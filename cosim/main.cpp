// Option C: live ARM (Unicorn C API) + DSP (dsp56300 core) co-simulation.
//
// One process runs the POD 2.0 ARM firmware and the DSPB56364 core together:
// the ARM's SPI0 drives the DSP's SHI live, the DSP is booted by the ARM's own
// blob load through a modelled bootstrap path, the two clocks are interleaved in
// sub-frame slices, and pots / MIDI can be changed while audio runs.
//
// Modes:
//   --pass1   boot with the Python-equivalent X-dict DSP model; write the DSP
//             transcript and the ARM speed
//   --cosim   full co-simulation: DSP boots from the ARM's blobs, audio captured,
//             live controls applied
//
// This file is a C++ port of round_b2/armemu2.py (the reference for behaviour);
// OPTION_C_REPORT.md documents the scheduler, HREQ choice, bootstrap model,
// speed numbers and every ASSUMPTION.

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <unicorn/unicorn.h>

#include "dsp56kEmu/dsp.h"
#include "dsp56kEmu/memory.h"
#include "dsp56kEmu/peripherals.h"
#include "dsp56kEmu/esai.h"
#include "dsp56kEmu/shi.h"
#include "dsp56kEmu/audio.h"
#include "dsp56kEmu/aar.h"
#include "dsp56kEmu/interrupts.h"
#include "dsp56kEmu/types.h"
#include "dsp56kBase/logging.h"

// Option C11: the analog circuit around the codec (the same model the engine library and the
// plugin use: one implementation, engine/podanalog.h).
#include "../engine/podanalog.h"
#if defined(PODSCHEME_ENGINE)
// Option C13 Step 1: the per-thread allocation counter (the engine's zero-allocation proof).
#include "../engine/podalloc.h"
#endif

using namespace dsp56k;

static constexpr uint32_t kProgRamWords = 0x500;
static constexpr uint32_t kExtEnd = 0x270000;
// 31.25 kHz (CONTEXT_v4 section 3): firmware ms<->samples constant 31250, codec MCLK
// 256*fs = 8 MHz from the 16 MHz reference, 64*fs = 2 MHz = the ESAI bit clock, and
// TCCR/RCCR=$7C0301 takes the bit clock from HCKT (8 MHz / 2 / 2). At the 100 MHz DSP
// clock one slot is 1600 cycles and one 2-slot frame is 3200 cycles.
static constexpr double kSampleRate = 31250.0;
static constexpr uint64_t kCyclesPerSlot = 1600;
static constexpr uint64_t kDspCyclesPerFrame = 2 * kCyclesPerSlot;
static constexpr double kArmInstrPerFrame = 60000000.0 / 31250.0;

static constexpr uint32_t FLASH_BASE = 0x80000000;
static constexpr uint32_t FLASH_SIZE = 0x80000;
static constexpr uint32_t RAM_BASE = 0x40000000;
static constexpr uint32_t RAM_SIZE = 0x4000;
static constexpr uint32_t APP_BASE = 0x80009000;
static constexpr uint32_t VEC_BASE = 0x00000000;
static constexpr uint32_t VEC_SIZE = 0x1000;

static constexpr uint32_t WDT = 0xE0000000;
static constexpr uint32_t T0 = 0xE0004000;
static constexpr uint32_t T1 = 0xE0008000;
static constexpr uint32_t UART0 = 0xE000C000;
static constexpr uint32_t UART1 = 0xE0010000;
static constexpr uint32_t SPI0 = 0xE0020000;
static constexpr uint32_t GPIO = 0xE0028000;
static constexpr uint32_t PINSEL = 0xE002C000;
static constexpr uint32_t ADC_BASE = 0xE0034000;
static constexpr uint32_t SCB = 0xE01FC000;
static constexpr uint32_t EMC = 0xFFE00000;
static constexpr uint32_t VIC = 0xFFFFF000;

static bool inRange(uint32_t a, uint32_t base, uint32_t size)
{
    return a >= base && a < base + size;
}

static std::string hexStr(uint32_t v)
{
    char b[16];
    std::snprintf(b, sizeof(b), "%X", v);
    return b;
}

// ---------------------------------------------------------------------------
// --rt: one emulated clock and the rendezvous rule (BRIEF_OPTION_C6, steps 1 and 2)
//
// Emulated time is counted in DSP cycles since power-on (100 MHz) for both threads:
//   T_arm = ARM instructions * 100 / N   (the lockstep ratio of --cosim, --arm-mips N)
//   T_dsp = idle cycles + the DSP's own cycle counter, which starts at power-on
// The DSP's counter does not run while the harness executes nothing, i.e. while the DSP
// waits in its boot ROM for host words; that time is counted as idle, so T_dsp keeps
// advancing there (in --cosim the ARM is the only clock then, and the same accounting
// is applied, see g_dspIdleCycles).
//
//   R1  the DSP never runs ahead of the ARM: it runs while T_dsp < T_arm and stops at the
//       peripheral service point where it catches up (the service point the core calls
//       inside blocks and DO loops - not a per-instruction poll).
//   R2  the ARM leads by at most L = --rt-ahead-ms of emulated time; beyond that it waits.
//
// Every ARM access that observes or changes the DSP - the SPI word that completes a
// transfer, and every sample of HREQ (P0.24) - publishes (kind, data, T_arm) and waits
// until the DSP thread has reached T_arm. The DSP thread performs the operation there
// (the SHI exchange, or the Table 7-5 sample), publishes the result and only then
// continues. The two threads therefore observe each other only at defined emulated times.
// ---------------------------------------------------------------------------
enum RtRequestKind : uint32_t
{
    kRtSpiWord = 1,     // reqData = the host word; result = the SHI's TX word
    kRtHreq    = 2,     // result = HREQ ready (1) / busy (0), Table 7-5 at T_arm
    kRtDspReset = 3,    // Option C9: RESET_DSP was asserted; the DSP performs it at T_arm
    /*	Option C14: sample HTX (SHI::peekTx) at the transfer start. An SPI slave loads its shift
        register when the transfer begins, so this is the word the ARM receives - the exchange
        op that delivers the word cannot supply it, because it runs at the END of the transfer
        and therefore before the DSP's handler has answered it (Step 1's mechanism). */
    kRtSpiPeek  = 4
};

// Option C9 Step 2: the headless engine's audio path. When set (engine/podengine.cpp), the
// DSP thread's ESAI callbacks take the two input samples from and pass the two output samples
// to the engine instead of the built-in test tone and the --rt block handover.
struct RtEngineAudio
{
    void* ctx = nullptr;
    // Option C11: both codec input slots (clean, hot), see engine/podanalog.h
    void (*rx)(void* _ctx, uint64_t _frame, float& _clean, float& _hot) = nullptr;
    void (*tx)(void* _ctx, uint64_t _frame, float _l, float _r) = nullptr;
    // Option C12: the DSP thread's pacing gate, called at the top of every run-loop iteration
    // (never from inside DSP execution). It blocks until the DSP may produce again - the host
    // has input for it and room in its output ring - or until the engine is stopping. This is
    // what makes the DSP, not the ARM, the clock master: audio production never waits for the
    // ARM. 0 = no gate (cosim --rt, the C6 lockstep).
    void (*pace)(void* _ctx) = nullptr;
};
static thread_local RtEngineAudio* g_rtEngineAudio = nullptr;   // Option C16 Step 3: per instance (per DSP thread)

struct RtShared
{
    // the one clock (DSP cycles since power-on); one writer each
    std::atomic<uint64_t> tArm{0};
    std::atomic<uint64_t> tDsp{0};
    std::atomic<uint64_t> aheadCycles{500000};
    // Option C12: the engine's scheduling mode. dspMaster = the DSP produces audio paced by
    // the host and never waits for the ARM; the ARM follows behind it by armOffset DSP cycles
    // and every ARM operation is applied at the DSP time its own rule computes (rtRequest).
    // false (cosim --rt) = the C6 lockstep: the DSP never runs ahead of the ARM (R1/R2).
    std::atomic<bool> dspMaster{false};
    std::atomic<uint64_t> armOffset{0};        // O: the ARM stays this far behind T_dsp
    std::atomic<bool> prodReady{false};        // the host is feeding audio: gate the DSP on input
    // The last performed operation's two times: the spacing rule of rtRequest needs them.
    std::atomic<uint64_t> lastOpArm{0};
    std::atomic<uint64_t> lastOpDsp{0};
    // Option C12 statistics: the DSP's lead over the ARM at the operation (signed) and the
    // arm-time vs dsp-time spacing of consecutive operations (the C6 rule's margin).
    std::atomic<int64_t> leadMin{0}, leadMax{0};
    std::atomic<uint64_t> spaceMin{~0ull};
    std::atomic<uint64_t> paceParks{0};        // the DSP stopped to wait for the host
    std::atomic<uint64_t> paceParkUs{0};
    // Option C12: the engine's control requests (flash save/load) are serviced at the top of the
    // ARM loop; when the ARM is waiting behind the DSP and the host has stopped feeding audio,
    // that wait must end so the request can run.
    std::atomic<bool> armEscape{false};
    /*	Option C43: a read-only control request (the host saves its project) is waiting. The ARM answers
        it even from inside a rendezvous: with the host's audio stopped the DSP is parked on its input,
        the rendezvous can't end, and the save used to give up after 5 s without the user's presets.
        ctrlFn runs on the ARM thread, inside Unicorn's hook, so it may only read.
    */
    std::atomic<bool> ctrlRead{false};
    void (*ctrlFn)(void*) = nullptr;
    void* ctrlCtx = nullptr;
    // rendezvous: one operation in flight, ARM publishes, DSP performs
    std::atomic<uint32_t> reqSeq{0};
    std::atomic<uint32_t> reqKind{0};
    std::atomic<uint32_t> reqData{0};
    std::atomic<uint64_t> reqTime{0};
    std::atomic<uint32_t> reqAck{0};
    std::atomic<uint32_t> reqResult{0};
    // progress
    std::atomic<uint64_t> frames{0};
    std::atomic<uint64_t> dspInstr{0};
    std::atomic<uint32_t> dspPc{0};
    std::atomic<bool>     programLoaded{false};   // the engine program is in P memory
    std::atomic<bool>     dspIdleClock{true};     // boot ROM: the DSP clock is the ARM's (see below)
    std::atomic<bool>     dspParked{false};
    std::atomic<bool>     stop{false};
    /*	PODSCHEME (Option C20): the bootstrap loader's word queue. The ROM's SHI loader consumes a
        word the moment it arrives (ASSUMPTION A6 of C3) and no word of a blob has an answer, so a
        boot word needs neither a rendezvous nor a result: the ARM pushes it, the DSP thread applies
        it with bootFeed() in order. Single producer (ARM) / single consumer (DSP): the head/tail
        atomics are enough. The ARM keeps the rendezvous on the LAST word of each blob, which is the
        one place the SHI path needs an ordering point (programLoaded becomes visible there).
    */
    static constexpr uint32_t kBootQueue = 2048;  // the largest blob seen is 1271 words
    uint32_t bootQ[kBootQueue] = {};
    std::atomic<uint32_t> bootQHead{0};           // ARM: one past the last word pushed
    std::atomic<uint32_t> bootQTail{0};           // DSP thread: one past the last word taken
    std::atomic<uint64_t> bootQWords{0};          // words taken from the queue (diagnostic)

    bool bootPush(uint32_t _w)
    {
        const uint32_t head = bootQHead.load(std::memory_order_relaxed);
        const uint32_t tail = bootQTail.load(std::memory_order_acquire);
        if (head - tail >= kBootQueue) return false;      // full: the caller rendezvouses instead
        bootQ[head & (kBootQueue - 1)] = _w;
        bootQHead.store(head + 1, std::memory_order_release);
        return true;
    }
    bool bootPop(uint32_t& _w)
    {
        const uint32_t tail = bootQTail.load(std::memory_order_relaxed);
        if (tail == bootQHead.load(std::memory_order_acquire)) return false;
        _w = bootQ[tail & (kBootQueue - 1)];
        bootQTail.store(tail + 1, std::memory_order_release);
        bootQWords.fetch_add(1, std::memory_order_relaxed);
        return true;
    }
    bool bootEmpty() const
    {
        return bootQHead.load(std::memory_order_acquire) == bootQTail.load(std::memory_order_acquire);
    }
    uint32_t bootQueued() const
    {
        return bootQHead.load(std::memory_order_acquire) - bootQTail.load(std::memory_order_acquire);
    }
    void bootClear()
    {
        bootQTail.store(bootQHead.load(std::memory_order_acquire), std::memory_order_release);
    }
    std::mutex mtx;
    std::condition_variable cvArm;            // DSP -> ARM: request done / clock advanced
    std::condition_variable cvDsp;            // ARM -> DSP: clock advanced / request published
};

// A waiter holds the mutex while it tests its predicate, so a state change is published
// through the same mutex before the wakeup - otherwise a notify that arrives between the
// test and the wait is lost and the thread sleeps forever.
static void rtNotify(std::mutex& _m, std::condition_variable& _cv)
{
    { std::lock_guard<std::mutex> lk(_m); }
    _cv.notify_one();
}

// The audio block handover of --rt (C6 step 3): the DSP thread produces blocks of
// --rt-block frames, the ARM thread plays them. A bounded queue, so a consumer that falls
// behind (overrun: the block is dropped) and a producer that falls behind (underrun: the
// consumer would have nothing to play) are counted instead of being absorbed silently.
struct AudioBlockQueue
{
    std::mutex mtx;
    std::deque<std::vector<float>> q;
    // Option C11: the codec sends two channels; the right one travels in a second queue so
    // the player gets both blocks of the same push.
    std::deque<std::vector<float>> qR;
    size_t capacity = 1024;                   // 1024 * 64 frames = 2.1 s of audio
    uint64_t produced = 0, consumed = 0;
    uint64_t framesProduced = 0, framesConsumed = 0;
    uint64_t overruns = 0, underruns = 0, maxDepth = 0;

    void push(std::vector<float>&& b, std::vector<float>&& bR = {})
    {
        std::lock_guard<std::mutex> lk(mtx);
        if (q.size() >= capacity) { ++overruns; return; }
        framesProduced += b.size();
        q.push_back(std::move(b));
        qR.push_back(std::move(bR));
        ++produced;
        if (q.size() > maxDepth) maxDepth = q.size();
    }

    // the player: takes everything that has arrived. A block that never arrives is the
    // underrun the end of the run checks for (framesConsumed != framesProduced)
    void drain(std::vector<float>& _out, std::vector<float>& _outR)
    {
        std::deque<std::vector<float>> local, localR;
        {
            std::lock_guard<std::mutex> lk(mtx);
            local.swap(q);
            localR.swap(qR);
        }
        size_t k = 0;
        for (auto& b : local)
        {
            _out.insert(_out.end(), b.begin(), b.end());
            framesConsumed += b.size();
            ++consumed;
            if (k < localR.size()) { _outR.insert(_outR.end(), localR[k].begin(), localR[k].end()); }
            ++k;
        }
    }
    bool starved() const { return framesConsumed < framesProduced; }
};

// ---------------------------------------------------------------------------
// DSP machine (from dspboot/main.cpp, minus the preloaded variant)
// ---------------------------------------------------------------------------
struct MemValidator final : IMemoryValidator
{
    bool memValidateAccess(EMemArea, TWord, bool) const override { return true; }
};

struct DspMachine
{
    MemValidator validator;
    Memory mem;
    Peripherals56362 periph;
    PeripheralsNop nop;
    DSP dsp;
    uint64_t instructions = 0;
    // the top-level scheduler state: a program has been loaded through the
    // bootstrap FSM, and the ESAI clock has been started (TE/RE by the variant)
    bool programLoaded = false;
    bool esaiStarted = false;

    DspMachine()
        : mem(validator, kProgRamWords, kExtEnd, kExtEnd)
        , dsp(mem, &periph, &nop)
    {
        periph.setDeviceId(0x364);
        periph.getEsaiClock().setExternalClockFrequency(16000000);
        periph.getEsaiClock().setSamplerate(static_cast<uint32_t>(kSampleRate + 0.5));
        periph.getEsai().setReadRxCallback([](uint64_t& idx, Audio::RxFrame& f)
        {
            f.resize(2);
            f[0] = Audio::RxSlot{};
            f[1] = Audio::RxSlot{};
            ++idx;
        });
        periph.getEsai().setWriteTxCallback([](uint64_t& idx, const Audio::TxFrame&)
        {
            ++idx;
        });
        periph.getEsaiClock().setEnabled(false);
    }

    void enableEsaiClock()
    {
        // Option C4 step 1: 31.25 kHz is the default. POD_CPS overrides the cycles per
        // slot (1024 restores the pre-C4 48.828 kHz configuration as an experiment).
        const char* cps = std::getenv("POD_CPS");
        periph.getEsaiClock().setCyclesPerSample(cps ? std::atoi(cps) : static_cast<int>(kCyclesPerSlot));
        periph.getEsaiClock().setClockSource(EsxiClock::ClockSource::Cycles);
        periph.getEsaiClock().setEnabled(true);
        periph.getEsaiClock().restartClock();
    }

    /*	Option C9: the DSP's RESET pin. RESET_DSP is driven by the MCU's P2.16 (schematic
        sheet 1: MCU pin 132 -> RESET_DSP, 4.75k pull-down R46) and goes to the DSP's RESET
        pin 29 through R34; active low. The firmware pulses it in dsp_boot (0x8000BAD0:
        set/clr/set on P2.16) before each DSP program load, so a re-bootstrap is a real
        reset: the CPU goes back to its bootstrap ROM and the next host words are taken by
        the bootstrap FSM (bootFeed) instead of the running program's SHI handler.
    */
    void resetDsp()
    {
        dsp.resetCpu(0xFF0000);
        periph.reset();
        periph.getEsaiClock().setEnabled(false);
        for (uint32_t a = 0; a < kProgRamWords; ++a) dsp.memWriteP(static_cast<TWord>(a), 0);
        dsp.clearOpcodeCache();
#if COSIM_HAVE_JIT
        // Option C9: the JIT's translated blocks are keyed by PC and hold the old program's
        // semantics; after P memory changed they must not be reused (the second reload of a
        // re-bootstrap otherwise executes the previous program's blocks at the same PCs).
        dsp.getJit().destroyAllBlocks();
#endif
        programLoaded = false;
        esaiStarted = false;
    }

    void loadWords(TWord start, const std::vector<TWord>& words)
    {
        for (size_t i = 0; i < words.size(); ++i)
            dsp.memWriteP(static_cast<TWord>(start + i), words[i]);
        dsp.clearOpcodeCache();
    }

    // One interpreted instruction. The DSP is only ever executed from the
    // top-level loop of the co-simulation, never from an ARM (Unicorn) callback;
    // dsp56k::g_hostService (called by execInterpreter before every instruction)
    // advances the ARM from in here, so the two clocks stay interleaved.
    bool inStep = false;    // Option C9 diagnostic: is this the co-sim main loop's DSP step?
    // Option C9: the DSP's RESET_DSP line was asserted by the ARM. The reset itself must not
    // run inside the ARM's Unicorn callback (hostService is called at the top of
    // execInterpreter, so changing the PC there would fetch at the new address in the same
    // exec), so the GPIO handler only raises this flag and the owner of the DSP thread
    // performs it between steps.
    std::atomic<bool> resetPending{false};
    void step()
    {
        inStep = true;
        dsp.exec();
        inStep = false;
        ++instructions;
    }

    // "in the bootstrap ROM": no program in P memory yet, or the init blob's
    // jmp $FF0000 took the PC outside it. While this is true the ARM's SPI words
    // go to the bootstrap FSM (as the ROM's SHI loader would take them), not to
    // the running program's SHI handler.
    bool runningFromProgRam() const
    {
        return programLoaded && dsp.getPC().toWord() < kProgRamWords;
    }

    TWord pc() const { return dsp.getPC().toWord(); }
};

// ---------------------------------------------------------------------------
// One ARM->DSP protocol transaction of the transcript.
//
// Option C13: fixed storage. emitTxn() runs on the ARM thread for every protocol word (the
// peak meter alone is ~30 reads/s, and a preset load is hundreds of words), so a
// std::string origin plus a std::vector data was several allocations per transaction - the
// Step 1 rule (zero allocations on the emulation threads after settle) forbids that. The
// origin is the kPrims name (a string literal), the data words are inline, and the
// transcript format is unchanged.
struct Txn
{
    enum { kMaxData = 64 };         // the longest op-4 stream measured is 36 words
    uint64_t seq = 0;
    uint64_t instr = 0;
    const char* origin = "?";
    uint32_t caller = 0;
    uint32_t op = 0;
    uint32_t addr = 0;
    uint32_t nData = 0;
    uint32_t data[kMaxData] = {};
    int64_t answer = -1;
};

struct AudioEvent
{
    uint64_t frame = 0;
    std::string what;
    bool done = false;
    int64_t firstWriteFrame = -1;
    int64_t audibleFrame = -1;
    // C5 step 3 stress: the event carries what to do, so the schedule can be generated
    //   kind 0 = named event of the C4 step-3 schedule (matched by its text)
    //   kind 1 = pot: channel + value;  kind 2 = MIDI program change: value = program
    int kind = 0;
    int channel = 0;
    uint32_t value = 0;
    std::vector<uint8_t> bytes;     // Option C8: --midi raw bytes
};

// ---------------------------------------------------------------------------
// Option C13 Step 1: the peripheral register store.
//
// It was a std::map<uint32_t,uint32_t>: every first write of a register allocated a 40-byte
// node, on the ARM thread, inside the firmware's I/O path (the allocation counter measured
// ~100 per second of play). A fixed open-addressed table does the same job - get() returns 0
// for an absent register, operator[] inserts - without a single allocation. The register set
// of this chip is a few dozen addresses, so 512 slots is generous; a full table drops the
// write and counts it instead of growing.
class RegStore
{
public:
    static constexpr uint32_t kCap = 512;
    static constexpr uint32_t kMask = kCap - 1;

    uint32_t get(uint32_t _key) const
    {
        for (uint32_t i = slot(_key);; i = (i + 1) & kMask)
        {
            if (!m_slots[i].used) return 0;
            if (m_slots[i].key == _key) return m_slots[i].val;
        }
    }
    bool has(uint32_t _key) const
    {
        for (uint32_t i = slot(_key);; i = (i + 1) & kMask)
        {
            if (!m_slots[i].used) return false;
            if (m_slots[i].key == _key) return true;
        }
    }
    uint32_t& operator[](uint32_t _key)
    {
        for (uint32_t i = slot(_key);; i = (i + 1) & kMask)
        {
            if (!m_slots[i].used)
            {
                if (m_count < kCap)
                {
                    m_slots[i].used = true;
                    m_slots[i].key = _key;
                    m_slots[i].val = 0;
                    ++m_count;
                    return m_slots[i].val;
                }
                ++m_dropped;
                m_overflow = 0;
                return m_overflow;
            }
            if (m_slots[i].key == _key) return m_slots[i].val;
        }
    }
    size_t size() const { return m_count; }
    uint64_t dropped() const { return m_dropped; }
    void clear()
    {
        for (uint32_t i = 0; i < kCap; ++i) m_slots[i] = Slot();
        m_count = 0;
        m_dropped = 0;
    }
    template <typename Fn> void forEach(Fn _fn) const
    {
        for (uint32_t i = 0; i < kCap; ++i)
            if (m_slots[i].used) _fn(m_slots[i].key, m_slots[i].val);
    }

private:
    struct Slot { uint32_t key = 0; uint32_t val = 0; bool used = false; };
    static uint32_t slot(uint32_t _key) { return (_key ^ (_key >> 12) ^ (_key >> 24)) & kMask; }
    Slot m_slots[kCap];
    uint32_t m_count = 0;
    uint64_t m_dropped = 0;
    uint32_t m_overflow = 0;
};

// ---------------------------------------------------------------------------
/*	PODSCHEME (Option C20): the reload window recorder.

	Entering or leaving the tuner makes the firmware pulse RESET_DSP and load another program
	(425 or 1271 words through the bootstrap FSM). The window this records runs from that RESET_DSP
	edge to the first NON-ZERO sample the new program produces, and it is timed three ways:
	  * emulated DSP cycles (the clock that survives the reset: the ARM's, while the DSP is in its
	    boot ROM) - that is the *faithful* silence the hardware would also have;
	  * audio frames produced (the engine's frame counter);
	  * wall time, and on the DSP thread where that wall time went.
	The recorder is off unless POD_RELOAD_LOG=1; the function pointers below are filled by whichever
	harness runs (the --rt engine or the lockstep loop) because only it knows its clocks, rings and
	counters.
*/
struct ReloadSource
{
	uint64_t (*emu)() = nullptr;			// emulated DSP-cycle clock
	uint64_t (*frames)() = nullptr;			// audio frames produced
	uint64_t (*padded)() = nullptr;			// host samples padded so far (engine only)
	uint64_t (*armOps)() = nullptr;			// ARM-side rendezvous operations
	uint64_t (*armWaitUs)() = nullptr;		// ARM-side wall time in those rendezvous
	uint64_t (*execUs)() = nullptr;			// DSP thread: wall time executing
	uint64_t (*execInterpUs)() = nullptr;	// DSP thread: wall time in the interpreter/ROM phase
	uint64_t (*gateUs)() = nullptr;			// DSP thread: wall time parked at the pacing gate
	uint64_t (*idleUs)() = nullptr;			// DSP thread: wall time waiting for work
	uint64_t (*allocDsp)() = nullptr;		// DSP thread allocations
};

struct ReloadRecorder
{
	ReloadSource src;
	bool     on = false;
	int      idx = 0;
	bool     open = false;
	double   wall0 = 0.0, wallStart = 0.0;
	uint64_t emu0 = 0, frames0 = 0, padded0 = 0, armOps0 = 0, armWait0 = 0;
	uint64_t exec0 = 0, execI0 = 0, gate0 = 0, idle0 = 0, compile0 = 0, compileN0 = 0, alloc0 = 0;
	uint64_t instr0 = 0;
};
static ReloadRecorder g_reload;

static double reloadNow()
{
	return std::chrono::duration<double>(
		std::chrono::steady_clock::now().time_since_epoch()).count();
}

static uint64_t reloadRead(uint64_t (*_fn)())
{
	return _fn ? _fn() : 0;
}

static bool reloadEnabled()
{
	static const bool on = []()
	{
		g_reload.on = std::getenv("POD_RELOAD_LOG") != nullptr;
		return g_reload.on;
	}();
	return on;
}

// The RESET_DSP falling edge: open a window (the counters of the previous one are closed by the
// first non-zero output; if a reset arrives while a window is open, the window is restarted).
static void reloadResetEvent()
{
	if (!reloadEnabled())
		return;
	auto& r = g_reload;
	if (r.wallStart == 0.0)
		r.wallStart = reloadNow();
	r.open = true;
	++r.idx;
	r.wall0 = reloadNow();
	r.emu0 = reloadRead(r.src.emu);
	r.frames0 = reloadRead(r.src.frames);
	r.padded0 = reloadRead(r.src.padded);
	r.armOps0 = reloadRead(r.src.armOps);
	r.armWait0 = reloadRead(r.src.armWaitUs);
	r.exec0 = reloadRead(r.src.execUs);
	r.execI0 = reloadRead(r.src.execInterpUs);
	r.gate0 = reloadRead(r.src.gateUs);
	r.idle0 = reloadRead(r.src.idleUs);
	r.compile0 = dsp56k::g_jitCompileUs;
	r.compileN0 = dsp56k::g_jitCompileCount;
	r.alloc0 = reloadRead(r.src.allocDsp);
}

// One output frame of the running DSP program: closes the window at the first non-zero sample.
static inline void reloadOutputCheck(float _l, float _r)
{
	if (!g_reload.open || (_l == 0.0f && _r == 0.0f))
		return;
	auto& r = g_reload;
	r.open = false;

	const double wall1 = reloadNow();
	const uint64_t emu1 = reloadRead(r.src.emu);
	const uint64_t frames1 = reloadRead(r.src.frames);
	const uint64_t padded1 = reloadRead(r.src.padded);
	const uint64_t armOps1 = reloadRead(r.src.armOps);
	const uint64_t armWait1 = reloadRead(r.src.armWaitUs);
	const uint64_t exec1 = reloadRead(r.src.execUs);
	const uint64_t execI1 = reloadRead(r.src.execInterpUs);
	const uint64_t gate1 = reloadRead(r.src.gateUs);
	const uint64_t idle1 = reloadRead(r.src.idleUs);
	const uint64_t compile1 = dsp56k::g_jitCompileUs;
	const uint64_t compileN1 = dsp56k::g_jitCompileCount;
	const uint64_t alloc1 = reloadRead(r.src.allocDsp);

	const double emuMs = double(emu1 - r.emu0) / 1e5;		// 100 MHz DSP clock
	const double wallMs = (wall1 - r.wall0) * 1000.0;
	const double sinceStart = wall1 - r.wallStart;
	std::fprintf(stderr,
		"[reload] #%d reset at wall %.4f s, frame %llu -> first non-zero output after %llu frames "
		"(%.2f ms emulated), wall %.2f ms\n"
		"[reload]     window: exec %.2f ms (JIT %.2f / interpreter %.2f), JIT compile %.2f ms in %llu blocks, "
		"gate %.2f ms, dsp-wait %.2f ms, ARM rendezvous %llu ops / %.2f ms, padded %llu samples, "
		"DSP alloc %llu\n",
		r.idx, r.wall0 - r.wallStart, (unsigned long long)r.frames0,
		(unsigned long long)(frames1 - r.frames0), emuMs, wallMs,
		double(exec1 - r.exec0) / 1000.0, double(exec1 - execI1 - (r.exec0 - r.execI0)) / 1000.0,
		double(execI1 - r.execI0) / 1000.0, double(compile1 - r.compile0) / 1000.0,
		(unsigned long long)(compileN1 - r.compileN0),
		double(gate1 - r.gate0) / 1000.0, double(idle1 - r.idle0) / 1000.0,
		(unsigned long long)(armOps1 - r.armOps0), double(armWait1 - r.armWait0) / 1000.0,
		(unsigned long long)(padded1 - r.padded0), (unsigned long long)(alloc1 - r.alloc0));
	(void)sinceStart;
}

// ---------------------------------------------------------------------------
struct ArmMachine
{
    uc_engine* uc = nullptr;
    DspMachine* dsp = nullptr;
    bool realDsp = false;
    bool fatal = false;
    std::string fatalMsg;

    uint64_t instr = 0;
    uint32_t memmap = 3;
    std::vector<uint8_t> image;
    uint32_t imageEnd = APP_BASE;

    // SST39VF400A
    int flState = 0;
    std::vector<std::string> flashLog;
    uint64_t flashOpsCount = 0;          // Option C13: every flash operation (text is optional)
    std::vector<uint8_t> flashFill;      // Option C13: the erase buffer, allocated once

    uint32_t gpioOut[4] = {0, 0, 0, 0};
    uint32_t gpioDir[4] = {0, 0, 0, 0};
    uint32_t gpioIn[4] = {0, 0, 0, 0};
    // Option C8: the front-panel model (see the constants above). In --inputs real the
    // P1.16..P1.21 image lines and the P3.21/22/24/25 sense lines come from these.
    uint32_t panelPressed = 0;          // switches held, bit = scan index (6..13)
    uint32_t panelKnob[2] = {0, 0};     // encoder positions, [0] = E1/group0, [1] = E2/group1
    uint32_t panelJacks = 0;            // P3 sense lines, 1 = high
    // Option C9 Step 2: the engine's host-side inputs (null in the CLI modes). The host
    // thread stores them; panelImages() and the ADC read path load them on the ARM thread.
    std::atomic<uint32_t>* hostPanelPressed = nullptr;
    std::atomic<uint32_t>* hostPanelKnob = nullptr;    // [2] (E1, E2)
    std::atomic<uint32_t>* hostAdc = nullptr;          // [8] (ADC ch0..7)
    // Option C11: the P3 jack-sense lines (P3.21 headphones, P3.22 guitar, P3.24/25 direct
    // outs). The engine sets them from its "Outputs used" option; the CLI modes leave it null
    // and use g_jackLevels.
    std::atomic<uint32_t>* hostJacks = nullptr;
    uint32_t adcValue(int _ch) const
    {
        if (hostAdc) return hostAdc[_ch].load(std::memory_order_relaxed) & 0x3FF;
        return adcVal[_ch];
    }
    uint32_t panelImages() const;
    // Option C8 step 3: the DSP X dump at settle + 1.0 s (--dump-x)
    uint64_t dumpFrame = 0;
    bool dumpedX = false;
    bool dumpedX2 = false;              // Option C14: the POD_DUMP_X2 second dump
    bool dumpedArm = false;             // Option C17: the POD_DUMP_ARM RAM snapshot
    void dumpArm(const std::string& _path);
    bool dspDumped = false;             // Option C15: the POD_DUMP_DSP state dump
    void dumpX(const std::string& _path, bool _first = true);
    void dumpDspState(const std::string& _path);
    /*	Option C15: POD_DUMP_X_EVERY=frames:path[:fromFrame] - append X:0..0x1FF every that
        many engine frames after the settle, so a periodic signal can be traced cell by cell.
        Option C16 Step 2: the same line carries Y:0..0x1FF after a "|" - the waveshaper, the
        cab FIR and the A.I.R. block C keep their state and their outputs in Y memory, so a
        stage-by-stage HF analysis needs both areas at the same emulated frame. A reader that
        only wants X stops at the "|" (the C15 format is otherwise unchanged). */
    void dumpXEvery(const std::string& _path, uint64_t _from);
    // Option C6 step 2: which GPIO pins the firmware drives, and the PINSEL values it
    // writes - the evidence for "which lines face the DSP"
    uint32_t gpioSetSeen[4] = {0, 0, 0, 0}, gpioClrSeen[4] = {0, 0, 0, 0}, gpioDirSeen[4] = {0, 0, 0, 0};
    RegStore pinselSeen;          // Option C13: fixed, allocation-free (see RegStore)
    uint32_t adcVal[8] = {0x200, 0x200, 0x200, 0x200, 0x200, 0x200, 0x200, 0x200};
    uint32_t adcCr = 0, adcDr = 0;

    RegStore treg[2];             // Option C13: fixed, allocation-free
    uint32_t tcnt[2][2] = {{0, 0}, {0, 0}};
    uint32_t tir[2] = {0, 0};

    uint32_t vicEnable = 0, vicSelect = 0, vicSoft = 0, vicDef = 0;
    uint32_t vicVectAddr[16] = {0};
    uint32_t vicVectCntl[16] = {0};
    // HREQ statistics: polls per SPI word (max/mean), and the count of words whose
    // poll loop exceeded the firmware's 2000 retries (dsp_spi_xfer_word timeout)
    uint64_t bootBatchWords = 0;       // words batched (diagnostic)
    bool     bootBatchLegacy = false;  // POD_BATCH_LEGACY=1: the per-word rendezvous (C19 rule)
    /*	Option C20: the ARM's mirror of the bootstrap FSM, used only to decide which words may be
        batched. The DSP stays the only place the loader runs; the mirror exists because the
        batching must leave the LAST word of a blob on the rendezvous path - that is where
        programLoaded becomes visible and the next word is a SHI word. The routing rule mirrored
        here is the DSP's own: the FSM takes the words until a blob with more than 64 words
        completes, then the program runs and the SHI takes them.
    */
    bool     bootBatchFsm = true;      // the DSP's romPhase, mirrored
    uint32_t bootBatchState = 0;       // 0 = count, 1 = start address, 2 = payload
    uint32_t bootBatchCount = 0, bootBatchLoaded = 0;
    static constexpr uint32_t kBootFsmMinWords = 64;

    // true when the word was queued (no rendezvous), false when it must take the rendezvous path
    bool bootBatchWord(uint32_t _w)
    {
        if (!rt || bootBatchLegacy || !bootBatchFsm) return false;
        bool last = false;
        switch (bootBatchState)
        {
        case 0: bootBatchCount = _w; bootBatchState = 1; break;
        case 1: bootBatchLoaded = 0; bootBatchState = bootBatchCount ? 2 : 0; break;
        default:
            if (++bootBatchLoaded >= bootBatchCount)
            {
                last = true;
                bootBatchState = 0;
                if (bootBatchCount > kBootFsmMinWords) bootBatchFsm = false;
            }
            break;
        }
        if (last) return false;                 // a blob's last word: the rendezvous and its ordering
        // A full queue cannot happen (2048 slots, the largest blob is 1271 words, and the loader
        // drains continuously). If it ever did, the rendezvous path is still correct: the DSP
        // drains the queue before it performs a rendezvoused word (performRequest), so the order
        // is kept either way.
        if (!rt->bootPush(_w)) return false;
        ++bootBatchWords;
        return true;
    }

    uint64_t hreqBusy = 0;
    uint64_t hreqPolls = 0;
    uint64_t hreqPollsThisWord = 0;
    uint64_t hreqWords = 0;
    uint64_t hreqPollsSum = 0;
    uint64_t hreqPollsMax = 0;
    uint64_t hreqTimeouts = 0;
    /*	PODSCHEME (Option C19 Step 3): the polls of the words the firmware ABANDONED. Before this
        they stayed in hreqPollsThisWord and were added to the next word that completed, so
        "mean polls" divided them by the completed words - a single 2000-poll give-up dominated
        it. They are moved here, 2000 at a time, at the moment the retry limit is hit.
    */
    uint64_t hreqAbandonedPolls = 0;
    uint64_t spiWrites = 0;
    uint32_t lastHcsr = 0;
    uint64_t irqDelivered = 0;
    uint64_t irqChan[32] = {0};
    uint64_t dspResets = 0;             // Option C9: RESET_DSP edges seen (and acted on)
    uint32_t pclkDiv = 1, pllcon = 0;
    RegStore store;               // Option C13: fixed, allocation-free

    /*	C28 Step 1: the UART receive path, two producers and one consumer.
        - Producer A, the AUDIO thread (the plugin's processBlock: host MIDI and its own CCs):
          uartRxPushAudio(), a bounded lock-free SPSC ring of kUartRxRing bytes for UART0. The
          C27 code pushed into the std::deque below under uartRxMtx, and MSVC's deque allocates a
          16-byte block per 16 bytes pushed (and the ARM thread frees them as it pops) - on the
          audio thread, on every automation change. A full ring drops the WHOLE new message
          (never half of one) and counts it in uartRxDrops; it never blocks the callback.
        - Producer B, every other thread: the plugin's message thread (a program change from the
          UI), its control/log thread (the "program" control command), podhost, and this file's
          own scheduled events applied on the ARM thread. None of them is an audio thread, so
          uartRxPush() keeps the original deque + mutex for all of them (and for UART1).
        - The consumer is the ARM thread alone (readPeriph/irqInputs). It drains the audio ring
          FIRST and the deque second, a fixed order: each producer's messages keep their relative
          order, and because one push call is one message the two paths never interleave halves.
    */
    std::deque<uint8_t> uartRx[2];
    mutable std::mutex uartRxMtx;
    static constexpr size_t kUartRxRing = 4096;
    uint8_t uartRxRing[kUartRxRing] = {};
    std::atomic<uint32_t> uartRxRingHead{0}, uartRxRingTail{0};   // monotonic byte counters
    std::atomic<uint32_t> uartRxDrops{0};                         // whole messages dropped
    bool uartRxRingHas() const
    {
        return uartRxRingTail.load(std::memory_order_acquire) !=
               uartRxRingHead.load(std::memory_order_acquire);
    }
    bool uartRxRingPeek(uint8_t& _b) const
    {
        const uint32_t t = uartRxRingTail.load(std::memory_order_relaxed);
        if (t == uartRxRingHead.load(std::memory_order_acquire)) return false;
        _b = uartRxRing[t % kUartRxRing];
        return true;
    }
    bool uartRxDequePeek(int _u, uint8_t& _b) const
    {
        std::lock_guard<std::mutex> lk(uartRxMtx);
        if (uartRx[_u].empty()) return false;
        _b = uartRx[_u].front();
        return true;
    }
    bool uartRxRingPop1(uint8_t& _b)
    {
        const uint32_t t = uartRxRingTail.load(std::memory_order_relaxed);
        if (t == uartRxRingHead.load(std::memory_order_acquire)) return false;
        _b = uartRxRing[t % kUartRxRing];
        uartRxRingTail.store(t + 1, std::memory_order_release);
        return true;
    }
    bool uartRxDequePop1(int _u, uint8_t& _b)
    {
        std::lock_guard<std::mutex> lk(uartRxMtx);
        if (uartRx[_u].empty()) return false;
        _b = uartRx[_u].front();
        uartRx[_u].pop_front();
        return true;
    }
    /*	C29 Step 1: the consumer finishes a message before it switches source.
        Two producers feed UART0 - the audio thread's ring (the plugin's CCs) and the deque (the
        message thread's program changes, the ARM thread's own events) - and the ARM thread is the
        only consumer. The C28 code took from the ring first ON EVERY BYTE, so a program change
        whose C0 had just been read could get a CC's bytes ahead of its program number: the firmware
        then saw `C0 B0 cc vv nn` and lost the program change (cosim --rx-order reproduces it).
        Now the consumer latches the source it is inside a message on: it keeps taking that
        source's bytes while the next one is a data byte (< 0x80) or F7, and switches only at a
        message boundary (where the ring still goes first) or when the latched source runs dry and
        the OTHER one holds the continuation. uartRxSrc is the ARM thread's own state - no lock, and
        none of the audio-side paths changed.
    */
    uint8_t uartRxSrc = 0;                    // 0 = none, 1 = the audio ring, 2 = the deque
    static bool uartRxContinues(uint8_t _b) { return _b < 0x80 || _b == 0xF7; }
    bool uartRxEmpty(int _u) const
    {
        if (_u == 0 && uartRxRingHas()) return false;
        std::lock_guard<std::mutex> lk(uartRxMtx);
        return uartRx[_u].empty();
    }
    bool uartRxPop(int _u, uint8_t& _b)
    {
        if (_u != 0) return uartRxDequePop1(_u, _b);   // UART1 has one producer path only
        if (uartRxSrc != 0)
        {
            const bool onRing = (uartRxSrc == 1);
            uint8_t peek = 0;
            const bool has = onRing ? uartRxRingPeek(peek) : uartRxDequePeek(0, peek);
            if (has && uartRxContinues(peek))
            {
                if (onRing ? uartRxRingPop1(_b) : uartRxDequePop1(0, _b)) return true;
            }
            if (!has)
            {
                // the latched source ran dry: the other one may hold the rest of this message
                uint8_t other = 0;
                const bool otherHas = onRing ? uartRxDequePeek(0, other) : uartRxRingPeek(other);
                if (otherHas && uartRxContinues(other))
                {
                    if (onRing ? uartRxDequePop1(0, _b) : uartRxRingPop1(_b))
                    {
                        uartRxSrc = onRing ? 2 : 1;
                        return true;
                    }
                }
            }
            uartRxSrc = 0;                             // a message boundary now
        }
        uint8_t b = 0;
        if (uartRxRingPop1(b)) { uartRxSrc = 1; _b = b; return true; }
        if (uartRxDequePop1(0, b)) { uartRxSrc = 2; _b = b; return true; }
        return false;
    }
    void uartRxPush(int _u, const uint8_t* _p, size_t _n)
    {
        std::lock_guard<std::mutex> lk(uartRxMtx);
        for (size_t i = 0; i < _n; ++i) uartRx[_u].push_back(_p[i]);
    }
    // The AUDIO thread's entry point (UART0 only): no lock, no allocation. One push call is one
    // message; if it does not fit, the whole message is dropped and counted (a real UART FIFO
    // overflow loses MIDI the same way).
    void uartRxPushAudio(const uint8_t* _p, size_t _n)
    {
        if (_p == nullptr || _n == 0) return;
        const uint32_t h = uartRxRingHead.load(std::memory_order_relaxed);
        const uint32_t t = uartRxRingTail.load(std::memory_order_acquire);
        if (kUartRxRing - size_t(h - t) < _n)
        {
            uartRxDrops.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        for (size_t i = 0; i < _n; ++i) uartRxRing[(h + uint32_t(i)) % kUartRxRing] = _p[i];
        uartRxRingHead.store(h + uint32_t(_n), std::memory_order_release);
    }
    std::vector<uint8_t> uartTxLog;
    // C27 Step 3: the plugin's MIDI-out ring. One producer (the ARM thread, inside the UART0 THR
    // write) and one consumer (the plugin's message thread). Lock-free, fixed size, no allocation;
    // a full ring drops the byte - the plugin drains it every 100 ms, so that only happens if the
    // firmware floods the UART, and a dropped byte must never block the emulation.
    static constexpr size_t kMidiOutRing = 1024;
    uint8_t midiOutRing[kMidiOutRing] = {};
    std::atomic<uint32_t> midiOutHead{0}, midiOutTail{0};
    void pushMidiOut(uint8_t b)
    {
        const uint32_t h = midiOutHead.load(std::memory_order_relaxed);
        if (h - midiOutTail.load(std::memory_order_acquire) >= kMidiOutRing) return;
        midiOutRing[h % kMidiOutRing] = b;
        midiOutHead.store(h + 1, std::memory_order_release);
    }
    int readMidiOut(uint8_t* dst, int max)
    {
        const uint32_t t = midiOutTail.load(std::memory_order_relaxed);
        const uint32_t h = midiOutHead.load(std::memory_order_acquire);
        int n = 0;
        while (t + uint32_t(n) < h && n < max)
        {
            dst[n] = midiOutRing[(t + uint32_t(n)) % kMidiOutRing];
            ++n;
        }
        midiOutTail.store(t + uint32_t(n), std::memory_order_release);
        return n;
    }
    bool threPend[2] = {true, true};

    // SPI <-> DSP
    uint32_t spiWord = 0;
    int spiByteIdx = 0;
    uint32_t spiRespWord = 0;       // the 24-bit word this transfer shifts in (latched at byte 0)
    uint32_t spiPendingResp = 0;    // the pass1 model's answer for the next transfer
    uint32_t spiRxByte = 0;
    uint32_t lastExchangeTx = 0;    // word returned by the most recent SHI exchange

    /*	Option C14 Step 1 (d): the read-answer check. The DSP's read handler loads the answer
        with `movep x:(r5),x:<<M_HTX` (variant 1: P:0x72). At that instruction the answer must
        be x:(r5) in the DSP's own memory and r5 must be the address the ARM sent; the word the
        ARM then receives in the 4th transfer of the read command must be that value. The
        observations are taken on the DSP side (at the instruction) and on the ARM side (when
        the transcript records the answer), so the reference is checked against the DSP's memory
        and not against an earlier run.
    */
    static constexpr uint32_t kAnswerWritePc = 0x72;
    struct AnswerCheck
    {
        uint64_t frame = 0, dspCycles = 0, armInstr = 0;
        uint32_t asked = 0;         // the address the ARM's read command named
        uint32_t r5 = 0;            // the address the DSP's handler used, x:(r5)
        uint32_t htx = 0;           // HTX right after the handler wrote it (SHI::peekTx)
        uint32_t dspMem = 0;        // x:(r5) read from the DSP's own memory
        uint32_t arm = 0;           // the word the ARM received (the transcript's answer)
        bool dspOk = false, armSeen = false, armOk = false;
        // Option C14 step 2: the handler's reload latency - DSP cycles from the exchange that
        // delivered the command's 3rd word to the answer write (the quantity a "HTX at the
        // next transfer's start" design would have to be larger than)
        uint64_t latency = 0;
    };
    std::vector<AnswerCheck> answers;   // --check-answers only, preallocated before audio starts
    size_t answersArmNext = 0;
    uint64_t answerSkipped = 0;         // P:0x72 reached but not executed (an interrupt won)
    uint64_t answerExchCycles = 0;      // DSP cycles right after the 3rd word's exchange
    bool answerExchValid = false;
    void observeDspAnswer(uint32_t _pcAfter);
    void recordArmAnswer(uint32_t _asked, uint32_t _word);
    bool writeAnswers(const std::string& _path);

    // X-dict DSP (pass1)
    std::map<uint32_t, uint32_t> xmem;
    int st = 0;
    uint32_t op = 0, opAddr = 0, opLen = 0, rdAnswer = 0;
    std::vector<uint32_t> opData;
    uint32_t pollAddr = 0x12E;
    uint64_t dspLastActivity = 0, dspLastChange = 0;
    // Option C22 Step 1: the mirror of that parser for the drive hook (0 = idle)
    int hookSt = 0;
    uint32_t hookAddr = 0, hookLen = 0, hookCount = 0;
    uint32_t driveHookWord(uint32_t _w);

    // --rt: the SPI link and the HREQ line go through the shared clock/rendezvous
    // (BRIEF_OPTION_C6); rt == nullptr in the other modes
    RtShared* rt = nullptr;
    // --rt: the audio block handover to the ARM thread (step 3)
    AudioBlockQueue audioHandover;

    // Option C6: the ARM's side of the rendezvous, and its statistics
    uint32_t rtSeq = 0;                 // request id, ARM thread only
    uint64_t rtRendezvous = 0;          // operations published (SPI words + HREQ samples)
    uint64_t rtRendezvousWaitUs = 0;    // wall clock spent waiting for the DSP thread
    uint64_t rtRendezvousTimeouts = 0;
    /*	Option C17 Step 3: HREQ polls the DSP thread could not answer in time (it was parked on the
        host's input gate, e.g. while the host saves its state and stops feeding audio). Each of
        them used to be a 20 s block inside a Unicorn hook, which is how a state save lost the
        flash. Counted apart: a starved HREQ poll is not a data error, its answer is "not ready".
    */
    uint64_t rtHreqStarved = 0;
    uint64_t rtArmWaitUs = 0;           // wall clock spent behind the lead window (R2)
    uint64_t rtArmWaits = 0;
    double rtPublishWall = 0.0, rtRequestWall = 0.0, rtDrainWall = 0.0, rtStepWall = 0.0;
    uint64_t rtErrMax = 0, rtErrSum = 0, rtErrCount = 0;
    std::map<uint64_t, uint64_t> rtErrHist;   // T_dsp(at the operation) - T_arm (unused)
    // the last TX word the DSP returned (transfer k+1 reads it: the reply framing of C5)
    uint32_t rtReplyWord = 0;

    // Step 2: fractional PCLK cycles carried between timer steps
    double timerAcc = 0.0;

    // Option C7 step 2: the effective ARM rate per phase of the run
    struct PhaseStat { std::string name; uint64_t instr0 = 0, cyc0 = 0, instr1 = 0, cyc1 = 0; bool open = false; };
    std::vector<PhaseStat> phases;
    // the first 100 ms after the first MIDI program change (Option C7 step 2 asks for the rate there)
    bool     pcWinActive = false, pcWinDone = false;
    uint64_t pcWinInstr0 = 0, pcWinCycles0 = 0, pcWinInstr = 0, pcWinCycles = 0, pcWinEndFrame = 0;
    void phaseBegin(const char* _name)
    {
        if (!phases.empty() && phases.back().open) phaseEnd();
        phases.push_back({_name, instr, armCycles, 0, 0, true});
    }
    void phaseEnd()
    {
        if (phases.empty() || !phases.back().open) return;
        phases.back().instr1 = instr;
        phases.back().cyc1 = armCycles;
        phases.back().open = false;
    }
    // Option C7: the ARM clock. armCycles is the emulated CCLK count and the time base for
    // the ARM<->DSP coupling; in --arm-mips mode it equals instr (one instruction, one
    // cycle), in --arm-clock mode every step charges the modelled cycles of its blocks.
    uint64_t armCycles = 0;
    uint64_t stepCycles = 0;            // CCLK attributed to the last stepArm()
    bool     armClockMode = false;
    bool     armThumb = true;           // CPSR.T at the start of the current step
    uint64_t blkFlash = 0, blkRam = 0, blkOther = 0;   // bytes of the blocks of this step
    // data accesses, counted only with POD_ARM_DATA_TRACE (calibration run)
    uint64_t dataFlashReads = 0, dataRam = 0, dataIo = 0, dataInstr = 0;
    std::map<std::string, uint64_t> dataSizes;

    std::vector<Txn> txns;
    uint64_t txnsDropped = 0;       // Option C13: transactions beyond the engine's cap
    // C26 Step 2.3: the last value each DSP X cell was written with (the plugin's read-back: the
    // hidden hold-TAP values are DSP patch data). A fixed table updated with the transactions; it
    // does not affect the emulation. 0xFFFFFFFF = never written.
    static constexpr uint32_t kLastXSize = 0x2000;
    // 0 = never written; otherwise (1 << 32) | value
    std::array<std::atomic<uint64_t>, kLastXSize> lastXWrite{};
    bool lastWrite(uint32_t addr, uint32_t& value) const;
    std::vector<uint32_t> blobWords;
    int blobRemaining = 0;
    std::vector<std::string> blobLog;
    uint64_t totalWords = 0, protoWords = 0;
    struct Frame { const char* name; uint32_t lr; uint32_t sp; };   // Option C13: no string per frame
    std::vector<Frame> stack;

    // bootstrap
    int bootState = 0;
    uint32_t bootCount = 0, bootStart = 0, bootLoaded = 0;
    bool releaseLogged = false;     // the clock event for the DSP's release from reset
    uint32_t lastBlobWords = 0;     // size of the blob the FSM completed last
    bool settled = false;
    std::vector<TWord> bootBuf;
    std::vector<std::string> bootLog;
    uint64_t dspModeEntries = 0;    // times the scheduler handed over to the DSP loop
    uint64_t romReturns = 0;        // times the DSP's PC left program RAM (jmp $FF0000)
    uint64_t bootBlobs = 0;

    // audio
    std::vector<float> audioIn, audioOut;
    std::vector<float> audioOutR;      // Option C11: the codec's right channel (X:3)
    float codecInNow = 0.0f;           // the clean codec input of the current frame (in.wav)
    uint64_t audioFrames = 0;
    uint64_t esaiStartFrame = 0;
    uint64_t settleInstr = 0, settleFrame = 0;
    uint64_t settleDspInstr = 0;
    double settleWallSeconds = 0.0;
    // ESAI frame period measured on the DSP cycle counter (diagnostic: the core's
    // cycle counter does not count every instruction that changes the PC, so the
    // ratio has to be measured, not assumed)
    uint64_t frameCycleLast = 0, frameCycleSum = 0, frameCycleMax = 0;
    uint64_t frameInstrLast = 0, frameInstrSum = 0;
    // Option C4 step 3: the settled window is measured separately from the boot
    // transient, so the pass criteria (3200 cycles +-1%, one engine ISR per frame,
    // zero RX exception ISRs) are stated over the window the brief asks for.
    uint64_t winFrames = 0, winCycleSum = 0, winCycleMax = 0, winCycleMin = ~0ull;
    bool winSkipOne = true;
    std::map<uint64_t, uint64_t> winDeltaHist;
    uint64_t isrEvenAtSettle = 0, isrOddAtSettle = 0, isrExcAtSettle = 0;
    // Option C6: ISR entries per vector, from the core's dispatch counter (the only way to
    // count them when the DSP runs on the JIT, which has no per-instruction hook)
    uint64_t isrVecAtSettle[256] = {};
    // the ESAI clock's own corrections, from the settle point (see EsxiClock::exec)
    uint64_t stallAtSettle = 0, stallCyclesAtSettle = 0, servedLateAtSettle = 0, servedAtSettle = 0;
    std::map<uint64_t, uint64_t> frameDeltaHist;
    std::vector<std::array<uint64_t, 4>> frameLog;   // frame, cycle delta, instr delta, DSP PC
    uint64_t periphExecCalls = 0;                    // Peripherals56362::exec() calls
    std::vector<AudioEvent> events;
    int pendingEvent = -1;
    double armSeconds = 0.0;        // wall clock spent inside uc_emu_start

    // methods
    bool init(const std::string& decoded);
    bool initFromImage(std::vector<uint8_t> img);
    void destroy();
    uint32_t pcOf();
    uint32_t lrOf();
    uint32_t spOf();
    void refreshVectors();
    uint32_t readPeriph(uint32_t addr);
    void writePeriph(uint32_t addr, uint32_t value);
    void flashWrite(uint32_t addr, uint32_t value);
    void onPrim(uc_engine* u, uint32_t addr);
    void spiByte(uint8_t b);
    uint32_t rtRequest(uint32_t kind, uint32_t data);
    void rtPublishClock();
    void rtPaceWait(uint64_t sliceCycles, uint64_t aheadCycles);
    void recordFrame();
    uint64_t modelCycles(uint64_t n);
    void onBlock(uint32_t addr, uint32_t size);
    void onDataAccess(uint64_t addr, uint32_t size, bool write);
    void feedWord(uint32_t w);
    bool bootFeed(uint32_t w);
    void shadowWord(uint32_t w);
    void emitTxn(uint32_t o, uint32_t a, const uint32_t* d, uint32_t n, int64_t ans);
    const char* originOf(uint32_t& lr);      // Option C13: a literal, no allocation
    void tickTimers(uint64_t n);
    void timerStep(int t, uint64_t cycles);
    uint32_t irqInputs();
    uint32_t vicStatus();
    uint32_t vicResolve();
    void deliverIrq();
    bool stepArm(uint64_t n);
    void applyEvent(size_t i);
    void installAudio();
    void startWindow();
    void scheduleEvents(uint64_t baseFrame);
    bool settledNow();
    void writeWav(const std::string& path, const std::vector<float>& s);
    // Option C11: the stereo capture of the codec's two output channels (L = X:2, R = X:3)
    void writeWavStereo(const std::string& path, const std::vector<float>& l,
                        const std::vector<float>& r);
    void writeCsv(const std::string& path);
    void writeTranscript(const std::string& path);
    void writeSummary(const std::string& path, const std::string& tag,
                      double armSecs, double dspSecs, uint64_t dspInstr, uint64_t dspCycles);
};

// ---------------------------------------------------------------------------
// the scheduler: DSP drives, ARM follows (BRIEF_OPTION_C2.md)
//
// dsp56k::g_hostService is called by DSP::execInterpreter() before every
// interpreted instruction, including inside DO loops and interrupt handlers.
// From there the ARM is advanced so that its instruction count tracks the DSP
// cycle count at the hardware ratio (60 MHz / 100 MHz).  Because g_hostService
// is only reached from the top-level DSP loop, uc_emu_start() is never called
// from inside another uc_emu_start(), and the DSP is never executed from inside
// an ARM callback.  Both directions are asserted with flags below.
// ---------------------------------------------------------------------------
static thread_local ArmMachine* g_arm = nullptr;   // Option C16 Step 3: per instance, bound on each of its threads
static thread_local DspMachine* g_dspm = nullptr;
static thread_local bool g_inUc = false;             // inside uc_emu_start (ARM callback context)
static thread_local bool g_armFromDsp = false;       // hostService drives the ARM
static thread_local uint64_t g_armBaseCclk = 0;      // ARM CCLK cycles at the last hand-over
static thread_local uint64_t g_armBaseCycles = 0;    // DSP cycles at the last hand-over
static thread_local uint64_t g_reentryViolations = 0;
static uint64_t g_armBatchInstr = 64;   // instructions per stepArm() in the DSP loop
// measured over the DSP-driven phase only (the ARM also runs on its own before
// the first blob and while the DSP is in its boot ROM)
static uint64_t g_dspModeArmInstr = 0;
static uint64_t g_dspModeCycles = 0;
static uint64_t g_hostServiceCalls = 0;   // proof that the interpreter calls the hook

static constexpr double kArmPerDspCycle = 60.0 / 100.0;   // ASSUMPTION A1 (60/100 MHz)

// Step 2: the ARM's instruction rate is a parameter. The timers stay in time (see
// tickTimers), so the ARM keeps the same emulated seconds per DSP cycle for any N: it
// only spends fewer instructions on the same firmware work. N = 60 is the behaviour of
// every earlier round (1 ARM instruction = 1 CCLK = 1/60 us).
static double g_armMips = 60.0;
static bool g_diagPacing = false;         // --framelog: count peripheral servicing too
// Option C13 Step 1: what the emulation threads may append to, and how much. The engine sets
// all four to its real-time-safe values before it starts (engine/podengine.cpp); the CLI modes
// keep the diagnostics (the co-simulator is not real time, and its reports read them).
static uint64_t g_txnCap = 0;             // 0 = unbounded; the engine keeps the first N txns
static bool g_frameStats = true;          // the per-frame cycle histograms (CLI reports)
static bool g_frameLogOn = true;          // ArmMachine::frameLog (reserved up front when on)
static bool g_captureAudio = true;        // the in.wav/out.wav capture vectors
static bool g_flashLogText = true;        // the flashLog strings (the CLI reports print them)
static uint32_t g_uartLogCap = 4096;      // uartTxLog bytes kept (it is a UI/report tail)
static bool g_bootLogText = true;         // the blobLog/bootLog strings (the CLI reports print them)
// The clock-event table (clocks.txt) is the CLI's report material; the engine does not write it,
// and its rows are std::strings appended from the ARM thread (one of them at settle).
static bool g_clockEventsOn = true;
static bool g_clockResetAtSettle = false; // --clock-reset: experiment, drop the clock backlog
static bool g_periphTrace = false;        // --ptrace: per-peripheral-register access counts
// Option C9: --heartbeat prints the main loop's position every 64 iterations (program-37 work)
static bool g_heartbeat = false;
static uint64_t hbTick = 0;
static int g_gpioLog = 0;              // Option C9: POD_GPIO_LOG=1 pin-register writes, 2 = all GPIO writes
// Option C9 Step 2: the engine (engine/podengine.cpp) observes the panel's LED drive lines
// from the GPIO write handler, i.e. on the ARM thread, after every port-0/port-2 write.
typedef void (*PanelLedObserverFn)(const uint32_t* _out, const uint32_t* _dir, uint64_t _instr);
static thread_local PanelLedObserverFn g_panelLedObserver = nullptr;
static uint32_t g_watchAddr = 0;       // Option C9: POD_WATCH=0xADDR, log writes to that RAM/any address
static void watchWriteCb(uc_engine*, uc_mem_type, uint64_t address, int, int64_t value, void* user)
{
    ArmMachine* m = static_cast<ArmMachine*>(user);
    std::fprintf(stderr, "[watch] w 0x%08X = 0x%llX at pc=0x%08X instr=%llu\n",
                 static_cast<unsigned>(address), static_cast<unsigned long long>(value),
                 m->pcOf(), static_cast<unsigned long long>(m->instr));
}
static uint64_t g_stepArmCalls = 0;    // Option C9 diagnostics: how often the ARM is stepped
static uint64_t g_loopIterations = 0;  // and how often the co-sim main loop iterates
static uint64_t g_hostSteps = 0;       // stepArm calls from hostService (DSP-driven)
static bool     g_inHostService = false;

/*	Option C22 Step 1: the shaper-drive test hook, POD_SHAPER_DRIVE_DB=<dB> (0 by default).
    The waveshaper at P:0x1AC multiplies its input (Y:1CB) by the drive cell X:18
    (`move x:$18,x0; mpysu y0,x0,a`, C16 section 2.2), so scaling the value the firmware
    writes to X:18 scales the shaper's input. The ARM's protocol words are mirrored (a second
    parser, the transcript's is shadowWord) and the data word addressed to X:18 is rewritten
    before it reaches the DSP; every other word passes through untouched. Diagnostic only -
    the hook's on/off is the evidence that a mechanism is (or is not) this scaling. */
static constexpr uint32_t kDriveCell = 0x17;   // the cell the firmware writes; X:18 mirrors it
static double g_shaperDriveScale = 1.0;
static double g_shaperDriveDb = 0.0;
static uint64_t g_shaperDriveWrites = 0;
static void shaperDriveLog(uint32_t _from, uint32_t _to)
{
    ++g_shaperDriveWrites;
    if (g_shaperDriveWrites <= 20)
        std::fprintf(stderr, "[shaper] drive hook %+.2f dB: X:17 %06X -> %06X\n",
                     g_shaperDriveDb, _from, _to);
}
static uint32_t scaleDriveWord(uint32_t _w)
{
    int32_t v = static_cast<int32_t>(_w << 8) >> 8;        // sign-extend the 24-bit word
    const long long s = std::llround(static_cast<double>(v) * g_shaperDriveScale);
    const int32_t c = static_cast<int32_t>(s > 0x7FFFFF ? 0x7FFFFF : (s < -0x800000 ? -0x800000 : s));
    return static_cast<uint32_t>(c) & 0xFFFFFFu;
}

// ---------------------------------------------------------------------------
// Option C6, step 1: the one emulated clock, in DSP cycles since power-on.
//   T_arm = ARM instructions * 100 / N, exactly the lockstep ratio of --cosim
//   T_dsp = g_dspIdleCycles + the DSP's own cycle counter
// While the harness executes nothing (the DSP waits in its boot ROM for host words, and
// the ARM alone boots), the DSP's clock advances as idle time. In --cosim the ARM is the
// only clock in that phase and the idle offset is derived from its instruction count, so
// both modes report the same T_dsp for the same event.
// ---------------------------------------------------------------------------
static uint64_t g_dspIdleCycles = 0;
static thread_local RtShared* g_rtShared = nullptr;    // set in --rt

// Option C7: the ARM clock model
//
// Two modes, and the emulated ARM time is CCLK cycles in both:
//   --arm-mips N   (default, the C4-C6 behaviour) one ARM instruction is one CCLK at N MHz,
//                  PCLK 60 MHz - kept unchanged so the C4-C6 reference hashes stay valid;
//   --arm-clock    a CCLK cycle budget per region from BCFG0/the manual: a Thumb fetch from
//                  the 16-bit external flash is one read of WST1+3 = 7 CCLK, one from the
//                  32-bit internal RAM is 1 CCLK, plus the data accesses (measured once,
//                  POD_ARM_DATA_TRACE) and the peripheral accesses.
// CCLK and PCLK come from the firmware itself (PLLCFG, VPBDIV - see OPTION_C7_REPORT.md):
// 24 MHz with VPBDIV=1 unless --cclk-hz says otherwise. The DSP coupling is unchanged in
// its form: T_arm (DSP cycles) = CCLK cycles * 100 / f_CCLK.
// ---------------------------------------------------------------------------
static bool   g_armClock = false;          // --arm-clock
static bool   armMipsGiven = false;        // --arm-mips was on the command line
static double g_cclkHz = 48e6;             // --cclk-hz: what the firmware's own divisors say
static double g_armHz = 60e6;              // CCLK in Hz used by the time base (set in main)
static double g_pclkHz = 60000000.0;       // PCLK: CCLK with VPBDIV=1 in --arm-clock
// the cost model (BCFG0 = 0x10002480: WST1 = 4 -> read access 7 CCLK, 16-bit bus; internal
// RAM is 32-bit, one word per CCLK)
static double g_flashCyclesPerByte = 3.5;  // one 7 CCLK read per 2 bytes
static double g_ramCyclesPerByte = 0.5;    // one 1 CCLK read per word (2 Thumb bytes)
/*	Data accesses per instruction, in CCLK: measured once with POD_ARM_DATA_TRACE over 38.4 M
    instructions of the boot and the splash (flash reads 6,654,128 halfwords = 23.3 M CCLK,
    RAM accesses 10,283,254 = 10.3 M CCLK -> 0.873 CCLK per instruction; flash 32-bit literal
    loads are the bulk of the first term). One average for the whole run: ASSUMPTION, the mix
    differs between boot and play by a few percent. --data-cycles / POD_DATA_CYCLES override.
*/
static double g_dataCyclesPerInstr = 0.87;
static int    g_armIoTrace = 0;            // POD_ARM_IO_TRACE=N: print the first N peripheral writes
static int    g_armDataTrace = 0;          // POD_ARM_DATA_TRACE=1: count the data accesses

static inline uint64_t armClockCycles(uint64_t _armCycles)
{
    // T_arm in DSP cycles: one CCLK cycle is 100 MHz / f_CCLK DSP cycles. With --arm-mips N
    // this is the C4-C6 ratio (0.48 at N = 60, 5 at N = 20); with --arm-clock it follows the
    // model's CCLK.
    return static_cast<uint64_t>(static_cast<double>(_armCycles) * (100e6 / g_armHz));
}


static uint64_t currentTArm()
{
    if (g_rtShared) return g_rtShared->tArm.load(std::memory_order_acquire);
    return g_arm ? armClockCycles(g_arm->armCycles) : 0;
}

static uint64_t currentTDsp()
{
    if (g_rtShared) return g_rtShared->tDsp.load(std::memory_order_acquire);
    return g_dspm ? g_dspIdleCycles + g_dspm->dsp.getCycles() : 0;
}

// The clock event table (step 1): both clocks at the same points of the run, so the
// --cosim and the --rt run can be put side by side.
struct ClockEventRow { std::string name; uint64_t tArm, tDsp, frames; };
static std::vector<ClockEventRow> g_clockEvents;
static std::mutex g_clockEventMutex;

static void clockEvent(const char* _name, const char* _mode)
{
    if (!g_clockEventsOn) return;
    ClockEventRow r;
    r.name = _name;
    r.tArm = currentTArm();
    r.tDsp = currentTDsp();
    r.frames = g_arm ? g_arm->audioFrames : 0;
    {
        std::lock_guard<std::mutex> lk(g_clockEventMutex);
        g_clockEvents.push_back(r);
    }
    std::fprintf(stderr, "[clock] %-5s %-12s t_arm=%llu t_dsp=%llu lead=%+lld cycles (%+.3f ms) frames=%llu\n",
                 _mode, _name, (unsigned long long)r.tArm, (unsigned long long)r.tDsp,
                 (long long)r.tDsp - (long long)r.tArm,
                 (double(r.tDsp) - double(r.tArm)) / (100.0 * 1000.0), (unsigned long long)r.frames);
}

static void writeClockEvents(const std::string& _path)
{
    std::ofstream f(_path);
    f << "# Option C6 step 1: the one emulated clock at the same events (DSP cycles since power-on)\n";
    f << "event,t_arm_cycles,t_dsp_cycles,lead_ms,frames\n";
    std::lock_guard<std::mutex> lk(g_clockEventMutex);
    for (const auto& r : g_clockEvents)
        f << r.name << "," << r.tArm << "," << r.tDsp << ","
          << (double(r.tDsp) - double(r.tArm)) / (100.0 * 1000.0) << "," << r.frames << "\n";
}

// Option C4: core switches. Both are ON by default here (the brief) and OFF by default in
// the core itself, so the rest of the library keeps the behaviour it had:
//   POD_PACE_ISR=0  do not step the peripherals during a long interrupt (pre-C4 starvation)
//   POD_IPRI=0      use the old hard-coded priority (no IPRP/IPRC levels, no mask on entry)
//   POD_ROE_TRACE=N print the first N DSP receive-overrun events with PC/SR/mode
static bool envFlag(const char* _name, const bool _default)
{
    const char* v = std::getenv(_name);
    if (!v || !*v) return _default;
    return std::atoi(v) != 0;
}

// The core's PODSCHEME switches (patches/core-patches.diff): the ESAI slot clock is paced
// in DSP cycles while a long interrupt runs (Step 3) and the interrupt priority model is
// applied (Step 2). Both default to OFF in the core and are switched ON here.
static void applyCoreSwitches()
{
    g_paceLongInterrupts = envFlag("POD_PACE_ISR", true);
    g_interruptPriorities = envFlag("POD_IPRI", true);
    g_holdEsaiInLongInterrupt = envFlag("POD_HOLD_ESAI", false);
    g_esaiClockStats = true;              // clock stall / late counters (option C4 step 3)
    // The clock asks to be called again after an instruction delay that it converts from a
    // cycle delay with a measured ratio, so a slot's serving instant slips by the ratio error
    // times that horizon. 24 instructions re-measure at least every 24 instructions.
    // POD_CLK_MAXSTEP=0 restores the uncapped behaviour.
    g_esaiClockMaxStep = 24;
    if (const char* v = std::getenv("POD_CLK_MAXSTEP"))
        g_esaiClockMaxStep = static_cast<uint32_t>(std::atoi(v));
    // POD_CPS is a timing experiment: it moves the ESAI frame period, but the test tone and
    // the WAV header follow kSampleRate, so the tone's frequency is not the nominal 1 kHz at
    // any other setting. Audio references must be made at the default (1600).
    if (const char* v = std::getenv("POD_CPS"))
    {
        const int cps = std::atoi(v);
        if (cps != static_cast<int>(kCyclesPerSlot))
            std::fprintf(stderr, "[core] WARNING POD_CPS=%d: frame %.0f Hz, the test tone and the "
                         "WAV rate still say %.0f Hz (timing experiment only, not a reference run)\n",
                         cps, 100000000.0 / (2.0 * cps), kSampleRate);
    }
    if (const char* v = std::getenv("POD_ROE_TRACE"))
        g_esaiRoeTraceRemaining = std::atoi(v);
    std::fprintf(stderr, "[core] interrupt priorities=%s, ESAI paced during long interrupts=%s"
                 " (%s by default in the co-simulation)\n",
                 g_interruptPriorities ? "ON" : "OFF", g_paceLongInterrupts ? "ON" : "OFF",
                 "ON");
}
// --rt (step 3): audio block handed between the threads, and how far either thread may
// run ahead of the other in emulated milliseconds
static bool rtDebug = false;              // POD_RT_DEBUG: per-thread progress lines
// Option C5 step 3: the stress schedule (a program change every 0.5 s, a pot sweep every 5 s)
static bool   stress = false;             // --stress
static double stressSeconds = 60.0;       // --stress-seconds
static uint32_t rtBlockFrames = 64;
static double rtAheadMs = 5.0;

// ---------------------------------------------------------------------------
// Option C8 step 2: the front-panel input model (BRIEF_OPTION_C8)
//
// The panel is a 3 x 6 diode matrix read by the firmware's scan at 0x8000B158: for
// row k it drives SW_GROUPk (P1.22+k) low, reads IO1PIN, XORs with 0xFFFFFFFF and
// stores the result at 0x400005B4+4k; row 3 reads IO3PIN (P3, not inverted). With a
// contact closed and its group line driven low, the image line (P1.16..P1.21) is
// pulled low, so the stored word has 1 = closed/pressed. The pre-C8 model read every
// input as 0 = every button pressed and every encoder contact closed
// (REVIEW_OPTION_C7, finding 2); --inputs legacy keeps exactly that model.
//
// Pin -> panel mapping: schematic sheet 6 ("SWITCH MATRIX: 5 X 3") and the firmware's
// input table at 0x8001B514 (14 inputs, see OPTION_C8_REPORT.md step 1).
struct PanelSwitch { const char* name; int group; int image; int scan; };
static const PanelSwitch kPanelSwitches[] = {
    {"TAP/HOLD",   2, 4,  6},   // SW1, SW_IMAGE4 group2
    {"SAVE",       0, 5,  7},   // SW2, SW_IMAGE5 group0
    {"NOISE GATE", 0, 4,  8},   // SW3, SW_IMAGE4 group0
    {"MIDI",       1, 4,  9},   // SW4, SW_IMAGE4 group1
    {"TUNER",      2, 5, 10},   // SW5, SW_IMAGE5 group2
    {"DOWN",       2, 1, 11},   // SW7, SW_IMAGE1 group2
    {"MANUAL",     2, 2, 12},   // SW6, SW_IMAGE2 group2
    {"UP",         1, 5, 13},   // SW8, SW_IMAGE5 group1
};
static constexpr int kPanelSwitchCount = static_cast<int>(sizeof(kPanelSwitches) / sizeof(kPanelSwitches[0]));
// Encoder contact code per position: the firmware decodes the inverted 4-bit contact
// nibble with the table at 0x80021343 (SW_GROUP1, E2) / 0x80021353 (SW_GROUP0, E1).
// These are the inverse tables, i.e. the contacts (bit i = encoder contact i+1) that
// must be closed for position p. The 16 codes in position order are a cyclic
// unit-distance (Gray) code (see the report).
static const uint32_t kKnobCode[2][16] = {
    // SW_GROUP0, encoder E1 (firmware table 0x80021353 inverted)
    { 6, 14, 10, 2, 3, 11, 15, 7, 5, 13, 9, 1, 0, 8, 12, 4 },
    // SW_GROUP1, encoder E2 (firmware table 0x80021343 inverted)
    { 5, 13, 9, 1, 0, 8, 12, 4, 6, 14, 10, 2, 3, 11, 15, 7 },
};
// IO3PIN (P3) sense lines (scan row 3, XOR 0: 1 = the line reads high).
// Sheet 4/5: +3.3V - 20k - node - 20k - SENSE, node switched to ground by the jack's
// normal contact, so high = contact open = a plug is inserted (ASSUMPTION A1).
static constexpr uint32_t kJackHeadphone = 1u << 21;   // P3.21, HEADPHONE_SENSE
static constexpr uint32_t kJackGuitar    = 1u << 22;   // P3.22, GUITAR_IN_SENSE
static constexpr uint32_t kJackDirLeft   = 1u << 24;   // P3.24, DIROUT_LEFT_SENSE
static constexpr uint32_t kJackDirRight  = 1u << 25;   // P3.25, DIROUT_RIGHT_SENSE

static bool g_inputsLegacy = false;             // --inputs legacy; the default is "real"
static uint32_t g_heldMask = 0;                 // switches held from power-on, bit = scan index
static uint32_t g_knobStart[2] = {0, 0};        // knob positions at power-on, [0] = E1, [1] = E2
static uint32_t g_jackLevels = kJackGuitar;     // guitar in, no headphones, no direct outs
// ---------------------------------------------------------------------------
// Option C11: the analog I/O around the codec (service manual sheets 4/5, FINDINGS_ANALOG_IO.md)
//
// The default is the hardware: the guitar jack's signal goes through U5-A's treble shelf into
// TWO codec input slots (clean = 1x, hot = 16x, both clipped at the codec's full scale), the
// rear SW9 A.I.R. Mode switch sits on ADC channel 7 (0x3FF = DIRECT = A.I.R. on, 0x000 = AMP),
// the direct outputs' jack sense is on P3.21/22/24/25, and the codec's output leaves through
// U19's x4.43 stage and the MASTER VOLUME pot. --analog legacy restores the pre-C11 model
// (one sample in both slots, no gain, mono) so the old reference hashes stay valid.
static bool g_analogLegacy = false;             // --analog legacy
static double g_toneDb = -12.0;                 // --tone-db: the test tone, dBFS at the jack
static double g_toneHz = 1000.0;                // --tone-hz: its frequency (C12: the coupling check)
static double g_coupleHz = 0.0;                 // --couple-hz: override the input coupling corner (test hook)
static bool g_toneGiven = false;                // --tone-db was on the command line
static uint32_t g_ain7 = 0x3FF;                 // --air direct|amp: the SW9 position
static uint32_t g_outputsMode = 0;              // --outputs: 0 left only, 1 left+right, 2 phones
static double g_masterVolume = 10.0;            // --master 0..10 (R101)
static double g_inputTrimDb = 0.0;              // --input-trim: the "Input level" calibration
static pod::AnalogInput g_analogIn;             // the codec's input model (ESAI callbacks)
static pod::SplitModel g_split;                 // Option C25: 1/L on the slots, L on the output
static double g_analogOutGain = 1.0;            // U19 x4.43 x the master volume

// The test tone of --cosim/--rt: --tone-db dBFS (0 dBFS = the clean channel's full scale, i.e.
// 5 Vpp at the guitar jack, see engine/podanalog.h). --analog legacy without --tone-db keeps
// the historical amplitude 0.2512 bit-exactly, so the pre-C11 reference hashes still hold.
static float toneSample(uint64_t _idx)
{
    const double t = static_cast<double>(_idx) / kSampleRate;
    const double a = (g_analogLegacy && !g_toneGiven) ? 0.2512 : std::pow(10.0, g_toneDb / 20.0);
    return static_cast<float>(a * std::sin(2.0 * M_PI * g_toneHz * t));
}

// The codec's two input slots for one jack sample: legacy = the same sample in both (the
// pre-C11 model), real = U5-A -> coupling -> clean 1x / hot 16x, both clipped.
static pod::CodecIn codecInput(float _x)
{
    pod::CodecIn ci;
    if (g_analogLegacy) { ci.clean = _x; ci.hot = _x; return ci; }
    return g_analogIn.process(_x);
}

// The codec's output through U19's x4.43 stage and the MASTER VOLUME pot (legacy: unchanged).
static void codecOutput(float _l, float _r, float& _outL, float& _outR)
{
    if (g_analogLegacy) { _outL = _l; _outR = _r; return; }
    _outL = static_cast<float>(_l * g_analogOutGain);
    _outR = static_cast<float>(_r * g_analogOutGain);
}

// (Re)build the analog model for the 31.25 kHz paths (--cosim and --rt). The engine library
// runs the same model at the host rate, before its down-converter (see podengine.cpp).
static void configureAnalog()
{
    g_analogIn.setCouplingCornerHz(g_coupleHz);      // before init(): init() builds the biquad
    g_analogIn.init(kSampleRate);
    g_analogIn.setTrimDb(g_inputTrimDb);
    g_analogOutGain = g_analogLegacy ? 1.0 : pod::AnalogOutput::gain(g_masterVolume);
    /*	Option C25: the 7.5 kHz split for the CLI paths (--cosim, and --rt's idle boot before the
        engine's own callbacks take over). In the engine library the same model lives in the
        engine's rx()/tx(), where its own callbacks replace these ESAI ones (podengine.cpp).
    */
    g_split.init();
}

// The P3 jack-sense lines for the three "Outputs used" settings (1 = a plug is inserted).
static uint32_t jackLevelsForOutputs()
{
    switch (g_outputsMode)
    {
    case 1:  return kJackGuitar | kJackDirLeft | kJackDirRight;   // left + right
    case 2:  return kJackGuitar | kJackHeadphone;                 // headphones
    default: return kJackGuitar | kJackDirLeft;                   // left only (the user's rig)
    }
}
static bool g_noDefaultSchedule = false;        // --no-schedule: keep the C4 control schedule out
static std::string g_dumpXPath;                 // --dump-x FILE: X:0..0x1FF at settle + 1 s
static uint64_t g_dumpXAtFrame = 0;             // --dump-x-at N: dump at this absolute DSP frame instead
/*	Option C14 diagnostic: a second X dump at a chosen DSP frame, in every mode (the engine and
    --rt included, where the first dump is at the fixed settle + 1 s): POD_DUMP_X2="frame:path".
    It exists to compare the DSP's parameter state after a program change between the engine and
    the lockstep, which is how Step 3.2's tuner bug was localised.
*/
static std::string g_dumpX2Path;
/*	Option C17 Step 1: POD_DUMP_ARM="frame:path" - the firmware's 16 KB of RAM (0x40000000) at that
    absolute audio frame, in every mode. The first-difference hunt between two harnesses that
    disagree at the same audio frame (the engine's tuner routine vs the co-simulator's).
*/
static std::string g_dumpArmPath;
static uint64_t g_dumpArmFrame = 0;
static uint64_t g_dumpX2Frame = 0;
/*	Option C15 Step 1.3: POD_DUMP_DSP=framesAfterSettle:path - the full DSP state (registers,
    P/X/Y, the ESAI and the SHI) that many engine frames after the settle, in every mode. Keyed
    on the settle, not on the absolute frame, so two runs with different boot lengths (the JIT
    and the interpreter settle a few thousand frames apart) are dumped at the same emulated
    point after it - the first-difference hunt of Step 1.3.
*/
static std::string g_dumpDspPath;
static uint64_t g_dumpDspFrame = 0;
static std::string g_dumpEveryPath;
static uint64_t g_dumpEveryFrames = 0, g_dumpEveryFrom = 0;
/*	Option C17 Step 1: POD_PC_LOG=<path> - where the ARM spends its instructions. One line per
    bucket of 2^20 ARM instructions with the five most frequent slice-start PCs in it, so the ARM's
    loop addresses at any point of a run can be read off without a debugger. Written on the ARM
    thread; the file is opened by installAudio(), which every mode calls before any audio exists.
    The engine (podhost) and both co-simulator modes use the same ArmMachine::stepArm(), so the
    same switch works everywhere the ARM runs.
*/
static std::string g_pcLogPath;
static std::FILE* g_pcLogFile = nullptr;
static uint64_t g_pcBucket = ~0ull;
static std::map<uint32_t, uint32_t> g_pcHist;
/*	The RAM cells that say which firmware state the ARM is in when the bucket starts: the UI mode
    byte (0x400023CA, the mode-handler table 0x8001CDE0 is indexed by it), the flag the tuner
    level routine sets (0x4000240F), the argument of that routine's own helper (0x40002210,
    0x40002214) and the DSP command word (0x400005C4/0x400005C8). They are read once per bucket.
*/
static uint32_t g_pcProbe[6] = {};
static void pcLogFlush()
{
    if (!g_pcLogFile || g_pcHist.empty()) return;
    std::vector<std::pair<uint32_t, uint32_t>> v(g_pcHist.begin(), g_pcHist.end());
    std::sort(v.begin(), v.end(),
              [](const std::pair<uint32_t, uint32_t>& a, const std::pair<uint32_t, uint32_t>& b)
              { return a.second > b.second; });
    std::fprintf(g_pcLogFile, "%8llu %8llu", static_cast<unsigned long long>(g_pcBucket),
                 static_cast<unsigned long long>(v[0].second));
    for (size_t i = 0; i < v.size() && i < 5; ++i)
        std::fprintf(g_pcLogFile, "  0x%08X:%.1f%%", v[i].first,
                     100.0 * double(v[i].second) / double(v[0].second));
    std::fprintf(g_pcLogFile, "  mode=%u 240F=%u 2210=%u 2214=%u 5C4=%06X 5C8=%06X",
                 g_pcProbe[0], g_pcProbe[1], g_pcProbe[2], g_pcProbe[3],
                 g_pcProbe[4] & 0xFFFFFFu, g_pcProbe[5] & 0xFFFFFFu);
    std::fputc('\n', g_pcLogFile);
    std::fflush(g_pcLogFile);
    g_pcHist.clear();
}
/*	Option C15 Step 1.2: POD_INTERP_FROM=<engineFrame> - the DSP thread switches to the interpreter
    when the engine reaches that frame, and every later program load keeps it there. With the
    offline host the boot can then run on the JIT in both runs (same state at the switch) and only
    the engine under test changes - the single-variable switch Step 1.3 needs.
*/
static uint64_t g_pokeFrame = 0, g_pokeAddr = 0, g_pokeValue = 0;
static bool g_pokeDone = false;
static uint64_t g_interpFrom = 0;
static bool g_keepInterp = false;      // the switch was asked for (0 = off)
static bool g_interpSwitched = false;  // it has happened: later loads stay on the interpreter
// Option C14 Step 1 (d): --check-answers FILE, the DSP-side check of every read answer (P2a)
static std::string g_answerCheckPath;

// A timed panel action, in seconds after the settle point (same base as the C4 schedule)
struct PanelAction
{
    enum Kind { kPress = 1, kRelease = 2, kKnob = 3 } kind = kPress;
    int scan = 0;          // kPress/kRelease: scan input index
    int knob = 0;          // kKnob: 0 = E1/SW_GROUP0, 1 = E2/SW_GROUP1
    uint32_t value = 0;    // kKnob: new position
    double sec = 0.0;
};
static std::vector<PanelAction> g_panelActions;
// --midi B0,B1,...@SEC: raw bytes queued on UART0 at that time (MIDI-in experiments)
struct MidiAction { double sec = 0.0; std::vector<uint8_t> bytes; };
static std::vector<MidiAction> g_midiActions;
static int panelSwitchByName(const std::string& _name);
static int panelKnobByName(const std::string& _name);

static std::string panelKey(const std::string& _s)
{
    std::string r;
    for (char c : _s)
        if (std::isalnum(static_cast<unsigned char>(c)))
            r.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    return r;
}

static int panelSwitchByName(const std::string& _name)
{
    const std::string k = panelKey(_name);
    for (const auto& s : kPanelSwitches)
        if (k == panelKey(s.name)) return s.scan;
    return -1;
}

// [0] = SW_GROUP0 encoder (E1), [1] = SW_GROUP1 encoder (E2). Which one is the amp
// model knob is measured, not assumed: see OPTION_C8_REPORT.md step 4.
static int panelKnobByName(const std::string& _name)
{
    const std::string k = panelKey(_name);
    if (k == "AMP" || k == "AMPMODEL" || k == "G0" || k == "E1") return 0;
    if (k == "FX" || k == "EFFECT" || k == "G1" || k == "E2") return 1;
    return -1;
}

// One DSP-thread wakeup per this many DSP cycles of lead: the DSP runs that far per
// wakeup, so a slice-by-slice wakeup (one per 512 ARM instructions) is not needed. Small
// enough that the DSP stays well inside the lead window of R2.
static uint64_t rtWakeCycles()
{
    uint64_t k = static_cast<uint64_t>(rtAheadMs * 1e-3 * 1e8) / 2;
    if (k < 4096) k = 4096;
    if (k > 65536) k = 65536;
    return k;
}
static uint64_t rtArmSlice = 512;
static bool     rtSliceGiven = false;     // --rt-slice was on the command line

// ---------------------------------------------------------------------------
static double armSecondsOf(uint64_t _armCycles) { return static_cast<double>(_armCycles) / g_armHz; }
static double armCyclesPerDspCycle() { return g_armHz / 100e6; }
// measured CCLK cycles per ARM instruction (7 = one 16-bit flash read, the first guess)
static double g_armCyclesPerInstr = 7.0;
static uint64_t armSliceCycles(uint64_t _instr)
{
    if (!g_armClock) return _instr;
    return static_cast<uint64_t>(std::max(1.0, static_cast<double>(_instr) * g_armCyclesPerInstr));
}

static uint64_t g_isrEven = 0, g_isrOdd = 0, g_isrExc = 0;   // Claude C3 review: ESAI RX ISR entries
// Option C9: a ring of the DSP PCs, so a DSP that never returns from one exec() (the
// interpreter runs a whole DO loop inside exec()) can be reported with its PC trace.
static uint32_t g_pcRing[64];
static uint32_t g_pcRingN = 0;
static uint64_t g_lastLoopIterSeen = 0, g_callsSinceLoop = 0;
static bool g_stallDumped = false;
static void hostService()
{
    ++g_hostServiceCalls;
    // Option C9: stall detection - the DSP executing inside one exec() call (a DO loop that
    // never ends) shows as many hostService calls while the main loop has not iterated.
    if (g_dspm)
    {
        g_pcRing[g_pcRingN++ & 63] = g_dspm->pc();
        if (g_loopIterations != g_lastLoopIterSeen)
        {
            g_lastLoopIterSeen = g_loopIterations;
            g_callsSinceLoop = 0;
        }
        else if (++g_callsSinceLoop == 8000000ull && !g_stallDumped)
        {
            g_stallDumped = true;
            std::fprintf(stderr, "[stall] %llu hostService calls since main loop iteration %llu ; "
                                 "DSP PC trace (oldest first):\n", (unsigned long long)g_callsSinceLoop,
                         (unsigned long long)g_lastLoopIterSeen);
            for (uint32_t k = 0; k < 64; ++k)
            {
                if (k % 8 == 0) std::fprintf(stderr, "[stall]  ");
                std::fprintf(stderr, "%03X ", static_cast<unsigned>(g_pcRing[(g_pcRingN + k) & 63]));
                if (k % 8 == 7) std::fprintf(stderr, "\n");
            }
            if (g_arm)
            {
                std::fprintf(stderr, "[stall] ARM pc=0x%08X lr=0x%08X sp=0x%08X instr=%llu ; frame stack:",
                             g_arm->pcOf(), g_arm->lrOf(), g_arm->spOf(),
                             (unsigned long long)g_arm->instr);
                for (auto& fr : g_arm->stack)
                    std::fprintf(stderr, " %s@0x%08X(lr=0x%08X)", fr.name, fr.lr, fr.sp);
                std::fprintf(stderr, "\n");
            }
            std::fflush(stderr);
        }
    }
    if (g_dspm)
    {
        const auto pcNow = g_dspm->pc();
        if (pcNow == 0x9E) ++g_isrEven; else if (pcNow == 0x97) ++g_isrOdd; else if (pcNow == 0x92) ++g_isrExc;
        static bool reg = false;
        if (!reg) { reg = true; std::atexit([]{ std::fprintf(stderr, "[isr] even($9A)=%llu odd($95)=%llu exc($8E)=%llu\n",
            (unsigned long long)g_isrEven, (unsigned long long)g_isrOdd, (unsigned long long)g_isrExc); }); }
    }
    if (!g_dspm->inStep)
    {
        static uint64_t outside = 0;
        if ((++outside % 2000000ull) == 0)
            std::fprintf(stderr, "[hs] hostService outside DspMachine::step(): dsppc=0x%X dsp_instr=%llu "
                                 "arm_pc=0x%08X n=%llu\n",
                         static_cast<unsigned>(g_dspm->pc()),
                         static_cast<unsigned long long>(g_dspm->dsp.getInstructionCounter()),
                         g_arm ? g_arm->pcOf() : 0u, static_cast<unsigned long long>(outside));
    }
    if (g_inUc)
    {
        // The DSP is being executed from inside a Unicorn callback: the very
        // design the brief on Option C2 removed.  Never happens.
        ++g_reentryViolations;
        return;
    }
    if (!g_armFromDsp || !g_arm || !g_dspm)
        return;

    const uint64_t due = static_cast<uint64_t>(
        static_cast<double>(g_dspm->dsp.getCycles() - g_armBaseCycles) * armCyclesPerDspCycle());
    const uint64_t done = g_arm->armCycles - g_armBaseCclk;
    if (due >= done + g_armBatchInstr)
    {
        ++g_hostSteps;
        g_inHostService = true;
        g_arm->stepArm(g_armBatchInstr);
        g_inHostService = false;
    }
}

struct RegionCtx { ArmMachine* m; uint32_t base; };
// Option C9 Step 2: one entry set per ArmMachine (the engine creates a new one per boot),
// so the array has room for several engines in the same process
static RegionCtx g_ctx[256];
static int g_ctxCount = 0;

static uint64_t mmioReadCb(uc_engine*, uint64_t offset, unsigned, void* user)
{
    RegionCtx* c = static_cast<RegionCtx*>(user);
    return c->m->readPeriph(c->base + static_cast<uint32_t>(offset));
}

static void mmioWriteCb(uc_engine*, uint64_t offset, unsigned, uint64_t value, void* user)
{
    RegionCtx* c = static_cast<RegionCtx*>(user);
    c->m->writePeriph(c->base + static_cast<uint32_t>(offset), static_cast<uint32_t>(value));
}

// UC_HOOK_MEM_WRITE_PROT is an "event" hook (uc_cb_eventmem_t): it must return true to
// skip the write and continue. The old void version only worked by luck on MSVC.
static bool flashWriteCb(uc_engine*, uc_mem_type, uint64_t address, int, int64_t value, void* user)
{
    static_cast<ArmMachine*>(user)->flashWrite(static_cast<uint32_t>(address),
                                               static_cast<uint32_t>(value));
    return true;
}

static void codeHookCb(uc_engine* u, uint64_t address, unsigned, void* user)
{
    static_cast<ArmMachine*>(user)->onPrim(u, static_cast<uint32_t>(address));
}

// Option C7: the cost model's callbacks. UC_HOOK_BLOCK gives (start address, byte size) of
// each block that runs; the data hooks are installed only for the calibration run.
static void blockHookCb(uc_engine*, uint64_t address, uint32_t size, void* user)
{
    static_cast<ArmMachine*>(user)->onBlock(static_cast<uint32_t>(address), size);
}

static void dataReadCb(uc_engine*, uc_mem_type, uint64_t address, int size, int64_t, void* user)
{
    static_cast<ArmMachine*>(user)->onDataAccess(address, static_cast<uint32_t>(size), false);
}

static void dataWriteCb(uc_engine*, uc_mem_type, uint64_t address, int size, int64_t, void* user)
{
    static_cast<ArmMachine*>(user)->onDataAccess(address, static_cast<uint32_t>(size), true);
}

// ---------------------------------------------------------------------------
// init / memory map / hooks
// ---------------------------------------------------------------------------
bool ArmMachine::init(const std::string& decoded)
{
    std::ifstream f(decoded, std::ios::binary);
    if (!f) { fatalMsg = "cannot open " + decoded; return false; }
    std::vector<uint8_t> img((std::istreambuf_iterator<char>(f)), {});
    return initFromImage(std::move(img));
}

// Option C9 Step 2: the same machine, from an in-memory image (the .mpf decoder's output:
// the 8-byte transfer header followed by the ARM image), so the engine needs no decoded.bin.
bool ArmMachine::initFromImage(std::vector<uint8_t> img)
{
    armClockMode = g_armClock;
    bootBatchLegacy = std::getenv("POD_BATCH_LEGACY") != nullptr;   // Option C20's on/off switch
    /*	Option C22 Step 1: POD_SHAPER_DRIVE_DB=<dB> scales the waveshaper's drive cell X:18 as
        the firmware writes it (diagnostic only; absent or 0 leaves the shipped model untouched).
        Read here, not in cosim's main(), so the engine (podhost/the plugin) gets it too.
    */
    if (const char* v = std::getenv("POD_SHAPER_DRIVE_DB"))
    {
        g_shaperDriveDb = std::atof(v);
        g_shaperDriveScale = std::pow(10.0, std::atof(v) / 20.0);   // decimal dB (C22)
        std::fprintf(stderr, "[shaper] POD_SHAPER_DRIVE_DB=%.2f dB -> X:17 scaled by %.6f\n",
                     std::atof(v), g_shaperDriveScale);
    }
    // Option C8: the front-panel model as set up on the command line
    panelPressed = g_heldMask;
    panelKnob[0] = g_knobStart[0];
    panelKnob[1] = g_knobStart[1];
    panelJacks = g_jackLevels;
    if (img.size() < 100000) { fatalMsg = "decoded image too short"; return false; }
    image.assign(img.begin() + 8, img.end());
    imageEnd = APP_BASE + static_cast<uint32_t>(image.size());
    if (uc_open(UC_ARCH_ARM, UC_MODE_ARM, &uc) != UC_ERR_OK) { fatalMsg = "uc_open"; return false; }

    uc_mem_map(uc, FLASH_BASE, FLASH_SIZE, UC_PROT_ALL);
    std::vector<uint8_t> ff(FLASH_SIZE, 0xFF);
    uc_mem_write(uc, FLASH_BASE, ff.data(), ff.size());
    uc_mem_write(uc, APP_BASE, image.data(), image.size());
    uc_mem_protect(uc, FLASH_BASE, FLASH_SIZE, UC_PROT_READ | UC_PROT_EXEC);
    uc_mem_map(uc, RAM_BASE, RAM_SIZE, UC_PROT_ALL);
    std::vector<uint8_t> zero(RAM_SIZE, 0);
    uc_mem_write(uc, RAM_BASE, zero.data(), zero.size());
    uc_mem_map(uc, VEC_BASE, VEC_SIZE, UC_PROT_ALL);

    // recreated bootloader vectors (ASSUMPTION A3)
    const uint32_t LDR_PC = 0xE59FF018, LDR_VIC = 0xE51FFFF0;
    const uint32_t appEntries[8] = {0x80009038, 0x80009064, 0x80009068, 0x8000906C,
                                    0x80009070, 0x80009074, 0x80009074, 0x80009074};
    for (uint32_t k = 0; k < 8; ++k)
    {
        if (k == 6) uc_mem_write(uc, FLASH_BASE + 4 * k, &LDR_VIC, 4);
        else
        {
            uc_mem_write(uc, FLASH_BASE + 4 * k, &LDR_PC, 4);
            uint32_t a = appEntries[k];
            uc_mem_write(uc, FLASH_BASE + 0x20 + 4 * k, &a, 4);
        }
    }
    refreshVectors();

    if (g_ctxCount + 4 > 256) g_ctxCount = 0;
    static const uint32_t bases[4] = {0xE0000000, SCB, EMC, VIC};
    static const uint32_t sizes[4] = {0x40000, 0x1000, 0x1000, 0x1000};
    for (int i = 0; i < 4; ++i)
    {
        RegionCtx* c = &g_ctx[g_ctxCount++];
        c->m = this;
        c->base = bases[i];
        uc_mmio_map(uc, bases[i], sizes[i], mmioReadCb, c, mmioWriteCb, c);
    }
    uc_hook hf = 0;
    uc_hook_add(uc, &hf, UC_HOOK_MEM_WRITE_PROT, (void*)flashWriteCb, this,
                FLASH_BASE, FLASH_BASE + FLASH_SIZE - 1);
    if (g_watchAddr)
    {
        uc_hook hw = 0;
        uc_hook_add(uc, &hw, UC_HOOK_MEM_WRITE, (void*)watchWriteCb, this,
                    g_watchAddr, g_watchAddr + 1);
    }
    static const uint32_t prims[] = {
        0x8000B7F4, 0x8000B854, 0x8000B580, 0x8000B8C4, 0x8000B8FC,
        0x8000AD64, 0x8000ADE0, 0x8000ED18, 0x8000F3D8, 0x8000ECEC,
        0x8000E6D0, 0x80014578, 0x80009428, 0x8000B624, 0x8000B600,
        0x80009800, 0x8000945C};
    for (uint32_t a : prims)
    {
        uc_hook hp = 0;
        uc_hook_add(uc, &hp, UC_HOOK_CODE, (void*)codeHookCb, this, a, a);
    }
    uint32_t cpsr = 0xD3, pc = APP_BASE, sp = RAM_BASE + RAM_SIZE - 4;
    uc_reg_write(uc, UC_ARM_REG_CPSR, &cpsr);
    uc_reg_write(uc, UC_ARM_REG_PC, &pc);
    uc_reg_write(uc, UC_ARM_REG_CPSR, &cpsr);   // PC write clears T
    uc_reg_write(uc, UC_ARM_REG_SP, &sp);
    // Option C7: the block hook is the cost model's only per-block callback (one call per
    // translated block, not per instruction); the data hooks are for the calibration run only
    if (g_armClock)
    {
        uc_hook hb = 0;
        uc_hook_add(uc, &hb, UC_HOOK_BLOCK, (void*)blockHookCb, this, 1, 0);
    }
    if (g_armDataTrace)
    {
        uc_hook hr = 0, hw = 0;
        uc_hook_add(uc, &hr, UC_HOOK_MEM_READ, (void*)dataReadCb, this,
                    FLASH_BASE, FLASH_BASE + FLASH_SIZE - 1);
        uc_hook_add(uc, &hr, UC_HOOK_MEM_READ, (void*)dataReadCb, this, RAM_BASE, RAM_BASE + RAM_SIZE - 1);
        uc_hook_add(uc, &hw, UC_HOOK_MEM_WRITE, (void*)dataWriteCb, this,
                    FLASH_BASE, FLASH_BASE + FLASH_SIZE - 1);
        uc_hook_add(uc, &hw, UC_HOOK_MEM_WRITE, (void*)dataWriteCb, this, RAM_BASE, RAM_BASE + RAM_SIZE - 1);
    }
    return true;
}

uint32_t ArmMachine::pcOf() { uint32_t p = 0; uc_reg_read(uc, UC_ARM_REG_PC, &p); return p; }
uint32_t ArmMachine::lrOf() { uint32_t p = 0; uc_reg_read(uc, UC_ARM_REG_LR, &p); return p; }
uint32_t ArmMachine::spOf() { uint32_t p = 0; uc_reg_read(uc, UC_ARM_REG_SP, &p); return p; }

void ArmMachine::destroy()
{
    if (g_pcLogFile)
    {
        pcLogFlush();
        std::fclose(g_pcLogFile);
        g_pcLogFile = nullptr;
    }
    if (uc) { uc_close(uc); uc = nullptr; }
}

// The six SW_IMAGE lines (P1.16..P1.21) at the moment the firmware reads IO1PIN, as a
// six-bit mask with 1 = line high (the LPC's internal pull-ups hold an unconnected line
// high; the firmware inverts the read, so 1 = open). A line is pulled low only by a
// closed contact whose SW_GROUP line is driven low right then.
uint32_t ArmMachine::panelImages() const
{
    // Option C9 Step 2: the engine feeds the panel from the host thread
    const uint32_t pressed = hostPanelPressed ? hostPanelPressed->load(std::memory_order_relaxed)
                                              : panelPressed;
    uint32_t img = 0x3F;
    for (int g = 0; g < 3; ++g)
    {
        const uint32_t pin = 1u << (22 + g);
        if (!(gpioDir[1] & pin)) continue;      // not an output: nothing drives the row
        if (gpioOut[1] & pin) continue;         // driven high: the series diode blocks
        uint32_t closed = 0;                    // image bits pulled low in this row
        if (g < 2)
        {
            const uint32_t knob = hostPanelKnob ? hostPanelKnob[g].load(std::memory_order_relaxed)
                                                : panelKnob[g];
            closed |= kKnobCode[g][std::min<uint32_t>(knob, 15)] & 0xFu;
        }
        for (const auto& s : kPanelSwitches)
            if (s.group == g && (pressed & (1u << s.scan))) closed |= 1u << s.image;
        img &= ~closed;
    }
    return img & 0x3F;
}

/*	Option C15: append X:0..0x1FF every N engine frames, from the settle onwards, so a periodic
    signal can be traced cell by cell (the tuner garbage is a 122/256-frame square wave: 32
    frames apart over two periods shows which cells carry the oscillation).
*/
void ArmMachine::dumpXEvery(const std::string& _path, uint64_t _from)
{
    if (!dsp) return;
    std::ofstream f(_path, std::ios::app);
    if (!f) return;
    char b[40];
    std::snprintf(b, sizeof(b), "F %llu", static_cast<unsigned long long>(audioFrames));
    f << b;
    for (uint32_t a = 0; a < 0x200; ++a)
    {
        std::snprintf(b, sizeof(b), " %06X", static_cast<unsigned>(dsp->mem.get(MemArea_X, static_cast<TWord>(a))));
        f << b;
    }
    /*	Option C16 Step 2: the Y area on the same line, after a "|". The audio chain's intermediate
        stages (the waveshaper's history and output, the cab FIR's delay line, the A.I.R. block C
        line) live in Y memory, so a stage-by-stage HF analysis needs both areas at the same
        emulated frame; a reader that only wants X stops at the "|" (the C15 format is unchanged).
    */
    f << " |";
    for (uint32_t a = 0; a < 0x200; ++a)
    {
        std::snprintf(b, sizeof(b), " %06X", static_cast<unsigned>(dsp->mem.get(MemArea_Y, static_cast<TWord>(a))));
        f << b;
    }
    f << "\n";
    (void)_from;
}


// Option C8 step 3: write X:0..0x1FF of the running DSP (the parameter block and the
// smoothing pairs X:E2..F5 are inside that range). Called from the audio frame callback,
// i.e. from the DSP's own thread, so the memory is not moving under us.
void ArmMachine::dumpX(const std::string& _path, bool _first)
{
    if (!dsp) return;
    std::ofstream f(_path);
    if (!f) { std::fprintf(stderr, "[dumpx] cannot write %s\n", _path.c_str()); return; }
    const uint64_t frames = audioFrames;
    f << "# Option C8 step 3: POD 2.0 DSP X memory at frame " << frames
      << " (settle frame " << settleFrame << " + " << (frames - settleFrame)
      << " frames = " << (double(frames - settleFrame) / kSampleRate) << " s)\n";
    f << "# ARM instr " << instr << " ; DSP instr " << dsp->dsp.getInstructionCounter()
      << " ; DSP cycles " << dsp->dsp.getCycles() << "\n";
    for (uint32_t a = 0; a < 0x200; ++a)
    {
        char buf[40];
        std::snprintf(buf, sizeof(buf), "X:%03X=%06X\n", a,
                      static_cast<unsigned>(dsp->mem.get(MemArea_X, a)));
        f << buf;
    }
    if (_first) dumpedX = true; else dumpedX2 = true;
    std::fprintf(stderr, "[dumpx] wrote %s at DSP frame %llu\n", _path.c_str(),
                 (unsigned long long)frames);
}

/*	Option C17 Step 1: the ARM's RAM at one audio frame (POD_DUMP_ARM="frame:path"). The
    firmware's state machine lives in the 16 KB of SRAM at 0x40000000 (mode byte, flags, buffers),
    so a first-difference hunt between two harnesses that disagree at the same audio frame starts
    here. Written from the DSP thread's frame callback, i.e. while the DSP, not the ARM, is the
    running thread (the ARM may still be in a slice, so a torn read is possible and is noted in
    the file when the ARM's PC is seen changing; the C17 use is a byte-for-byte hunt, and a torn
    byte shows up as a value no firmware write produces).
*/
void ArmMachine::dumpArm(const std::string& _path)
{
    std::ofstream f(_path);
    if (!f) { std::fprintf(stderr, "[dumparm] cannot write %s\n", _path.c_str()); return; }
    const uint64_t p0 = pcOf();
    std::vector<uint8_t> ram(0x4000, 0);
    uc_mem_read(uc, 0x40000000, ram.data(), ram.size());
    const uint64_t p1 = pcOf();
    f << "# Option C17: POD 2.0 ARM RAM 0x40000000..0x40003FFF at DSP frame " << audioFrames
      << " (settle " << settleFrame << " + " << (audioFrames - settleFrame) << " frames)\n";
    f << "# ARM instr " << instr << " pc 0x" << std::hex << p0 << " -> 0x" << p1 << std::dec
      << (p0 != p1 ? "  (TORN: the ARM was executing)" : "") << "\n";
    for (uint32_t a = 0; a < 0x4000; a += 16)
    {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "A:%04X ", a);
        f << buf;
        for (uint32_t i = 0; i < 16; ++i)
        {
            std::snprintf(buf, sizeof(buf), "%02X", ram[a + i]);
            f << buf;
        }
        f << "\n";
    }
    dumpedArm = true;
    std::fprintf(stderr, "[dumparm] wrote %s at DSP frame %llu\n", _path.c_str(),
                 static_cast<unsigned long long>(audioFrames));
}

/*	Option C15 Step 1.3: the full DSP state at a chosen frame, for a first-difference hunt
    between a failing and a clean configuration at the same emulated time: the CPU registers,
    P/X/Y memory (the low half verbatim, the whole areas hashed), the ESAI registers and frame
    counter, the SHI and the clock. Written from the audio frame callback of the DSP thread.
*/
void ArmMachine::dumpDspState(const std::string& _path)
{
    if (!dsp) return;
    std::ofstream f(_path);
    if (!f) { std::fprintf(stderr, "[dumpdsp] cannot write %s\n", _path.c_str()); return; }
    const auto& r = dsp->dsp.readRegs();
    auto fnv = [](uint64_t h, uint32_t v) {
        h ^= v & 0xFFFFFF; h *= 1099511628211ull; return h;
    };
    uint64_t xh = 1469598103934665603ull, yh = xh, ph = xh;
    for (uint32_t a = 0; a < 0x10000; ++a)
    {
        xh = fnv(xh, static_cast<uint32_t>(dsp->mem.get(MemArea_X, static_cast<TWord>(a))));
        yh = fnv(yh, static_cast<uint32_t>(dsp->mem.get(MemArea_Y, static_cast<TWord>(a))));
    }
    for (uint32_t a = 0; a < 0x1000; ++a)
        ph = fnv(ph, static_cast<uint32_t>(dsp->mem.get(MemArea_P, static_cast<TWord>(a))));
    auto& esai = dsp->periph.getEsai();
    auto& shi = dsp->periph.getSHI();
    f << "# Option C15 Step 1.3: POD 2.0 DSP state at engine frame " << audioFrames
      << " (settle " << settleFrame << " + " << (audioFrames - settleFrame) << ")\n";
    f << "frame " << audioFrames << " dspCycles " << dsp->dsp.getCycles()
      << " dspInstr " << dsp->dsp.getInstructionCounter() << " armInstr " << instr << "\n";
    char b[512];
    std::snprintf(b, sizeof(b),
                  "pc %06X sr %06X omr %06X la %06X lc %06X sp %06X sc %06X vba %06X ep %06X sz %06X\n",
                  static_cast<unsigned>(r.pc.toWord()), static_cast<unsigned>(r.sr.toWord() & 0xFFFFFF),
                  static_cast<unsigned>(r.omr.toWord() & 0xFFFFFF), static_cast<unsigned>(r.la.toWord()),
                  static_cast<unsigned>(r.lc.toWord()), static_cast<unsigned>(r.sp.toWord()),
                  static_cast<unsigned>(r.sc.toWord()), static_cast<unsigned>(r.vba.toWord()),
                  static_cast<unsigned>(r.ep.toWord()), static_cast<unsigned>(r.sz.toWord()));
    f << b;
    f << "a " << std::hex << (static_cast<uint64_t>(r.a.var) >> 8) << " b "
      << (static_cast<uint64_t>(r.b.var) >> 8) << std::dec << "\n";
    f << "x " << std::hex << static_cast<uint32_t>(r.x.var & 0xFFFFFFFF) << " y "
      << static_cast<uint32_t>(r.y.var & 0xFFFFFFFF) << std::dec << "\n";
    for (int i = 0; i < 8; ++i)
    {
        std::snprintf(b, sizeof(b), "r%d %06X n%d %06X m%d %06X\n",
                      i, static_cast<unsigned>(r.r[i].toWord() & 0xFFFFFF),
                      i, static_cast<unsigned>(r.n[i].toWord() & 0xFFFFFF),
                      i, static_cast<unsigned>(r.m[i].toWord() & 0xFFFFFF));
        f << b;
    }
    std::snprintf(b, sizeof(b), "esai tcr %06X tccr %06X rcr %06X rccr %06X cr %06X txFrames %u txWords %u rxWords %u te %06X re %06X clk %d cps %u\n",
                  static_cast<unsigned>(esai.readTransmitControlRegister()),
                  static_cast<unsigned>(esai.readTransmitClockControlRegister()),
                  static_cast<unsigned>(esai.readReceiveControlRegister()),
                  static_cast<unsigned>(esai.readReceiveClockControlRegister()),
                  static_cast<unsigned>(esai.readControlRegister()),
                  esai.getTxFrameCounter(), esai.getTxWordCount(), esai.getRxWordCount(),
                  static_cast<unsigned>(esai.getEnabledTransmitters()),
                  static_cast<unsigned>(esai.getEnabledReceivers()),
                  dsp->periph.getEsaiClock().isEnabled() ? 1 : 0,
                  dsp->periph.getEsaiClock().getCyclesPerSample());
    f << b;
    std::snprintf(b, sizeof(b), "shi hcsr %06X htx %06X\n", static_cast<unsigned>(shi.read(SHI::HCSR)),
                  static_cast<unsigned>(shi.peekTx()));
    f << b;
    f << std::hex << "xhash " << xh << " yhash " << yh << " phash " << ph << std::dec << "\n";
    for (uint32_t a = 0; a < 0x200; ++a)
    {
        std::snprintf(b, sizeof(b), "X:%03X=%06X Y:%03X=%06X\n", a,
                      static_cast<unsigned>(dsp->mem.get(MemArea_X, static_cast<TWord>(a))), a,
                      static_cast<unsigned>(dsp->mem.get(MemArea_Y, static_cast<TWord>(a))));
        f << b;
    }
    dspDumped = true;
    std::fprintf(stderr, "[dumpdsp] wrote %s at engine frame %llu\n", _path.c_str(),
                 (unsigned long long)audioFrames);
}

// ---------------------------------------------------------------------------
// Option C14 Step 1 (d): the read-answer check (the new P2a).
//
// A reference that cannot fail is not a reference: P2a compared the transcript with an older
// run whose read answers were all zero for thirteen rounds. This check takes the DSP side of
// every read: the handler's own instruction (`movep x:(r5),x:<<M_HTX`, variant 1 P:0x72) is
// observed on the DSP thread, and the value it puts in HTX is compared with x:(r5) read from
// the DSP's memory at that instant, with r5 checked against the address the ARM's command
// named. The ARM side (the word the 4th transfer shifts in, which is what the transcript
// records) is then matched to it. Both sides are written to the evidence file.
// ---------------------------------------------------------------------------
void ArmMachine::observeDspAnswer(uint32_t _pcAfter)
{
    if (!dsp) return;
    if (_pcAfter != kAnswerWritePc + 1)
    {
        // the instruction was not executed after all (an interrupt was taken at P:0x72):
        // no answer was written, so there is nothing to compare
        ++answerSkipped;
        return;
    }
    AnswerCheck c;
    c.frame = audioFrames;
    c.dspCycles = dsp->dsp.getCycles();
    c.armInstr = instr;
    // the read command the ARM has issued and not yet answered: the parser is in state 8
    // (the 4th word of `8 addr 0 0` is being transferred) after the address word was taken
    c.asked = (st == 8) ? opAddr : 0xFFFFFFFFu;
    c.r5 = dsp->dsp.readRegs().r[5].toWord() & 0xFFFFFF;     // the address the handler used
    c.htx = dsp->periph.getSHI().peekTx() & 0xFFFFFF;        // what the handler just wrote
    c.dspMem = dsp->mem.get(MemArea_X, static_cast<TWord>(c.r5)) & 0xFFFFFF;
    c.dspOk = (c.htx == c.dspMem) && (c.r5 == c.asked);
    if (answerExchValid && c.dspCycles > answerExchCycles) c.latency = c.dspCycles - answerExchCycles;
    answerExchValid = false;
    if (!g_answerCheckPath.empty() && answers.size() < answers.capacity()) answers.push_back(c);
    else ++answerSkipped;
}

void ArmMachine::recordArmAnswer(uint32_t _asked, uint32_t _word)
{
    if (!g_answerCheckPath.empty() && answersArmNext < answers.size())
    {
        AnswerCheck& c = answers[answersArmNext++];
        c.arm = _word & 0xFFFFFF;
        c.armSeen = true;
        c.armOk = c.armSeen && (c.arm == c.htx) && (c.asked == _asked);
    }
}

bool ArmMachine::writeAnswers(const std::string& _path)
{
    std::ofstream f(_path);
    if (!f) { std::fprintf(stderr, "[answers] cannot write %s\n", _path.c_str()); return false; }
    size_t dspOk = 0, armOk = 0, unpaired = 0;
    for (const auto& c : answers)
    {
        if (c.dspOk) ++dspOk;
        if (c.armSeen && c.armOk) ++armOk;
        if (!c.armSeen) ++unpaired;
    }
    f << "# Option C14 Step 1 (d): every ARM read answer against the DSP's own view.\n";
    f << "# dsp: at P:0x72 (`movep x:(r5),x:<<M_HTX`), HTX vs x:(r5) in DSP memory, r5 vs the\n";
    f << "#      address the command named. arm: the word the ARM received (transcript answer)\n";
    f << "#      vs the HTX value the DSP wrote. answerSkipped=" << answerSkipped
      << " (P:0x72 not executed after all)\n";
    f << "# columns: n frame dsp_cycles arm_instr asked r5 htx dsp_x_r5 arm_answer dsp_ok arm_ok latency\n";
    uint64_t latMin = ~0ull, latMax = 0, latSum = 0, latN = 0;
    for (size_t i = 0; i < answers.size(); ++i)
    {
        const AnswerCheck& c = answers[i];
        char asked[16], r5[16], htx[16], mem[16], arm[16];
        std::snprintf(asked, sizeof(asked), "%06X", c.asked);
        std::snprintf(r5, sizeof(r5), "%06X", c.r5);
        std::snprintf(htx, sizeof(htx), "%06X", c.htx);
        std::snprintf(mem, sizeof(mem), "%06X", c.dspMem);
        std::snprintf(arm, sizeof(arm), "%06X", c.arm);
        f << (i + 1) << " " << c.frame << " " << c.dspCycles << " " << c.armInstr << " "
          << asked << " " << r5 << " " << htx << " " << mem << " " << arm << " "
          << (c.dspOk ? 1 : 0) << " " << (c.armSeen && c.armOk ? 1 : 0) << " " << c.latency << "\n";
        if (c.latency)
        {
            if (c.latency < latMin) latMin = c.latency;
            if (c.latency > latMax) latMax = c.latency;
            latSum += c.latency;
            ++latN;
        }
    }
    f << "# handler reload latency (DSP cycles from the exchange that delivered the command's\n";
    f << "# 3rd word to the answer write at P:0x72): min " << (latN ? latMin : 0) << ", mean "
      << (latN ? double(latSum) / double(latN) : 0.0) << ", max " << latMax << " over " << latN
      << " reads\n";
    const bool pass = !answers.empty() && dspOk == answers.size() && armOk == answers.size();
    f << "# reads " << answers.size() << ": DSP side " << dspOk << "/" << answers.size()
      << " match (answer == x:(r5), r5 == the command's address), ARM side " << armOk << "/"
      << answers.size() << " match (received word == the DSP's HTX), unpaired " << unpaired << "\n";
    f << (pass ? "ANSWER CHECK: PASS" : "ANSWER CHECK: FAIL") << "\n";
    return pass;
}

void ArmMachine::refreshVectors()
{
    uint8_t page[VEC_SIZE];
    for (uint32_t i = 0; i < VEC_SIZE; i += 4)
    { page[i] = 0xFE; page[i + 1] = 0xFF; page[i + 2] = 0xFF; page[i + 3] = 0xEA; }
    uint32_t src = (memmap == 2) ? RAM_BASE : FLASH_BASE;
    uc_mem_read(uc, src, page, 64);
    uc_mem_write(uc, VEC_BASE, page, VEC_SIZE);
}

// ---------------------------------------------------------------------------
// peripherals (port of armemu2.py's Periph)
// ---------------------------------------------------------------------------
uint32_t ArmMachine::readPeriph(uint32_t addr)
{
    if (inRange(addr, SPI0, 0x20))
    {
        uint32_t off = addr - SPI0;
        if (off == 0x04) return 0x80;
        if (off == 0x08) return spiRxByte;
        return store.get(addr) & 0xFF;
    }
    if (inRange(addr, GPIO, 0x40))
    {
        uint32_t off = addr - GPIO, port = off >> 4, r = off & 0xF;
        if (port < 4)
        {
            if (r == 0x0)
            {
                uint32_t in = gpioIn[port];
                if (!g_inputsLegacy && port == 1)
                    in = (in & ~0x003F0000u) | (panelImages() << 16);   // SW_IMAGE0..5
                else if (!g_inputsLegacy && port == 3)
                    in = hostJacks ? hostJacks->load(std::memory_order_relaxed) : panelJacks;  // jack sense row
                if (port == 0)
                {
                    // P0.24 = HREQ, active low.  UM Table 7-5 (HREQ Function In
                    // SHI Slave Modes, p.7-14) for a slave:
                    //   00 high impedance, 01 asserted if IOSR is ready to receive
                    //   a new word, 10 asserted if IOSR is ready to transmit a new
                    //   word, 11 (SPI) asserted if IOSR is ready to transmit AND
                    //   receive.
                    // The variant writes HCSR = $1189 -> HEN=1, HRQE=11, HFIFO=0
                    // (one-word FIFO), so ready = HRX not full (HRNE=0) and HTX
                    // loaded (HTDE=0).  HEN=0 deasserts HREQ (SHI individual
                    // reset).  While the DSP is in its bootstrap ROM the loader's
                    // HCSR=$A9 (HEN=1, HRQE=01, HFIFO=1) applies and our FSM
                    // consumes a word the moment it arrives, so receive is always
                    // ready there (ASSUMPTION A6).
                    bool ready = true;
                    if (rt)
                    {
                        /*	--rt: HREQ is sampled at a defined emulated time (C6 step 2): the
                            ARM publishes the read and the DSP thread returns the Table 7-5
                            state as of T_arm.
                            The C5 code needed "armSeq == dspSeq" here, i.e. "the host word has
                            been taken", because its mailbox could still hold the previous word.
                            That qualifier is gone: every transfer ends with a rendezvous that
                            waits for the DSP to perform the exchange, so when the ARM samples
                            HREQ no word can be in flight, and the line follows only the SHI.
                        */
                        ++hreqPolls;
                        ++hreqPollsThisWord;
                        /*	Option C17 Step 1/2: dsp_spi_xfer_word gives up after 2000 HREQ polls
                            and drops the word (and with it the rest of its command).
                            Option C19 Step 3: the 2000 polls of that abandoned word are moved to
                            their own counter and the per-word counter starts over, so a completed
                            word's mean/max no longer includes a give-up it did not cause.
                        */
                        if ((hreqPollsThisWord % 2000) == 0)
                        {
                            ++hreqTimeouts;
                            hreqAbandonedPolls += 2000;
                            hreqPollsThisWord = 0;
                        }
                        /*	Option C20: while the DSP is in its boot ROM the loader consumes a word
                            the moment it arrives (ASSUMPTION A6), so HREQ is always ready and the
                            ARM can answer that itself - one less rendezvous per boot word.
                        */
                        ready = (bootBatchFsm && !bootBatchLegacy) ? true : (rtRequest(kRtHreq, 0) != 0);
                        if (!ready) ++hreqBusy;
                    }
                    else if (realDsp)
                    {
                        ++hreqPolls;
                        ++hreqPollsThisWord;
                        auto& shi = dsp->periph.getSHI();
                        if (!dsp->runningFromProgRam())
                        {
                            ready = true;
                            lastHcsr = shi.read(SHI::HCSR);
                        }
                        else
                        {
                            const uint32_t h = shi.read(SHI::HCSR);
                            const bool hen  = ((h >> SHI::HCSR_HEN) & 1) != 0;
                            const bool hrne = ((h >> SHI::HCSR_HRNE) & 1) != 0;
                            const bool htde = ((h >> SHI::HCSR_HTDE) & 1) != 0;
                            const uint32_t hrqe = (h >> SHI::HCSR_HRQE0) & 3;
                            lastHcsr = h;
                            if (!hen) ready = false;
                            else if (hrqe == 3) ready = !hrne && !htde;  // transmit and receive
                            else if (hrqe == 1 || hrqe == 2)             // receive / transmit only
                                ready = !hrne;                           // (see the report)
                            else ready = false;                          // 00: disabled
                        }
                        if (!ready) ++hreqBusy;
                    }
                    in = ready ? (in & ~(1u << 24)) : (in | (1u << 24));
                }
                return (gpioOut[port] & gpioDir[port]) | (in & ~gpioDir[port]);
            }
            if (r == 0x8) return gpioDir[port];
        }
        return store.get(addr);
    }
    if (inRange(addr, T0, 0x40) || inRange(addr, T1, 0x40))
    {
        int t = inRange(addr, T0, 0x40) ? 0 : 1;
        uint32_t base = t == 0 ? T0 : T1, off = addr - base;
        if (off == 0x08) return tcnt[t][0];
        if (off == 0x10) return tcnt[t][1];
        return treg[t].get(addr);
    }
    if (inRange(addr, UART0, 0x20) || inRange(addr, UART1, 0x20))
    {
        int u = inRange(addr, UART0, 0x20) ? 0 : 1;
        uint32_t base = u == 0 ? UART0 : UART1, off = addr - base;
        if (off == 0x00)
        {
            uint8_t b = 0;
            if (uartRxPop(u, b)) return b;
            return 0;
        }
        if (off == 0x08)
        {
            uint32_t ier = store[base + 4];
            if ((ier & 1) && !uartRxEmpty(u)) return 0x04;
            if ((ier & 2) && threPend[u]) { threPend[u] = false; return 0x02; }
            return 0x01;
        }
        if (off == 0x14) return 0x60 | (uartRxEmpty(u) ? 0 : 1);
        return store.get(addr) & 0xFF;
    }
    if (inRange(addr, ADC_BASE, 0x10)) return (addr == ADC_BASE + 4) ? adcDr : adcCr;
    if (inRange(addr, SCB, 0x120))
    {
        if (addr == SCB + 0x88) return (pllcon & 0xFF) | (1u << 8) | (1u << 10);
        if (addr == SCB + 0x40) return memmap;
        return store.get(addr);
    }
    if (inRange(addr, VIC, 0x300))
    {
        uint32_t off = addr - VIC;
        if (off == 0x00) return vicStatus();
        if (off == 0x04) return 0;
        if (off == 0x08) return irqInputs() & vicEnable;
        if (off == 0x30) return vicResolve();
        if (off >= 0x100 && off < 0x140) return vicVectAddr[(off - 0x100) / 4];
        if (off >= 0x200 && off < 0x240) return vicVectCntl[(off - 0x200) / 4];
        return store.get(addr);
    }
    return store.get(addr);
}

void ArmMachine::writePeriph(uint32_t addr, uint32_t value)
{
    // Option C7 diagnostic (POD_ARM_IO_TRACE=N): the first N ARM peripheral writes, so the
    // clock-dependent register settings (UART divisor, SPI clock, timer matches) can be read
    // back from a run. Additive, off by default.
    if (g_armIoTrace > 0 && addr >= 0xE0000000u && addr < 0xE0200000u)
    {
        --g_armIoTrace;
        std::fprintf(stderr, "[io] pc=0x%08X w 0x%08X = 0x%X\n", pcOf(), addr, value);
    }
    if (inRange(addr, SPI0, 0x20))
    {
        if (addr == SPI0 + 0x08) { ++spiWrites; spiByte(static_cast<uint8_t>(value & 0xFF)); }
        else store[addr] = value;
        return;
    }
    if (inRange(addr, GPIO, 0x40))
    {
        uint32_t off = addr - GPIO, port = off >> 4, r = off & 0xF;
        // Option C9: log the GPIO pins the firmware drives (POD_GPIO_LOG=1: the pin-register
        // writes; =2: every write, including IOSET/IOCLR, which the display refresh uses), with
        // the DSP's state, so the DSP reset/hold line can be identified
        if (g_gpioLog && port < 4 && (r == 0x0 || g_gpioLog > 1))
            std::fprintf(stderr, "[gpio] pc=0x%08X instr=%llu r=0x%X port%d=0x%08X dir=0x%08X dspLoaded=%d "
                                 "dspPc=0x%X dspInstr=%llu\n",
                         pcOf(), (unsigned long long)instr, r, port, value, gpioDir[port],
                         (dsp && dsp->programLoaded) ? 1 : 0,
                         dsp ? static_cast<unsigned>(dsp->pc()) : 0u,
                         static_cast<unsigned long long>(dsp ? dsp->dsp.getInstructionCounter() : 0));
        if (port < 4)
        {
            if (r == 0x0)
            {
                // Option C9: P2.16 = RESET_DSP (the DSP's reset line, active low). The
                // firmware pulses it before it loads a DSP program, at power-on and again on
                // a re-bootstrap (dsp_boot 0x8000B5D8 -> 0x8000BAD0). A falling edge resets
                // the DSP model into its bootstrap ROM.
                if (port == 2 && dsp && realDsp)
                {
                    constexpr uint32_t kResetDsp = 1u << 16;   // P2.16
                    const bool was = (gpioOut[2] & gpioDir[2] & kResetDsp) != 0;
                    const bool now = (value & gpioDir[2] & kResetDsp) != 0;
                    if (was && !now)
                    {
                        bootState = 0;
                        bootCount = bootStart = bootLoaded = 0;
                        bootBuf.clear();
                        st = 0;             // Claude, C9 fix 3: the transcript parser's state
                        opData.clear();     // does not survive a DSP reset either
                        hookSt = 0;         // Option C22: the drive hook's mirror of it
                        hookCount = 0;
                        std::fprintf(stderr, "[dsp] RESET_DSP asserted at ARM instr=%llu\n",
                                     (unsigned long long)instr);
                        /*	Option C9: the reset must happen between DSP instructions and after the
                            ARM has parked, so in --rt it is a rendezvous like a host word (the
                            DSP thread performs it at T_arm); in --cosim the flag does that and the
                            main loop applies it before its next DSP step.
                        */
                        if (rt) rtRequest(kRtDspReset, 0);
                        else dsp->resetPending.store(true, std::memory_order_release);
                        reloadResetEvent();     // Option C20: open the reload window
                        /*	Option C20: a reset puts the loader back in charge, so the ARM's mirror
                            of the routing starts over and nothing may stay in the boot queue.
                        */
                        bootBatchFsm = true;
                        bootBatchState = 0;
                        bootBatchCount = bootBatchLoaded = 0;
                        if (rt) rt->bootClear();
                    }
                }
                gpioOut[port] = value;
                gpioSetSeen[port] |= value;
            }
            else if (r == 0x4) { gpioOut[port] |= value; gpioSetSeen[port] |= value; }
            else if (r == 0x8) { gpioDir[port] = value; gpioDirSeen[port] |= value; }
            else if (r == 0xC) { gpioOut[port] &= ~value; gpioClrSeen[port] |= value; }
            // Option C9 Step 2: the engine's LED-matrix observer (P0.11..13 groups,
            // P0.16..23 digit segments, P2.18..25 discrete LEDs), on this thread
            if (g_panelLedObserver && (port == 0 || port == 2))
                g_panelLedObserver(gpioOut, gpioDir, instr);
        }
        return;
    }
    if (inRange(addr, T0, 0x40) || inRange(addr, T1, 0x40))
    {
        int t = inRange(addr, T0, 0x40) ? 0 : 1;
        uint32_t base = t == 0 ? T0 : T1;
        if (addr == base) tir[t] &= ~value;
        else
        {
            treg[t][addr] = value;
            if (addr == base + 0x08) tcnt[t][0] = value;
        }
        return;
    }
    if (inRange(addr, UART0, 0x20) || inRange(addr, UART1, 0x20))
    {
        int u = inRange(addr, UART0, 0x20) ? 0 : 1;
        uint32_t base = u == 0 ? UART0 : UART1;
        bool dlab = (store[base + 0x0C] & 0x80) != 0;
        if (addr == base && dlab) { store[addr] = value; return; }
        if (addr == base + 4 && !dlab)
        {
            bool was = (store[addr] & 2) != 0;
            store[addr] = value;
            if ((value & 2) && !was) threPend[u] = true;
            return;
        }
        if (addr == base && !dlab)
        {
            threPend[u] = true;
            // Option C13: bounded (it used to grow for the whole session, on the ARM thread)
            if (uartTxLog.size() < g_uartLogCap) uartTxLog.push_back(value & 0xFF);
            // C27 Step 3: every TX byte also goes into the plugin's lock-free ring
            pushMidiOut(static_cast<uint8_t>(value & 0xFF));
            return;
        }
        store[addr] = value;
        return;
    }
    if (inRange(addr, ADC_BASE, 0x10))
    {
        if (addr == ADC_BASE)
        {
            adcCr = value;
            uint32_t ch = value & 0xFF, start = (value >> 24) & 7, pdn = (value >> 21) & 1;
            if (pdn && start)
            {
                int chn = 0;
                for (int i = 7; i >= 0; --i) if (ch & (1u << i)) { chn = i; break; }
                adcDr = ((adcValue(chn) & 0x3FF) << 6) | (uint32_t(chn) << 24) | (1u << 31);
            }
        }
        return;
    }
    if (inRange(addr, SCB, 0x120))
    {
        store[addr] = value;
        if (addr == SCB + 0x40) { memmap = value & 3; refreshVectors(); }
        else if (addr == SCB + 0x80) pllcon = value;
        else if (addr == SCB + 0x100) pclkDiv = (value & 3) == 0 ? 4 : ((value & 3) == 2 ? 2 : 1);
        return;
    }
    if (inRange(addr, VIC, 0x300))
    {
        uint32_t off = addr - VIC;
        if (off == 0x00) return;
        if (off == 0x0C) { vicSelect = value; return; }
        if (off == 0x10) { vicEnable |= value; return; }
        if (off == 0x14) { vicEnable &= ~value; return; }
        if (off == 0x18) { vicSoft |= value; return; }
        if (off == 0x1C) { vicSoft &= ~value; return; }
        if (off == 0x30) return;
        if (off >= 0x100 && off < 0x140) { vicVectAddr[(off - 0x100) / 4] = value; return; }
        if (off >= 0x200 && off < 0x240) { vicVectCntl[(off - 0x200) / 4] = value; return; }
        if (off == 0x34) { vicDef = value; return; }
    }
    if (inRange(addr, PINSEL, 0x20)) pinselSeen[addr] = value;
    store[addr] = value;
}

void ArmMachine::flashWrite(uint32_t address, uint32_t value)
{
    if (!inRange(address, FLASH_BASE, FLASH_SIZE)) return;
    uint32_t wa = ((address - FLASH_BASE) >> 1) & 0x7FFF;
    uint32_t d = value & 0xFFFF;
    if (flState == 0 && wa == 0x5555 && (d & 0xFF) == 0xAA) flState = 1;
    else if (flState == 1 && wa == 0x2AAA && (d & 0xFF) == 0x55) flState = 2;
    else if (flState == 2 && wa == 0x5555 && (d & 0xFF) == 0xA0) flState = 3;
    else if (flState == 2 && wa == 0x5555 && (d & 0xFF) == 0x80) flState = 4;
    else if (flState == 2 && wa == 0x5555 && (d & 0xFF) == 0x90) flState = 0;
    else if ((d & 0xFF) == 0xF0 && flState <= 2) flState = 0;
    else if (flState == 3)
    {
        uint32_t a = address & ~1u;
        uint16_t old = 0, nv = 0;
        uc_mem_read(uc, a, &old, 2);
        nv = static_cast<uint16_t>(old & d);
        uc_mem_protect(uc, FLASH_BASE, FLASH_SIZE, UC_PROT_ALL);
        uc_mem_write(uc, a, &nv, 2);
        uc_mem_protect(uc, FLASH_BASE, FLASH_SIZE, UC_PROT_READ | UC_PROT_EXEC);
        ++flashOpsCount;
        if (g_flashLogText && flashLog.size() < 5000)
        {
            char lb[48];
            std::snprintf(lb, sizeof(lb), "PROG 0x%08X", static_cast<unsigned>(address));
            flashLog.push_back(lb);
        }
        flState = 0;
    }
    else if (flState == 4 && wa == 0x5555 && (d & 0xFF) == 0xAA) flState = 5;
    else if (flState == 5 && wa == 0x2AAA && (d & 0xFF) == 0x55) flState = 6;
    else if (flState == 6)
    {
        uint32_t a = 0, n = 0, c = d & 0xFF;
        if (c == 0x30) { a = address & ~0xFFFu; n = 0x1000; }
        else if (c == 0x50) { a = address & ~0xFFFFu; n = 0x10000; }
        else if (c == 0x10 && wa == 0x5555) { a = FLASH_BASE; n = FLASH_SIZE; }
        if (n)
        {
            ++flashOpsCount;
            if (a < imageEnd && a + n > APP_BASE)
            { if (g_flashLogText && flashLog.size() < 5000) flashLog.push_back("ERASE-IMAGE-IGNORED"); }
            else
            {
                // Option C13: one buffer for every erase (it used to be a fresh 64 KB vector
                // per erase, on the ARM thread)
                if (flashFill.size() < n) flashFill.assign(n, 0xFF);
                else std::fill(flashFill.begin(), flashFill.begin() + n, 0xFF);
                uc_mem_protect(uc, FLASH_BASE, FLASH_SIZE, UC_PROT_ALL);
                uc_mem_write(uc, a, flashFill.data(), n);
                uc_mem_protect(uc, FLASH_BASE, FLASH_SIZE, UC_PROT_READ | UC_PROT_EXEC);
                if (g_flashLogText && flashLog.size() < 5000)
                    flashLog.push_back("ERASE " + std::to_string(a) + "+" + std::to_string(n));
            }
        }
        flState = 0;
    }
    else
    {
        ++flashOpsCount;
        if (g_flashLogText && flashLog.size() < 5000) flashLog.push_back("unexpected");
        flState = 0;
    }
}

// ---------------------------------------------------------------------------
// timers / VIC / IRQ
// ---------------------------------------------------------------------------
void ArmMachine::tickTimers(uint64_t _cclkCycles)
{
    /*	The timer runs on PCLK. Option C7: the argument is CCLK cycles (in --arm-mips mode
        one instruction is one CCLK, which is what the earlier rounds assumed); the
        conversion is the PCLK:CCLK ratio, 1:1 with VPBDIV = 1. The accumulator keeps the
        fraction, so the timer rate in emulated time is exact for any ratio.
    */
    timerAcc += static_cast<double>(_cclkCycles) * (g_pclkHz / g_armHz);
    const uint64_t whole = static_cast<uint64_t>(timerAcc);
    timerAcc -= static_cast<double>(whole);
    if (!whole) return;
    timerStep(0, whole);
    timerStep(1, whole);
}

void ArmMachine::timerStep(int t, uint64_t cycles)
{
    uint32_t base = t == 0 ? T0 : T1;
    auto get = [&](uint32_t off) -> uint32_t {
        return treg[t].get(base + off);
    };
    uint32_t tcr = get(0x04);
    if (tcr & 2) { tcnt[t][0] = 0; tcnt[t][1] = 0; return; }
    if (!(tcr & 1)) return;
    uint32_t tc = tcnt[t][0], pc = tcnt[t][1], presc = get(0x0C) + 1, prev = tc;
    pc += static_cast<uint32_t>(cycles);
    tc += pc / presc;
    pc %= presc;
    uint32_t mcr = get(0x14);
    for (int i = 0; i < 4; ++i)
    {
        uint32_t mr = get(0x18 + 4 * i);
        if (mr && prev < mr && mr <= tc)
        {
            if ((mcr >> (3 * i)) & 1) tir[t] |= (1u << i);
            if ((mcr >> (3 * i + 1)) & 1) tc = 0;
        }
    }
    tcnt[t][0] = tc;
    tcnt[t][1] = pc;
}

uint32_t ArmMachine::irqInputs()
{
    uint32_t m = 0;
    if (tir[0]) m |= 1u << 4;
    if (tir[1]) m |= 1u << 5;
    for (int u = 0; u < 2; ++u)
    {
        uint32_t base = u == 0 ? UART0 : UART1;
        if (store[base + 0x0C] & 0x80) continue;
        uint32_t ier = store[base + 4];
        uint32_t ch = u == 0 ? 6 : 7;
        if ((ier & 1) && !uartRxEmpty(u)) { m |= 1u << ch; continue; }
        if ((ier & 2) && threPend[u]) m |= 1u << ch;
    }
    return m | vicSoft;
}

uint32_t ArmMachine::vicStatus() { return irqInputs() & vicEnable & ~vicSelect; }

uint32_t ArmMachine::vicResolve()
{
    uint32_t s = vicStatus();
    for (int i = 0; i < 16; ++i)
    {
        uint32_t c = vicVectCntl[i];
        if ((c & 0x20) && ((s >> (c & 0x1F)) & 1)) return vicVectAddr[i];
    }
    return vicDef;
}

void ArmMachine::deliverIrq()
{
    uint32_t cpsr = 0, pc = 0;
    uc_reg_read(uc, UC_ARM_REG_CPSR, &cpsr);
    uc_reg_read(uc, UC_ARM_REG_PC, &pc);
    uint32_t nc = (cpsr & ~0x3Fu) | (cpsr & 0x40u) | 0x80u | 0x12u;
    uc_reg_write(uc, UC_ARM_REG_CPSR, &nc);
    uc_reg_write(uc, UC_ARM_REG_SPSR, &cpsr);
    uint32_t lr = pc + 4, vec = 0x18;
    uc_reg_write(uc, UC_ARM_REG_LR, &lr);
    uc_reg_write(uc, UC_ARM_REG_PC, &vec);
    uc_reg_write(uc, UC_ARM_REG_CPSR, &nc);      // PC write clears T
    uint32_t s = vicStatus(), ch = 0;
    for (int i = 0; i < 32; ++i) if ((s >> i) & 1) { ch = static_cast<uint32_t>(i); break; }
    ++irqDelivered;
    ++irqChan[ch];
}

// ---------------------------------------------------------------------------
// SPI <-> DSP
// ---------------------------------------------------------------------------
static const struct { uint32_t va; const char* name; } kPrims[] = {
    {0x8000B7F4, "dsp_read"}, {0x8000B854, "dsp_send_block"},
    {0x8000B580, "dsp_load_blob"}, {0x8000B8C4, "dsp_cmd"},
    {0x8000B8FC, "dsp_write_word"}, {0x8000AD64, "block_stream"},
    {0x8000ADE0, "model_loader"}, {0x8000ED18, "effect_loader"},
    {0x8000F3D8, "config_block"}, {0x8000ECEC, "pair_stream"},
    {0x8000E6D0, "pair_sender"}, {0x80014578, "coeff_dump"},
    {0x80009428, "param_block"}, {0x8000B624, "slot_unmute"},
    {0x8000B600, "slot_mute"}, {0x80009800, "gain_fn"},
    {0x8000945C, "gain_apply"}};

void ArmMachine::onPrim(uc_engine* u, uint32_t addr)
{
    const char* name = "?";
    for (auto& p : kPrims) if (p.va == addr) { name = p.name; break; }
    uint32_t sp = 0, lr = 0;
    uc_reg_read(u, UC_ARM_REG_SP, &sp);
    uc_reg_read(u, UC_ARM_REG_LR, &lr);
    if (addr == 0x8000B580)
    {
        uint32_t ptr = 0;
        uc_reg_read(u, UC_ARM_REG_R0, &ptr);
        if (ptr >= FLASH_BASE && ptr < FLASH_BASE + FLASH_SIZE)
        {
            uint8_t c[3];
            uc_mem_read(u, ptr, c, 3);
            uint32_t n = (uint32_t(c[0]) << 16) | (uint32_t(c[1]) << 8) | c[2];
            blobRemaining = static_cast<int>(n);
            blobWords.clear();
            if (g_bootLogText)
                blobLog.push_back("blob@0x" + std::to_string(ptr) + " words=" + std::to_string(n));
        }
    }
    stack.erase(std::remove_if(stack.begin(), stack.end(),
                               [&](const Frame& f) { return f.sp <= sp; }), stack.end());
    stack.push_back({name, lr, sp});
    if (stack.size() > 24) stack.erase(stack.begin());
}

const char* ArmMachine::originOf(uint32_t& lr)
{
    // Option C13: no copy of the frame stack and no std::string per transaction (see Txn).
    const size_t maxN = 24;
    size_t idx[maxN];
    size_t n = 0;
    for (size_t i = 0; i < stack.size() && n < maxN; ++i) idx[n++] = i;
    for (size_t i = 0; i < n; ++i)
        for (size_t j = i + 1; j < n; ++j)
            if (stack[idx[j]].sp > stack[idx[i]].sp) { const size_t t = idx[i]; idx[i] = idx[j]; idx[j] = t; }
    for (size_t i = 0; i < n; ++i)
    {
        const char* nm = stack[idx[i]].name;
        if (std::strcmp(nm, "dsp_cmd") == 0 || std::strcmp(nm, "dsp_read") == 0 ||
            std::strcmp(nm, "dsp_send_block") == 0 || std::strcmp(nm, "dsp_load_blob") == 0)
        { lr = stack[idx[i]].lr; return nm; }
        if (std::strcmp(nm, "dsp_write_word") == 0)
        {
            if (i + 1 < n && (std::strcmp(stack[idx[i + 1]].name, "dsp_cmd") == 0 ||
                              std::strcmp(stack[idx[i + 1]].name, "dsp_read") == 0 ||
                              std::strcmp(stack[idx[i + 1]].name, "dsp_send_block") == 0))
            { lr = stack[idx[i + 1]].lr; return stack[idx[i + 1]].name; }
            lr = stack[idx[i]].lr;
            return nm;
        }
    }
    lr = 0;
    return "?";
}

void ArmMachine::emitTxn(uint32_t o, uint32_t a, const uint32_t* d, uint32_t n, int64_t ans)
{
    if (!(a == pollAddr && (o == 1 || o == 8))) dspLastChange = armCycles;
    // C26 Step 2.3: remember the last value written to each DSP X cell (reads are not writes, so
    // op 8 is skipped). The table never changes the emulation; the engine's read-back queries it.
    if ((o == 1 || o == 4) && d != nullptr)
    {
        for (uint32_t i = 0; i < n && a + i < kLastXSize; ++i)
            lastXWrite[a + i].store((1ull << 32) | (d[i] & 0xFFFFFFFFull), std::memory_order_relaxed);
    }
    // Option C13: bounded. The engine keeps the first txnCap transactions (the boot is what the
    // P2a comparison needs); the CLI modes keep all of them (txnCap = 0).
    if (g_txnCap != 0 && txns.size() >= g_txnCap) { ++txnsDropped; return; }
    Txn t;
    t.seq = txns.size() + 1;
    t.instr = instr;
    uint32_t lr = 0;
    t.origin = originOf(lr);        // one of kPrims' literals, or "?"
    t.caller = lr;
    t.op = o;
    t.addr = a;
    t.nData = n < Txn::kMaxData ? n : Txn::kMaxData;
    for (uint32_t i = 0; i < t.nData; ++i) t.data[i] = d[i];
    t.answer = ans;
    txns.push_back(t);
}

bool ArmMachine::lastWrite(uint32_t addr, uint32_t& value) const
{
    if (addr >= kLastXSize) return false;
    const uint64_t v = lastXWrite[addr].load(std::memory_order_relaxed);
    if ((v >> 32) == 0) return false;                 // never written
    value = static_cast<uint32_t>(v & 0xFFFFFFFFull);
    return true;
}

bool ArmMachine::bootFeed(uint32_t w)
{
    switch (bootState)
    {
    case 0:
        bootCount = w;
        bootState = 1;
        if (!releaseLogged)
        {
            // the first word the host sends releases the DSP from reset: the clock event table
            releaseLogged = true;
            clockEvent("dsp_release", rt ? "rt" : "cosim");
        }
        return true;
    case 1:
        bootStart = w;
        bootBuf.clear();
        bootLoaded = 0;
        bootState = bootCount ? 2 : 0;
        return true;
    case 2:
        bootBuf.push_back(w);
        if (++bootLoaded >= bootCount)
        {
            // The word stream is complete: copy it into P memory, point the PC at
            // the start address and return.  The top-level DSP loop runs it - no
            // probe loop here, this function is called from inside a Unicorn
            // callback.  If the program immediately jmps to $FF0000 (the init
            // blob) the top-level loop sees PC >= program RAM size and comes back
            // to bootstrap-wait; the variant stays in P memory and runs.
            dsp->loadWords(bootStart, bootBuf);
            dsp->dsp.setPC(bootStart);
            dsp->dsp.clearOpcodeCache();
#if COSIM_HAVE_JIT
            // Option C9: a blob changes P memory under the JIT as well; its blocks are keyed by PC
            dsp->dsp.getJit().destroyAllBlocks();
#endif
            dsp->programLoaded = true;
            bootState = 0;
            ++bootBlobs;
            lastBlobWords = bootLoaded;
            if (g_bootLogText)
            bootLog.push_back("blob " + std::to_string(bootBlobs) + ": " + std::to_string(bootBuf.size()) +
                              " words at 0x" + hexStr(bootStart));
            // the clock event table (C6 step 1): blob 1 is the init blob, blob 2 the engine
            clockEvent(bootBlobs == 1 ? "blob1" : (bootBlobs == 2 ? "blob2" : "blobN"),
                       rt ? "rt" : "cosim");
            std::fprintf(stderr, "[boot] blob #%llu: %zu words -> P:0x%X, PC=0x%X (DSP loop runs it)\n",
                         (unsigned long long)bootBlobs, bootBuf.size(),
                         static_cast<unsigned>(bootStart), static_cast<unsigned>(bootStart));
        }
        return true;
    default:
        bootState = 0;
        return true;
    }
}

// Option C14 step 1: the answer to `8 addr 0 0` must be the word the ARM's 4th transfer
// shifts in, so both parsers log that word (spiRespWord, latched at the transfer's first byte)
// instead of what the previous transfer's exchange returned.
void ArmMachine::feedWord(uint32_t w)
{
    if (blobRemaining > 0 && !realDsp)
    {
        blobWords.push_back(w);
        if (--blobRemaining == 0)
            if (g_bootLogText && !blobLog.empty())
                blobLog.back() += " payload=" + std::to_string(blobWords.size() - 2);
        return;
    }
    if (realDsp)
    {
        // Routing exactly as the hardware has it: while the DSP is in its
        // bootstrap ROM (no program loaded yet, or the init blob's jmp $FF0000
        // took the PC out of P memory) the ARM's words go to the bootstrap FSM,
        // as the ROM's SHI loader would take them.  Once a program runs from P
        // memory they go to the real SHI.  Either way: no DSP execution here -
        // this is called from an ARM (Unicorn) callback, and the DSP is driven
        // only by the top-level loop.
        if (!dsp->runningFromProgRam())
        {
            bootFeed(w);
            return;
        }
        auto& shi = dsp->periph.getSHI();
        const TWord tx = shi.exchange(static_cast<TWord>(w));
        spiPendingResp = tx & 0xFFFFFF;
        lastExchangeTx = tx & 0xFFFFFF;
        // HREQ statistics: polls the firmware spent on this word
        ++hreqWords;
        hreqPollsSum += hreqPollsThisWord;
        if (hreqPollsThisWord > hreqPollsMax) hreqPollsMax = hreqPollsThisWord;
        if (hreqPollsThisWord > 2000) ++hreqTimeouts;   // dsp_spi_xfer_word's retry limit
        if (hreqPollsThisWord > 500)
            std::fprintf(stderr, "[hreq] word #%llu 0x%06X waited %llu polls (ARM instr %llu)\n",
                         (unsigned long long)hreqWords, w,
                         (unsigned long long)hreqPollsThisWord, (unsigned long long)instr);
        hreqPollsThisWord = 0;
        shadowWord(w);   // protocol shadow: transactions + activity, no reply
        if (pendingEvent >= 0)
        {
            events[pendingEvent].firstWriteFrame = static_cast<int64_t>(audioFrames);
            pendingEvent = -1;
        }
        return;
    }
    ++protoWords;
    switch (st)
    {
    case 0:
        op = w;
        if (w == 1) st = 1; else if (w == 4) st = 3; else if (w == 8) st = 6;
        break;
    case 1: opAddr = w; st = 2; break;
    case 2: xmem[opAddr] = w; emitTxn(1, opAddr, &w, 1, -1); st = 0; break;
    case 3: opLen = w; st = 4; break;
    case 4:
        opAddr = w;
        opData.clear();
        st = opLen ? 5 : 0;
        if (!opLen) emitTxn(4, opAddr, nullptr, 0, -1);
        break;
    case 5:
        opData.push_back(w);
        if (opData.size() >= opLen)
        {
            for (size_t i = 0; i < opData.size(); ++i) xmem[opAddr + i] = opData[i];
            emitTxn(4, opAddr, opData.data(), static_cast<uint32_t>(opData.size()), -1);
            st = 0;
        }
        break;
    case 6: opAddr = w; st = 7; break;
    case 7:
        rdAnswer = (opAddr == 0xE5) ? 0 : (xmem.count(opAddr) ? xmem[opAddr] : 0);
        spiPendingResp = rdAnswer;
        st = 8;
        break;
    // Option C14: the answer logged is the word this (4th) transfer shifted in, which in this
    // model is spiPendingResp latched at its first byte (identical to rdAnswer above)
    case 8: emitTxn(8, opAddr, nullptr, 0, spiRespWord & 0xFFFFFF); st = 0; break;
    default: st = 0; break;
    }
}

// decode the opcode stream for bookkeeping only (the DSP answers for real)
void ArmMachine::shadowWord(uint32_t w)
{
    ++protoWords;
    switch (st)
    {
    case 0:
        op = w;
        if (w == 1) st = 1; else if (w == 4) st = 3; else if (w == 8) st = 6;
        break;
    case 1: opAddr = w; st = 2; break;
    case 2: emitTxn(1, opAddr, &w, 1, -1); st = 0; break;
    case 3: opLen = w; st = 4; break;
    case 4:
        opAddr = w;
        opData.clear();
        st = opLen ? 5 : 0;
        if (!opLen) emitTxn(4, opAddr, nullptr, 0, -1);
        break;
    case 5:
        opData.push_back(w);
        if (opData.size() >= opLen)
        { emitTxn(4, opAddr, opData.data(), static_cast<uint32_t>(opData.size()), -1); st = 0; }
        break;
    case 6: opAddr = w; st = 7; break;
    case 7:
        // the answer arrives in the 4th transfer: the DSP's handler loads HTX while it waits
        // for that transfer's word (P:0x72), and spiRespWord is HTX as of its first byte.
        // The DSP cycles here are the reference for the handler's reload latency (step 2).
        if (!g_answerCheckPath.empty() && dsp)
        {
            answerExchCycles = dsp->dsp.getCycles();
            answerExchValid = true;
        }
        st = 8;
        break;
    case 8:
        emitTxn(8, opAddr, nullptr, 0, spiRespWord & 0xFFFFFF);
        if (!g_answerCheckPath.empty()) recordArmAnswer(opAddr, spiRespWord & 0xFFFFFF);
        st = 0;
        break;
    default: st = 0; break;
    }
}

// ---------------------------------------------------------------------------
// Option C22 Step 1: the drive hook's mirror of the protocol parser (see the globals above)
// ---------------------------------------------------------------------------
uint32_t ArmMachine::driveHookWord(uint32_t _w)
{
    if (g_shaperDriveScale == 1.0) return _w;
    uint32_t w = _w;
    switch (hookSt)
    {
    case 0:
        if (w == 1) hookSt = 1;
        else if (w == 4) hookSt = 3;
        else if (w == 8) hookSt = 6;
        break;
    case 1: hookAddr = w; hookSt = 2; break;
    case 2:                                  // `1 addr data`: the data word
        if (hookAddr == kDriveCell) { const uint32_t s = scaleDriveWord(w); shaperDriveLog(w, s); w = s; }
        hookSt = 0;
        break;
    case 3: hookLen = w; hookSt = 4; break;
    case 4: hookAddr = w; hookCount = 0; hookSt = hookLen ? 5 : 0; break;
    case 5:                                  // `4 len addr data...`: any data word at X:18
        if (hookAddr + hookCount == kDriveCell) { const uint32_t s = scaleDriveWord(w); shaperDriveLog(w, s); w = s; }
        if (++hookCount >= hookLen) hookSt = 0;
        break;
    case 6: hookAddr = w; hookSt = 7; break; // `8 addr`: the read command's transfers
    case 7: hookSt = 8; break;
    case 8: hookSt = 0; break;
    default: hookSt = 0; break;
    }
    return w;
}

// ---------------------------------------------------------------------------
// Option C6 step 2: the ARM's side of a synchronised DSP access
// ---------------------------------------------------------------------------
uint32_t ArmMachine::rtRequest(uint32_t kind, uint32_t data)
{
    RtShared& s = *rt;
    const uint64_t tArm = armClockCycles(instr);      // T_arm at the start of the slice this runs in
    uint64_t t = tArm;
    if (s.dspMaster.load(std::memory_order_relaxed))
    {
        /*	Option C12: the operation belongs at the DSP time
              t_op = max(T_dsp_now, T_arm + O, t_lastOpDsp + (T_arm - t_lastOpArm))
            Term 1: the DSP is the clock master and may already be past the ARM's time.
            Term 2: the ARM stays O behind the DSP, so T_arm + O is normally where the DSP is.
            Term 3: the C6 rule that made the C5 race disappear - the DSP-time distance
            between two operations is at least their ARM-time distance, so the SHI handler
            gets at least the cycles it got in lockstep to answer (or to consume) the word.
            Late is the safe direction; early is the C5 bug. The DSP thread performs the
            operation when its own clock reaches reqTime (RtDsp::servicePoint).
        */
        const uint64_t tDsp = s.tDsp.load(std::memory_order_acquire);
        const uint64_t offset = s.armOffset.load(std::memory_order_relaxed);
        t = tArm + offset;
        if (t < tDsp) t = tDsp;
        const uint64_t lastArm = s.lastOpArm.load(std::memory_order_acquire);
        const uint64_t lastDsp = s.lastOpDsp.load(std::memory_order_acquire);
        if (tArm > lastArm)
        {
            const uint64_t spaced = lastDsp + (tArm - lastArm);
            if (t < spaced) t = spaced;
        }
    }
    const uint32_t id = ++rtSeq;

    s.reqData.store(data, std::memory_order_relaxed);
    s.reqKind.store(kind, std::memory_order_relaxed);
    s.reqTime.store(t, std::memory_order_relaxed);
    s.reqSeq.store(id, std::memory_order_release);
    rtNotify(s.mtx, s.cvDsp);

    ++rtRendezvous;
    const auto w0 = std::chrono::steady_clock::now();
    bool done = false;
    {
        std::unique_lock<std::mutex> lk(s.mtx);
        /*	Option C17 Step 3: HREQ is a level query, and its answer "not ready" is always safe -
            the firmware polls again. Its wait is therefore short: if the DSP thread cannot reach
            t_op (it is parked on the host's input gate, e.g. while the host saves its state and
            stops feeding audio) the ARM must not sit in the hook for the 20 s a state-changing
            operation gets. The measured failure: saveFlash() timed out (5 s) with the ARM stuck
            at PC 0x800151EA, the HREQ pin read inside dsp_spi_xfer_word's poll loop.
        */
        const bool isHreq = kind == kRtHreq;
        const auto cap = isHreq ? std::chrono::milliseconds(5) : std::chrono::seconds(20);
        const auto until = std::chrono::steady_clock::now() + cap;
        for (;;)
        {
            done = s.cvArm.wait_until(lk, until, [&]
            {
                return s.reqAck.load(std::memory_order_acquire) == id || s.stop.load(std::memory_order_relaxed) ||
                       s.ctrlRead.load(std::memory_order_acquire);
            });
            if (!s.ctrlRead.exchange(false, std::memory_order_acq_rel)) break;
            lk.unlock();                                    // Option C43
            if (s.ctrlFn) s.ctrlFn(s.ctrlCtx);
            lk.lock();
        }
        done = done && s.reqAck.load(std::memory_order_acquire) == id;
    }
    const double waited = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - w0).count();
    rtRendezvousWaitUs += static_cast<uint64_t>(waited * 1e6);
    rtRequestWall += waited;
    if (!done)
    {
        if (kind == kRtHreq)
        {
            ++rtHreqStarved;
            /*	Option C18 diagnostic: a starved HREQ poll, with what the DSP had reached. A 5 ms
                wait that reports no ack means the request was not performed at all (not that the
                answer was "not ready"). Capped, temporary.
            */
            if (rtHreqStarved < 40)
                std::fprintf(stderr, "[hreqstarve] waited %.1f us: id %u, ack now %u, reqTime %llu, "
                                     "tDsp %llu, tArm %llu, kindPending %u\n",
                             waited * 1e6, id, s.reqAck.load(std::memory_order_acquire),
                             (unsigned long long)s.reqTime.load(std::memory_order_relaxed),
                             (unsigned long long)s.tDsp.load(std::memory_order_relaxed),
                             (unsigned long long)s.tArm.load(std::memory_order_relaxed),
                             s.reqKind.load(std::memory_order_relaxed));
            return 0;       // "not ready": no word in flight, the firmware retries
        }
        ++rtRendezvousTimeouts;
    }
    return s.reqResult.load(std::memory_order_relaxed);
}

// Publish T_arm: the DSP thread reads it as its run limit (R1) and as the time at which
// an ARM operation belongs (step 2).
void ArmMachine::rtPublishClock()
{
    const auto w0 = std::chrono::steady_clock::now();
    const uint64_t t = armClockCycles(armCycles);
    rt->tArm.store(t, std::memory_order_release);
    if (rt->dspIdleClock.load(std::memory_order_relaxed))
    {
        /*	The DSP is in its boot ROM: it has no program whose progress a clock could
            depend on, so its clock IS the ARM's (in --cosim the ARM is the only clock in
            that phase, and g_dspIdleCycles keeps the two equal there). The ARM publishes
            that clock, and no wakeup is needed for it.
        */
        rt->tDsp.store(t, std::memory_order_release);
    }
    else
    {
        // wake the DSP when it has room to run: one wakeup per rtWakeCycles() of lead
        const uint64_t tDsp = rt->tDsp.load(std::memory_order_acquire);
        if (t > tDsp && t - tDsp >= rtWakeCycles()) rtNotify(rt->mtx, rt->cvDsp);
    }
    rtPublishWall += std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
}

// R2: the ARM may lead the DSP by at most L. Wait before the slice that would take the
// ARM clock past T_dsp + L; the DSP wakes us when it has caught up. The budget is in CCLK
// cycles (one instruction is one cycle in --arm-mips mode, the model's estimate otherwise).
void ArmMachine::rtPaceWait(uint64_t sliceCycles, uint64_t aheadCycles)
{
    const auto w0 = std::chrono::steady_clock::now();
    const bool master = rt->dspMaster.load(std::memory_order_relaxed);
    bool waited = false;
    while (!rt->stop.load(std::memory_order_relaxed))
    {
        const uint64_t next = armClockCycles(armCycles + sliceCycles);
        const uint64_t tDsp = rt->tDsp.load(std::memory_order_acquire);
        if (master)
        {
            /*	Option C12: the ARM follows BEHIND the DSP: it may not run past T_dsp - O.
                That is what guarantees that an operation published later has at least O DSP
                cycles of room, i.e. that t_op = T_arm + O is really behind the DSP. In the
                boot ROM the DSP's clock IS the ARM's (dspIdleClock), so there is no lead to
                keep and the ARM must not wait for itself.
            */
            if (rt->armEscape.load(std::memory_order_relaxed)) break;
            if (rt->dspIdleClock.load(std::memory_order_relaxed)) break;
            const uint64_t o = rt->armOffset.load(std::memory_order_relaxed);
            const uint64_t limit = tDsp > o ? tDsp - o : 0;
            if (next <= limit) break;
        }
        else if (next <= tDsp + aheadCycles) break;
        std::unique_lock<std::mutex> lk(rt->mtx);
        rt->cvArm.wait_for(lk, std::chrono::milliseconds(2));   // the DSP notifies when it stops
        waited = true;
    }
    if (waited)
    {
        ++rtArmWaits;
        rtArmWaitUs += static_cast<uint64_t>(1000000 * std::chrono::duration<double>(
            std::chrono::steady_clock::now() - w0).count());
    }
}

void ArmMachine::spiByte(uint8_t b)
{
    dspLastActivity = armCycles;
    // One DSP word = 3 SPI bytes, MSB first.  The reply word is latched into
    // spiRespWord when the transfer starts and shifted out one byte per transfer
    // byte (the framing of round_b2/armemu2.py's DspLink and of the SHI: the
    // answer to a read command arrives in the 4th transfer).
    if (spiByteIdx == 0)
    {
        spiWord = b;
        /*	Option C14: this is the framing a real SPI slave has. The slave loads its shift
            register when the transfer starts, so the word transfer k returns is HTX as it
            stands at the emulated time of k's first byte. It is NOT what exchange() returned
            for the previous word: exchange() runs at the END of a transfer, i.e. before the
            DSP's handler has answered the word it just delivered, and handing that value to
            the next transfer is the off-by-one in time that made every read answer 0.
            No lock is needed here: nothing executes on the DSP between the ARM's transfers,
            and the value cannot change before the next word arrives (the handler's next write
            to HTX waits for it).
        */
        if (rt)
        {
            /*	Option C20: during the boot ROM phase the transfer's answer is not defined - the
                ROM's loader has no read command and HTX is 0 - so the ARM answers 0 itself instead
                of paying a rendezvous per word.
            */
            if (bootBatchFsm && !bootBatchLegacy)
                spiRespWord = 0;
            else
                spiRespWord = rtRequest(kRtSpiPeek, 0) & 0xFFFFFF;   // sampled on the DSP thread
        }
        else if (realDsp && dsp->runningFromProgRam())
            spiRespWord = dsp->periph.getSHI().peekTx() & 0xFFFFFF;
        else
            // The bootstrap phase has no defined answer: the ROM's loader takes count/start/
            // words and has no read command, the SHI is not even driven there (the FSM is),
            // and its HTX is 0 from reset. Keep the pending value, which is 0 - the framing
            // the experiment used and the one the firmware's blob loader ignores.
            // The same branch serves --pass1, whose model fills spiPendingResp itself.
            spiRespWord = spiPendingResp;
        spiPendingResp = 0;
        spiRxByte = (spiRespWord >> 16) & 0xFF;
        spiByteIdx = 1;
        return;
    }
    if (spiByteIdx == 1)
    {
        spiWord = (spiWord << 8) | b;
        spiRxByte = (spiRespWord >> 8) & 0xFF;
        spiByteIdx = 2;
        return;
    }
    spiWord = (spiWord << 8) | b;
    spiRxByte = spiRespWord & 0xFF;
    spiByteIdx = 0;
    ++totalWords;
    // Option C22 Step 1: the drive hook rewrites only the data word addressed to X:18, and only
    // once the engine program is loaded (during the boot the stream is blob payload).
    const bool hooked = rt ? rt->programLoaded.load(std::memory_order_acquire)
                           : (realDsp && dsp && dsp->runningFromProgRam());
    if (hooked) spiWord = driveHookWord(spiWord);
    if (rt)
    {
        /*	--rt: the exchange of this word is an operation that observes and changes the DSP,
            so it happens at a defined emulated time (C6 step 2): publish the word with
            T_arm and wait until the DSP thread has reached it. The exchange itself runs on
            the DSP thread (the SHI is not thread safe). Its TX word is the answer to this
            word - the same value the lockstep path's feedWord() gets from shi.exchange().
            Option C20: during the boot ROM phase the word is batched instead - the loader
            consumes it unconditionally and has no answer, so it goes into the boot queue and
            the DSP thread applies it (only a blob's last word keeps the rendezvous).
        */
        if (bootBatchWord(spiWord))
        {
            ++hreqWords;
            hreqPollsSum += hreqPollsThisWord;
            if (hreqPollsThisWord > hreqPollsMax) hreqPollsMax = hreqPollsThisWord;
            if (hreqPollsThisWord > 2000) ++hreqTimeouts;
            hreqPollsThisWord = 0;
            return;
        }
        const uint32_t tx = rtRequest(kRtSpiWord, spiWord);
        rtReplyWord = tx & 0xFFFFFF;
        lastExchangeTx = tx & 0xFFFFFF;
        ++hreqWords;
        hreqPollsSum += hreqPollsThisWord;
        if (hreqPollsThisWord > hreqPollsMax) hreqPollsMax = hreqPollsThisWord;
        if (hreqPollsThisWord > 2000) ++hreqTimeouts;
        hreqPollsThisWord = 0;
        // only the protocol words are parsed for the transcript; the bootstrap blob
        // words are payload, exactly as in the lockstep path (feedWord routes them to the
        // FSM before shadowWord sees them)
        if (rt->programLoaded.load(std::memory_order_acquire))
            shadowWord(spiWord);
        if (pendingEvent >= 0)
        {
            events[pendingEvent].firstWriteFrame = static_cast<int64_t>(audioFrames);
            pendingEvent = -1;
        }
        return;
    }
    if ((totalWords % 500) == 0)
        std::fprintf(stderr, "[spi] words=%llu instr=%llu audio_frames=%llu arm_pc=0x%08X steps=%llu "
                             "iter=%llu hoststeps=%llu dsp_instr=%llu inUc=%d inHost=%d\n",
                     (unsigned long long)totalWords, (unsigned long long)instr,
                     (unsigned long long)audioFrames, pcOf(), (unsigned long long)g_stepArmCalls,
                     (unsigned long long)g_loopIterations, (unsigned long long)g_hostSteps,
                     static_cast<unsigned long long>(dsp ? dsp->dsp.getInstructionCounter() : 0),
                     g_inUc ? 1 : 0, g_inHostService ? 1 : 0);
    feedWord(spiWord);
}

// ---------------------------------------------------------------------------
// execution
// ---------------------------------------------------------------------------
// Option C7: the CCLK cycles of the n instructions just executed. The block hook reported
// the code bytes per region (flash: 16-bit bus, RAM: 32-bit), so the fetch cost is the
// region mix of this step times the cost per byte; the data accesses add the measure of
// POD_ARM_DATA_TRACE. If the hook did not fire at all (it is only installed in
// --arm-clock mode) the instruction count times the flash rate is the fallback.
uint64_t ArmMachine::modelCycles(uint64_t n)
{
    const uint64_t bytes = blkFlash + blkRam + blkOther;
    const double dataCycles = static_cast<double>(n) * g_dataCyclesPerInstr;
    double fetch;
    if (!bytes)
        fetch = static_cast<double>(n) * (armThumb ? 2.0 : 4.0) * g_flashCyclesPerByte;
    else
    {
        const double bytesPerInstr = armThumb ? 2.0 : 4.0;
        const double fFlash = double(blkFlash) / double(bytes);
        const double fRam = double(blkRam) / double(bytes);
        const double fOther = double(blkOther) / double(bytes);
        fetch = static_cast<double>(n) * bytesPerInstr *
                (fFlash * g_flashCyclesPerByte + fRam * g_ramCyclesPerByte + fOther * g_flashCyclesPerByte);
    }
    const uint64_t total = static_cast<uint64_t>(std::llround(fetch + dataCycles));
    return total ? total : n;
}

void ArmMachine::onBlock(uint32_t addr, uint32_t size)
{
    if (inRange(addr, FLASH_BASE, FLASH_SIZE)) blkFlash += size;
    else if (inRange(addr, RAM_BASE, RAM_SIZE)) blkRam += size;
    else blkOther += size;              // the vector page mirrors flash
}

// Calibration only (POD_ARM_DATA_TRACE=1): count the data accesses whose cost the model
// averages. Flash reads are one 7 CCLK read per 2 bytes, RAM one 1 CCLK access per 4 bytes.
void ArmMachine::onDataAccess(uint64_t addr, uint32_t size, bool write)
{
    char key[32];
    std::snprintf(key, sizeof(key), "%s%u", write ? "w" : "r", size);
    ++dataSizes[std::string(inRange(addr, FLASH_BASE, FLASH_SIZE) ? "flash " : "ram ") + key];
    if (inRange(addr, FLASH_BASE, FLASH_SIZE)) dataFlashReads += (size + 1) / 2;
    else dataRam += 1;
    ++dataIo;
}

bool ArmMachine::stepArm(uint64_t n)
{
    uint32_t cpsr = 0, pc = 0;
    uc_reg_read(uc, UC_ARM_REG_CPSR, &cpsr);
    if ((cpsr & 0x1F) != 0x12 && !(cpsr & 0x80) && vicStatus() != 0) deliverIrq();
    uc_reg_read(uc, UC_ARM_REG_PC, &pc);
    uc_reg_read(uc, UC_ARM_REG_CPSR, &cpsr);
    uint64_t begin = pc | ((cpsr & 0x20) ? 1u : 0u);
    armThumb = (cpsr & 0x20) != 0;
    // No DSP execution happens anywhere below this call: the MMIO/SPI/flash
    // callbacks only touch the SHI registers (see feedWord).  g_inUc marks the
    // callback context so a violation is visible instead of a deadlock.
    const auto t0 = std::chrono::steady_clock::now();
    blkFlash = blkRam = blkOther = 0;
    if (g_pcLogFile)
    {
        const uint64_t b = instr >> 20;
        if (b != g_pcBucket)
        {
            // close the previous bucket and read the mode flags for this one
            pcLogFlush();
            g_pcBucket = b;
            uc_mem_read(uc, 0x400023CA, &g_pcProbe[0], 1);
            uc_mem_read(uc, 0x4000240F, &g_pcProbe[1], 1);
            uc_mem_read(uc, 0x40002210, &g_pcProbe[2], 4);
            uc_mem_read(uc, 0x40002214, &g_pcProbe[3], 4);
            uc_mem_read(uc, 0x400005C4, &g_pcProbe[4], 4);
            uc_mem_read(uc, 0x400005C8, &g_pcProbe[5], 4);
            g_pcProbe[0] &= 0xFFu;
            g_pcProbe[1] &= 0xFFu;
        }
        ++g_pcHist[pc];
    }
    g_inUc = true;
    uc_err e = uc_emu_start(uc, begin, 0, 0, static_cast<uint32_t>(n));
    g_inUc = false;
    armSeconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (e != UC_ERR_OK)
    {
        uint32_t bad = 0;
        uc_reg_read(uc, UC_ARM_REG_PC, &bad);
        char buf[160];
        std::snprintf(buf, sizeof(buf), "UC error %d at PC=0x%08X instr=%llu",
                      static_cast<int>(e), bad, (unsigned long long)instr);
        fatal = true;
        fatalMsg = buf;
        return false;
    }
    ++g_stepArmCalls;
    stepCycles = armClockMode ? modelCycles(n) : n;
    armCycles += stepCycles;
    if (armClockMode) g_armCyclesPerInstr = static_cast<double>(armCycles) / static_cast<double>(instr + n);
    instr += n;
    dataInstr += n;                     // (calibration denominator)
    tickTimers(stepCycles);
    return true;
}

bool ArmMachine::settledNow()
{
    if (!dsp || !dsp->programLoaded) return false;
    if (dspLastChange == 0) return false;                 // at least one DSP write first
    // the dwell is 1/3 s of emulated time, so the settle point does not move when
    // --arm-mips changes the instruction rate (20 M instructions = 1/3 s at 60 MIPS)
    if (armSecondsOf(armCycles - dspLastChange) < (1.0 / 3.0)) return false;
    uint8_t mode = 0;
    uc_mem_read(uc, 0x400023CA, &mode, 1);
    return mode == 4;
}

// The ESAI interfaces are installed before the DSP runs at all: the variant
// starts the ESAI clock itself (bset M_RE0 / M_TE0 at PC=$4B9/$4BA during its
// init, long before the ARM has finished), so the capture must be in place from
// frame 0 (brief C2, item 7: "record the output from the start").
void ArmMachine::installAudio()
{
    // Option C13: the capture vectors and the frame log are preallocated once, before any
    // audio is produced, and only when the caller wants them (the engine wants neither: an
    // audio thread that grows a vector past its reserve reallocates, and C12 measured what a
    // 16 MB reallocation in the audio path costs).
    if (g_captureAudio)
    {
        audioIn.reserve(1 << 19);
        audioOut.reserve(1 << 19);
        audioOutR.reserve(1 << 19);
    }
    if (g_frameLogOn) frameLog.reserve(400000);
    // Option C14 Step 1 (d): the answer check records are written on the audio thread, so the
    // store is sized once, before any audio exists (a growth here would be an allocation in
    // the middle of the firmware's I/O path, which C13 removed).
    if (!g_answerCheckPath.empty()) answers.reserve(1 << 16);
    // Option C15 Step 1.3: the full DSP state dump, same place and for the same reason
    if (const char* v = std::getenv("POD_DUMP_DSP"))
    {
        const char* c = std::strchr(v, ':');
        if (c) { g_dumpDspFrame = std::strtoull(v, nullptr, 0); g_dumpDspPath = c + 1; }
    }
    if (const char* v = std::getenv("POD_POKE_X"))
    {
        unsigned long fr = 0, ad = 0, va = 0;
        if (std::sscanf(v, "%lu:%lx:%lx", &fr, &ad, &va) == 3)
        {
            g_pokeFrame = fr; g_pokeAddr = ad; g_pokeValue = va;
            std::fprintf(stderr, "[poke] armed: X:%03lX = %06lX at settle + %lu frames\n", ad, va, fr);
        }
    }
    // Option C15: the repeating X dump, "frames:path[:fromFrame]"
    if (const char* v = std::getenv("POD_INTERP_FROM"))
    {
        g_interpFrom = std::strtoull(v, nullptr, 0);
        g_keepInterp = g_interpFrom != 0;
    }
    if (const char* v = std::getenv("POD_DUMP_X_EVERY"))
    {
        const char* c = std::strchr(v, ':');
        if (c)
        {
            g_dumpEveryFrames = std::strtoull(v, nullptr, 0);
            const char* c2 = std::strchr(c + 1, ':');
            g_dumpEveryPath = c2 ? std::string(c + 1, c2) : std::string(c + 1);
            if (c2) g_dumpEveryFrom = std::strtoull(c2 + 1, nullptr, 0);
        }
    }
    // Option C17 Step 1: POD_PC_LOG=<path> - the ARM's loop addresses per 2^20 instructions
    if (const char* v = std::getenv("POD_PC_LOG"))
    {
        g_pcLogPath = v;
        g_pcLogFile = std::fopen(g_pcLogPath.c_str(), "wb");
        g_pcBucket = ~0ull;
    }
    // Option C14: the second X dump, read here because every mode calls installAudio() before
    // any audio exists (the engine has no main(), so the CLI parse cannot do it)
    if (const char* v = std::getenv("POD_DUMP_X2"))
    {
        const char* c = std::strchr(v, ':');
        if (c) { g_dumpX2Frame = std::strtoull(v, nullptr, 0); g_dumpX2Path = c + 1; }
    }
    // Option C17 Step 1: the firmware's RAM at one audio frame
    if (const char* v = std::getenv("POD_DUMP_ARM"))
    {
        const char* c = std::strchr(v, ':');
        if (c) { g_dumpArmFrame = std::strtoull(v, nullptr, 0); g_dumpArmPath = c + 1; }
    }
    // Option C13: everything else the ARM thread appends to, preallocated once (the firmware's
    // I/O path built a string per DSP primitive and grew bytes vectors on the audio thread).
    stack.reserve(24);
    blobLog.reserve(8);
    bootLog.reserve(16);
    if (uartTxLog.capacity() < g_uartLogCap) uartTxLog.reserve(g_uartLogCap);
    auto& esai = dsp->periph.getEsai();
    esai.setReadRxCallback([this](uint64_t& idx, Audio::RxFrame& f)
    {
        // Option C11: the guitar jack's two ranges. Slot 0 (LIN+, X:0) = clean, slot 1
        // (RIN+, X:1) = the hot channel (x16, clipped). The DSP crossfades between them
        // (engine/podanalog.h, FINDINGS_ANALOG_IO.md section 1). The clean value is kept for
        // the in.wav capture: the input model is stateful, so it must run once per frame.
        const pod::CodecIn ci = codecInput(toneSample(idx));
        codecInNow = ci.clean;
        // Option C25: the input lift 1/L on both slots, then the codec's full-scale limit
        float clean = ci.clean, hot = ci.hot;
        g_split.filterSlots(clean, hot);
        const TWord d0 = sample2dsp<float>(clean);
        const TWord d1 = sample2dsp<float>(hot);
        f.resize(2);
        f[0] = Audio::RxSlot{d0, 0, 0, 0};
        f[1] = Audio::RxSlot{d1, 0, 0, 0};
        ++idx;
    });
    esai.setWriteTxCallback([this](uint64_t& idx, const Audio::TxFrame& f)
    {
        const float l = f.size() > 0 ? dsp2sample<float>(f[0][0]) : 0.f;
        const float r = f.size() > 1 ? dsp2sample<float>(f[1][0]) : l;
        float outL = l, outR = r;
        // Option C25: the 7.5 kHz low-pass L on the DSP's output word, at 31.25 kHz and before
        // the output stage (engine/podanalog.h)
        g_split.filterOut(outL, outR);
        codecOutput(outL, outR, outL, outR);  // U19 x4.43 and the MASTER VOLUME pot
        ++idx;
        reloadOutputCheck(outL, outR);      // Option C20: closes a reload window
        if (g_captureAudio)
        {
            audioOut.push_back(outL);
            audioOutR.push_back(outR);
            audioIn.push_back(codecInNow);
        }
        recordFrame();
        // Option C8 step 3: the DSP X parameter area at settle + 1.0 s (dumped from the
        // frame callback, i.e. from the thread that owns the DSP state)
        if (g_pokeFrame && !g_pokeDone && settled && audioFrames >= settleFrame + g_pokeFrame)
        {
            g_pokeDone = true;
            dsp->mem.set(MemArea_X, static_cast<TWord>(g_pokeAddr), static_cast<TWord>(g_pokeValue));
            std::fprintf(stderr, "[poke] X:%03X = %06X at engine frame %llu\n",
                         static_cast<unsigned>(g_pokeAddr), static_cast<unsigned>(g_pokeValue),
                         (unsigned long long)audioFrames);
        }
        if (!g_dumpXPath.empty() && settled && !dumpedX && dumpFrame && audioFrames >= dumpFrame)
            dumpX(g_dumpXPath);
        if (!g_dumpX2Path.empty() && settled && !dumpedX2 && g_dumpX2Frame && audioFrames >= g_dumpX2Frame)
            dumpX(g_dumpX2Path, false);
        if (!g_dumpArmPath.empty() && settled && !dumpedArm && g_dumpArmFrame && audioFrames >= g_dumpArmFrame)
            dumpArm(g_dumpArmPath);
        if (!g_dumpDspPath.empty() && settled && !dspDumped &&
            audioFrames >= settleFrame + g_dumpDspFrame)
            dumpDspState(g_dumpDspPath);
        if (!g_dumpEveryPath.empty() && settled && g_dumpEveryFrames &&
            audioFrames >= settleFrame + g_dumpEveryFrom &&
            ((audioFrames - settleFrame - g_dumpEveryFrom) % g_dumpEveryFrames) == 0 &&
            audioFrames >= settleFrame + g_dumpEveryFrom)
            dumpXEvery(g_dumpEveryPath, settleFrame + g_dumpEveryFrom);
    });
    if (g_diagPacing)
    {
        // Count peripheral-servicing calls (Peripherals56362::exec). Returning UINT32_MAX
        // leaves the min() inside Peripherals56362::exec() unchanged: this only counts.
        dsp->periph.setExecCallback([this]() -> uint32_t
        {
            ++periphExecCalls;
            return 0xFFFFFFFFu;
        });
    }
}

// One transmitted audio frame: the frame-period statistics of the settled window (C4
// step 3, whose numbers the C6 criteria ask for in --rt as well). The capture of the
// samples is done by the caller, because in --rt the DSP thread captures and the ARM
// thread plays (see ArmMachine::audioHandover).
void ArmMachine::recordFrame()
{
    const uint64_t cyc = dsp->dsp.getCycles();
    const uint64_t ins = dsp->dsp.getInstructionCounter();
    // Option C13 Step 1: the per-frame statistics are the co-simulator's report material
    // (frame period histogram, the settled window). The engine does not read them and turns
    // them off: they were std::map inserts and a growing vector per produced frame, on the
    // audio thread (REVIEW_OPTION_C12's frame-2^18 stall).
    if (audioFrames && g_frameStats)
    {
        const uint64_t d = cyc - frameCycleLast;
        const uint64_t di = ins - frameInstrLast;
        frameCycleSum += d;
        frameInstrSum += di;
        if (d > frameCycleMax) frameCycleMax = d;
        ++frameDeltaHist[d];
        if (g_frameLogOn && frameLog.size() < 400000)
            frameLog.push_back({audioFrames, d, di, dsp->dsp.getPC().toWord()});
        // the settled window of step 3 (the first delta after settling spans the
        // settle instant and is dropped)
        if (settled)
        {
            if (winSkipOne) winSkipOne = false;
            else
            {
                ++winFrames;
                winCycleSum += d;
                if (d > winCycleMax) winCycleMax = d;
                if (d < winCycleMin) winCycleMin = d;
                ++winDeltaHist[d];
            }
        }
    }
    frameCycleLast = cyc;
    frameInstrLast = ins;
    ++audioFrames;
}

// Option C4 step 3: start the settled window. The frame-period statistics and the ISR
// counters are measured from here on, not from power-on, so the boot transient (the
// engine's first frames, the preset load) is not in the pass criteria.
void ArmMachine::startWindow()
{
    winFrames = 0;
    winCycleSum = 0;
    winCycleMax = 0;
    winCycleMin = ~0ull;
    winSkipOne = true;
    winDeltaHist.clear();
    isrEvenAtSettle = g_isrEven;
    isrOddAtSettle = g_isrOdd;
    isrExcAtSettle = g_isrExc;
    for (int i = 0; i < 256; ++i) isrVecAtSettle[i] = g_interruptEntryCount[i];
    stallAtSettle = g_esaiStallEvents;
    stallCyclesAtSettle = g_esaiStallCycles;
    servedLateAtSettle = g_esaiServedLateEvents;
    servedAtSettle = g_esaiServeCount;
}

// Step 3's fixed control schedule, relative to the moment the firmware settled
// (the co-simulation's "audio has started" point).
void ArmMachine::scheduleEvents(uint64_t baseFrame)
{
    events.clear();
    auto add = [&](double sec, const std::string& what) {
        AudioEvent e;
        e.frame = baseFrame + static_cast<uint64_t>(sec * kSampleRate);
        e.what = what;
        events.push_back(e);
    };
    if (!stress)
    {
        if (!g_noDefaultSchedule)
        {
            add(0.50, "pot ch0 Drive 0x200 -> 0x000");
            add(1.50, "pot ch0 Drive 0x000 -> 0x3FF");
            add(2.50, "pot ch4 ChanVol 0x200 -> 0x080");
            add(3.50, "MIDI C0 05 on UART0");
        }
        // Option C8: the timed panel actions (--press NAME@T, --release NAME@T,
        // --turn KNOB@T=POS), same time base as the schedule above
        for (const auto& a : g_panelActions)
        {
            AudioEvent e;
            e.frame = baseFrame + static_cast<uint64_t>(a.sec * kSampleRate);
            e.kind = (a.kind == PanelAction::kKnob) ? 5 : (a.kind == PanelAction::kPress ? 3 : 4);
            e.channel = (e.kind == 5) ? a.knob : a.scan;
            e.value = a.value;
            char buf[80];
            if (e.kind == 5)
            {
                std::snprintf(buf, sizeof(buf), "knob %s -> %u", a.knob == 0 ? "amp" : "fx", a.value);
            }
            else
            {
                const char* nm = "?";
                for (const auto& s : kPanelSwitches)
                    if (s.scan == a.scan) nm = s.name;
                std::snprintf(buf, sizeof(buf), "panel %s %s", e.kind == 3 ? "press" : "release", nm);
            }
            e.what = buf;
            events.push_back(e);
        }
        // Option C8: --midi raw bytes (MIDI-in experiments, e.g. the program-change range)
        for (const auto& ma : g_midiActions)
        {
            AudioEvent e;
            e.frame = baseFrame + static_cast<uint64_t>(ma.sec * kSampleRate);
            e.kind = 6;
            e.bytes = ma.bytes;
            char buf[96];
            std::snprintf(buf, sizeof(buf), "MIDI raw");
            e.what = buf;
            events.push_back(e);
        }
        std::sort(events.begin(), events.end(),
                  [](const AudioEvent& a, const AudioEvent& b) { return a.frame < b.frame; });
        return;
    }

    /*	BRIEF_OPTION_C5 step 3: a MIDI program change every 0.5 s cycling through the POD's
		channel range (ASSUMPTION: 36 programs, C0 00..C0 35, the POD 2.0's channel range; the
		firmware's UART0 handler was not disassembled to prove the accepted range), plus a pot
		sweep every 5 s: Drive first, then Treble, each sweeping 0x200 -> 0x000 -> 0x3FF. */
    const double total = double(stressSeconds);
    int prog = 0;
    for (double t = 0.5; t < total; t += 0.5)
    {
        AudioEvent e;
        e.frame = baseFrame + static_cast<uint64_t>(t * kSampleRate);
        e.kind = 2;
        e.value = static_cast<uint32_t>(prog);
        char buf[64];
        std::snprintf(buf, sizeof(buf), "MIDI C0 %02d", prog);
        e.what = buf;
        events.push_back(e);
        prog = (prog + 1) % 36;
    }
    int sweep = 0;
    for (double t = 5.0; t < total; t += 5.0, ++sweep)
    {
        const int ch = (sweep & 1) ? 3 : 0;                       // Drive (ch0), Treble (ch3)
        static const uint32_t vals[3] = { 0x000, 0x3FF, 0x200 };  // back to centre every third
        AudioEvent e;
        e.frame = baseFrame + static_cast<uint64_t>(t * kSampleRate);
        e.kind = 1;
        e.channel = ch;
        e.value = vals[sweep % 3];
        char buf[64];
        std::snprintf(buf, sizeof(buf), "pot ch%d %s -> 0x%03X", ch,
                      ch == 0 ? "Drive" : "Treble", e.value);
        e.what = buf;
        events.push_back(e);
    }
    std::sort(events.begin(), events.end(),
              [](const AudioEvent& a, const AudioEvent& b) { return a.frame < b.frame; });
}

void ArmMachine::applyEvent(size_t i)
{
    AudioEvent& e = events[i];
    e.done = true;
    pendingEvent = static_cast<int>(i);
    if (e.kind == 1)
    {
        adcVal[e.channel] = e.value;
        return;
    }
    if (e.kind == 2)
    {
        const uint8_t b[2] = { 0xC0, static_cast<uint8_t>(e.value & 0x7F) };
        uartRxPush(0, b, 2);
        return;
    }
    if (e.kind == 3)                    // Option C8: a panel switch pressed
    {
        panelPressed |= 1u << static_cast<uint32_t>(e.channel);
        return;
    }
    if (e.kind == 4)                    // a panel switch released
    {
        panelPressed &= ~(1u << static_cast<uint32_t>(e.channel));
        return;
    }
    if (e.kind == 5)                    // a knob turned to a new position
    {
        panelKnob[e.channel & 1] = e.value & 15u;
        return;
    }
    if (e.kind == 6)                    // Option C8: raw MIDI bytes on UART0
    {
        if (!e.bytes.empty()) uartRxPush(0, e.bytes.data(), e.bytes.size());
        return;
    }
    if (e.what.find("Drive 0x200") != std::string::npos) adcVal[0] = 0x000;
    else if (e.what.find("Drive 0x000") != std::string::npos) adcVal[0] = 0x3FF;
    else if (e.what.find("ChanVol") != std::string::npos) adcVal[4] = 0x080;
    else if (e.what.find("MIDI") != std::string::npos)
    {
        const uint8_t b[2] = { 0xC0, 0x05 };
        uartRxPush(0, b, 2);
    }
}

// ---------------------------------------------------------------------------
// outputs
// ---------------------------------------------------------------------------
void ArmMachine::writeTranscript(const std::string& path)
{
    std::ofstream f(path);
    f << "# POD 2.0 v2.54 ARM->DSP transcript (Option C, C++ co-simulator)\n";
    f << "# ARM instructions: " << instr << " ; IRQs: " << irqDelivered << "\n";
    for (auto& b : blobLog) f << "# " << b << "\n";
    f << "# total words " << totalWords << " ; transactions " << txns.size();
    if (txnsDropped) f << " (bounded: " << txnsDropped << " further transactions not recorded)";
    f << "\n";
    f << "# columns: seq instr origin caller_lr op addr [len] data... [->answer]\n";
    for (auto& t : txns)
    {
        char buf[64];
        f << t.seq << " " << t.instr << " " << t.origin << " ";
        std::snprintf(buf, sizeof(buf), "0x%08X", t.caller);
        f << buf << " " << std::hex << t.op << " " << t.addr << std::dec;
        if (t.op == 4) f << " " << std::hex << t.nData << std::dec;
        for (uint32_t i = 0; i < t.nData; ++i)
        {
            std::snprintf(buf, sizeof(buf), " %06X", t.data[i]);
            f << buf;
        }
        if (t.op == 8)
        {
            std::snprintf(buf, sizeof(buf), " ->%06X", static_cast<unsigned>(t.answer));
            f << buf;
        }
        f << "\n";
    }
}

void ArmMachine::writeWav(const std::string& path, const std::vector<float>& s)
{
    std::ofstream f(path, std::ios::binary);
    const uint32_t rate = static_cast<uint32_t>(kSampleRate + 0.5);
    const uint32_t dataBytes = static_cast<uint32_t>(s.size() * 2);
    auto u32 = [&](uint32_t v) { f.write(reinterpret_cast<const char*>(&v), 4); };
    auto u16 = [&](uint16_t v) { f.write(reinterpret_cast<const char*>(&v), 2); };
    f.write("RIFF", 4); u32(36 + dataBytes); f.write("WAVE", 4);
    f.write("fmt ", 4); u32(16); u16(1); u16(1); u32(rate); u32(rate * 2); u16(2); u16(16);
    f.write("data", 4); u32(dataBytes);
    for (float v : s)
    {
        double x = std::max(-1.0, std::min(1.0, static_cast<double>(v)));
        int16_t q = static_cast<int16_t>(x * 32767.0);
        f.write(reinterpret_cast<const char*>(&q), 2);
    }
}

void ArmMachine::writeWavStereo(const std::string& path, const std::vector<float>& l,
                                const std::vector<float>& r)
{
    std::ofstream f(path, std::ios::binary);
    const uint32_t rate = static_cast<uint32_t>(kSampleRate + 0.5);
    const size_t n = std::min(l.size(), r.size());
    const uint32_t dataBytes = static_cast<uint32_t>(n * 4);
    auto u32 = [&](uint32_t v) { f.write(reinterpret_cast<const char*>(&v), 4); };
    auto u16 = [&](uint16_t v) { f.write(reinterpret_cast<const char*>(&v), 2); };
    f.write("RIFF", 4); u32(36 + dataBytes); f.write("WAVE", 4);
    f.write("fmt ", 4); u32(16); u16(1); u16(2); u32(rate); u32(rate * 4); u16(4); u16(16);
    f.write("data", 4); u32(dataBytes);
    auto q = [](float v) {
        const double x = std::max(-1.0, std::min(1.0, static_cast<double>(v)));
        return static_cast<int16_t>(x * 32767.0);
    };
    for (size_t i = 0; i < n; ++i)
    {
        const int16_t a = q(l[i]), b = q(r[i]);
        f.write(reinterpret_cast<const char*>(&a), 2);
        f.write(reinterpret_cast<const char*>(&b), 2);
    }
}

void ArmMachine::writeCsv(const std::string& path)
{
    std::ofstream f(path);
    const size_t n = std::min(audioIn.size(), audioOut.size());
    if (g_analogLegacy)
    {
        f << "in,out\n";
        for (size_t i = 0; i < n; ++i)
        {
            // two rows per frame (L, R) like the Python harness, so round3/fft.py
            // can be reused unchanged ([0::2] = one sample per frame)
            for (int ch = 0; ch < 2; ++ch)
                f << audioIn[i] << "," << audioOut[i] << "\n";
        }
        return;
    }
    // Option C11: the right channel is a third column (the format's first two columns are
    // unchanged, so cosim/fft_check.py still reads in/out).
    f << "in,out,out_r\n";
    for (size_t i = 0; i < n; ++i)
        for (int ch = 0; ch < 2; ++ch)
            f << audioIn[i] << "," << audioOut[i] << "," << audioOutR[i] << "\n";
}

// simple 100 ms window analysis: rms + DFT magnitude at 1 k / 3 k / 5 kHz
static void windowStats(const std::vector<float>& s, size_t from, size_t to,
                        double& rms, double& h1, double& h3, double& h5)
{
    const size_t n = to > from ? to - from : 0;
    rms = h1 = h3 = h5 = 0;
    if (!n) return;
    double acc = 0;
    double re[3] = {0, 0, 0}, im[3] = {0, 0, 0};
    const double fs = kSampleRate;
    const double f[3] = {1000.0, 3000.0, 5000.0};
    for (size_t i = 0; i < n; ++i)
    {
        const double x = s[from + i] * (0.5 - 0.5 * std::cos(2.0 * M_PI * double(i) / double(n - 1 ? n - 1 : 1)));
        acc += s[from + i] * s[from + i];
        for (int k = 0; k < 3; ++k)
        {
            const double ph = 2.0 * M_PI * f[k] * double(i) / fs;
            re[k] += x * std::cos(ph);
            im[k] += x * std::sin(ph);
        }
    }
    rms = std::sqrt(acc / double(n));
    auto mag = [&](int k) { return std::sqrt(re[k] * re[k] + im[k] * im[k]) / (double(n) * 0.25); };
    h1 = mag(0); h3 = mag(1); h5 = mag(2);
}

static double db(double v) { return 20.0 * std::log10(v + 1e-12); }

void ArmMachine::writeSummary(const std::string& path, const std::string& tag,
                              double armSecs, double dspSecs, uint64_t dspInstr, uint64_t dspCycles)
{
    std::ofstream f(path);
    f << "== Option C2 co-simulation (" << tag << ") ==\n";
    f << "scheduler: DSP drives, ARM follows (dsp56k::g_hostService, 64-instruction batch)\n";
    f << "ARM instructions: " << instr << " in " << armSecs << " s -> "
      << (instr / (armSecs > 0 ? armSecs : 1)) << " instr/s\n";
    f << "DSP instructions: " << dspInstr << " in " << dspSecs << " s -> "
      << (dspInstr / (dspSecs > 0 ? dspSecs : 1)) << " instr/s\n";
    f << "DSP cycles: " << dspCycles << " (" << (dspCycles / 100000000.0) << " s at 100 MHz); "
      << "cycles per audio frame: " << (audioFrames ? double(dspCycles) / double(audioFrames) : 0.0)
      << " (expected " << kDspCyclesPerFrame << ")\n";
    f << "sample rate: " << kSampleRate << " Hz (" << kCyclesPerSlot
      << " DSP cycles per slot, 2 slots per frame); ESAI frame period on the DSP cycle counter: mean "
      << (audioFrames > 1 ? double(frameCycleSum) / double(audioFrames - 1) : 0.0)
      << ", max " << frameCycleMax << " cycles\n";
    f << "ESAI frame period in DSP instructions: mean "
      << (audioFrames > 1 ? double(frameInstrSum) / double(audioFrames - 1) : 0.0) << "\n";
    if (dsp)
    {
        const auto& clk = dsp->periph.getEsaiClock();
        const auto& esai = dsp->periph.getEsai();
        f << "ESAI clock: source="
          << (clk.getClockSource() == EsxiClock::ClockSource::Cycles ? "Cycles" : "Instructions")
          << " cyclesPerSample=" << clk.getCyclesPerSample()
          << " speedHz=" << clk.getSpeedInHz()
          << " ; slots per frame tx=" << (esai.getTxWordCount() + 1)
          << " rx=" << (esai.getRxWordCount() + 1) << "\n";
        f << "peripheral servicing calls: " << periphExecCalls
          << " (" << (audioFrames ? double(periphExecCalls) / double(audioFrames) : 0.0)
          << " per audio frame)\n";
    }
    {
        // the ten most frequent frame periods, to tell "always late" from "every n-th long"
        std::vector<std::pair<uint64_t, uint64_t>> h(frameDeltaHist.begin(), frameDeltaHist.end());
        std::sort(h.begin(), h.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
        f << "frame period histogram (top): ";
        for (size_t i = 0; i < h.size() && i < 10; ++i)
            f << h[i].first << "x" << h[i].second << " ";
        f << "(" << frameDeltaHist.size() << " distinct)\n";
    }
    {
        // ---- Option C4 step 3: the pass criteria, over the settled window only ----
        const uint64_t winEven = g_isrEven - isrEvenAtSettle;
        const uint64_t winOdd = g_isrOdd - isrOddAtSettle;
        const uint64_t winExc = g_isrExc - isrExcAtSettle;
        const double mean = winFrames ? double(winCycleSum) / double(winFrames) : 0.0;
        const double maxDev = mean > 0 ? 100.0 * std::fabs(double(winCycleMax) - double(kDspCyclesPerFrame)) / double(kDspCyclesPerFrame) : 0.0;
        const bool periodOk = winFrames > 0 && std::fabs(mean - double(kDspCyclesPerFrame)) <= 0.01 * double(kDspCyclesPerFrame)
                              && maxDev <= 1.0;
        // one engine ISR per frame, up to the capture boundary: an ISR whose frame's TX
        // callback falls after the end of the capture is counted, its frame is not
        /*	Option C6: with the DSP on the JIT the PC counters cannot see anything, so the same
            two criteria are evaluated on the core's vector dispatch counter. VBA is 0 in this
            engine (the handlers are the program's first words), so the effective addresses are
            the vector numbers: 0x30/0x32 are the ESAI receive slot vectors (one interrupt per
            frame each), 0x34 is receive-with-exception (a receive overrun) and 0x4A a SHI
            receive overrun.
        */
        const uint64_t winVecEngine = std::max(g_interruptEntryCount[0x30] - isrVecAtSettle[0x30],
                                               g_interruptEntryCount[0x32] - isrVecAtSettle[0x32]);
        const uint64_t winVecExc = (g_interruptEntryCount[0x34] - isrVecAtSettle[0x34]) +
                                   (g_interruptEntryCount[0x4A] - isrVecAtSettle[0x4A]);
        const bool isrOk = winFrames > 0 && ((winEven == winFrames || winEven == winFrames + 1) ||
                                             (winVecEngine == winFrames || winVecEngine == winFrames + 1));
        const bool noOverrun = winExc == 0 && winVecExc == 0;
        f << "\n# ---- Option C4 step 3: settled window (from the settle point, "
          << ((audioFrames - settleFrame) / kSampleRate) << " s) ----\n";
        f << "window frames: " << winFrames << " ; engine ISR entries ($9E): " << winEven
          << " (" << (winFrames ? double(winEven) / double(winFrames) : 0.0) << " per frame)"
          << " ; odd-slot ISR entries ($97): " << winOdd << "\n";
        f << "overrun exceptions (RX exception ISR $8E): " << winExc << "\n";
        f << "engine ISR entries per frame (core dispatch counter, vector 0x30/0x32): "
          << winVecEngine << " for " << winFrames << " frames ("
          << (winFrames ? double(winVecEngine) / double(winFrames) : 0.0)
          << ") ; receive/SHI overrun vectors 0x34+0x4A: " << winVecExc << "\n";
        // Option C6: the same two criteria from the core's per-vector dispatch counter, which
        // works in both engines (the PC counters above need the interpreter). VBA tells which
        // effective address each vector got.
        {
            uint64_t total = 0, busiest = 0, busiestVec = 0;
            for (int i = 0; i < 256; ++i)
            {
                const uint64_t d = g_interruptEntryCount[i] - isrVecAtSettle[i];
                if (!d) continue;
                total += d;
                if (d > busiest) { busiest = d; busiestVec = static_cast<uint64_t>(i); }
            }
            f << "ISR entries per vector (window, core dispatch counter, VBA=0x" << std::hex
              << dsp->dsp.regs().vba.toWord() << std::dec << "): ";
            for (int i = 0; i < 256; ++i)
            {
                const uint64_t d = g_interruptEntryCount[i] - isrVecAtSettle[i];
                if (d) f << "0x" << std::hex << i << std::dec << "=" << d << " ";
            }
            f << "\n  all vectors " << total << " entries for " << winFrames << " frames ; busiest 0x"
              << std::hex << busiestVec << std::dec << " with " << busiest << " = "              << (winFrames ? (double(busiest) / double(winFrames)) : 0.0) << " entries per frame\n";
        }
        f << "frame period: mean " << mean << " cycles, min " << (winFrames ? winCycleMin : 0)
          << ", max " << winCycleMax << ", max deviation from " << kDspCyclesPerFrame << " = "
          << maxDev << " %\n";
        {
            std::vector<std::pair<uint64_t, uint64_t>> h(winDeltaHist.begin(), winDeltaHist.end());
            std::sort(h.begin(), h.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
            f << "frame period histogram (window, top): ";
            for (size_t i = 0; i < h.size() && i < 10; ++i) f << h[i].first << "x" << h[i].second << " ";
            f << "(" << winDeltaHist.size() << " distinct)\n";
        }
        f << "STEP3 " << ((periodOk && isrOk && noOverrun) ? "PASS" : "FAIL")
          << " (criteria: period " << kDspCyclesPerFrame << " +-1% mean and max, one engine ISR per frame, 0 overrun)\n";
        // REVIEW_OPTION_C6 note 1: the frame-period rule for --rt on the JIT allows 3 %
        {
            const double maxDev3 = mean > 0 ? 100.0 * std::fabs(double(winCycleMax) - double(kDspCyclesPerFrame)) / double(kDspCyclesPerFrame) : 0.0;
            const bool ok3 = winFrames > 0 && std::fabs(mean - double(kDspCyclesPerFrame)) <= 0.001 * double(kDspCyclesPerFrame)
                             && maxDev3 <= 3.0;
            f << "STEP3+ (the rule of REVIEW_OPTION_C6 for --rt: mean exactly " << kDspCyclesPerFrame
              << ", max deviation <= 3 %): " << ((ok3 && isrOk && noOverrun) ? "PASS" : "FAIL")
              << " (max deviation " << maxDev3 << " %)\n";
        }
        // PODSCHEME diagnostic: where the clock's own corrections went. A slot whose request the
        // DSP did not take within a slot period waits for it (see EsxiClock::exec), which moves
        // that frame's serving instant - the source of any deviation that is not the mean.
        f << "stress statistics: worst SHI handler " << g_shiHandlerCyclesMax
          << " DSP cycles over " << g_shiHandlerCount << " SHI entries; max interrupt nesting depth "
          << g_interruptNestingMax << " long-interrupt frames\n";
        f << "ESAI clock corrections (window): slots served " << (g_esaiServeCount - servedAtSettle)
          << " ; stalls " << (g_esaiStallEvents - stallAtSettle) << " (waited "
          << (g_esaiStallCycles - stallCyclesAtSettle) << " cycles total, max "
          << g_esaiStallMaxCycles << ")"
          << " ; slots served a whole slot late " << (g_esaiServedLateEvents - servedLateAtSettle)
          << " (max " << g_esaiServedLateMaxCycles << " cycles)\n";
        f << "frame period: mean equals " << mean << " -> " << (winFrames ? double(mean) / double(kDspCyclesPerFrame) * 100.0 : 0.0)
          << " % of " << kDspCyclesPerFrame << " ; frames outside +-1 %: ";
        {
            uint64_t outside = 0;
            const double lo = 0.99 * double(kDspCyclesPerFrame), hi = 1.01 * double(kDspCyclesPerFrame);
            for (const auto& kv : winDeltaHist)
                if (double(kv.first) < lo || double(kv.first) > hi) outside += kv.second;
            f << outside << " of " << winFrames << " (" << (winFrames ? 100.0 * double(outside) / double(winFrames) : 0.0) << " %)\n";
        }
    }
    f << "ARM CCLK cycles per DSP cycle (DSP-driven phase only): "
      << (g_dspModeCycles ? double(g_dspModeArmInstr) / double(g_dspModeCycles) : 0.0)
      << " over " << g_dspModeArmInstr << " ARM cycles / " << g_dspModeCycles
      << " DSP cycles (target " << armCyclesPerDspCycle() << ")\n";
    if (g_armDataTrace)
    {
        const double flashCycles = double(dataFlashReads) * g_flashCyclesPerByte;
        const double ramCycles = double(dataRam);
        f << "data accesses (POD_ARM_DATA_TRACE): flash reads " << dataFlashReads << " ("
          << flashCycles << " CCLK), RAM accesses " << dataRam << " (" << ramCycles
          << " CCLK) over " << dataInstr << " instructions -> "
          << ((flashCycles + ramCycles) / double(dataInstr > 0 ? dataInstr : 1))
          << " data CCLK per instruction\n";
        for (const auto& kv : dataSizes) f << "  " << kv.first << ": " << kv.second << "\n";
    }
    if (!phases.empty())
    {
        f << "\n# effective ARM rate per phase\nphase,instr,emulated_s,mips,cclk_per_instr\n";
        if (pcWinInstr && pcWinCycles)
        {
            const double sec = armSecondsOf(pcWinCycles);
            f << "program change (first " << (kSampleRate / 10) << " frames after the first MIDI event),"
              << pcWinInstr << "," << sec << ","
              << (double(pcWinInstr) / (sec > 0 ? sec : 1) / 1e6) << ","
              << (double(pcWinCycles) / double(pcWinInstr)) << "\n";
        }
        for (const auto& ph : phases)
        {
            if (!ph.instr1 || ph.instr1 <= ph.instr0) continue;
            const double sec = armSecondsOf(ph.cyc1 - ph.cyc0);
            f << ph.name << "," << (ph.instr1 - ph.instr0) << "," << sec << ","
              << (double(ph.instr1 - ph.instr0) / (sec > 0 ? sec : 1) / 1e6) << ","
              << (double(ph.cyc1 - ph.cyc0) / double(ph.instr1 - ph.instr0)) << "\n";
        }
    }
    f << "ARM clock: " << (g_armClock ? "cycle model (--arm-clock)" : "one instruction = one CCLK (--arm-mips)")
      << ", CCLK " << (g_armHz / 1e6) << " MHz, PCLK " << (g_pclkHz / 1e6) << " MHz"
      << (g_armClock ? "" : " (the C4-C6 model)")
      << " ; " << (g_pclkHz / g_armHz) << " PCLK ticks per CCLK cycle\n";
    f << "effective ARM rate: " << (double(instr) / (armCycles > 0 ? armSecondsOf(armCycles) : 1.0) / 1e6)
      << " MIPS (" << instr << " instructions over " << (armSecondsOf(armCycles))
      << " emulated s = " << (double(armCycles) / double(instr > 0 ? instr : 1)) << " CCLK per instruction)\n";
    f << "audio frames: " << audioFrames << " (" << (audioFrames / kSampleRate) << " s)\n";
    f << "wall clock: " << (armSecs + dspSecs) << " s for "
      << (audioFrames / kSampleRate) << " s of audio -> "
      << ((audioFrames / kSampleRate) / (armSecs + dspSecs)) << "x real time\n";
    f << "settle: ARM instr " << settleInstr << ", audio frame " << settleFrame << " ("
      << (settleFrame / kSampleRate) << " s of audio before the firmware settled)\n";
    f << "\n# speed split at the settle point (wall clock from the start of the run)\n";
    f << "boot:   wall " << settleWallSeconds << " s, ARM instr " << settleInstr
      << ", DSP instr " << settleDspInstr << "\n";
    f << "audio:  wall " << ((armSecs + dspSecs) - settleWallSeconds) << " s, DSP instr "
      << (dspInstr - settleDspInstr) << " for " << ((audioFrames - settleFrame) / kSampleRate)
      << " s of audio -> " << (((audioFrames - settleFrame) / kSampleRate) /
                                (((armSecs + dspSecs) - settleWallSeconds) > 0
                                     ? ((armSecs + dspSecs) - settleWallSeconds) : 1)) << "x real time\n";
    f << "sum:    wall " << (armSecs + dspSecs) << " s (" << armSecs << " s in uc_emu_start = ARM, "
      << dspSecs << " s DSP+loop) for " << (audioFrames / kSampleRate) << " s of audio\n";
    f << "DSP hand-overs (ARM slice -> DSP loop): " << dspModeEntries
      << " ; bootstrap blobs: " << bootBlobs << " ; returns to the boot ROM: " << romReturns << "\n";
    f << "g_hostService calls (interpreter hook): " << g_hostServiceCalls
      << " ; re-entrancy violations (DSP executed from an ARM callback): " << g_reentryViolations << "\n";
    f << "IRQs: " << irqDelivered << " (";
    for (int i = 0; i < 32; ++i) if (irqChan[i]) f << "ch" << i << "=" << irqChan[i] << " ";
    f << ")\n";
    f << "DSP words: " << totalWords << " ; transactions " << txns.size() << "\n";
    f << "flash ops: " << flashLog.size() << "\n";
    // Option C8: the patch-area erase is the factory-reset path of the splash (UP+DOWN at
    // tick 200 -> 0x8000A46C); list every erase and count the 0x80065000..0x8007EFFF ones
    {
        uint32_t patchErases = 0;
        for (const auto& op : flashLog)
        {
            f << "flash: " << op << "\n";
            if (op.rfind("ERASE ", 0) == 0)
            {
                const uint32_t a = static_cast<uint32_t>(std::strtoul(op.c_str() + 6, nullptr, 10));
                if (a >= 0x80065000u && a < 0x80080000u) ++patchErases;
            }
        }
        f << "patch-area erases (0x80065000-0x8007FFFF): " << patchErases << "\n";
    }
    f << "panel inputs: " << (g_inputsLegacy ? "legacy (every input reads 0)" : "real")
      << " ; held from power-on: 0x" << std::hex << panelPressed << std::dec
      << " ; knob E1=" << panelKnob[0] << " E2=" << panelKnob[1]
      << " ; jack sense P3=0x" << std::hex << panelJacks << std::dec << "\n";
    f << "ARM GPIO (which lines the firmware drives): ";
    for (int p = 0; p < 4; ++p)
        if (gpioSetSeen[p] || gpioClrSeen[p] || gpioDirSeen[p])
            f << "port" << p << " set=0x" << std::hex << gpioSetSeen[p] << " clr=0x" << gpioClrSeen[p]
              << " dir=0x" << gpioDirSeen[p] << std::dec << " | ";
    f << "\n";
    f << "ARM PINSEL writes: ";
    // Option C13: RegStore is not iterable as a range; forEach keeps the same output
    pinselSeen.forEach([&](uint32_t k, uint32_t v)
    { f << "PINSEL+" << (k - PINSEL) << "=0x" << std::hex << v << std::dec << " "; });
    f << "\n";
    f << "SPI0 SPDR writes: " << spiWrites << " ; HREQ polls: " << hreqPolls
      << " (not ready: " << hreqBusy << ") last HCSR=0x" << std::hex << lastHcsr << std::dec << "\n";
    f << "HREQ polls per protocol word: words " << hreqWords << ", mean "
      << (hreqWords ? double(hreqPollsSum) / double(hreqWords) : 0.0) << ", max " << hreqPollsMax
      << " ; words over the firmware's 2000-retry limit: " << hreqTimeouts << "\n";
    // Option C19 Step 3: the same figures split - completed words against abandoned ones
    f << "HREQ split: completed " << hreqWords << " words, "
      << (hreqWords ? double(hreqPollsSum) / double(hreqWords) : 0.0) << " mean / " << hreqPollsMax
      << " max polls per completed word ; abandoned " << hreqTimeouts << " words at the 2000-retry "
      << "limit, " << hreqAbandonedPolls << " polls ; " << hreqBusy << " not-ready polls in total\n";
    for (auto& s : bootLog) f << "boot: " << s << "\n";
    // per-100 ms table, from the settle point on (the boot produces audio too, but
    // the preset is only loaded when the ARM stops)
    const size_t base = (settleFrame > 0 && settleFrame < audioOut.size())
                            ? static_cast<size_t>(settleFrame) : 0;
    const size_t win = static_cast<size_t>(kSampleRate / 10.0);
    f << "\n# per-100 ms output analysis (rms dB, 1k/3k/5k dB), time relative to settle\n";
    f << "t_ms,rms_db,1k_db,3k_db,5k_db\n";
    std::vector<std::array<double, 4>> rows;
    for (size_t from = base; from + win <= audioOut.size(); from += win)
    {
        double rms, h1, h3, h5;
        windowStats(audioOut, from, from + win, rms, h1, h3, h5);
        rows.push_back({db(rms), db(h1), db(h3), db(h5)});
        char buf[128];
        std::snprintf(buf, sizeof(buf), "%.0f,%.1f,%.1f,%.1f,%.1f",
                      1000.0 * double(from + win - base) / kSampleRate,
                      db(rms), db(h1), db(h3), db(h5));
        f << buf << "\n";
    }
    // audible-change detection: first window after the event whose 1 kHz or
    // 3 kHz level moved > 1 dB from the two windows before the event
    f << "\n# control events and latencies (relative to the settle point)\n";
    f << "event,ms,frames_to_first_dsp_write,ms_to_first_dsp_write,frames_to_audible,ms_to_audible\n";
    for (auto& e : events)
    {
        const size_t w = e.frame > base ? (e.frame - base) / win : 0;
        double base1 = 0, base3 = 0;
        int nb = 0;
        for (size_t k = (w > 2 ? w - 2 : 0); k < w && k < rows.size(); ++k)
        { base1 += rows[k][1]; base3 += rows[k][2]; ++nb; }
        if (nb) { base1 /= nb; base3 /= nb; }
        int64_t aud = -1;
        for (size_t k = w; k < rows.size(); ++k)
        {
            if (std::fabs(rows[k][1] - base1) > 1.0 || std::fabs(rows[k][2] - base3) > 1.0)
            { aud = static_cast<int64_t>(base + (k + 1) * win); break; }
        }
        e.audibleFrame = aud;
        f << "\"" << e.what << "\","
          << (1000.0 * double(e.frame - base) / kSampleRate) << ","
          << (e.firstWriteFrame >= 0 ? e.firstWriteFrame - static_cast<int64_t>(e.frame) : -1) << ","
          << (e.firstWriteFrame >= 0 ? 1000.0 * double(e.firstWriteFrame - int64_t(e.frame)) / kSampleRate : -1) << ","
          << (aud >= 0 ? aud - static_cast<int64_t>(e.frame) : -1) << ","
          << (aud >= 0 ? 1000.0 * double(aud - int64_t(e.frame)) / kSampleRate : -1) << "\n";
    }
}

// ===========================================================================
// Step 3: threaded real-time mode (--rt)
//
// Two threads, one process, one emulated clock (BRIEF_OPTION_C6):
//   DSP thread  - the dsp56300 JIT (or interpreter), owns the DSP object and the SHI;
//                 audio crosses the thread boundary in blocks of --rt-block frames.
//   ARM thread  - Unicorn in slices of --rt-slice instructions.
//
// The clock is the DSP's, in cycles since power-on: T_arm = ARM instructions * 100 / N,
// T_dsp = idle cycles + the DSP cycle counter (see RtShared above). R1: the DSP runs
// while T_dsp < T_arm and stops at the peripheral service point where it catches up -
// Peripherals56362::exec's callback, which the core calls on the DSP thread inside
// compiled blocks, at peripheral accesses and inside DO loops - and waits there for the
// ARM. R2: the ARM leads by at most L = --rt-ahead-ms of emulated time, then it waits.
//
// Every ARM operation that observes or changes the DSP (the SPI word that completes a
// transfer, every HREQ sample) is published with T_arm and performed by the DSP thread
// once it has reached that time, so the DSP program has executed exactly up to the
// operation. This is what the C5 runs were missing: there the ARM was ahead of the
// program by an unknown, scheduling-dependent amount, and the SHI's filler word went out.
// ===========================================================================
#if defined(_WIN32)
#include <windows.h>
#endif

static double threadCpuSeconds()
{
#if defined(_WIN32)
    FILETIME c, e, k, u;
    if (!GetThreadTimes(GetCurrentThread(), &c, &e, &k, &u)) return 0.0;
    auto toSec = [](const FILETIME& f) {
        uint64_t v = (static_cast<uint64_t>(f.dwHighDateTime) << 32) | f.dwLowDateTime;
        return static_cast<double>(v) * 1e-7;      // 100 ns units
    };
    return toSec(k) + toSec(u);
#else
    timespec ts;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    return static_cast<double>(ts.tv_sec) + 1e-9 * static_cast<double>(ts.tv_nsec);
#endif
}

// The DSP side of --rt: everything that touches the DSP object lives here and runs
// on the DSP thread.
struct RtDsp
{
    DspMachine* dsp = nullptr;
    ArmMachine* arm = nullptr;        // bootFeed()/audio capture, DSP thread only
    RtEngineAudio* audio = nullptr;   // Option C16 Step 3: this instance's host callbacks (set by the engine)
    RtShared* sh = nullptr;
    uint32_t blockFrames = 64;
    /*	Option C18: how many DSP instructions the next exec chunk may run. The pacing gate sets it
        (engine/podengine.cpp, Impl::dspPaceWait): when the host's input is exhausted, the DSP may
        still do its own work (the SHI that answers the ARM, timers, the idle loop) up to - never
        across - the next ESAI slot, so the chunk is bounded by the instructions left to that slot.
        0 = no bound from the gate (the default 128-instruction chunk, --rt and the lockstep).
    */
    std::atomic<uint32_t> paceChunk{0};
    std::vector<float> blockOut;      // left (X:2)
    std::vector<float> blockOutR;     // right (X:3), Option C11
    uint64_t frames = 0;
    double wall = 0.0, cpu = 0.0;
    uint64_t serviceCalls = 0;
    uint64_t wordsTaken = 0;
    uint64_t blocks = 0;
    uint64_t loopCount = 0;
    uint64_t hostServiceCalls = 0;
    // the one clock (step 1)
    uint64_t idleCycles = 0;          // emulated cycles the DSP spent not executing
    uint64_t parkCount = 0, parkWallUs = 0;
    uint64_t waitWorkCount = 0, waitWorkUs = 0;
    // Option C12 diagnostic: where the DSP thread's wall time went (the engine's gate, the DSP
    // execution itself, the service points). Printed by the engine's POD_DBG_PACE line.
    uint64_t gateWallUs = 0, execWallUs = 0, svcWallUs = 0, dbgLoops = 0;
    uint64_t execInterpUs = 0;      // Option C20: the part of execWallUs that ran the interpreter
    uint64_t execMaxUs = 0, gateMaxUs = 0;   // the longest single exec()/gate call (a JIT spike shows here)
    uint64_t execSpikes = 0;                  // exec() calls longer than 1 ms (compile spikes)
    uint64_t execSpikeFrame = 0;              // the frame the last one happened in
    uint64_t overshootMax = 0, overshootSum = 0;   // cycles past T_arm at each stop (R1)
    // rendezvous statistics (step 2): the error T_dsp(at the operation) - T_arm
    uint64_t rdvCount = 0, rdvErrMax = 0, rdvErrSum = 0;
    // Option C13: a fixed histogram (it was a std::map insert on the DSP thread). 0..64 exact,
    // then 64-cycle buckets up to 128 -> index 129.
    uint64_t rdvErrHist[130] = {};
    // measured instructions per DSP cycle, for the pace deadline
    uint64_t ratioInstr = 0, ratioCycles = 0;
    double instrPerCycle = 1.0 / 3.0;
    // an exchange performed while the SHI's own HREQ state said "not ready"
    uint64_t shiNotReady = 0;
    /*	Option C14 step 2: the peek op's statistics. ops: how many transfer-start samples were
        taken; gap: DSP cycles between the previous exchange op (the word before this transfer)
        and the peek - i.e. how much DSP time the handler had to write HTX; htde: the SHI's
        transmit register was writable-empty at the peek (1 = someone had taken the old word and
        the handler has not refilled it), which would mean the sampled word was stale.
    */
    uint64_t peekOps = 0, peekGapMin = ~0ull, peekGapSum = 0, peekGapMax = 0;
    uint64_t peekEmpty = 0, lastExchangeT = 0, lastExchangeSeen = 0;
    // true while the DSP is in its modelled bootstrap ROM: the FSM takes the host words
    // and the DSP executes only the small init blob. It becomes false when the engine
    // program (the big blob) is loaded; it is never derived from the PC, because the JIT
    // does not report the PC of the jmp $FF0000 that ends the init blob.
    bool romPhase = true;
    bool resetSafePoint = false;   // Claude, C9 fix 1: true only in run()'s own loop
    bool esaiStarted = false;
    static inline thread_local RtDsp* s_instance = nullptr;   // Option C16 Step 3: the DSP thread's own instance

    uint64_t tDspNow() const
    {
        if (sh->dspIdleClock.load(std::memory_order_relaxed))
            return sh->tArm.load(std::memory_order_acquire);      // boot ROM: the ARM's clock
        return idleCycles + dsp->dsp.getCycles();
    }

    void publishClock()
    {
        if (!sh->dspIdleClock.load(std::memory_order_relaxed))
            sh->tDsp.store(tDspNow(), std::memory_order_release);
        sh->dspInstr.store(dsp->dsp.getInstructionCounter(), std::memory_order_relaxed);
        sh->dspPc.store(dsp->pc(), std::memory_order_relaxed);
    }

    // Option C20: apply every word the ARM has batched for the bootstrap loader, in order.
    // DSP thread only (it owns bootFeed and the DSP state).
    void drainBootQueue()
    {
        if (!sh) return;
        uint32_t w;
        while (sh->bootPop(w))
            arm->bootFeed(w);
    }

    bool requestPending() const
    {
        return sh->reqSeq.load(std::memory_order_acquire) != sh->reqAck.load(std::memory_order_relaxed);
    }

    void waitForWork(int _ms)
    {
        const auto w0 = std::chrono::steady_clock::now();
        {
            std::unique_lock<std::mutex> lk(sh->mtx);
            sh->cvDsp.wait_for(lk, std::chrono::milliseconds(_ms), [&]
            {
                return sh->stop.load(std::memory_order_relaxed) || requestPending();
            });
        }
        ++waitWorkCount;
        waitWorkUs += static_cast<uint64_t>(1e6 * std::chrono::duration<double>(
            std::chrono::steady_clock::now() - w0).count());
    }

    // Table 7-5 (HREQ function in SHI slave modes): for a slave with HEN=1,
    //   HRQE=11 (this firmware): asserted while the receive side has room (HRNE=0) and
    //          the transmit register is loaded (HTDE=0)
    //   HRQE=01 receive only: HRNE=0 ; HRQE=10 transmit only: HTDE=0 ; HRQE=00 disabled
    bool hreqReady()
    {
        auto& shi = dsp->periph.getSHI();
        const uint32_t h = shi.read(SHI::HCSR);
        const bool hen = ((h >> SHI::HCSR_HEN) & 1) != 0;
        const bool hrne = ((h >> SHI::HCSR_HRNE) & 1) != 0;
        const bool htde = ((h >> SHI::HCSR_HTDE) & 1) != 0;
        const uint32_t hrqe = (h >> SHI::HCSR_HRQE0) & 3;
        if (!hen) return false;
        if (hrqe == 3) return !hrne && !htde;
        if (hrqe == 1) return !hrne;
        if (hrqe == 2) return !htde;
        return false;
    }

    // Perform the ARM's pending operation at the DSP's current time (DSP thread).
    void performRequest()
    {
        const uint32_t id = sh->reqSeq.load(std::memory_order_acquire);
        const uint32_t kind = sh->reqKind.load(std::memory_order_relaxed);
        const uint32_t w = sh->reqData.load(std::memory_order_relaxed);
        const uint64_t tReq = sh->reqTime.load(std::memory_order_relaxed);
        const uint64_t tNow = tDspNow();

        const uint64_t err = tNow > tReq ? tNow - tReq : 0;
        ++rdvCount;
        rdvErrSum += err;
        if (err > rdvErrMax) rdvErrMax = err;
        {
            const uint64_t bi = err <= 64 ? err : 64 + (err >> 6);
            ++rdvErrHist[bi < 129 ? bi : 129];
        }

        uint32_t result = 0;
        if (kind == kRtDspReset)
        {
            /*	Option C9: the DSP's RESET_DSP line was asserted. The ARM is parked here (this is
                a rendezvous), so the DSP state can be reset safely: back to the bootstrap ROM,
                the interpreter (the ROM phase runs on it, C3 blocker 1), and the DSP clock
                following the ARM again until the next program loads.
            */
            dsp->resetDsp();
            dsp->dsp.setInterpreterMode(true);
            dsp->periph.setDelayCycles(0);      // the peripherals are due now (as at power-on)
            romPhase = true;
            esaiStarted = false;
            sh->programLoaded.store(false, std::memory_order_release);
            sh->dspIdleClock.store(true, std::memory_order_release);
            {
                const uint64_t t = sh->tArm.load(std::memory_order_acquire);
                const uint64_t cyc = dsp->dsp.getCycles();
                idleCycles = t > cyc ? t - cyc : 0;
            }
            /*	Option C17 Step 2: the frame the reload starts at. The ESAI restart's own line logs
                the frame it resumes at, so the difference is the reload's audio silence, which is
                what the engine's output ring has to cover.
            */
            std::fprintf(stderr, "[rt] DSP reset applied at T_arm, frame %llu\n",
                         (unsigned long long)frames);
            sh->reqResult.store(0, std::memory_order_relaxed);
            sh->reqAck.store(id, std::memory_order_release);
            rtNotify(sh->mtx, sh->cvArm);
            return;
        }
        if (kind == kRtSpiPeek)
        {
            /*	Option C14: the SPI transfer's first byte takes HTX as it stands now - the word a
                slave loads into its shift register when the transfer starts. Read-only: nothing
                is consumed, HTDE and HTX are untouched, and exchange() remains the one function
                that owns "the word that went out" (it takes HTX and sets HTDE).
                Correctness relies on the firmware's own HREQ gate: it starts a transfer only
                after HREQ said HTDE=0 and HRNE=0, and the handler cannot write HTX again until
                the next word of the command arrives, which is the exchange op at this
                transfer's third byte.
            */
            result = romPhase ? 0u : (dsp->periph.getSHI().peekTx() & 0xFFFFFF);
            if (!romPhase)
            {
                ++peekOps;
                if (lastExchangeSeen)
                {
                    const uint64_t gap = tNow > lastExchangeT ? tNow - lastExchangeT : 0;
                    if (gap < peekGapMin) peekGapMin = gap;
                    if (gap > peekGapMax) peekGapMax = gap;
                    peekGapSum += gap;
                }
                else
                {
                    lastExchangeSeen = 1;    // the first peek has no previous exchange
                }
                // HTDE=1 at a transfer start means HTX holds no unread word: the sample would
                // be the previous (already transferred) word
                if ((dsp->periph.getSHI().read(SHI::HCSR) >> SHI::HCSR_HTDE) & 1) ++peekEmpty;
            }
        }
        else if (kind == kRtHreq)
        {
            // the bootstrap loader's HCSR = $A9 (HEN=1, HRQE=01, HFIFO=1) consumes a word the
            // moment it arrives, so receive is always ready there (ASSUMPTION A6 of C3)
            result = (romPhase || hreqReady()) ? 1u : 0u;
        }
        else if (romPhase)
        {
            const uint64_t blobsBefore = arm->bootBlobs;
            /*	Option C20: the ARM's batched boot words are applied first, in the order it sent
                them; only then the word this rendezvous carries (a blob's last one). That is what
                keeps the loader's stream in order without a rendezvous per word.
            */
            drainBootQueue();
            arm->bootFeed(w);          // loads P memory / sets PC when a blob completes
            if (arm->bootBlobs != blobsBefore && arm->lastBlobWords > 64)
            {
                // The engine program has just been loaded. Everything before this ran on
                // the interpreter, because the init blob ends with jmp $FF0000, a jump
                // outside program RAM: the reference detects "back in the boot ROM" by
                // PC >= 0x500, which the interpreter steps over but the JIT executes,
                // leaving the DSP stuck outside its program memory. From here on the
                // engine runs on the JIT, whose per-block peripheral checks make the
                // host service work inside DO loops as well.
                romPhase = false;
                // the DSP starts executing the engine: from here on its own cycle counter is the
                // clock, continued from the ARM's clock without a jump
                {
                    const uint64_t t = sh->tArm.load(std::memory_order_acquire);
                    const uint64_t cyc = dsp->dsp.getCycles();
                    idleCycles = t > cyc ? t - cyc : 0;
                }
                sh->dspIdleClock.store(false, std::memory_order_release);
                sh->tDsp.store(tDspNow(), std::memory_order_release);
                sh->programLoaded.store(true, std::memory_order_release);
                if (!g_interpSwitched && !std::getenv("POD_RT_NOJIT"))
                {
                    dsp->dsp.setInterpreterMode(false);
                    dsp->dsp.clearOpcodeCache();
                    std::fprintf(stderr, "[rt] engine program loaded (%u words): DSP thread switches to the JIT "
                                         "P:0=%06X P:1=%06X P:494=%06X pc=%06X\n",
                                 arm->lastBlobWords, dsp->dsp.memory().get(dsp56k::MemArea_P, 0), dsp->dsp.memory().get(dsp56k::MemArea_P, 1),
                                 dsp->dsp.memory().get(dsp56k::MemArea_P, 0x494), dsp->dsp.getPC().toWord());
                }
                else
                    std::fprintf(stderr, "[rt] engine program loaded (%u words): staying on the interpreter "
                                         "P:0=%06X P:1=%06X P:494=%06X pc=%06X\n",
                                 arm->lastBlobWords, dsp->dsp.memory().get(dsp56k::MemArea_P, 0), dsp->dsp.memory().get(dsp56k::MemArea_P, 1),
                                 dsp->dsp.memory().get(dsp56k::MemArea_P, 0x494), dsp->dsp.getPC().toWord());
            }
            ++wordsTaken;
        }
        else
        {
            auto& shi = dsp->periph.getSHI();
            // unconditional, exactly like the lockstep path's feedWord(): the handshake is
            // the ARM's HREQ gate, and an exchange while the SHI says "not ready" is counted
            if (!hreqReady()) ++shiNotReady;
            const TWord tx = shi.exchange(static_cast<TWord>(w));
            result = tx & 0xFFFFFF;
            lastExchangeT = tNow;
            lastExchangeSeen = 1;
            ++wordsTaken;
        }

        sh->reqResult.store(result, std::memory_order_relaxed);
        if (sh->dspMaster.load(std::memory_order_relaxed))
        {
            /*	Option C12: remember when this operation was performed. rtRequest's spacing rule
                reads the pair; the stores happen before the ack (release), and the ARM reads
                them only after it has seen the ack.
            */
            const uint64_t tDone = tDspNow();
            const uint64_t prevArm = sh->lastOpArm.load(std::memory_order_relaxed);
            const uint64_t prevDsp = sh->lastOpDsp.load(std::memory_order_relaxed);
            const int64_t lead = static_cast<int64_t>(tDone) -
                                 static_cast<int64_t>(sh->tArm.load(std::memory_order_relaxed));
            if (lead < sh->leadMin.load(std::memory_order_relaxed)) sh->leadMin.store(lead, std::memory_order_relaxed);
            if (lead > sh->leadMax.load(std::memory_order_relaxed)) sh->leadMax.store(lead, std::memory_order_relaxed);
            if (tReq > prevArm && tDone > prevDsp)
            {
                const uint64_t margin = (tDone - prevDsp) - (tReq - prevArm);
                if (margin < sh->spaceMin.load(std::memory_order_relaxed))
                    sh->spaceMin.store(margin, std::memory_order_relaxed);
            }
            sh->lastOpArm.store(tReq, std::memory_order_relaxed);
            sh->lastOpDsp.store(tDone, std::memory_order_relaxed);
        }
        sh->reqAck.store(id, std::memory_order_release);
        rtNotify(sh->mtx, sh->cvArm);
    }

    void measureRatio()
    {
        const uint64_t i = dsp->dsp.getInstructionCounter();
        const uint64_t c = dsp->dsp.getCycles();
        if (i <= ratioInstr || c <= ratioCycles) { ratioInstr = i; ratioCycles = c; return; }
        if (i - ratioInstr < 16) return;
        instrPerCycle = double(i - ratioInstr) / double(c - ratioCycles);
        ratioInstr = i;
        ratioCycles = c;
    }

    // R1, the stop: the DSP has caught up with the ARM and waits for it here.
    void park()
    {
        const uint64_t tArm = sh->tArm.load(std::memory_order_acquire);
        const uint64_t tDsp = tDspNow();
        const uint64_t over = tDsp > tArm ? tDsp - tArm : 0;
        ++parkCount;
        overshootSum += over;
        if (over > overshootMax) overshootMax = over;

        const auto w0 = std::chrono::steady_clock::now();
        sh->dspParked.store(true, std::memory_order_relaxed);
        {
            std::unique_lock<std::mutex> lk(sh->mtx);
            sh->cvDsp.wait_for(lk, std::chrono::milliseconds(20), [&]
            {
                return sh->stop.load(std::memory_order_relaxed) ||
                       requestPending() ||
                       sh->tArm.load(std::memory_order_acquire) > tDspNow();
            });
        }
        sh->dspParked.store(false, std::memory_order_relaxed);
        parkWallUs += static_cast<uint64_t>(1e6 * std::chrono::duration<double>(
            std::chrono::steady_clock::now() - w0).count());
        // the ARM may be waiting for the DSP (R2): it is here now
        rtNotify(sh->mtx, sh->cvArm);
    }

    // The service point: perform the ARM's pending operation at the DSP's current time,
    // then, when the DSP has caught up with the ARM, park it (R1).
    void servicePoint()
    {
        if (rtDebug)
        {
            static uint64_t n = 0;
            if ((++n & 0xFFFFF) == 0)
                std::fprintf(stderr, "[rtsvc] n=%llu rom=%d pend=%d kind=%u tArm=%llu tDsp=%llu pc=0x%X "
                                     "idle=%d cyc=%llu dspInstr=%llu\n",
                             (unsigned long long)n, romPhase ? 1 : 0, requestPending() ? 1 : 0,
                             sh->reqKind.load(std::memory_order_relaxed),
                             (unsigned long long)sh->tArm.load(std::memory_order_relaxed),
                             (unsigned long long)tDspNow(), dsp->pc(),
                             sh->dspIdleClock.load(std::memory_order_relaxed) ? 1 : 0,
                             (unsigned long long)dsp->dsp.getCycles(),
                             (unsigned long long)dsp->dsp.getInstructionCounter());
        }
        for (;;)
        {
            publishClock();
            if (sh->stop.load(std::memory_order_relaxed)) return;
            if (requestPending() && tDspNow() >= sh->reqTime.load(std::memory_order_relaxed))
            {
                // Claude, C9 fix 1: a DSP reset destroys the JIT's blocks and switches the engine,
                // so it must not run from inside generated code (hostService is called from JIT
                // blocks and DO loops). It stays pending - the ARM stays parked, so the order with
                // the bootstrap words is kept - until the DSP thread's own loop takes it.
                if (sh->reqKind.load(std::memory_order_relaxed) == kRtDspReset && !resetSafePoint) return;
                performRequest();
                continue;
            }
            // Option C12: in the master mode the DSP never waits for the ARM - it runs on to
            // produce audio and stops only in the engine's pacing gate (the run loop). Here it
            // just returns when there is nothing to perform.
            if (sh->dspMaster.load(std::memory_order_relaxed)) return;
            if (tDspNow() < sh->tArm.load(std::memory_order_acquire)) return;
            park();
        }
    }

    // Per-interpreted-instruction entry point (dsp56k::g_hostService), interpreter only.
    // It must be cheap: two atomic loads and a compare while there is nothing to do.
    void pollHost()
    {
        if (romPhase) return;
        if (!requestPending() && tDspNow() < sh->tArm.load(std::memory_order_acquire)) return;
        servicePoint();
    }
    static void hostServiceThunk() { s_instance->pollHost(); }

    // The ESAI clock starts when the engine program enables TE/RE (the reference does the
    // same from its top-level loop). Same thread as the DSP, so no locking.
    void checkEsaiStart()
    {
        if (esaiStarted) return;
        auto& esai = dsp->periph.getEsai();
        if (esai.hasEnabledTransmitters() || esai.hasEnabledReceivers())
        {
            dsp->enableEsaiClock();
            esaiStarted = true;
            clockEvent("esai_start", "rt");
            /*	Option C17 Step 2: the frame count too. Between a DSP reset and this line no audio
                frame is produced (the program is being loaded), which is the reload's silence; the
                engine's ring has to cover it.
            */
            std::fprintf(stderr, "[esai] clock started at DSP PC=0x%X instr=%llu frame=%llu\n",
                         dsp->pc(), (unsigned long long)dsp->dsp.getInstructionCounter(),
                         (unsigned long long)frames);
        }
    }

    // The peripheral service point of the core, on the DSP thread: R1 and the rendezvous.
    uint32_t hostService()
    {
        ++serviceCalls;
        // Claude, C9 fix 2: a freshly loaded program may wait inside one JIT exec (a DO loop
        // polling an ESAI flag) for the clock that only this check starts (variant 2, TAP/HOLD)
        checkEsaiStart();
        servicePoint();

        // How far the next service point may be: up to the ARM's clock (or the pending
        // request's time), so the DSP stops there. The peripherals' own deadlines and the
        // JIT's per-block test are min()ed with this.
        const uint64_t tNow = tDspNow();
        if (sh->dspMaster.load(std::memory_order_relaxed))
        {
            // Option C12: no ARM limit - the DSP is the clock master. A pending operation is
            // the only extra deadline (it must be performed at its own DSP time); otherwise
            // the peripherals' own deadlines (the ESAI frame clock) pace the service points.
            if (!requestPending()) return 1000000u;
            const uint64_t tReq = sh->reqTime.load(std::memory_order_relaxed);
            if (tReq <= tNow) return 0;             // perform it at the next service point
            measureRatio();
            double d = double(tReq - tNow) * instrPerCycle;
            if (d < 1.0) d = 1.0;
            if (d > 200.0) d = 200.0;
            return static_cast<uint32_t>(d);
        }
        uint64_t target = sh->tArm.load(std::memory_order_acquire);
        if (requestPending())
        {
            const uint64_t tReq = sh->reqTime.load(std::memory_order_relaxed);
            if (tReq < target) target = tReq;
        }
        if (target <= tNow) return 0;
        measureRatio();
        double d = double(target - tNow) * instrPerCycle;
        if (d < 1.0) d = 1.0;
        if (d > 200.0) d = 200.0;        // bound the overshoot of the estimate
        return static_cast<uint32_t>(d);
    }

    void run()
    {
#if defined(PODSCHEME_ENGINE)
        podalloc::threadBegin(podalloc::kDsp);      // Option C13: count this thread's allocations
#endif
        /*	Option C16 Step 3: bind this instance to the thread that runs its DSP. The co-simulator's
            instance pointers were process-wide: a second engine in the same host overwrote them and
            the first engine's DSP thread then drove the second engine's machines (the C15 hang).
            They are thread_local now and every emulation thread binds its own instance here.
        */
        s_instance = this;
        g_arm = arm;
        g_dspm = dsp;
        g_rtShared = sh;
        g_rtEngineAudio = audio;
        const auto t0 = std::chrono::steady_clock::now();
        const double c0 = threadCpuSeconds();
        const uint32_t block = blockFrames ? blockFrames : 64;

        auto& esai = dsp->periph.getEsai();
        esai.setReadRxCallback([this](uint64_t& idx, Audio::RxFrame& f)
        {
            float clean = 0.0f, hot = 0.0f;
            const bool enginePath = audio && audio->rx;
            if (enginePath)
                audio->rx(audio->ctx, idx, clean, hot);   // the engine already lifted (C25)
            else
            {
                // the CLI's own test tone through the codec's input model (C11)
                const pod::CodecIn ci = codecInput(toneSample(idx));
                clean = ci.clean;
                hot = ci.hot;
                // Option C25: the input lift 1/L + the codec's full-scale limit, CLI path only
                g_split.filterSlots(clean, hot);
                arm->codecInNow = clean;
                arm->audioIn.push_back(clean);
            }
            const TWord d0 = sample2dsp<float>(clean);
            const TWord d1 = sample2dsp<float>(hot);
            f.resize(2);
            f[0] = Audio::RxSlot{d0, 0, 0, 0};
            f[1] = Audio::RxSlot{d1, 0, 0, 0};
            ++idx;
        });

        esai.setWriteTxCallback([this, block](uint64_t& idx, const Audio::TxFrame& f)
        {
            float lRaw = f.size() > 0 ? dsp2sample<float>(f[0][0]) : 0.f;
            float rRaw = f.size() > 1 ? dsp2sample<float>(f[1][0]) : lRaw;
            const bool enginePath = audio && audio->tx;
            float l = lRaw, r = rRaw;
            // the engine applies U19 + the master volume in its own host-rate path; the CLI
            // mode applies the same model here (engine/podanalog.h)
            if (!enginePath)
            {
                // Option C25: the 7.5 kHz low-pass on the DSP's output word, CLI path only
                // (the engine's tx() applies it before its own analog stage)
                g_split.filterOut(lRaw, rRaw);
                codecOutput(lRaw, rRaw, l, r);
            }
            ++idx;
            reloadOutputCheck(l, r);       // Option C20: closes a reload window
            arm->recordFrame();            // capture + frame statistics, DSP thread
            // Option C8 step 3: the X dump at settle + 1.0 s, from the thread that owns the
            // DSP state
            if (g_pokeFrame && !g_pokeDone && arm->settled &&
                arm->audioFrames >= arm->settleFrame + g_pokeFrame)
            {
                g_pokeDone = true;
                arm->dsp->mem.set(MemArea_X, static_cast<TWord>(g_pokeAddr),
                                  static_cast<TWord>(g_pokeValue));
                std::fprintf(stderr, "[poke] X:%03X = %06X at engine frame %llu\n",
                             static_cast<unsigned>(g_pokeAddr), static_cast<unsigned>(g_pokeValue),
                             (unsigned long long)arm->audioFrames);
            }
            if (!g_dumpXPath.empty() && arm->settled && !arm->dumpedX && arm->dumpFrame &&
                arm->audioFrames >= arm->dumpFrame)
                arm->dumpX(g_dumpXPath);
            if (!g_dumpX2Path.empty() && arm->settled && !arm->dumpedX2 && g_dumpX2Frame &&
                arm->audioFrames >= g_dumpX2Frame)
                arm->dumpX(g_dumpX2Path, false);
            if (!g_dumpArmPath.empty() && arm->settled && !arm->dumpedArm && g_dumpArmFrame &&
                arm->audioFrames >= g_dumpArmFrame)
                arm->dumpArm(g_dumpArmPath);
            if (!g_dumpDspPath.empty() && arm->settled && !arm->dspDumped &&
                arm->audioFrames >= arm->settleFrame + g_dumpDspFrame)
                arm->dumpDspState(g_dumpDspPath);
            if (!g_dumpEveryPath.empty() && arm->settled && g_dumpEveryFrames &&
                arm->audioFrames >= arm->settleFrame + g_dumpEveryFrom &&
                ((arm->audioFrames - arm->settleFrame - g_dumpEveryFrom) % g_dumpEveryFrames) == 0)
                arm->dumpXEvery(g_dumpEveryPath, arm->settleFrame + g_dumpEveryFrom);
            // Option C9 Step 2: the engine's sample ring, one push per frame
            if (enginePath)
            {
                audio->tx(audio->ctx, idx - 1, l, r);
                ++frames;
                sh->frames.store(frames, std::memory_order_release);
                return;
            }
            blockOut.push_back(l);
            blockOutR.push_back(r);
            if (blockOut.size() >= block)
            {
                // the block handover: the ARM thread plays them (C6 step 3 counts a
                // dropped block as an overrun)
                arm->audioHandover.push(std::move(blockOut), std::move(blockOutR));
                blockOut.clear();
                blockOutR.clear();
                ++blocks;
            }
            ++frames;
            sh->frames.store(frames, std::memory_order_release);
        });

        dsp->periph.setExecCallback([this]() -> uint32_t { return hostService(); });
        // the peripherals may be idle for a long time; make them due now so the first
        // host word is picked up
        dsp->periph.setDelayCycles(0);

        while (!sh->stop.load(std::memory_order_relaxed))
        {
            // Claude, C9 fix 1: a due DSP reset is performed here, outside any JIT/interpreter exec
            if (requestPending() && sh->reqKind.load(std::memory_order_relaxed) == kRtDspReset &&
                tDspNow() >= sh->reqTime.load(std::memory_order_relaxed))
            {
                resetSafePoint = true;
                servicePoint();
                resetSafePoint = false;
                continue;
            }
            /*	The DSP only executes while a program is in program RAM. That covers both
                the power-on state (nothing loaded) and the init blob's jmp $FF0000, which
                models "back in the boot ROM": the interpreter steps over it, the JIT would
                execute at 0xFF0000, which is outside program RAM. So the ROM phase is
                interpreter-stepped one instruction at a time, and the host words are taken
                from the idle loop instead of from a peripheral service point.
            */
            if (romPhase)
            {
                if (dsp->programLoaded && dsp->pc() < kProgRamWords)
                {
                    dsp->dsp.exec();        // the init blob, one instruction at a time
                    checkEsaiStart();
                    publishClock();
                }
                else
                {
                    publishClock();         // (in the boot ROM the ARM publishes the clock)
                    /*	Option C20: the ARM's batched boot words have no rendezvous, so this is
                        where they are applied - before anything else in the boot loop, in order.
                        While a load is in flight the wait is short: the ARM pushes the next word
                        within a few microseconds, and a 50 ms cv wait would let the wall time
                        (not the loader) decide how fast the reload goes.
                    */
                    const bool hadWords = !sh->bootEmpty();
                    drainBootQueue();
                    if (requestPending()) servicePoint();
                    else if (!hadWords) waitForWork(2);
                }
                if (!sh->stop.load(std::memory_order_relaxed) && requestPending()) servicePoint();
                continue;
            }

#if COSIM_HAVE_JIT
            // Option C12: the pacing gate. The DSP produces audio only when the host has given
            // it input and has room in its output ring, so audio production never waits for the
            // ARM; it is called here, in the DSP thread's own loop, never inside DSP execution.
            if (sh->dspMaster.load(std::memory_order_relaxed) && audio &&
                audio->pace)
            {
                const auto g0 = std::chrono::steady_clock::now();
                audio->pace(audio->ctx);
                {
                    const uint64_t us = static_cast<uint64_t>(1e6 * std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - g0).count());
                    gateWallUs += us;
                    if (us > gateMaxUs) gateMaxUs = us;
                }
                if (sh->stop.load(std::memory_order_relaxed)) break;
            }
            // Option C15 Step 1.2: POD_INTERP_FROM - switch to the interpreter here, in the DSP
            // thread's own loop (never from a callback that runs inside DSP execution), once the
            // engine has reached the frame. The boot can then stay on the JIT in both runs of a
            // single-variable comparison (Step 1.3).
            if (g_interpFrom && !dsp->dsp.isInterpreterMode() &&
                sh->frames.load(std::memory_order_relaxed) >= g_interpFrom)
            {
                dsp->dsp.setInterpreterMode(true);
                g_interpSwitched = true;
                std::fprintf(stderr, "[rt] POD_INTERP_FROM: interpreter on at engine frame %llu\n",
                             (unsigned long long)sh->frames.load(std::memory_order_relaxed));
            }
            // The engine can change once, when the bootstrap hands over: interpreter for
            // the ROM phase, JIT for the engine program (see performRequest()).
            /*	Option C18: the gate's bound. When the host's input is exhausted the DSP may run to
                the next ESAI slot but not across it, so the gate hands over the instructions it
                still has; the exec chunk must not overshoot that point or the slot would be served
                without its input sample (the C15 rule).
            */
            const uint32_t chunk = paceChunk.load(std::memory_order_relaxed);
            const uint32_t nExec = chunk ? chunk : 128u;
            const bool interpChunk = dsp->dsp.isInterpreterMode();
            const auto e0 = std::chrono::steady_clock::now();
            if (interpChunk)
            {
                for (uint32_t i = 0; i < nExec && dsp->runningFromProgRam(); ++i) dsp->dsp.exec();
            }
            else
                dsp->dsp.getJit().getTrampoline().exec(&dsp->dsp, nExec);
            {
                const uint64_t us = static_cast<uint64_t>(1e6 * std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - e0).count());
                execWallUs += us;
                // Option C20: the reload attribution splits the interpreter/ROM phase from the JIT
                if (interpChunk) execInterpUs += us;
                if (us > execMaxUs) { execMaxUs = us; execSpikeFrame = sh->frames.load(std::memory_order_relaxed); }
                if (us > 1000) ++execSpikes;
            }
#else
            {
                const uint32_t chunk = paceChunk.load(std::memory_order_relaxed);
                const uint32_t nExec = chunk ? chunk : 128u;
                for (uint32_t i = 0; i < nExec && dsp->runningFromProgRam(); ++i) dsp->dsp.exec();
            }
#endif
            ++dbgLoops;
            checkEsaiStart();
            publishClock();
            // safety net: if a long block kept the service point from running, park here
            // rather than let the DSP run further ahead of the ARM
            if (tDspNow() >= sh->tArm.load(std::memory_order_acquire)) servicePoint();

            ++hostServiceCalls;
            if (rtDebug && (++loopCount & 0x3FFF) == 0)
                std::fprintf(stderr, "[dspthr] loops=%llu instr=%llu pc=0x%X svc=%llu frames=%llu "
                             "clk=%d cps=%u txfr=%u te=%d re=%d hcsr=0x%X mask=%d shiPend=%d isrFunc=%s "
                             "t_dsp=%llu t_arm=%llu parks=%llu\n",
                             (unsigned long long)loopCount,
                             (unsigned long long)dsp->dsp.getInstructionCounter(),
                             dsp->pc(), (unsigned long long)serviceCalls,
                             (unsigned long long)frames,
                             dsp->periph.getEsaiClock().isEnabled() ? 1 : 0,
                             dsp->periph.getEsaiClock().getCyclesPerSample(),
                             dsp->periph.getEsai().getTxFrameCounter(),
                             dsp->periph.getEsai().hasEnabledTransmitters() ? 1 : 0,
                             dsp->periph.getEsai().hasEnabledReceivers() ? 1 : 0,
                             dsp->periph.getSHI().read(SHI::HCSR),
                             dsp->dsp.interruptMask(),
                             dsp->dsp.hasPendingInterrupt(Vba_SHI_Receive_FIFO_Not_Empty) ? 1 : 0,
                             dsp->dsp.getInterruptFunc() == &dspExecNop ? "nop" :
                             dsp->dsp.getInterruptFunc() == &dspExecInterrupts ? "isr" : "other",
                             (unsigned long long)tDspNow(),
                             (unsigned long long)sh->tArm.load(std::memory_order_relaxed),
                             (unsigned long long)parkCount);
            if (rtDebug && (loopCount & 0x3FFF) == 0)
            {
                auto& mem = dsp->dsp.memory();
                std::fprintf(stderr, "[dspx] X:2=%06X X:5=%06X X:7=%06X X:E2=%06X X:E4=%06X X:0C=%06X esaictl=%u\n",
                             mem.get(MemArea_X, 2), mem.get(MemArea_X, 5), mem.get(MemArea_X, 7),
                             mem.get(MemArea_X, 0xE2), mem.get(MemArea_X, 0xE4), mem.get(MemArea_X, 0x0C),
                             static_cast<unsigned>(dsp->periph.getEsai().getTxWordCount()));
            }
        }
        if (!blockOut.empty())
        {
            arm->audioHandover.push(std::move(blockOut), std::move(blockOutR));
            blockOut.clear();
            blockOutR.clear();
            ++blocks;
        }
        wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        cpu = threadCpuSeconds() - c0;
    }
};



static std::string g_dumpRamEnv;          // Option C9: POD_DUMP_RAM=addr:len:file
static void dumpRamEnv(ArmMachine& _m)
{
    if (g_dumpRamEnv.empty() || !_m.uc) return;
    unsigned long addr = 0, len = 0;
    char path[512] = {0};
    if (std::sscanf(g_dumpRamEnv.c_str(), "%lx:%lx:%511[^\n]", &addr, &len, path) != 3) return;
    std::vector<uint8_t> b(len, 0);
    if (uc_mem_read(_m.uc, addr, b.data(), len) != UC_ERR_OK) return;
    std::ofstream f(path, std::ios::binary);
    f.write(reinterpret_cast<const char*>(b.data()), b.size());
    std::fprintf(stderr, "[ram] dumped 0x%lX..0x%lX to %s\n", addr, addr + len, path);
}

// ---------------------------------------------------------------------------
/*	PODSCHEME (Option C20): the lockstep harness's reload counters. The lockstep has no wall-time
	pacing to attribute (it renders as fast as the machine goes), so only the two emulated clocks
	matter here: the DSP-cycle clock that survives the reset (the ARM's, while the DSP is in its
	boot ROM) and the frames the new program has produced.
*/
static ArmMachine* g_reloadArm = nullptr;
static DspMachine* g_reloadDsp = nullptr;

static uint64_t reloadEmuLockstep()
{
    return g_dspIdleCycles + (g_reloadDsp ? g_reloadDsp->dsp.getCycles() : 0);
}

static uint64_t reloadFramesLockstep()
{
    return g_reloadArm ? g_reloadArm->audioFrames : 0;
}

static void reloadSourceLockstep(ArmMachine* _arm, DspMachine* _dsp)
{
    g_reloadArm = _arm;
    g_reloadDsp = _dsp;
    g_reload.src.emu = &reloadEmuLockstep;
    g_reload.src.frames = &reloadFramesLockstep;
}

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------
#ifndef PODSCHEME_ENGINE   // engine/podengine.cpp compiles this file for the machinery only
// ---------------------------------------------------------------------------
// C29 Step 1 (test only): the UART0 consumer's message ordering, without the emulation and without
// any timing. Two producers feed one consumer: the deque (program changes from the message thread,
// the ARM thread's own events) and the audio ring (the plugin's CCs). What the firmware receives is
// the pop order, so this prints it. With the C28 consumer ("the ring first, on every byte") a
// program change is split as soon as a CC lands in the ring between its two bytes.
// ---------------------------------------------------------------------------
static int runRxOrderSelfTest()
{
    struct Case
    {
        std::string name, got, want;
        bool ok = false;
    };
    std::vector<Case> cases;
    auto hex = [](uint8_t v) {
        char t[4];
        std::snprintf(t, sizeof(t), "%02X ", v);
        return std::string(t);
    };
    auto popAll = [&](ArmMachine& m, std::string& out) {
        uint8_t v = 0;
        for (int i = 0; i < 32 && m.uartRxPop(0, v); ++i) out += hex(v);
    };
    const uint8_t pc[2] = { 0xC0, 0x05 };            // "program 5", the message-thread path
    const uint8_t cc1[3] = { 0xB0, 0x26, 0x00 };     // the audio thread's CC
    const uint8_t cc2[3] = { 0xB0, 0x27, 0x7F };

    // 1. the C0 is already out; then an automation CC lands in the ring.
    {
        ArmMachine m;
        std::string got;
        uint8_t b = 0;
        m.uartRxPush(0, pc, 2);                       // the deque holds C0 05
        if (m.uartRxPop(0, b)) got += hex(b);         // the firmware reads C0
        m.uartRxPushAudio(cc1, 3);                    // the CC arrives now
        popAll(m, got);
        cases.push_back({ "a CC lands between a program change's two bytes", got,
                          "C0 05 B0 26 00 " });
    }
    // 2. two CCs land after the C0.
    {
        ArmMachine m;
        std::string got;
        uint8_t b = 0;
        m.uartRxPush(0, pc, 2);
        if (m.uartRxPop(0, b)) got += hex(b);
        m.uartRxPushAudio(cc1, 3);
        m.uartRxPushAudio(cc2, 3);
        popAll(m, got);
        cases.push_back({ "two CCs land after the C0", got, "C0 05 B0 26 00 B0 27 7F " });
    }
    // 3. a message boundary with both paths full: the ring goes first (unchanged by C29).
    {
        ArmMachine m;
        std::string got;
        m.uartRxPush(0, pc, 2);
        m.uartRxPushAudio(cc1, 3);
        popAll(m, got);
        cases.push_back({ "a boundary with both paths full: the ring first", got,
                          "B0 26 00 C0 05 " });
    }
    // 4. the CC's own bytes must never be split by a program change either.
    {
        ArmMachine m;
        std::string got;
        uint8_t b = 0;
        m.uartRxPushAudio(cc1, 3);
        if (m.uartRxPop(0, b)) got += hex(b);         // B0
        m.uartRxPush(0, pc, 2);                       // the program change arrives now
        popAll(m, got);
        cases.push_back({ "a program change lands between a CC's bytes", got,
                          "B0 26 00 C0 05 " });
    }

    int fails = 0;
    for (auto& c : cases)
    {
        c.ok = c.got == c.want;
        if (!c.ok) ++fails;
        std::printf("[rx-order] %-52s got [%s] want [%s] -> %s\n", c.name.c_str(),
                    c.got.c_str(), c.want.c_str(), c.ok ? "PASS" : "FAIL");
    }
    std::printf("[rx-order] %s (%d of %zu fail)\n", fails == 0 ? "PASS" : "FAIL",
                fails, cases.size());
    return fails == 0 ? 0 : 1;
}

int main(int argc, char** argv)
{
    // stdout is redirected by the harness, which makes it block buffered: a crash then loses
    // every line before it. Unbuffered, so a diagnostic mode that dies says where it got to.
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    std::string mode = "pass1", decoded = "decoded.bin", outdir = "cosim/out";
    uint64_t maxInstr = 0;              // 0: per-mode default (pass1 215 M, cosim 800 M)
    double seconds = 5.0;
    double wallCapSeconds = 0.0;
    bool controls = true;
    bool rxOrder = false;          // C29 Step 1: the consumer's ordering self-test
    for (int i = 1; i < argc; ++i)
    {
        std::string a = argv[i];
        if (a == "--pass1") mode = "pass1";
        else if (a == "--cosim") mode = "cosim";
        else if (a == "--selftest") mode = "selftest";
        else if (a == "--decoded" && i + 1 < argc) decoded = argv[++i];
        else if (a == "--outdir" && i + 1 < argc) outdir = argv[++i];
        else if (a == "--max-instr" && i + 1 < argc) maxInstr = std::strtoull(argv[++i], nullptr, 0);
        else if (a == "--seconds" && i + 1 < argc) seconds = std::atof(argv[++i]);
        else if (a == "--wall-cap" && i + 1 < argc) wallCapSeconds = std::atof(argv[++i]);
        else if (a == "--arm-mips" && i + 1 < argc)
        {
            g_armMips = std::atof(argv[++i]);
            armMipsGiven = true;
        }
        else if (a == "--arm-clock") g_armClock = true;
        else if (a == "--cclk-hz" && i + 1 < argc) g_cclkHz = std::atof(argv[++i]);
        else if (a == "--data-cycles" && i + 1 < argc) g_dataCyclesPerInstr = std::atof(argv[++i]);
        else if (a == "--framelog") g_diagPacing = true;
        else if (a == "--heartbeat") g_heartbeat = true;
        else if (a == "--ptrace") g_periphTrace = true;
        else if (a == "--clock-reset") g_clockResetAtSettle = true;
        else if (a == "--rt") mode = "rt";
        else if (a == "--rt-block" && i + 1 < argc) rtBlockFrames = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 0));
        else if (a == "--rt-ahead-ms" && i + 1 < argc) rtAheadMs = std::atof(argv[++i]);
        else if (a == "--rt-slice" && i + 1 < argc)
        {
            rtArmSlice = std::strtoull(argv[++i], nullptr, 0);
            rtSliceGiven = true;
        }
        else if (a == "--no-controls") controls = false;
        else if (a == "--rx-order") rxOrder = true;
        else if (a == "--stress") stress = true;
        else if (a == "--stress-seconds" && i + 1 < argc) stressSeconds = std::atof(argv[++i]);
        // Option C11: the analog I/O around the codec
        else if (a == "--analog" && i + 1 < argc)
        {
            const std::string v = argv[++i];
            if (v == "legacy") g_analogLegacy = true;
            else if (v == "real") g_analogLegacy = false;
            else { std::fprintf(stderr, "--analog must be legacy or real\n"); return 2; }
        }
        else if (a == "--tone-db" && i + 1 < argc)
        {
            g_toneDb = std::atof(argv[++i]);
            g_toneGiven = true;
            if (g_toneDb > 0.0 || g_toneDb < -120.0)
            { std::fprintf(stderr, "--tone-db must be -120..0\n"); return 2; }
        }
        else if (a == "--tone-hz" && i + 1 < argc)
        {
            // Option C12: the test tone's frequency (the default 1 kHz). The input coupling
            // check runs it at a guitar's low E, where the C11 corner was audible.
            g_toneHz = std::atof(argv[++i]);
            if (g_toneHz < 5.0 || g_toneHz > 0.499 * kSampleRate)
            { std::fprintf(stderr, "--tone-hz must be 5..15500\n"); return 2; }
        }
        else if (a == "--couple-hz" && i + 1 < argc)
        {
            // Option C12 test hook: override the C26/C32 coupling corner (0 = the hardware's).
            g_coupleHz = std::atof(argv[++i]);
        }
        else if (a == "--air" && i + 1 < argc)
        {
            const std::string v = argv[++i];
            if (v == "direct") g_ain7 = 0x3FF;      // the switch to the left (the user's POD)
            else if (v == "amp") g_ain7 = 0x000;    // the switch to the right
            else { std::fprintf(stderr, "--air must be direct or amp\n"); return 2; }
        }
        else if (a == "--ain7" && i + 1 < argc)
        {
            // the raw 10-bit value on ADC channel 7 (the A.I.R. switch): the threshold
            // experiments of the C11 report use this
            g_ain7 = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 0)) & 0x3FF;
        }
        else if (a == "--outputs" && i + 1 < argc)
        {
            const std::string v = argv[++i];
            if (v == "left") g_outputsMode = 0;
            else if (v == "stereo") g_outputsMode = 1;
            else if (v == "phones") g_outputsMode = 2;
            else { std::fprintf(stderr, "--outputs must be left, stereo or phones\n"); return 2; }
        }
        else if (a == "--master" && i + 1 < argc)
        {
            g_masterVolume = std::atof(argv[++i]);
            if (g_masterVolume < 0.0 || g_masterVolume > 10.0)
            { std::fprintf(stderr, "--master must be 0..10\n"); return 2; }
        }
        else if (a == "--input-trim" && i + 1 < argc) g_inputTrimDb = std::atof(argv[++i]);
        // Option C8: the front panel
        else if (a == "--inputs" && i + 1 < argc)
        {
            const std::string v = argv[++i];
            if (v == "legacy") g_inputsLegacy = true;
            else if (v == "real") g_inputsLegacy = false;
            else { std::fprintf(stderr, "--inputs must be legacy or real\n"); return 2; }
        }
        else if (a == "--hold" && i + 1 < argc)
        {
            std::string v = argv[++i];
            size_t p = 0;
            while (p <= v.size())
            {
                const size_t q = v.find(',', p);
                const std::string nm = v.substr(p, q == std::string::npos ? std::string::npos : q - p);
                if (!nm.empty())
                {
                    const int scan = panelSwitchByName(nm);
                    if (scan < 0) { std::fprintf(stderr, "--hold: unknown panel switch '%s'\n", nm.c_str()); return 2; }
                    g_heldMask |= 1u << scan;
                }
                if (q == std::string::npos) break;
                p = q + 1;
            }
        }
        else if (a == "--knob" && i + 1 < argc)
        {
            // --knob amp=N or --knob fx=N: the encoder position at power-on (0..15)
            const std::string v = argv[++i];
            const size_t eq = v.find('=');
            if (eq == std::string::npos) { std::fprintf(stderr, "--knob wants KNOB=POS\n"); return 2; }
            const int k = panelKnobByName(v.substr(0, eq));
            const long pos = std::strtol(v.c_str() + eq + 1, nullptr, 0);
            if (k < 0) { std::fprintf(stderr, "--knob: unknown knob '%s' (amp, fx)\n", v.substr(0, eq).c_str()); return 2; }
            if (pos < 0 || pos > 15) { std::fprintf(stderr, "--knob position must be 0..15\n"); return 2; }
            g_knobStart[k] = static_cast<uint32_t>(pos);
        }
        else if (a == "--no-schedule") g_noDefaultSchedule = true;
        else if (a == "--midi" && i + 1 < argc)
        {
            // --midi C0,05@1.0 : raw bytes on UART0, seconds after settle
            const std::string v = argv[++i];
            const size_t at = v.find('@');
            if (at == std::string::npos) { std::fprintf(stderr, "--midi wants BYTES@SEC\n"); return 2; }
            MidiAction ma;
            ma.sec = std::atof(v.c_str() + at + 1);
            std::string hex = v.substr(0, at);
            size_t p = 0;
            while (p <= hex.size())
            {
                const size_t q = hex.find(',', p);
                const std::string tok = hex.substr(p, q == std::string::npos ? std::string::npos : q - p);
                if (!tok.empty()) ma.bytes.push_back(static_cast<uint8_t>(std::strtoul(tok.c_str(), nullptr, 16)));
                if (q == std::string::npos) break;
                p = q + 1;
            }
            if (ma.bytes.empty()) { std::fprintf(stderr, "--midi: no bytes\n"); return 2; }
            g_midiActions.push_back(ma);
        }
        else if (a == "--dump-x" && i + 1 < argc) g_dumpXPath = argv[++i];
        else if (a == "--dump-x-at" && i + 1 < argc) g_dumpXAtFrame = std::strtoull(argv[++i], nullptr, 0);
        // Option C14 Step 1 (d): the read-answer check (a DSP-side view of every read)
        else if (a == "--check-answers" && i + 1 < argc) g_answerCheckPath = argv[++i];
        else if ((a == "--press" || a == "--release" || a == "--turn") && i + 1 < argc)
        {
            // --press NAME@SEC, --release NAME@SEC, --turn amp@SEC=POS (relative to settle)
            const std::string v = argv[++i];
            PanelAction pa;
            const size_t at = v.find('@');
            if (at == std::string::npos) { std::fprintf(stderr, "%s wants NAME@SEC\n", a.c_str()); return 2; }
            const std::string nm = v.substr(0, at);
            const size_t eq = v.find('=');
            const std::string tstr = v.substr(at + 1, eq == std::string::npos ? std::string::npos : eq - at - 1);
            pa.sec = std::atof(tstr.c_str());
            if (a == "--turn")
            {
                if (eq == std::string::npos) { std::fprintf(stderr, "--turn wants KNOB@SEC=POS\n"); return 2; }
                const int k = panelKnobByName(nm);
                const long pos = std::strtol(v.c_str() + eq + 1, nullptr, 0);
                if (k < 0) { std::fprintf(stderr, "--turn: unknown knob '%s'\n", nm.c_str()); return 2; }
                if (pos < 0 || pos > 15) { std::fprintf(stderr, "--turn position must be 0..15\n"); return 2; }
                pa.kind = PanelAction::kKnob;
                pa.knob = k;
                pa.value = static_cast<uint32_t>(pos);
            }
            else
            {
                const int scan = panelSwitchByName(nm);
                if (scan < 0) { std::fprintf(stderr, "%s: unknown panel switch '%s'\n", a.c_str(), nm.c_str()); return 2; }
                pa.kind = (a == "--press") ? PanelAction::kPress : PanelAction::kRelease;
                pa.scan = scan;
            }
            g_panelActions.push_back(pa);
        }
    }
    if (rxOrder) return runRxOrderSelfTest();
    if (!(g_armMips > 0)) { std::fprintf(stderr, "--arm-mips must be positive\n"); return 2; }
    /*	Option C7 step 3: --arm-clock is the default for --rt (the model of the hardware clock),
        --cosim keeps --arm-mips so the C4-C6 reference hashes stay valid; either mode can be
        selected explicitly in both.
    */
    if (mode == "rt" && !g_armClock && !armMipsGiven)
    {
        g_armClock = true;
        std::fprintf(stderr, "[rt] --arm-clock is the default for --rt (give --arm-mips N for the C4-C6 model)\n");
    }
    // Option C7: the time base. --arm-mips keeps the C4-C6 model (one instruction, one CCLK
    // at N MHz, PCLK 60 MHz). --arm-clock counts CCLK cycles at the firmware's own clock:
    // PLLCFG MSEL=2/PSEL=01 with the 16 MHz crystal Y1 -> M = 3, P = 2 -> 24 MHz, and
    // VPBDIV = 1 -> PCLK = CCLK (see the report; --cclk-hz overrides).
    if (g_armClock)
    {
        g_armHz = g_cclkHz;
        g_pclkHz = g_cclkHz;
    }
    else
    {
        g_armHz = g_armMips * 1e6;
        g_pclkHz = 60000000.0;
    }
    if (g_pclkHz <= 0 || g_armHz <= 0) { std::fprintf(stderr, "--cclk-hz must be positive\n"); return 2; }
    // Option C11: the analog I/O model in force. legacy is the pre-C11 behaviour (one sample in
    // both codec input slots, AIN7 at mid scale, no output gain, mono wav); real is the
    // hardware of sheets 4/5.
    if (g_analogLegacy)
    {
        g_ain7 = 0x200;                 // the old model read 0x200, which the firmware treats as AMP
        g_jackLevels = kJackGuitar;     // guitar in, nothing else
    }
    else
    {
        g_jackLevels = jackLevelsForOutputs();
    }
    configureAnalog();
    std::fprintf(stderr, "[analog] %s: tone %.1f dBFS; input shelf zero %.1f Hz pole %.1f Hz HF "
                         "%+.2f dB, coupling %.1f Hz, hot x%.0f, clamp %sx, trim %+.1f dB; AIN7=0x%03X (SW9 %s); "
                         "outputs %s; U19 %+.2f dB, master %.1f (%.2f dB) -> total %+.2f dB\n",
                 g_analogLegacy ? "legacy (pre-C11: one sample in both slots, no gain)"
                                : "real (dual-range input, shelf, U19 + master volume)",
                 g_toneDb, g_analogIn.shelfZeroHz(), g_analogIn.shelfPoleHz(),
                 20.0 * std::log10(g_analogLegacy ? 1.0 : g_analogIn.shelfHighGain()),
                 g_analogIn.couplingCornerHz(), pod::AnalogInput::kHotGain,
                 std::to_string(g_analogIn.clipFactor()).c_str(), g_inputTrimDb,
                 g_ain7, g_ain7 == 0x3FF ? "DIRECT (A.I.R. on)" : (g_ain7 == 0x000 ? "AMP" : "mid"),
                 g_outputsMode == 1 ? "left+right" : (g_outputsMode == 2 ? "headphones" : "left only"),
                 20.0 * std::log10(pod::AnalogOutput::kStageGain), g_masterVolume,
                 20.0 * std::log10(pod::AnalogOutput::masterGain(g_masterVolume)),
                 20.0 * std::log10(g_analogOutGain));
    // Option C8: the input model in force (the legacy one held every button)
    {
        std::string held;
        for (const auto& s : kPanelSwitches)
            if (g_heldMask & (1u << s.scan)) { if (!held.empty()) held += ","; held += s.name; }
        std::fprintf(stderr, "[inputs] model %s; knobs E1=%u E2=%u; jacks %s%s%s%s\n",
                     g_inputsLegacy ? "legacy (every input reads 0 = every button pressed)"
                                    : (std::string("real (switch matrix + encoders + jack sense), held: ") +
                                       (held.empty() ? "none" : held)).c_str(),
                     g_knobStart[0], g_knobStart[1],
                     (g_jackLevels & kJackGuitar) ? "guitar-in " : "no-guitar ",
                     (g_jackLevels & kJackHeadphone) ? "headphones " : "no-headphones ",
                     (g_jackLevels & kJackDirLeft) ? "dir-left " : "",
                     (g_jackLevels & kJackDirRight) ? "dir-right" : "");
        std::fprintf(stderr, "[inputs] jack sense: P3.22 guitar, P3.21 headphones, P3.24/25 direct out "
                             "L/R (1 = high = plug inserted, ASSUMPTION A1)\n");
    }
    if (const char* v = std::getenv("POD_ARM_IO_TRACE")) g_armIoTrace = std::atoi(v);
    if (const char* v = std::getenv("POD_ARM_DATA_TRACE")) g_armDataTrace = std::atoi(v);
    if (const char* v = std::getenv("POD_DATA_CYCLES")) g_dataCyclesPerInstr = std::atof(v);
    // R2's window has to be larger than one ARM slice (the check before each slice), so the
    // default slice shrinks in --arm-clock mode where one instruction costs ~7 CCLK
    if (g_armClock && !rtSliceGiven) rtArmSlice = 128;
    std::fprintf(stderr, "[arm] clock: %s, CCLK %.3f MHz, PCLK %.3f MHz%s\n",
                 g_armClock ? "cycle model (--arm-clock)" : "one instruction = one CCLK (--arm-mips)",
                 g_armHz / 1e6, g_pclkHz / 1e6,
                 g_armClock ? "" : " (the C4-C6 model)");
    // POD_RT_DEBUG was documented but never read (C3 introduced it); wire it up, it is the only
    // view into where the two threads of --rt are
    if (std::getenv("POD_RT_DEBUG")) rtDebug = true;
    if (const char* v = std::getenv("POD_GPIO_LOG")) g_gpioLog = std::atoi(v);
    if (const char* v = std::getenv("POD_WATCH")) g_watchAddr = static_cast<uint32_t>(std::strtoul(v, nullptr, 0));
    // Option C9: POD_DUMP_RAM=0xADDR:LEN:FILE  dump that ARM memory range at the end of the
    // run (a diagnostic for the front-panel/LED code the firmware copies into RAM)
    g_dumpRamEnv = std::getenv("POD_DUMP_RAM") ? std::getenv("POD_DUMP_RAM") : "";
    if (maxInstr == 0) maxInstr = (mode == "cosim" || mode == "rt") ? 800000000ull : 215000000ull;
    {
        std::error_code ec;
        std::filesystem::create_directories(outdir, ec);
        if (ec) { std::fprintf(stderr, "cannot create %s: %s\n", outdir.c_str(), ec.message().c_str()); return 2; }
    }

    if (mode == "selftest")
    {
        // DSP-side only: feed the two blobs through the bootstrap FSM exactly as
        // the ARM sends them, then exercise the SHI.  Isolates the co-sim DSP
        // path from Unicorn.  After a blob completes the FSM returns with PC at
        // the blob's start address; the loop below is what the top-level
        // scheduler does with it.
        std::ifstream f(decoded, std::ios::binary);
        std::vector<uint8_t> img((std::istreambuf_iterator<char>(f)), {});
        auto u24 = [&](size_t o) {
            return (uint32_t(img[8 + o]) << 16) | (uint32_t(img[8 + o + 1]) << 8) | img[8 + o + 2];
        };
        auto voff = [&](uint32_t va) { return size_t(va - 0x80009000); };
        DspMachine d;
        ArmMachine m;
        m.realDsp = true;
        m.dsp = &d;
        for (uint32_t va : {0x80021363u, 0x8002138Au})
        {
            const uint32_t n = u24(voff(va));
            std::printf("[selftest] blob 0x%08X: %u words sent\n", va, n);
            for (uint32_t i = 0; i < n; ++i)
                m.bootFeed(u24(voff(va) + 3 + 3 * i));
            std::printf("[selftest]   loaded=%d PC=0x%X HCSR=0x%X inProgRam=%d\n",
                        d.programLoaded ? 1 : 0, d.pc(),
                        d.periph.getSHI().read(SHI::HCSR), d.runningFromProgRam() ? 1 : 0);
        }
        // JIT check: run ONLY the init blob (it is what ends with jmp $FF0000 and what
        // the --rt DSP thread has to get through before the variant can be loaded)
        {
            DspMachine d2;
            ArmMachine m2;
            m2.realDsp = true;
            m2.dsp = &d2;
            const uint32_t va = 0x80021363u, n = u24(voff(va));
            for (uint32_t i = 0; i < n; ++i) m2.bootFeed(u24(voff(va) + 3 + 3 * i));
            std::printf("[selftest] init blob only: loaded=%d PC=0x%X\n", d2.programLoaded ? 1 : 0, d2.pc());
            // stop when the init blob's jmp $FF0000 takes the PC out of program RAM: the
            // co-simulation's top-level loop does the same (an interpreter fetch at 0xFF0000
            // is outside the memory the machine models and crashed here)
            for (int i = 0; i < 400 && d2.pc() < kProgRamWords; ++i)
            {
                d2.dsp.exec();
                if (i < 20 || (i % 50) == 0)
                    std::printf("[selftest]   i=%d PC=0x%X I=%llu C=%llu\n", i, d2.pc(),
                                (unsigned long long)d2.dsp.getInstructionCounter(),
                                (unsigned long long)d2.dsp.getCycles());
            }
        }
        for (int i = 0; i < 300000 && d.pc() < kProgRamWords; ++i) { d.dsp.exec(); ++d.instructions; }
        std::printf("[selftest] after 300k: PC=0x%X HCSR=0x%X\n", d.pc(),
                    d.periph.getSHI().read(SHI::HCSR));
        for (int k = 0; k < 3; ++k)
        {
            uint64_t guard = 0;
            while (guard < 5000000ull)
            {
                uint32_t h = d.periph.getSHI().read(SHI::HCSR);
                if (!((h >> SHI::HCSR_HRNE) & 1)) break;
                d.dsp.exec();
                ++d.instructions;
                ++guard;
            }
            TWord tx = d.periph.getSHI().exchange(static_cast<TWord>(0x000001));
            std::printf("[selftest] exchange %d: tx=0x%06X guard=%llu PC=0x%X HCSR=0x%X\n", k,
                        static_cast<unsigned>(tx), (unsigned long long)guard, d.pc(),
                        d.periph.getSHI().read(SHI::HCSR));
        }
        return 0;
    }
    if (mode == "pass1")
    {
        ArmMachine m;
        g_arm = &m;
        m.realDsp = false;
        if (!m.init(decoded)) { std::fprintf(stderr, "%s\n", m.fatalMsg.c_str()); return 2; }
        const auto t0 = std::chrono::steady_clock::now();
        while (m.instr < maxInstr && !m.fatal)
        {
            uint64_t n = std::min<uint64_t>(512, maxInstr - m.instr);
            if (!m.stepArm(n)) break;
        }
        const auto t1 = std::chrono::steady_clock::now();
        const double secs = std::chrono::duration<double>(t1 - t0).count();
        m.writeTranscript(outdir + "/transcript_pass1.txt");
        std::ofstream sp(outdir + "/speed_pass1.txt");
        sp << "arm_instr=" << m.instr << "\nwall_seconds=" << secs << "\n"
           << "instr_per_second=" << (m.instr / secs) << "\n"
           << "transactions=" << m.txns.size() << "\nwords=" << m.totalWords << "\n";
        std::printf("[pass1] instr=%llu t=%.2fs %.2f M instr/s txns=%zu fatal=%d %s\n",
                    (unsigned long long)m.instr, secs, m.instr / secs / 1e6,
                    m.txns.size(), m.fatal ? 1 : 0, m.fatalMsg.c_str());
        m.destroy();
        return m.fatal ? 1 : 0;
    }

    // ---- rt (step 3) ----
    if (mode == "rt")
    {
        ArmMachine m;
        DspMachine d;
        m.realDsp = true;
        m.adcVal[7] = g_ain7;                 // Option C11: the SW9 A.I.R. switch position
        m.dsp = &d;
        g_arm = &m;
        g_dspm = &d;
        if (!m.init(decoded)) { std::fprintf(stderr, "%s\n", m.fatalMsg.c_str()); return 2; }
        m.installAudio();
        if (g_periphTrace) g_periphTraceEnabled = true;
        applyCoreSwitches();

        RtShared sh;
        {
            // R2's window has to be larger than one ARM slice, or an ARM that ran a slice would
            // wait for a DSP that can never pass its own limit (R1 stops it at T_arm)
            uint64_t ahead = static_cast<uint64_t>(rtAheadMs * 1e-3 * 1e8);
            const uint64_t minAhead = armClockCycles(rtArmSlice) * 2 + 2 * kDspCyclesPerFrame;
            if (ahead < minAhead)
            {
                std::fprintf(stderr, "[rt] --rt-ahead-ms %.3f is below two ARM slices; using %llu DSP cycles (%.3f ms)\n",
                             rtAheadMs, (unsigned long long)minAhead, double(minAhead) / 1e5);
                ahead = minAhead;
            }
            sh.aheadCycles.store(ahead);   // L, in DSP cycles
        }
        RtDsp rt;
        rt.dsp = &d;
        rt.arm = &m;
        rt.sh = &sh;
        rt.blockFrames = rtBlockFrames;
        RtDsp::s_instance = &rt;
        m.rt = &sh;
        g_rtShared = &sh;
        m.audioIn.reserve(1 << 21);
        m.audioOut.reserve(1 << 21);

        d.dsp.setInterpreterMode(true);             // bootstrap on the interpreter (see performRequest)
        if (COSIM_HAVE_JIT) d.dsp.clearOpcodeCache();
        std::fprintf(stderr, "[rt] DSP engine: %s; audio blocks %u frames, lead window %.1f ms "
                     "(%llu DSP cycles), ARM slice %llu instructions\n",
                     COSIM_HAVE_JIT ? "JIT" : "interpreter (core built with DSP56K_FORCE_INTERPRETER)",
                     rtBlockFrames, rtAheadMs, (unsigned long long)sh.aheadCycles.load(),
                     (unsigned long long)rtArmSlice);

        const auto tStart = std::chrono::steady_clock::now();
        const double armCpu0 = threadCpuSeconds();
        // the interpreter (and only the interpreter) calls this before every instruction
        dsp56k::g_hostService = &RtDsp::hostServiceThunk;
        std::thread dspThread([&rt] { rt.run(); });

        const uint64_t framesAfterSettle = static_cast<uint64_t>(seconds * kSampleRate);
        size_t nextEvent = 0;
        uint64_t nextSettleCheck = 0;
        bool capHit = false, fatal = false;
        // the lead of each clock over the other, over the whole run (the criteria of step 1)
        int64_t leadMax = 0, leadMin = 0;       // T_arm - T_dsp, DSP cycles (positive: ARM leads)
        uint64_t slices = 0;

        while (true)
        {
            // R2: do not start a slice that would take the ARM further than L ahead
            m.rtPaceWait(armSliceCycles(rtArmSlice), sh.aheadCycles.load(std::memory_order_relaxed));
            {
                const auto w0 = std::chrono::steady_clock::now();
                if (!m.stepArm(rtArmSlice)) { fatal = true; break; }
                m.rtStepWall += std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
            }
            ++slices;
            // publish T_arm (the DSP's run limit and the time of the ARM's DSP accesses)
            m.rtPublishClock();
            // the player of the audio block handover (step 3)
            {
                const auto w0 = std::chrono::steady_clock::now();
                m.audioHandover.drain(m.audioOut, m.audioOutR);
                m.rtDrainWall += std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
            }

            {
                const int64_t lead = static_cast<int64_t>(armClockCycles(m.armCycles)) -
                                     static_cast<int64_t>(sh.tDsp.load(std::memory_order_acquire));
                if (lead > leadMax) leadMax = lead;
                if (lead < leadMin) leadMin = lead;
            }

            const uint64_t frames = sh.frames.load(std::memory_order_acquire);
            if (!m.settled)
            {
                if (m.instr >= nextSettleCheck)
                {
                    if (m.settledNow())
                    {
                        m.settled = true;
                        m.settleInstr = m.instr;
                        m.settleFrame = frames;
                        m.settleDspInstr = d.dsp.getInstructionCounter();
                        m.settleWallSeconds = std::chrono::duration<double>(
                            std::chrono::steady_clock::now() - tStart).count();
                        m.startWindow();
                        m.dumpFrame = g_dumpXAtFrame ? g_dumpXAtFrame : (m.settleFrame + static_cast<uint64_t>(kSampleRate));
                        if (controls) m.scheduleEvents(m.settleFrame);
                        clockEvent("settle", "rt");
                        std::fprintf(stderr, "[settle] ARM instr=%llu DSP frame=%llu (%.2f s of audio)\n",
                                     (unsigned long long)m.settleInstr,
                                     (unsigned long long)m.settleFrame,
                                     double(m.settleFrame) / kSampleRate);
                    }
                    nextSettleCheck = m.instr + (g_armClock ? 20000ull : 500000ull);
                }
            }
            else
            {
                while (nextEvent < m.events.size() && m.events[nextEvent].frame <= frames)
                    m.applyEvent(nextEvent++);
                if (frames >= m.settleFrame + framesAfterSettle) break;
            }
            if (m.instr > maxInstr) { capHit = true; break; }

            if (rtDebug && (slices & 0x3FFF) == 0)
            {
                uint8_t modeByte = 0;
                uc_mem_read(m.uc, 0x400023CA, &modeByte, 1);
                uint8_t splash = 0;
                uc_mem_read(m.uc, 0x400020A0, &splash, 1);
                std::fprintf(stderr, "[rtprog] arm_instr=%llu arm_pc=0x%X dsp_pc=0x%X frames=%llu "
                             "irq=%llu uiMode=%u tick=%u t_arm=%llu t_dsp=%llu\n",
                             (unsigned long long)m.instr, m.pcOf(),
                             sh.dspPc.load(std::memory_order_relaxed),
                             (unsigned long long)frames,
                             (unsigned long long)m.irqDelivered,
                             static_cast<unsigned>(modeByte), static_cast<unsigned>(splash),
                             (unsigned long long)armClockCycles(m.armCycles),
                             (unsigned long long)sh.tDsp.load(std::memory_order_relaxed));
            }
        }

        sh.stop.store(true);
        rtNotify(sh.mtx, sh.cvDsp);
        rtNotify(sh.mtx, sh.cvArm);
        dspThread.join();
        dsp56k::g_hostService = nullptr;
        g_rtShared = nullptr;
        g_arm = nullptr;
        g_dspm = nullptr;
        m.audioHandover.drain(m.audioOut, m.audioOutR);   // whatever is left in the queue

        const double totalSecs = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - tStart).count();
        const double armCpu = threadCpuSeconds() - armCpu0;
        if (fatal) { std::fprintf(stderr, "rt failed: %s\n", m.fatalMsg.c_str()); return 1; }

        m.writeCsv(outdir + "/audio.csv");
        if (g_analogLegacy) m.writeWav(outdir + "/out.wav", m.audioOut);
        else m.writeWavStereo(outdir + "/out.wav", m.audioOut, m.audioOutR);
        m.writeWav(outdir + "/in.wav", m.audioIn);
        m.writeTranscript(outdir + "/transcript_cosim.txt");
        {
            const double audioSecs = rt.frames / kSampleRate;
            const double armSecs = armSecondsOf(m.armCycles);
            std::ofstream f(outdir + "/summary_rt.txt");
            f << "== Option C6 threaded mode (--rt): one emulated clock ==\n";
            f << "DSP engine: " << (COSIM_HAVE_JIT ? "JIT (core built without DSP56K_FORCE_INTERPRETER)"
                                                  : "interpreter (FORCE_INTERPRETER build)") << "\n";
            f << "clock: T in DSP cycles since power-on (100 MHz); T_arm = ARM instructions * 100 / N,\n";
            f << "       T_dsp = idle cycles + the DSP cycle counter; the DSP's clock advances while it\n";
            f << "       waits in its boot ROM (idle), which in --cosim is the ARM's clock in that phase.\n";
            f << "R1: the DSP runs while T_dsp < T_arm and stops at the peripheral service point; R2:\n";
            f << "    the ARM leads by at most " << rtAheadMs << " ms (" << sh.aheadCycles.load() << " DSP cycles).\n";
            f << "rendezvous: every ARM SPI word exchange and every HREQ sample is published with T_arm,\n";
            f << "            performed by the DSP thread once it has reached T_arm (step 2).\n";
            f << "ARM: " << g_armMips << " MIPS, slice " << rtArmSlice << " instructions, " << slices << " slices\n";
            f << "audio blocks: " << rtBlockFrames << " frames, " << rt.blocks << " produced, "
              << m.audioHandover.consumed << " played, queue max depth "
              << m.audioHandover.maxDepth << " of " << m.audioHandover.capacity << "\n";
            f << "ARM thread: wall " << totalSecs << " s, CPU " << armCpu << " s -> "
              << (100.0 * armCpu / (totalSecs > 0 ? totalSecs : 1)) << " % of one core\n";
            f << "DSP thread: wall " << rt.wall << " s, CPU " << rt.cpu << " s -> "
              << (100.0 * rt.cpu / (rt.wall > 0 ? rt.wall : 1)) << " % of one core\n";
            f << "DSP instructions " << d.dsp.getInstructionCounter() << " ; peripheral service calls "
              << rt.serviceCalls << " (host service " << rt.hostServiceCalls << ") ; words taken "
              << rt.wordsTaken << "\n";
            f << "DSP frames " << rt.frames << " (" << audioSecs << " s at " << kSampleRate << " Hz)\n";
            f << "DSP cycles " << d.dsp.getCycles() << " (" << (double(d.dsp.getCycles()) / 1e8)
              << " s at 100 MHz); cycles per audio frame "
              << (rt.frames ? double(d.dsp.getCycles()) / double(rt.frames) : 0.0) << "\n";
            f << "ARM clock: " << (g_armClock ? "cycle model (--arm-clock)" : "one instruction = one CCLK (--arm-mips)")
              << ", CCLK " << (g_armHz / 1e6) << " MHz, PCLK " << (g_pclkHz / 1e6) << " MHz\n";
            f << "effective ARM rate: " << (double(m.instr) / (armSecs > 0 ? armSecs : 1) / 1e6) << " MIPS ("
              << m.instr << " instructions, " << ((double)(m.armCycles) / double(m.instr > 0 ? m.instr : 1))
              << " CCLK per instruction)\n";
            f << "emulated seconds: audio " << audioSecs << " ; ARM clock " << armSecs
              << " ; DSP clock " << (double(rt.tDspNow()) / 1e8) << "\n";
            f << "REAL-TIME FACTOR (audio seconds / wall seconds): " << (audioSecs / totalSecs)
              << " ; (ARM seconds / wall seconds): " << (armSecs / totalSecs) << "\n";
            f << "lead T_arm - T_dsp over the run: min " << leadMin << " cycles ("
              << (double(leadMin) / 1e5) << " ms), max " << leadMax << " cycles ("
              << (double(leadMax) / 1e5) << " ms); window L = " << sh.aheadCycles.load() << " cycles\n";
            f << "R1 stops: " << rt.parkCount << " parks, overshoot past T_arm max " << rt.overshootMax
              << " cycles, mean " << (rt.parkCount ? double(rt.overshootSum) / double(rt.parkCount) : 0.0)
              << " cycles; DSP parked wall " << (rt.parkWallUs / 1e6) << " s\n";
            f << "R2 waits: ARM waited " << m.rtArmWaits << " times, " << (m.rtArmWaitUs / 1e6)
              << " s wall\n";
            f << "wall profile (ARM side): uc_emu_start " << m.rtStepWall << " s, clock publish "
              << m.rtPublishWall << " s, R2 wait " << (m.rtArmWaitUs / 1e6) << " s, rendezvous wait "
              << m.rtRequestWall << " s, block drain " << m.rtDrainWall << " s; whole run "
              << totalSecs << " s\n";
            f << "wall profile (DSP side): exec+loop " << (rt.wall - (rt.parkWallUs / 1e6) - (rt.waitWorkUs / 1e6))
              << " s, park " << (rt.parkWallUs / 1e6) << " s (" << rt.parkCount << "), wait for work "
              << (rt.waitWorkUs / 1e6) << " s (" << rt.waitWorkCount << "); DSP thread wall "
              << rt.wall << " s\n";
            f << "rendezvous: " << m.rtRendezvous << " operations ("
              << (armSecs > 0 ? double(m.rtRendezvous) / armSecs : 0.0) << " per emulated second) in "
              << (m.rtRendezvousWaitUs / 1e6) << " s wall (ARM side); timeouts "
              << m.rtRendezvousTimeouts << "\n";
            f << "rendezvous error T_dsp(operation) - T_arm: max " << rt.rdvErrMax << " cycles, mean "
              << (rt.rdvCount ? double(rt.rdvErrSum) / double(rt.rdvCount) : 0.0) << " cycles over "
              << rt.rdvCount << " operations\n";
            f << "rendezvous error histogram (cycles): ";
            {
                size_t shown = 0;
                for (size_t b = 0; b < 130 && shown < 12; ++b)
                {
                    if (rt.rdvErrHist[b] == 0) continue;
                    ++shown;
                    f << (b == 129 ? 128 : b) << ":" << rt.rdvErrHist[b] << " ";
                }
            }
            f << "\n";
            f << "SHI exchanges while the core said not ready: " << rt.shiNotReady << "\n";
            // Option C14 step 2: the transfer-start samples (the read-answer framing)
            f << "transfer-start samples (SHI::peekTx): " << rt.peekOps << " ops; DSP cycles since the"
              << " previous exchange: min " << (rt.peekOps > 1 ? rt.peekGapMin : 0) << ", mean "
              << (rt.peekOps > 1 ? double(rt.peekGapSum) / double(rt.peekOps - 1) : 0.0)
              << ", max " << rt.peekGapMax << "; sampled while HTX was empty: " << rt.peekEmpty
              << "\n";
            f << "audio handover: " << m.audioHandover.framesProduced << " frames produced, "
              << m.audioHandover.framesConsumed << " played, overruns " << m.audioHandover.overruns
              << ", underruns " << m.audioHandover.underruns << "\n";
            f << "settle: ARM instr " << m.settleInstr << ", DSP frame " << m.settleFrame << "\n";
            f << "ARM instructions " << m.instr << " ; IRQs " << m.irqDelivered
              << " ; DSP words " << m.totalWords << " ; transactions " << m.txns.size() << "\n";
            f << "HREQ polls per word: words " << m.hreqWords << ", mean "
              << (m.hreqWords ? double(m.hreqPollsSum) / double(m.hreqWords) : 0.0)
              << ", max " << m.hreqPollsMax << " ; words over 2000 polls: " << m.hreqTimeouts
              << " (not-ready polls: " << m.hreqBusy << ")\n";
            f << "halt: " << (capHit ? "instruction cap" : "target audio length reached") << "\n";
            for (auto& b : m.bootLog) f << "boot: " << b << "\n";
        }
        writeClockEvents(outdir + "/clocks.txt");
        if (g_diagPacing)
        {
            std::ofstream fl(outdir + "/frames.csv");
            fl << "frame,cycle_delta,instr_delta,dsp_pc\n";
            for (auto& r : m.frameLog)
                fl << r[0] << "," << r[1] << "," << r[2] << ",0x" << std::hex << r[3] << std::dec << "\n";
        }
        // the same table the --cosim runs write (frame period, ISRs, control events)
        m.writeSummary(outdir + "/summary.txt", "rt", armCpu, rt.cpu, d.dsp.getInstructionCounter(),
                       d.dsp.getCycles());
        std::printf("[rt] frames=%llu (%.2f s) arm_instr=%llu dsp_instr=%llu wall=%.2fs rtf=%.3f settled=%d\n",
                    (unsigned long long)rt.frames, rt.frames / kSampleRate,
                    (unsigned long long)m.instr, (unsigned long long)d.dsp.getInstructionCounter(), totalSecs,
                    (rt.frames / kSampleRate) / totalSecs, m.settled ? 1 : 0);
        m.destroy();
        return m.settled ? 0 : 1;
    }

    // ---- cosim ----
    ArmMachine m;
    DspMachine dspm;
    m.realDsp = true;
    m.adcVal[7] = g_ain7;                     // Option C11: the SW9 A.I.R. switch position
    m.dsp = &dspm;
    g_arm = &m;
    g_dspm = &dspm;
    if (!m.init(decoded)) { std::fprintf(stderr, "%s\n", m.fatalMsg.c_str()); return 2; }
    m.installAudio();
    if (g_periphTrace) g_periphTraceEnabled = true;
    // Option C4 switches: ESAI paced in cycles during long interrupts and the interrupt
    // priority model, both ON by default in the co-simulation (see patches/core-patches.diff)
    applyCoreSwitches();
    // The lockstep reference runs the interpreter even when the core has the JIT
    // compiled in (patches/core-patches.diff makes the interpreted path identical in
    // both builds). In an interpreter-only build this is a no-op.
    dspm.dsp.setInterpreterMode(true);
    dsp56k::g_hostService = &hostService;
    reloadSourceLockstep(&m, &dspm);      // Option C20: the reload window's clock and frames

    const double wallCap = wallCapSeconds;
    const auto tStart = std::chrono::steady_clock::now();
    bool dspMode = false;             // DSP loop drives the ARM
    uint64_t nextReport = 20000000ull;
    uint64_t nextSettleCheck = 0;
    size_t nextEvent = 0;
    bool capHit = false, wallHit = false;
    uint64_t wallTick = 0;
    const uint64_t framesAfterSettle = static_cast<uint64_t>(seconds * kSampleRate);

    m.phaseBegin("boot");
    while (!m.fatal)
    {
        // Option C9: a RESET_DSP the ARM asserted inside a Unicorn callback is performed here,
        // between DSP instructions (never inside exec(), whose fetch would use the new PC).
        if (dspm.resetPending.exchange(false, std::memory_order_acq_rel))
        {
            const uint64_t armCclkWas = m.armCycles, dspCycWas = dspm.dsp.getCycles();
            dspm.resetDsp();
            if (dspMode)
            {
                g_dspModeArmInstr += armCclkWas - g_armBaseCclk;
                g_dspModeCycles += dspCycWas - g_armBaseCycles;
                dspMode = false;
                g_armFromDsp = false;
            }
            ++m.dspResets;
        }
        if (!dspMode)
        {
            // No DSP program in P memory (power-on, or the init blob's jmp
            // $FF0000 put the DSP back in its bootstrap ROM): the ARM advances
            // in 512-instruction slices and the words go to the bootstrap FSM.
            if (!m.stepArm(512)) break;
            // Option C6 step 1: while the harness runs no DSP code, the DSP's clock is the
            // ARM's - the time it spends in its boot ROM waiting for host words. The --rt
            // path keeps the same phase through RtShared::dspIdleClock (the ARM publishes
            // T_dsp until the engine program is loaded).
            {
                const uint64_t tArm = armClockCycles(m.armCycles);
                g_dspIdleCycles = tArm > dspm.dsp.getCycles() ? tArm - dspm.dsp.getCycles() : 0;
            }
            if (m.releaseLogged && !m.phases.empty() && m.phases.back().name == "boot") m.phaseBegin("splash");
            if (dspm.programLoaded && dspm.pc() < kProgRamWords)
            {
                dspMode = true;
                ++m.dspModeEntries;
                g_armBaseCycles = dspm.dsp.getCycles();
                g_armBaseCclk = m.armCycles;
                g_armFromDsp = true;
                std::fprintf(stderr, "[sched] DSP loop takes over at ARM instr=%llu PC=0x%X cycles=%llu\n",
                             (unsigned long long)m.instr, static_cast<unsigned>(dspm.pc()),
                             (unsigned long long)g_armBaseCycles);
            }
        }
        else
        {
            /*	Option C14 Step 1 (d): observe the read handler's answer write (P:0x72) as it
                happens. The interpreter reports the PC of the instruction it just executed, so
                the DSP-side comparison is taken on the DSP's own state at that instruction.
            */
            const uint32_t pcBefore = dspm.pc();
            dspm.step();      // one interpreted DSP instruction; g_hostService advances the ARM
            if (!g_answerCheckPath.empty() && pcBefore == ArmMachine::kAnswerWritePc)
                m.observeDspAnswer(dspm.pc());
            if (g_hostServiceCalls == 0 && dspm.instructions > 200000)
            {
                // A DSP core built with the JIT never calls g_hostService (it is
                // only reached from execInterpreter), so the ARM would never run.
                m.fatal = true;
                m.fatalMsg = "DSP core runs the JIT: g_hostService is only called by the "
                             "interpreter, build with DSP56K_FORCE_INTERPRETER=1";
                break;
            }
            if (dspm.pc() >= kProgRamWords)
            {
                // back in the boot ROM (the init blob's jmp $FF0000)
                dspMode = false;
                g_armFromDsp = false;
                g_dspModeArmInstr += m.armCycles - g_armBaseCclk;
                g_dspModeCycles += dspm.dsp.getCycles() - g_armBaseCycles;
                ++m.romReturns;
                std::fprintf(stderr, "[sched] back to the boot ROM at ARM instr=%llu PC=0x%X\n",
                             (unsigned long long)m.instr, static_cast<unsigned>(dspm.pc()));
            }
        }
        // brief C2 item 7: the ESAI clock starts the moment the variant enables
        // TE/RE, not at "audio start"
        if (!dspm.esaiStarted &&
            (dspm.periph.getEsai().hasEnabledTransmitters() ||
             dspm.periph.getEsai().hasEnabledReceivers()))
        {
            dspm.enableEsaiClock();
            dspm.esaiStarted = true;
            m.esaiStartFrame = m.audioFrames;
            clockEvent("esai_start", "cosim");
            std::fprintf(stderr, "[esai] clock started at ARM instr=%llu DSP PC=0x%X frame=%llu\n",
                         (unsigned long long)m.instr, static_cast<unsigned>(dspm.pc()),
                         (unsigned long long)m.audioFrames);
        }
        if (!m.settled)
        {
            if (m.instr >= nextSettleCheck)
            {
                if (m.settledNow())
                {
                    m.settled = true;
                    m.settleInstr = m.instr;
                    m.settleFrame = m.audioFrames;
                    m.settleDspInstr = dspm.instructions;
                    m.settleWallSeconds = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - tStart).count();
                    if (g_diagPacing) g_esaiClockTraceRemaining = 12;   // ESAI clock decisions
                    if (g_clockResetAtSettle) dspm.periph.getEsaiClock().restartClock();
                    m.startWindow();
                    m.dumpFrame = g_dumpXAtFrame ? g_dumpXAtFrame : (m.settleFrame + static_cast<uint64_t>(kSampleRate));
                    m.phaseEnd();
                    m.phaseBegin("steady");
                    if (controls) m.scheduleEvents(m.audioFrames);
                    clockEvent("settle", "cosim");
                    std::fprintf(stderr, "[settle] ARM instr=%llu audio frame=%llu (%.2f s of audio)\n",
                                 (unsigned long long)m.settleInstr,
                                 (unsigned long long)m.settleFrame,
                                 double(m.settleFrame) / kSampleRate);
                    if (g_armClock)
                        std::fprintf(stderr, "[settle] clocks: armCycles=%llu (%.4f s) dspCycles=%llu "
                                     "(%.4f s) idle=%llu t_arm=%.4f s t_dsp=%.4f s\n",
                                     (unsigned long long)m.armCycles, armSecondsOf(m.armCycles),
                                     (unsigned long long)dspm.dsp.getCycles(),
                                     double(dspm.dsp.getCycles()) / 1e8,
                                     (unsigned long long)g_dspIdleCycles,
                                     double(armClockCycles(m.armCycles)) / 1e8,
                                     double(g_dspIdleCycles + dspm.dsp.getCycles()) / 1e8);
                }
                nextSettleCheck = m.instr + (g_armClock ? 20000ull : 500000ull);
            }
        }
        else
        {
            while (nextEvent < m.events.size() && m.events[nextEvent].frame <= m.audioFrames)
            {
                const bool midi = m.events[nextEvent].kind == 2 ||
                                  m.events[nextEvent].what.find("MIDI") != std::string::npos;
                m.applyEvent(nextEvent++);
                if (midi && !m.pcWinDone)
                {
                    m.pcWinDone = true;
                    m.pcWinActive = true;
                    m.pcWinInstr0 = m.instr;
                    m.pcWinCycles0 = m.armCycles;
                    m.pcWinEndFrame = m.audioFrames + static_cast<uint64_t>(kSampleRate / 10);
                }
            }
            if (m.pcWinActive && m.audioFrames >= m.pcWinEndFrame)
            {
                m.pcWinActive = false;
                m.pcWinInstr = m.instr - m.pcWinInstr0;
                m.pcWinCycles = m.armCycles - m.pcWinCycles0;
            }
            if (m.audioFrames >= m.settleFrame + framesAfterSettle) break;
        }
        ++g_loopIterations;
        // Option C9: heartbeat for the program-37 diagnosis (--heartbeat)
        if (g_heartbeat && (++hbTick & 0x3F) == 0)
        {
            std::fprintf(stderr, "[hb] instr=%llu arm_pc=0x%08X dsp_pc=0x%X frames=%llu words=%llu "
                                 "dspmode=%d irq=%llu dsp_instr=%llu\n",
                         (unsigned long long)m.instr, m.pcOf(), static_cast<unsigned>(dspm.pc()),
                         (unsigned long long)m.audioFrames, (unsigned long long)m.totalWords,
                         dspMode ? 1 : 0, (unsigned long long)m.irqDelivered,
                         (unsigned long long)dspm.instructions);
            std::fflush(stderr);
        }
        if (m.instr >= nextReport)
        {
            std::fflush(stderr);
            std::fprintf(stderr, "[prog] instr=%llu dsp_instr=%llu words=%llu frames=%llu settled=%d pc=0x%X\n",
                         (unsigned long long)m.instr, (unsigned long long)dspm.instructions,
                         (unsigned long long)m.totalWords, (unsigned long long)m.audioFrames,
                         m.settled ? 1 : 0, static_cast<unsigned>(dspm.pc()));
            nextReport += 20000000ull;
        }
        if (m.instr > maxInstr) { capHit = true; break; }
        if (wallCap > 0 && ((++wallTick & 0x3FFFF) == 0) &&
            std::chrono::duration<double>(std::chrono::steady_clock::now() - tStart).count() > wallCap)
        {
            wallHit = true;
            break;
        }
    }
    g_armFromDsp = false;
    dsp56k::g_hostService = nullptr;
    m.phaseEnd();
    if (dspMode)
    {
        g_dspModeArmInstr += m.armCycles - g_armBaseCclk;
        g_dspModeCycles += dspm.dsp.getCycles() - g_armBaseCycles;
    }
    const double totalSecs = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - tStart).count();
    if (m.fatal) { std::fprintf(stderr, "cosim failed: %s\n", m.fatalMsg.c_str()); return 1; }

    std::fprintf(stderr, "[done] instr=%llu dsp_instr=%llu frames=%llu (%.2f s) settled=%d "
                 "cap=%d wall=%d wall_t=%.2f s\n",
                 (unsigned long long)m.instr, (unsigned long long)dspm.instructions,
                 (unsigned long long)m.audioFrames, double(m.audioFrames) / kSampleRate,
                 m.settled ? 1 : 0, capHit ? 1 : 0, wallHit ? 1 : 0, totalSecs);
    std::fflush(stderr);

    const double armSecs = m.armSeconds;
    const double dspSecs = totalSecs - armSecs;     // everything outside uc_emu_start
    m.writeCsv(outdir + "/audio.csv");
    if (g_analogLegacy) m.writeWav(outdir + "/out.wav", m.audioOut);
    else m.writeWavStereo(outdir + "/out.wav", m.audioOut, m.audioOutR);
    m.writeWav(outdir + "/in.wav", m.audioIn);
    m.writeTranscript(outdir + "/transcript_cosim.txt");
    if (!g_answerCheckPath.empty()) m.writeAnswers(g_answerCheckPath);
    if (g_diagPacing)
    {
        std::ofstream fl(outdir + "/frames.csv");
        fl << "frame,cycle_delta,instr_delta,dsp_pc\n";
        for (auto& r : m.frameLog)
            fl << r[0] << "," << r[1] << "," << r[2] << ",0x" << std::hex << r[3] << std::dec << "\n";
    }
    if (g_periphTrace)
    {
        std::ofstream pf(outdir + "/ptrace.csv");
        pf << "addr,reads,writes,lastRead,lastWrite\n";
        std::vector<std::pair<TWord, PeriphTraceStat>> v(g_periphTraceStats.begin(), g_periphTraceStats.end());
        std::sort(v.begin(), v.end(), [](const auto& a, const auto& b)
                  { return (a.second.reads + a.second.writes) > (b.second.reads + b.second.writes); });
        for (size_t i = 0; i < v.size() && i < 60; ++i)
            pf << "0x" << std::hex << v[i].first << std::dec << "," << v[i].second.reads << ","
               << v[i].second.writes << ",0x" << std::hex << v[i].second.lastRead << ",0x"
               << v[i].second.lastWrite << std::dec << "\n";
    }
    {
        std::ofstream sp(outdir + "/speed_cosim.txt");
        sp << "arm_instr_total=" << m.instr << "\n";
        sp << "dsp_instr_total=" << dspm.instructions << "\n";
        sp << "dsp_cycles_total=" << dspm.dsp.getCycles() << "\n";
        sp << "frames=" << m.audioFrames << "\n";
        sp << "audio_seconds=" << (m.audioFrames / kSampleRate) << "\n";
        sp << "settle_frame=" << m.settleFrame << "\n";
    sp << "settle_wall_seconds=" << m.settleWallSeconds << "\n";
    sp << "settle_dsp_instr=" << m.settleDspInstr << "\n";
        sp << "esai_start_frame=" << m.esaiStartFrame << "\n";
        sp << "wall_total_seconds=" << totalSecs << "\n";
        sp << "wall_arm_seconds=" << armSecs << "\n";
        sp << "wall_dsp_seconds=" << dspSecs << "\n";
        sp << "speed_x_realtime=" << ((m.audioFrames / kSampleRate) / totalSecs) << "\n";
        sp << "arm_instr_per_second=" << (m.instr / (armSecs > 0 ? armSecs : 1)) << "\n";
        sp << "dsp_instr_per_second=" << (dspm.instructions / (dspSecs > 0 ? dspSecs : 1)) << "\n";
        sp << "dsp_cycles_per_second=" << (dspm.dsp.getCycles() / (dspSecs > 0 ? dspSecs : 1)) << "\n";
        sp << "reentry_violations=" << g_reentryViolations << "\n";
    }
    writeClockEvents(outdir + "/clocks.txt");
    m.writeSummary(outdir + "/summary.txt", "cosim", armSecs, dspSecs, dspm.instructions,
                   dspm.dsp.getCycles());
    std::printf("[cosim] instr=%llu settled=%d settle_frame=%llu audio_frames=%llu "
                "dsp_instr=%llu wall=%.2fs fatal=%d %s\n",
                (unsigned long long)m.instr, m.settled ? 1 : 0,
                (unsigned long long)m.settleFrame, (unsigned long long)m.audioFrames,
                (unsigned long long)dspm.instructions, totalSecs,
                m.fatal ? 1 : 0, m.fatalMsg.c_str());
    dumpRamEnv(m);
    m.destroy();
    return (m.fatal || !m.settled) ? 1 : 0;
}
#endif  // !PODSCHEME_ENGINE




