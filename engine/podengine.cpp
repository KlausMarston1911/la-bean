// Option C9 Step 2: PodEngine -- the headless engine library.
//
// This file compiles the co-simulator's machinery (cosim/main.cpp, the C6/C9 scheduler with
// the thread rules of REVIEW_OPTION_C9a) into the library translation unit, and adds the
// engine's own layer: the audio rings, the resamplers, the panel decode, the flash image and
// the host-facing API of engine/podengine.h. cosim/main.cpp has a single source of truth for
// the ARM/DSP scheduling: --rt and the engine run the same code.
#define PODSCHEME_ENGINE 1
#include "../cosim/main.cpp"

#include "podengine.h"
#include "poddecode.h"
#include "podresample.h"
#include "podring.h"
#include "podanalog.h"
#include "podalloc.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <deque>

#ifdef _WIN32
#include <mmsystem.h>       // timeBeginPeriod: the C++ wait/sleep resolution is 15.6 ms otherwise
#include <avrt.h>           // C40: the "Pro Audio" thread class
#endif

namespace pod
{

// C40: the emulation threads join Windows' "Pro Audio" class (MMCSS), like a DAW's own audio
// threads. With an ordinary high priority Windows paused the DSP thread for up to 30 ms and more
// when every core was busy (measured with hosttest --ring-margin, RM_LOAD).
struct ProAudioThread
{
#ifdef _WIN32
    HANDLE h = nullptr;
    explicit ProAudioThread(int who)                    // 1 = the DSP thread, 2 = the ARM thread
    {
        int use = 3;
        if (const char* s = std::getenv("PODSCHEME_PRO_AUDIO")) use = std::atoi(s);      // tests: a bit per thread
        if ((use & who) == 0) return;
        DWORD task = 0;
        h = AvSetMmThreadCharacteristicsW(L"Pro Audio", &task);
        if (h != nullptr) AvSetMmThreadPriority(h, who == 1 ? AVRT_PRIORITY_HIGH : AVRT_PRIORITY_NORMAL);
        else std::fprintf(stderr, "[engine] no Pro Audio class for thread %d (error %lu)\n", who, GetLastError());
    }
    ~ProAudioThread() { if (h != nullptr) AvRevertMmThreadCharacteristics(h); }
#else
    explicit ProAudioThread(int) {}
#endif
    ProAudioThread(const ProAudioThread&) = delete;
    ProAudioThread& operator=(const ProAudioThread&) = delete;
};

const char* const kLedNames[8] = {
    "MANUAL", "AMP", "SAVE", "TUNER", "NOISE GATE", "TAP HOLD", "TUNER <", "TUNER >"
};

// The patch area: schematic sheet 1 lists four patch devices at 0x80065000+0x14000,
// 0x80079000 (2 sectors), 0x8007B000 (4) and 0x8007D000 (2); their union is the 26 sectors
// 0x80065000..0x8007EFFF that the firmware's factory reset erases and SAVE writes into
// (cosim/OPTION_C8_REPORT.md, "The patch area").
static constexpr uint32_t kPatchBase = 0x80065000;
static constexpr uint32_t kPatchSize = 0x1A000;      // 26 * 4 KB

// Option C12: the DSP's emulated clock and the offset the ARM thread keeps behind it. O = 2 ms
// is the C6 lead window in the other direction: large enough that an ARM operation's DSP time
// (T_arm + O, see ArmMachine::rtRequest) stays behind the DSP through a burst of protocol
// words, small enough that a control change reaches the audio within a few milliseconds of the
// firmware issuing it. The report measures the actual distribution.
static constexpr double kDspHz = 100e6;
static constexpr double kArmOffsetMs = 2.0;
// C39: the shortest press and the shortest gap a panel switch gets, in the emulated unit's time.
// Measured (hosttest --tap-bursts, PODSCHEME_BUTTON_MIN): the firmware needs about 50 ms from one
// press to the next (24 + 24 loses taps, 26 + 26 and 20 + 30 do not) and about 20 ms of press.
static constexpr double kMinPressMs = 30.0, kMinGapMs = 30.0;

static double nowSeconds()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// ---------------------------------------------------------------- 7-segment decode
// Segment bit order: bit0=a, bit1=b, bit2=c, bit3=d, bit4=e, bit5=f, bit6=g, bit7=DP.
static char segToChar(uint8_t _s)
{
    switch (_s & 0x7F)
    {
    case 0x3F: return '0';
    case 0x06: return '1';
    case 0x5B: return '2';
    case 0x4F: return '3';
    case 0x66: return '4';
    case 0x6D: return '5';
    case 0x7D: return '6';
    case 0x07: return '7';
    case 0x7F: return '8';
    case 0x6F: return '9';
    case 0x67: return '9';                 // the POD's own 9 has no bottom bar (C63)
    case 0x73: return 'P';
    case 0x5C: return 'o';
    case 0x5E: return 'd';
    case 0x78: return 't';
    case 0x77: return 'A';
    case 0x7C: return 'b';
    case 0x39: return 'C';
    case 0x79: return 'E';
    case 0x71: return 'F';
    case 0x76: return 'H';
    case 0x38: return 'L';
    case 0x54: return 'n';
    case 0x50: return 'r';
    case 0x3E: return 'U';
    case 0x6E: return 'y';
    case 0x40: return '-';
    case 0x00: return ' ';
    default:   return '?';
    }
}

// Option C13 Step 1: a fixed first-in-first-out queue of host-rate samples. It was a
// std::deque<float>, whose push_back allocated (a 16-byte map node every so often) inside the
// host's audio callback. The queue never holds more than a block plus the up-converter's
// priming, so a fixed vector with head/tail is enough and allocates nothing after prepare().
struct FloatFifo
{
    void init(size_t _cap)
    {
        buf.assign(_cap + 1, 0.0f);     // one slot stays empty (head == tail means empty)
        head = tail = 0;
    }
    size_t size() const { return tail >= head ? tail - head : buf.size() - head + tail; }
    bool empty() const { return head == tail; }
    void clear() { head = tail = 0; }
    float front() const { return buf[head]; }
    void pop_front()
    {
        if (head == tail) return;
        head = (head + 1) % buf.size();
    }
    bool push_back(float _v)
    {
        const size_t next = (tail + 1) % buf.size();
        if (next == head) return false;         // full: the caller counts it as an overrun
        buf[tail] = _v;
        tail = next;
        return true;
    }
    std::vector<float> buf;
    size_t head = 0, tail = 0;
};

// ---------------------------------------------------------------- the engine
// Option C15 Step 3: the codec's two input slots travel as one element. Two separate rings
// could be read out of step - a read that succeeded on one and failed on the other shifted the
// pair permanently - so the pair is written and read as a unit.
struct InPair { float clean = 0.0f, hot = 0.0f; };

// Option C20: defined after the Impl struct (it reads that struct's counters)
static void reloadSourceEngine(PodEngine::Impl* _impl);

struct PodEngine::Impl
{
    // configuration / image
    std::vector<uint8_t> image;
    int maxBlock = 128;
    double configuredRate = 48000.0;            // the host rate the converters were built for

    // machines
    ArmMachine arm;
    DspMachine dsp;
    RtShared sh;
    RtDsp* rt = nullptr;
    RtEngineAudio engineAudio;

    // threads
    std::thread armThread;
    std::thread dspThread;
    std::atomic<bool> running{false};
    std::atomic<bool> started{false};

    // audio rings (engine rate, 31.25 kHz) and resamplers
    // Option C11: the codec has two input slots (clean, hot) and two output channels (L, R).
    // Option C15 Step 3: ONE ring of (clean, hot) pairs. Two separate rings could be read out of
    // step - a read that succeeded on one and failed on the other shifted the pair permanently -
    // so the pair travels together and is read as a unit.
    SpscRing<InPair> inRing;
    SpscRing<float> outRing, outRingR;
    std::vector<InPair> pairScratch;
    Resampler down, downHot, up, upR;
    std::vector<float> downBuf, downBufHot, engBuf, upBuf, upBufR;
    FloatFifo hostOut, hostOutR;               // host-rate samples not yet consumed
    // Option C11: the analog I/O model at the host rate (the shelf runs before the
    // down-converter, the output stage after the up-converter; see engine/podanalog.h)
    AnalogInput analogIn;
    // Option C25: the 7.5 kHz split - the input lift on both codec slots (after the
    // down-converters, before the DSP) and the low-pass on the DSP's output word (before the
    // up-converter). Off with POD_SPLIT_LEGACY=1 (engine/podanalog.h).
    pod::SplitModel split;
    // Option C21: the model-rate samples that went through the input clamp (for its counters)
    uint64_t clipSamples = 0;
    // Option C13 Step 4.2: the output's DC block (see podanalog.h); reset with the analog model
    pod::DcBlocker dcL, dcR;
    std::atomic<double> trimDb{0.0};
    std::atomic<double> masterVol{10.0};
    std::atomic<bool> analogLegacy{false};
    double outGainNow = 1.0;                   // host thread only (smoothed)
    std::atomic<size_t> paceHigh{192};         // engine samples the ARM may run ahead with
    // Export-latency fix (Claude, 2026-12-04): a prepare() on a RUNNING engine that changes
    // paceHigh changes the reported latency, so the real delay must change by the same amount.
    // > 0: engine samples of silence pumpOut() still owes the output; < 0: samples it still has
    // to skip from the output ring. FL re-prepares with large blocks for an export: the report
    // rose to ~257 ms while the audio stayed at ~9.5 ms, and FL's PDC put the track ~0.25 s early.
    std::atomic<int64_t> delayAdjust{0};
    // Export speed fix (Claude, 2026-12-04 17:30): the bounce's fill wait in pumpOut() is needed
    // ONCE after a re-prepare raised the target (to move the backlog into the output ring), not
    // on every block: on Windows each 2 ms poll sleeps ~15.6 ms, so a per-block wait made the
    // user's FL export run at about real time.
    std::atomic<bool> fillPending{false};
    // Export-latency fix, second half (DeepSeek, 2026-12-04): with an export's large block the
    // host can outrun the DSP, so the output ring was read half-filled and the bounce measured
    // 178.6 ms against a reported 257.5 ms. pumpOut()'s offline wait moves the input-ring backlog
    // into the ring before it reads (see pumpOut), which cannot change the total delay.
    // Option C12: the DSP is the clock master. paceHigh is the output ring's high-water mark:
    // the DSP thread produces until the ring holds that much and then waits for the host (see
    // dspMayRun/dspPaceWait). It is the engine's latency budget, set by prepare() from the
    // "Latency" parameter.
    // Option C10 Step 1: the input ring's target fill. C12: 0 - the DSP consumes the host's
    // input as it arrives (it is gated on it), so the input ring is only a block buffer now; a
    // primed fill would make the audio leave the engine that much later.
    size_t inFill = 0;                         // Option C12: no input priming (see above)
    std::atomic<uint64_t> inLowWater{~0ull};
    std::vector<float> inScratch;
    // Option C11: the two codec input slots at the host rate, before the down-converters
    std::vector<float> cleanScratch, hotScratch, engBufR;
    std::mutex paceMtx;
    std::condition_variable paceCv;

    // Option C10 Step 1: the start-up mute and the depth measurement of the ring
    std::atomic<bool> ready{false};            // process() may touch the buffers
    std::atomic<bool> muted{true};             // start-up: output silence, count apart
    std::atomic<double> muteEndedSec{-1.0};
    std::atomic<uint64_t> framesAtUnmute{0};
    std::atomic<uint64_t> lowWater{~0ull};     // min output-ring level after the mute lifted
    std::atomic<uint64_t> lowWaterFrame{0};
    // C40: see PodEngine::slackStats(). Written by the host's audio thread only.
    std::atomic<uint64_t> slackBehind[PodEngine::kSlackBins] = {}, slackLate[PodEngine::kSlackBins] = {};
    double slackLastStart = 0.0, slackLastMs = 0.0;
    static void slackCount(std::atomic<uint64_t>* bins, double ms)
    {
        const int b = std::min(PodEngine::kSlackBins - 1, static_cast<int>(std::max(0.0, ms) * 4.0));
        bins[b].store(bins[b].load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
    }
    std::atomic<uint64_t> underBefore{0};      // padded samples while muted
    std::atomic<uint64_t> underAfter{0};       // padded samples after the mute lifted
    std::atomic<uint64_t> underBlocksAfter{0};
    std::atomic<uint64_t> firstUnderAfter{~0ull};
    // production stalls (Step 1.3): written by the DSP thread, read by the host
    std::atomic<double> lastTxWall{0.0};
    std::atomic<uint64_t> lastTxSpi{0};
    uint64_t lastTxArm = 0, lastTxDsp = 0;     // DSP thread only
    std::atomic<uint32_t> armStatePub{0};      // what the ARM thread is doing (kArmState*)
    std::atomic<uint64_t> armSpiWordsPub{0};   // ARM->DSP protocol words, total
    std::atomic<double> armSliceMaxMs{0.0};    // the slowest stepArm() of the run
    std::atomic<uint64_t> armSliceMaxPc{0};
    std::atomic<double> rdvWallPub{0.0};       // ARM wall time waiting for the DSP (rendezvous)
    std::atomic<uint64_t> rdvOpsPub{0}, rdvTimeoutPub{0};
    // live CPU for the UI (published by each emulation thread's own loop)
    std::atomic<double> armCpuLive{0.0}, dspCpuLive{0.0};
    double dspCpuWall0 = 0.0, dspCpu0 = 0.0;   // DSP thread only
    uint64_t armLoopCount = 0;                 // ARM thread only
    std::mutex stallMtx;
    std::vector<StallEvent> stallLog;          // the 32 longest gaps after the mute lifted
    std::atomic<uint64_t> stallCountPub{0};

    // host-facing control (written by the host thread, read by the ARM/DSP threads)
    std::atomic<uint32_t> hostPressed{0};
    // C33 Step 1: the user's buttons and the HOLD gestures' buttons are separate masks; the
    // combined value above is what the emulated panel reads. A gesture on TAP must never
    // release a press the user is holding, and the other way round.
    std::atomic<uint32_t> userPressed{0}, gesturePressed{0};
    // C39: the user's presses are queued as edges and played by the ARM thread in the emulated
    // unit's own time. The host's clock cannot time them: a host that works in bursts (or a busy
    // PC) runs the emulation in jumps, and two edges 40 ms apart on the wall could be a millisecond
    // apart for the firmware, which then never saw the press (or the gap between two).
    // buttonEdges counts the edges asked for per panel switch (odd = down; any thread);
    // buttonPlayed counts the ones played (ARM thread). Nothing to overflow, nothing to allocate.
    static constexpr int kButtonScans = 32;
    std::atomic<uint32_t> buttonEdges[kButtonScans] = {};
    uint32_t buttonPlayed[kButtonScans] = {};
    uint64_t buttonEdgeAt[kButtonScans] = {};       // T_arm (DSP cycles) of the last edge played
    uint32_t buttonGestureSeen = 0;
    uint64_t buttonMinPress = 0, buttonMinGap = 0;  // DSP cycles
    void resetButtons()                             // before the threads start: only the state counts
    {
        double press = kMinPressMs, gap = kMinGapMs;
        if (const char* s = std::getenv("PODSCHEME_BUTTON_MIN")) std::sscanf(s, "%lf,%lf", &press, &gap);   // tests
        buttonMinPress = static_cast<uint64_t>(press * 1e-3 * kDspHz);
        buttonMinGap = static_cast<uint64_t>(gap * 1e-3 * kDspHz);
        uint32_t mask = 0;
        for (int b = 0; b < kButtonScans; ++b)
        {
            buttonPlayed[b] = buttonEdges[b].load(std::memory_order_acquire);
            if (buttonPlayed[b] & 1u) mask |= 1u << b;
            buttonEdgeAt[b] = 0;
        }
        userPressed.store(mask, std::memory_order_release);
        buttonGestureSeen = gesturePressed.load(std::memory_order_acquire);
        publishPressed();
    }
    void serviceButtons()                           // ARM thread, between slices
    {
        const uint64_t now = armClockCycles(arm.armCycles);
        const uint32_t gesture = gesturePressed.load(std::memory_order_acquire);
        const uint32_t moved = gesture ^ buttonGestureSeen;
        buttonGestureSeen = gesture;
        uint32_t mask = userPressed.load(std::memory_order_relaxed);
        const uint32_t before = mask;
        for (int b = 0; b < kButtonScans; ++b)
        {
            const uint32_t bit = 1u << b;
            if (moved & bit) buttonEdgeAt[b] = now;
            if (buttonPlayed[b] == buttonEdges[b].load(std::memory_order_acquire)) continue;
            if (gesture & bit) continue;            // a HOLD gesture owns this switch: play them after it
            const bool isDown = (buttonPlayed[b] & 1u) != 0;
            if (now - buttonEdgeAt[b] < (isDown ? buttonMinPress : buttonMinGap)) continue;
            ++buttonPlayed[b];
            buttonEdgeAt[b] = now;
            mask ^= bit;
        }
        if (mask != before)
        {
            userPressed.store(mask, std::memory_order_release);
            publishPressed();
        }
    }
    void publishPressed()
    {
        for (;;)
        {
            const uint32_t v = userPressed.load() | gesturePressed.load();
            hostPressed.store(v);
            if ((userPressed.load() | gesturePressed.load()) == v) break;
        }
    }
    std::atomic<uint32_t> hostKnob[2] = {{0}, {0}};
    // Option C11: ADC channel 7 is the rear SW9 A.I.R. Mode switch (0x3FF = DIRECT = A.I.R. on,
    // 0x000 = AMP); the default is the plain model's mid scale until setAnalog() says otherwise.
    std::atomic<uint32_t> hostAdc[8] = {{0x200}, {0x200}, {0x200}, {0x200},
                                        {0x200}, {0x200}, {0x200}, {0x200}};
    // the P3 jack-sense lines (P3.21 headphones, P3.22 guitar, P3.24/25 direct out L/R)
    std::atomic<uint32_t> hostJacks{0};

    // panel decode (written by the ARM thread, read by the host thread)
    std::atomic<uint32_t> panelSeg[3] = {{0}, {0}, {0}};
    std::atomic<uint32_t> panelLeds{0};
    std::atomic<uint64_t> panelFrame{0};

    // progress
    std::atomic<uint64_t> armInstrPub{0};
    std::atomic<uint64_t> flashOpsPub{0};
    std::atomic<uint64_t> framesPub{0};
    std::atomic<uint64_t> settleFramePub{0};
    std::atomic<bool> settledPub{false};
    std::atomic<uint64_t> inputDropped{0};
    // Input-ring backlog fix (2026-12-12, CONTEXT 7.4): the latency is constant only while every
    // gap in the output timeline is matched by a gap in the input. A host-side pad (the output ring
    // ran dry) or a DSP-side rx miss (a frame with no input) adds one sample of delay each;
    // latencyDebt counts them in engine samples, and the DSP thread (rx, the ring's consumer)
    // discards that much of the queued input. Before, the leftover input stayed queued (seen:
    // +10 ms after a 150 ms host stall) and the 20 ms trim dropped input nobody owed (-5.9 ms after
    // a 40 ms one) - and read the ring from the producer's thread.
    std::atomic<int64_t> latencyDebt{0};
    std::atomic<uint64_t> debtSkipped{0};          // input samples rx discarded for the debt
    double padAccEng = 0.0;                        // host thread: pads in engine samples, fractional
    // The backstop: in real time the audio in flight (input ring + output ring) equals the target
    // (measured: 269-270 of 270, whatever the DSP's lag, which only moves samples from one ring to
    // the other). A persistent excess - from any cause the debt did not see, e.g. an export's input
    // backlog carried into real time - becomes debt; a persistent shortfall is served as silence.
    int64_t flightMin = INT64_MAX, flightMax = INT64_MIN;   // host thread: this window's excess
    int flightBlocks = 0;
    std::atomic<uint64_t> flightExcessFixed{0}, flightShortFixed{0};
    std::atomic<uint64_t> inputUnderrunAfter{0};   // Option C15: rx starved AFTER the settle
    std::atomic<uint64_t> inputUnderFirst{~0ull}, inputUnderLast{0};   // where they happened
    std::atomic<uint64_t> convMismatch{0};         // Option C15: down/downHot produced unequal counts
    std::atomic<uint64_t> overrunSamples{0};
    std::atomic<uint64_t> inputUnderrunFrames{0};
    std::atomic<uint64_t> blocksPub{0};
    std::atomic<bool> fatalPub{false};
    std::string fatalMsg;
    // Option C13: the DSP thread's counters start one second of audio after the unmute (the
    // JIT's warm-up, see tx()); kAllocWarmFrames is that second at 31.25 kHz.
    static constexpr uint64_t kAllocWarmFrames = 31250;
    bool allocCountStarted = false;
    uint64_t allocDspWarm = 0;          // the DSP's allocations from the unmute to the warm-up
    uint64_t warmAllocsAtStart = 0;
    // Option C13: the diagnostic switches are read once at start(), not with std::getenv() on
    // the audio thread (getenv locks the CRT's environment block).
    bool dbgPace = false, dbgGate = false;
    bool dbgDebt = false;                          // POD_DBG_DEBT: the latency debt, every 131 ms
    // Option C11 Step 0: the offline render (processOffline)
    std::atomic<int> offlineWaiters{0};        // the DSP thread notifies pacing when set
    std::atomic<uint64_t> offlineWaits{0};
    std::atomic<uint64_t> offlineWaitUs{0};
    std::atomic<uint64_t> offlinePadded{0};    // must stay 0: a padded offline sample is the bug

    // process() timing
    // Option C13: a fixed ring, not a vector. C12 let this grow to 4,000,000 floats (16 MB):
    // an allocation inside the host's audio callback and 16 MB of growth per session.
    static constexpr size_t kProcCap = 65536;      // 175 s of 128-sample blocks at 48 kHz
    float procMs[kProcCap] = {};
    size_t procCount = 0, procHead = 0;
    double armCpu0 = 0.0, armCpu = 0.0;
    double armWall0 = 0.0, armWall = 0.0;
    double armCpuWall0 = 0.0;          // Option C13: the live CPU window (ARM thread only)
    double startWall = 0.0;
    // pacing instrumentation
    uint64_t paceWaits = 0, paceWaitUs = 0;
    uint64_t r2Waits = 0, r2WaitUs = 0;
    // Option C12: the DSP's lead over the ARM (T_dsp - T_arm) as the ARM thread sees it after
    // each slice, in six buckets: negative, 0-0.5, 0.5-1, 1-2, 2-4, >4 ms. Plus the DSP thread's
    // own park accounting and the request spacing the C6 rule guarantees.
    std::atomic<uint64_t> leadHist[6] = {{0}, {0}, {0}, {0}, {0}, {0}};
    std::atomic<int64_t> leadWorstNeg{0};      // the most negative lead seen (cycles)
    std::atomic<uint64_t> leadMaxPub{0};       // the largest lead seen (cycles)
    std::atomic<uint64_t> dspParksPub{0};      // times the DSP stopped for the host
    std::atomic<uint64_t> dspParkUsPub{0};
    double dspParkUsLocal = 0.0;               // DSP thread only (published at stop)
    uint64_t dspParksLocal = 0;

    // flash control: a request performed by the ARM thread between emulated instructions
    enum Ctrl { kCtrlNone = 0, kCtrlSave = 1, kCtrlLoad = 2, kCtrlTranscript = 3, kCtrlPeek = 4,
            kCtrlUart = 5 };   // kCtrlUart: the firmware's UART0 TX log (test only)
    std::atomic<int> ctrlKind{0};
    std::mutex ctrlMtx;
    std::condition_variable ctrlCv;
    bool ctrlDone = false, ctrlOk = false;
    std::vector<uint8_t> ctrlData;
    std::string ctrlPath;
    uint32_t ctrlAddr = 0;                     // C26: the kCtrlPeek address and length
    size_t ctrlLen = 0;
    // C37: the RAM watch (PodEngine::setRamWatch / ramWatch). One writer, the ARM thread; a
    // seqlock over word-sized atomics, so readers never block it and never see a torn copy.
    std::atomic<uint32_t> watchAddr{0}, watchLen{0};
    std::atomic<uint32_t> watchSeq{0};                       // odd while the ARM thread writes
    std::atomic<uint32_t> watchWords[PodEngine::kRamWatchMax / 4] = {};
    std::atomic<uint64_t> watchFramePub{0}, watchStablePub{0}, watchSamePub{0};
    std::atomic<uint32_t> watchPushesPub{0}, watchLenPub{0};
    std::atomic<uint32_t> midiPushes{0};                     // midiIn + midiInAudio messages
    uint8_t watchCur[PodEngine::kRamWatchMax] = {};          // ARM thread only
    uint32_t watchCurLen = 0, watchCurAddr = 0;
    uint64_t watchLastFrame = 0, watchStableFrom = 0, watchSameFrom = 0;
    bool watchHave = false;
    void serviceRamWatch(uint64_t frames)
    {
        const uint32_t len = watchLen.load(std::memory_order_acquire);
        const uint32_t addr = watchAddr.load(std::memory_order_acquire);
        if (len == 0 || len > uint32_t(PodEngine::kRamWatchMax) || !arm.uc) return;
        if (watchHave && frames >= watchLastFrame && frames - watchLastFrame < 16) return;   // ~0.5 ms
        watchLastFrame = frames;
        // the push count first, then the queues: a message pushed after this read changes the count
        const uint32_t pushes = midiPushes.load(std::memory_order_seq_cst);
        // the queues only: uartRxSrc stays latched after a message until the next byte comes
        const bool rxBusy = !arm.uartRxEmpty(0);
        uint8_t now[PodEngine::kRamWatchMax];
        if (uc_mem_read(arm.uc, addr, now, len) != UC_ERR_OK) return;
        const bool changed = !watchHave || len != watchCurLen || addr != watchCurAddr ||
                             std::memcmp(now, watchCur, len) != 0;
        if (changed || rxBusy || frames < watchStableFrom) watchStableFrom = frames;
        if (changed || frames < watchSameFrom) watchSameFrom = frames;
        if (changed)
        {
            std::memcpy(watchCur, now, len);
            watchCurLen = len;
            watchCurAddr = addr;
        }
        const uint32_t s = watchSeq.load(std::memory_order_relaxed);
        watchSeq.store(s + 1, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        for (uint32_t w = 0; w < (len + 3) / 4; ++w)
        {
            uint32_t v = 0;
            for (uint32_t k = 0; k < 4 && 4 * w + k < len; ++k) v |= uint32_t(watchCur[4 * w + k]) << (8 * k);
            watchWords[w].store(v, std::memory_order_relaxed);
        }
        watchFramePub.store(frames, std::memory_order_relaxed);
        watchStablePub.store(watchStableFrom, std::memory_order_relaxed);
        watchSamePub.store(watchSameFrom, std::memory_order_relaxed);
        watchPushesPub.store(pushes, std::memory_order_relaxed);
        watchLenPub.store(len, std::memory_order_relaxed);
        watchSeq.store(s + 2, std::memory_order_release);
        watchHave = true;
    }
    // the DSP thread's own totals, saved at stop (RtDsp is deleted with the engine)
    double dspCpu = 0.0, dspWall = 0.0;
    uint64_t dspInstr = 0;
    uint64_t dspExecMaxUs = 0, dspGateMaxUs = 0;   // saved from RtDsp before it is deleted
    uint64_t dspExecSpikes = 0, dspExecSpikeFrame = 0;
    // a flash image loaded before prepare(): applied right after the firmware image is mapped
    std::vector<uint8_t> pendingFlash;

    // ---------------------------------------------------------- panel
    // The mapping was measured, not assumed: the display code's own bytes for the known
    // strings decode uniquely with it ("Pod" = CE 3A 7A, "tst" = 1E B6 1E, "CAb" = 9C EE 3E
    // in the frame's digit order). LED_IMAGE7 is the display's segment a, IMAGE0 is DP
    // (schematic sheet 6 lists the eight image lines in the opposite order), the digit
    // cathodes are LED_GROUP0..2 (active high through the 2N7002s) and the eight discrete
    // LEDs are active low for IMAGE8..13 but active HIGH for the two super-red IMAGE14/15
    // (schematic sheet 6: those two return to ground, the others to +5 V).
    void onPanel(const uint32_t* _out, const uint32_t* _dir)
    {
        const uint32_t p0 = _out[0] & _dir[0];
        const uint32_t group = (p0 >> 11) & 7u;
        if (group && (group & (group - 1)) == 0)
        {
            const uint32_t img = (p0 >> 16) & 0xFFu;
            uint8_t seg = 0;
            if (img & 0x80) seg |= 1u << 0;     // IMAGE7 = a
            if (img & 0x40) seg |= 1u << 1;     // IMAGE6 = b
            if (img & 0x20) seg |= 1u << 2;     // IMAGE5 = c
            if (img & 0x10) seg |= 1u << 3;     // IMAGE4 = d
            if (img & 0x08) seg |= 1u << 4;     // IMAGE3 = e
            if (img & 0x04) seg |= 1u << 5;     // IMAGE2 = f
            if (img & 0x02) seg |= 1u << 6;     // IMAGE1 = g
            if (img & 0x01) seg |= 1u << 7;     // IMAGE0 = DP
            const int digit = (group == 1) ? 0 : (group == 2 ? 1 : 2);
            panelSeg[digit].store(seg, std::memory_order_relaxed);
            panelFrame.store(framesPub.load(std::memory_order_relaxed), std::memory_order_relaxed);
        }
        const uint32_t p2 = _out[2] & _dir[2];
        const uint32_t img8 = p2 >> 18;                 // IMAGE8..15 in bits 0..7
        uint32_t leds = (~img8) & 0x3Fu;                // IMAGE8..13: a low pin lights the LED
        leds |= img8 & 0xC0u;                           // IMAGE14/15 (super red): active high
        panelLeds.store(leds & 0xFFu, std::memory_order_relaxed);
    }
    static void panelThunk(const uint32_t* _out, const uint32_t* _dir, uint64_t)
    {
        if (g_engine) g_engine->onPanel(_out, _dir);
    }

    // ---------------------------------------------------------- audio callbacks (DSP thread)
    // Option C11: the two codec input slots. The host-rate analog model already produced the
    // clean and the hot (x16, clipped) sample, so this is only the ring read.
    void rx(uint64_t, float& _clean, float& _hot)
    {
        InPair p;
        const int64_t debt = latencyDebt.load(std::memory_order_relaxed);
        if (debt > 0)
        {
            // pay the delay the output gaps added: drop that much of the oldest input, keeping one
            // sample for this frame
            const size_t avail = inRing.size();
            if (avail > 1)
            {
                size_t left = static_cast<size_t>(std::min<int64_t>(debt, static_cast<int64_t>(avail - 1)));
                const size_t want = left;
                InPair tmp[64];
                while (left > 0)
                {
                    const size_t got = inRing.read(tmp, std::min<size_t>(left, 64));
                    if (got == 0) break;
                    left -= got;
                }
                const size_t done = want - left;
                latencyDebt.fetch_sub(static_cast<int64_t>(done), std::memory_order_relaxed);
                debtSkipped.fetch_add(done, std::memory_order_relaxed);
            }
        }
        if (inRing.size() < 1) rxWaitInput();
        if (inRing.read(&p, 1) != 1)
        {
            // a frame without input delays everything after it by one sample
            if (sh.prodReady.load(std::memory_order_relaxed))
                latencyDebt.fetch_add(1, std::memory_order_relaxed);
            ++inputUnderrunFrames;
            if (settledPub.load(std::memory_order_relaxed))
            {
                ++inputUnderrunAfter;
                const uint64_t fr = framesPub.load(std::memory_order_relaxed);
                if (inputUnderFirst.load(std::memory_order_relaxed) == ~0ull)
                    inputUnderFirst.store(fr, std::memory_order_relaxed);
                inputUnderLast.store(fr, std::memory_order_relaxed);
            }
            ++rxMiss;
            _clean = _hot = 0.0f;
            return;
        }
        _clean = p.clean;
        _hot = p.hot;
        // Option C25: the input lift 1/L, after the down-converters and before the DSP, on both
        // slots; each slot is then re-limited to the codec's full scale (the hardware's lift is
        // analog and the codec clips its result - BRIEF_OPTION_C25.md ASSUMPTION A1).
        split.filterSlots(_clean, _hot);
    }
    /*	Option C42: the input gate at the point of consumption. dspMayRun() looks at the input only
        between two exec chunks, and a chunk is up to 1024 block entries. In play mode that is less
        than a frame; the tuner program sleeps in `wait` for most of its frame, so one chunk crossed
        several frames, and the ones the ring could not cover were served as zeros (about 330 a
        second, each followed by a skipped sample: the tuner crackled in real time, never in an
        export). The DSP now waits here for the sample, exactly as it would have at the gate: the
        host alone wakes it, so nothing new can wait on it. POD_RX_WAIT=0 = the old behaviour.
    */
    void rxWaitInput()
    {
        if (!rxWait || !sh.prodReady.load(std::memory_order_relaxed)) return;
        ++rxWaits;
        std::unique_lock<std::mutex> lk(sh.mtx);
        while (!sh.stop.load(std::memory_order_relaxed) &&
               sh.prodReady.load(std::memory_order_relaxed) && inRing.size() < 1)
            sh.cvDsp.wait_for(lk, std::chrono::milliseconds(2));
    }
    // Option C10 Step 1.3: a gap in frame production, with the mechanism's fingerprint: the
    // ARM->DSP protocol words transferred during the gap and what the ARM thread was doing.
    static constexpr uint32_t kArmRun = 1, kArmR2Wait = 2, kArmRingPark = 3, kArmCtrl = 4;
    void recordStall(double gapMs, uint64_t frame, uint64_t ringAfter, uint64_t spiWords,
                     uint64_t armDelta, uint64_t dspDelta)
    {
        StallEvent ev;
        ev.sec = nowSeconds() - startWall;
        ev.ms = gapMs;
        ev.frame = frame;
        ev.gapFrames = static_cast<uint64_t>(gapMs * kSampleRate / 1000.0 + 0.5);
        ev.ringAtEnd = ringAfter;
        ev.depth = paceHigh.load(std::memory_order_relaxed);
        ev.spiWords = spiWords;
        ev.armInstr = armDelta;
        ev.dspInstr = dspDelta;
        ev.dspOvershoot = (rt != nullptr && rt->overshootMax < 0xFFFFFFFFull)
                              ? static_cast<uint32_t>(rt->overshootMax) : 0u;
        ev.armState = armStatePub.load(std::memory_order_relaxed);
        std::lock_guard<std::mutex> lk(stallMtx);
        stallCountPub.fetch_add(1, std::memory_order_relaxed);
        stallLog.push_back(ev);
        std::sort(stallLog.begin(), stallLog.end(),
                  [](const StallEvent& a, const StallEvent& b) { return a.ms > b.ms; });
        if (stallLog.size() > 32) stallLog.resize(32);
    }
    void tx(uint64_t frame, float l, float r)
    {
        // Option C13 Step 1: count this thread's allocations from the moment the start-up mute
        // lifts (before that the boot legitimately allocates: the .mpf tables, the JIT blocks).
        // A second later still (kAllocWarmFrames): the DSP's JIT compiles the few code blocks of
        // the play-mode paths the preset touches for the first time in the first second of play.
        // Those are counted separately (allocDspWarm), so the steady-state figure is exact.
        if (!allocCountStarted && !muted.load(std::memory_order_relaxed))
        {
            const uint64_t at = framesAtUnmute.load(std::memory_order_relaxed);
            if (at != 0 && frame >= at + kAllocWarmFrames)
            {
                allocCountStarted = true;
                podalloc::reset();
            }
            else if (at != 0 && frame >= at) podalloc::publish();
        }
        if ((frame & 0x3FF) == 0) podalloc::publish();
        const double now = nowSeconds();
        const double last = lastTxWall.load(std::memory_order_relaxed);
        const uint64_t spi = armSpiWordsPub.load(std::memory_order_relaxed);
        const uint64_t armNow = armInstrPub.load(std::memory_order_relaxed);
        const uint64_t dspNow = sh.dspInstr.load(std::memory_order_relaxed);
        if (last > 0.0 && !muted.load(std::memory_order_relaxed))
        {
            const double gapMs = (now - last) * 1000.0;
            // Option C12: a gap is only a stall if the DSP had work it could have done - input
            // waiting in the ring. The DSP now sleeps whenever the host has not given it input
            // (the pacing gate), which is normal operation, not a production stall.
            if (gapMs > 1.0 && inRing.size() > 0)
                recordStall(gapMs, frame, outRing.size() + 1,
                            spi - lastTxSpi.load(std::memory_order_relaxed),
                            armNow - lastTxArm, dspNow - lastTxDsp);
        }
        lastTxWall.store(now, std::memory_order_relaxed);
        lastTxSpi.store(spi, std::memory_order_relaxed);
        lastTxArm = armNow;
        lastTxDsp = dspNow;
        if ((frame & 0xFFF) == 0)
        {
            /*	Option C18 Step 1: the HREQ handshake per 4096-frame window (131 ms), so "where do
                the not-ready polls come from" can be read off a run instead of guessed at.
            */
            if (dbgPark)
                std::fprintf(stderr, "[hreq] frame %llu (%.3f s): words %llu, polls %llu, not-ready %llu, "
                                     "starved %llu, retry-limit hits %llu\n",
                             (unsigned long long)frame, double(frame) / kSampleRate,
                             (unsigned long long)arm.hreqWords, (unsigned long long)arm.hreqPolls,
                             (unsigned long long)arm.hreqBusy,
                             (unsigned long long)arm.rtHreqStarved,
                             (unsigned long long)arm.hreqTimeouts);
            // the DSP thread's own CPU share, for the UI (every 4096 frames = 131 ms).
            // Option C13: the window is reset each update. It used to be the average since
            // power-on, so the editor showed the boot (which runs the threads flat out) for
            // minutes while the stress summary showed the settled 24-27 %.
            const double nowCpu = threadCpuSeconds();
            if (dspCpuWall0 <= 0.0) { dspCpuWall0 = now; dspCpu0 = nowCpu; }
            const double dw = now - dspCpuWall0;
            if (dw > 0.25)
            {
                dspCpuLive.store(100.0 * (nowCpu - dspCpu0) / dw, std::memory_order_relaxed);
                dspCpuWall0 = now;
                dspCpu0 = nowCpu;
            }
            if (dbgDebt)
                std::fprintf(stderr, "[debt] wall %.3f frame %llu: in %zu out %zu/%zu debt %lld skipped %llu "
                                     "rxMissAfter %llu inDropped %llu delayAdjust %lld prodReady %d fixed +%llu/-%llu\n",
                             now - startWall, (unsigned long long)frame, inRing.size(), outRing.size(),
                             paceHigh.load(std::memory_order_relaxed),
                             (long long)latencyDebt.load(std::memory_order_relaxed),
                             (unsigned long long)debtSkipped.load(std::memory_order_relaxed),
                             (unsigned long long)inputUnderrunAfter.load(std::memory_order_relaxed),
                             (unsigned long long)inputDropped.load(std::memory_order_relaxed),
                             (long long)delayAdjust.load(std::memory_order_relaxed),
                             sh.prodReady.load(std::memory_order_relaxed) ? 1 : 0,
                             (unsigned long long)flightExcessFixed.load(std::memory_order_relaxed),
                             (unsigned long long)flightShortFixed.load(std::memory_order_relaxed));
            if (dbgPace)
            {
                static uint64_t lastFrame = 0;
                static double lastWall = 0.0;
                static uint64_t lastDsp = 0, lastMiss = 0, lastIn = 0;
                const uint64_t dspNow = sh.dspInstr.load(std::memory_order_relaxed);
                const double fRate = (frame - lastFrame) / (now - lastWall) / kSampleRate;
                const double iRate = double(dspNow - lastDsp) / (now - lastWall) / 1e6;
                std::fprintf(stderr, "[pace] frame %llu wall %.3f: in %zu out %zu/%zu ready %d pend %d "
                                     "parks %llu (%.1f ms) dspCpu %.0f%% | rate %.2fx dsp %.1f M/s | "
                                     "blockedIn %llu blockRoom %llu rxMiss %llu (+%llu) drop %llu | "
                                     "loops %llu gate %.0f%% exec %.0f%%\n",
                             (unsigned long long)frame, now - startWall, inRing.size(), outRing.size(),
                             paceHigh.load(std::memory_order_relaxed),
                             sh.prodReady.load(std::memory_order_relaxed) ? 1 : 0,
                             (sh.reqSeq.load(std::memory_order_acquire) !=
                              sh.reqAck.load(std::memory_order_acquire)) ? 1 : 0,
                             (unsigned long long)dspParksLocal, dspParkUsLocal / 1000.0,
                             dspCpuLive.load(std::memory_order_relaxed), fRate, iRate,
                             (unsigned long long)gateNoInput, (unsigned long long)gateNoRoom,
                             (unsigned long long)rxMiss, (unsigned long long)(rxMiss - lastMiss),
                             (unsigned long long)inputDropped.load(std::memory_order_relaxed),
                             (unsigned long long)(rt ? rt->dbgLoops : 0),
                             rt ? 100.0 * double(rt->gateWallUs) / 1e6 / (now - lastWall) : 0.0,
                             rt ? 100.0 * double(rt->execWallUs) / 1e6 / (now - lastWall) : 0.0);
                if (rt) { rt->gateWallUs = 0; rt->execWallUs = 0; rt->dbgLoops = 0; }
                lastFrame = frame; lastWall = now; lastDsp = dspNow; lastMiss = rxMiss;
                (void)lastIn;
            }
        }
        // Option C25: the 7.5 kHz low-pass L on the DSP's output word, at 31.25 kHz and before
        // the up-converter (the hardware's own low-pass, so it is modelled on the output side).
        split.filterOut(l, r);
        if (outRing.write(&l, 1) != 1) ++overrunSamples;
        if (outRingR.write(&r, 1) != 1) ++overrunSamples;
        framesPub.store(frame + 1, std::memory_order_release);
        // Option C11 Step 0: an offline render waits in processOffline(); wake it as frames
        // arrive (every 64 frames is far below one host block at any rate).
        if ((frame & 0x3F) == 0 && offlineWaiters.load(std::memory_order_relaxed) != 0)
            rtNotify(paceMtx, paceCv);
    }
    static void rxThunk(void* ctx, uint64_t frame, float& _clean, float& _hot)
    {
        static_cast<Impl*>(ctx)->rx(frame, _clean, _hot);
    }
    static void txThunk(void* ctx, uint64_t frame, float l, float r)
    {
        static_cast<Impl*>(ctx)->tx(frame, l, r);
    }

    // ---------------------------------------------------------- Option C12: the DSP's pacing gate
    // Called on the DSP thread at the top of every run-loop iteration, never from inside DSP
    // execution (the C9 rule). The DSP produces only when
    //   * the host has input queued for it (it consumes one input frame per frame produced),
    //   * and its output ring has room (the ring is the latency budget: paceHigh frames).
    // A pending ARM operation overrides both: the DSP has to advance to that operation's DSP
    // time (rtRequest's spacing rule), and performing it early is the C5 bug. Whatever that
    // costs is counted (a dropped frame is an overrun, a frame without input an input
    // underrun). During the boot there is no host input yet, so the DSP runs on ring room
    // alone, exactly as before.
    // The gate blocks; the host wakes it (rtNotify(sh.mtx, sh.cvDsp)) when it writes input,
    // consumes output, or an operation is published.
    mutable uint64_t gateNoRoom = 0, gateNoInput = 0;   // DSP thread only (diagnostics)
    uint64_t rxMiss = 0;                                 // rx found an input ring empty (DSP thread)
    uint64_t rxWaits = 0;                                // Option C42: rx waited for the host (DSP thread)
    bool rxWait = true;                                  // Option C42: POD_RX_WAIT=0 turns it off
    /*	Option C18 Step 1: where the DSP stops at the pacing gate. For every park the DSP thread
        records the instructions since the last serviced ESAI slot (the point that reads the next
        input sample), whether an ARM operation is pending and its t_op - T_dsp, and which check
        stopped it. POD_PARK_LOG=1 prints the first 400 parks and the histograms at stop.
    */
    /*	POD_GATE_SLOT=1 selects the C18 Step 2 gate (the DSP runs between slots up to the slot it
        cannot serve). It is OFF by default: the measured variants below deadlocked the ARM's word
        exchange at the program-37 reload (PC 0x400029BC, a 20 s rendezvous) or produced 80k
        overruns in real time - see plugin/OPTION_C18_REPORT.md. The default is the pre-C18 gate.
    */
    bool gateSlot = false;
    bool dbgPark = false;
    uint64_t parkHist[8] = {};          // instructions since the last slot, eighths of cps
    uint64_t parkTotal = 0;
    uint64_t parkPend = 0;
    uint64_t parkPendDelta[5] = {};     // t_op - T_dsp: <0, <1 frame, <10 frames, <100, more
    uint64_t parkRoom = 0, parkInput = 0, parkBoth = 0;
    uint64_t parkDbgPrinted = 0;
    uint32_t cpsNow = 1600;             // the ESAI clock's instructions per slot
    uint32_t toSlotNow = 0;             // instructions left to the next slot (DSP thread only)

    // Instructions left to the next ESAI slot: the point at which the DSP needs the next input
    // sample. 0 when the slot is due now (or the clock is off).
    /*	The phase must come from the clock's own slot boundary. getRemainingInstructionsForFrameSync()
        is clamped by the peripheral service horizon (it returns 0 when a peripheral is due), so it
        cannot answer "is the DSP at a slot boundary": C18's first attempt parked the DSP at those
        points, which kept the peripheral service point - the SHI that answers the ARM - from ever
        running (the ARM's word exchange waited 20 s; the deadlock was measured).
    */
    uint32_t instructionsToNextSlot() const
    {
        Impl& self = const_cast<Impl&>(*this);
        auto& clk = self.dsp.periph.getEsaiClock();
        if (!clk.isEnabled()) return 0;
        self.cpsNow = clk.getCyclesPerSample();
        /*	The clock's source is Cycles (cosim/main.cpp), so the phase is in DSP cycles:
            instructionsToNextSlot() is a conservative instruction budget for the same interval -
            an instruction costs at least one cycle, so this many instructions cannot cross it.
        */
        const uint64_t since = self.dsp.dsp.getCycles() - clk.getLastSlotClock();
        if (since >= self.cpsNow) return 0;                 // the slot is due now
        const uint64_t left = self.cpsNow - since;
        self.toSlotNow = static_cast<uint32_t>(left);
        return self.toSlotNow;
    }

    void parkNote(bool _roomFull, bool _noInput)
    {
        /*	The phase comes from the clock's own slot boundary (getLastSlotClock), not from the
            "remaining" value: that one is clamped by the peripheral service horizon and would read
            as "just before the next slot" at every park.
        */
        const uint32_t toSlot = instructionsToNextSlot();
        // the clock's source is Cycles: the phase is in DSP cycles
        const uint64_t sinceRaw = dsp.dsp.getCycles() - dsp.periph.getEsaiClock().getLastSlotClock();
        const uint32_t since = toSlot == 0 ? 0 : static_cast<uint32_t>(sinceRaw);
        const uint32_t cps = cpsNow ? cpsNow : 1600;
        const int bucket = static_cast<int>(std::min<uint32_t>(7, (since * 8) / cps));
        ++parkHist[bucket];
        ++parkTotal;
        if (_roomFull) ++parkRoom;
        if (_noInput) ++parkInput;
        if (_roomFull && _noInput) ++parkBoth;
        const bool pending = sh.reqSeq.load(std::memory_order_acquire) !=
                             sh.reqAck.load(std::memory_order_acquire);
        int64_t delta = 0;
        if (pending)
        {
            ++parkPend;
            const int64_t tOp = static_cast<int64_t>(sh.reqTime.load(std::memory_order_relaxed));
            const int64_t tDsp = static_cast<int64_t>(rt ? rt->tDspNow() : 0);
            delta = tOp - tDsp;
            const int64_t frame = 3200;
            ++parkPendDelta[delta < 0 ? 0 : (delta < frame ? 1 : (delta < 10 * frame ? 2
                                 : (delta < 100 * frame ? 3 : 4)))];
        }
        if (dbgPark && parkDbgPrinted < 400 && (_noInput || pending))
        {
            ++parkDbgPrinted;
            std::fprintf(stderr, "[park] %5llu wall %.3f frame %llu: sinceSlot %u/%u (toNext %u) "
                         "dspCycles %llu, in %zu out %zu/%zu ready %d, why %s%s, pending %d tOp-Tdsp %+lld\n",
                         (unsigned long long)parkTotal,
                         nowSeconds() - startWall,
                         (unsigned long long)framesPub.load(std::memory_order_relaxed), since, cps,
                         toSlot, (unsigned long long)dsp.dsp.getCycles(), inRing.size(),
                         outRing.size(), paceHigh.load(std::memory_order_relaxed),
                         sh.prodReady.load(std::memory_order_relaxed) ? 1 : 0,
                         _roomFull ? "room" : "", _noInput ? "input" : "", pending ? 1 : 0,
                         (long long)delta);
        }
    }

    bool dspMayRun() const
    {
        const bool pending = sh.reqSeq.load(std::memory_order_acquire) !=
                             sh.reqAck.load(std::memory_order_acquire);
        /*	Option C15 Step 2: a pending ARM request used to return true here, which let the DSP
            run free while the firmware polled it - during the tuner it produced 30 s of audio in
            a 9 s run (1.4 M dropped samples, the ARM 7.8 s behind). An operation needs no *audio*:
            its time is already reached (t_op >= T_dsp), so the request may skip the room check,
            but never the input one - the DSP must not manufacture frames from input the host has
            not provided. With the input gate in force the output ring cannot overflow either: one
            input sample produces at most one frame.
        */
        if (!gateSlot)
        {
            if (!pending && outRing.size() >= paceHigh.load(std::memory_order_relaxed))
            {
                ++gateNoRoom;
                return false;
            }
            if (!sh.prodReady.load(std::memory_order_relaxed)) return true;
            if (inRing.size() < 1) { ++gateNoInput; return false; }
            return true;
        }
        /*	Option C18 Step 2: the gate sits at the point of *consumption* - the ESAI slot that reads
            the next input sample and produces the next output frame - not at the end of the previous
            frame. Between two slots nothing the DSP does costs input or output: the SHI that answers
            the ARM, the timers, the idle loop all run for free. So:
              * before the next slot: run (the chunk is bounded so it cannot cross the slot);
              * at the slot: the DSP needs its input sample and its output room - park there.
            C17 measured the old gate: the DSP parked as soon as a frame was served, so an ARM
            operation a few hundred cycles ahead of it waited for the next host block on every poll
            (18 not-ready polls per word, 39-86 words dropped by the firmware's 2000-retry limit).
            The chunk bound travels through RtDsp::paceChunk: min(instructions to the slot, 128).
        */
        const uint32_t toSlot = instructionsToNextSlot();
        const bool prodReady = sh.prodReady.load(std::memory_order_relaxed);
        if (!prodReady)
        {
            if (rt) rt->paceChunk.store(0, std::memory_order_relaxed);
            return true;
        }
        /*	Can the next slot be served? That needs one input sample and one frame of room in the
            output ring (a pending ARM request may relax the room check - C15), and the DSP must not
            have fallen a whole slot behind.
        */
        const bool noInput = inRing.size() < 1;
        const bool roomFull = outRing.size() >= paceHigh.load(std::memory_order_relaxed);
        const bool servable = !noInput && (!roomFull || pending);
        if (toSlot > 0)
        {
            if (servable)
            {
                if (rt) rt->paceChunk.store(0, std::memory_order_relaxed);
                return true;
            }
            /*	The slot cannot be served, but the DSP's own work between two slots costs neither
                input nor output: the SHI that answers the ARM, the timers, the idle loop. Run it -
                up to, never across, the slot. Four cycles per instruction is the safe divisor: the
                core's measured ratio is 2-3, and a chunk that is short only costs a gate pass.
            */
            const uint32_t chunk = std::min<uint32_t>(128, toSlot / 4);
            if (chunk > 0)
            {
                if (rt) rt->paceChunk.store(chunk, std::memory_order_relaxed);
                return true;
            }
            // within one chunk of the slot: nothing left to run
        }
        if (noInput) { ++gateNoInput; return false; }
        ++gateNoRoom;
        return false;
    }

    void dspPaceWait()
    {
        if (dspMayRun()) return;
        if (dbgPark)
        {
            const bool pending = sh.reqSeq.load(std::memory_order_acquire) !=
                                 sh.reqAck.load(std::memory_order_acquire);
            const bool roomFull = !pending &&
                                  outRing.size() >= paceHigh.load(std::memory_order_relaxed);
            // "the input is empty at this park", whatever stopped it first: with the pre-C18 gate
            // the room check comes first, so an input-starved park also shows a full ring
            const bool noInput = sh.prodReady.load(std::memory_order_relaxed) && inRing.size() < 1;
            parkNote(roomFull, noInput);
        }
        const double w0 = nowSeconds();
        const bool dbg = dbgGate;
        if (dbg)
            std::fprintf(stderr, "[gate] enter wall %.4f frame %llu out %zu/%zu in %zu ready %d pend %d\n",
                         w0 - startWall,
                         (unsigned long long)framesPub.load(std::memory_order_relaxed),
                         outRing.size(), paceHigh.load(std::memory_order_relaxed), inRing.size(),
                         sh.prodReady.load(std::memory_order_relaxed) ? 1 : 0,
                         (sh.reqSeq.load(std::memory_order_acquire) !=
                          sh.reqAck.load(std::memory_order_acquire)) ? 1 : 0);
        {
            std::unique_lock<std::mutex> lk(sh.mtx);
            while (!sh.stop.load(std::memory_order_relaxed) && !dspMayRun())
                sh.cvDsp.wait_for(lk, std::chrono::milliseconds(2), [&]
                {
                    return sh.stop.load(std::memory_order_relaxed) || dspMayRun();
                });
        }
        ++dspParksLocal;
        dspParkUsLocal += (nowSeconds() - w0) * 1e6;
        if (dbg)
            std::fprintf(stderr, "[gate] leave wall %.4f after %.3f ms out %zu in %zu frame %llu\n",
                         nowSeconds() - startWall, (nowSeconds() - w0) * 1000.0, outRing.size(),
                         inRing.size(), (unsigned long long)framesPub.load(std::memory_order_relaxed));
        dspParksPub.store(dspParksLocal, std::memory_order_relaxed);
        dspParkUsPub.store(static_cast<uint64_t>(dspParkUsLocal), std::memory_order_relaxed);
    }
    static void dspPaceThunk(void* ctx) { static_cast<Impl*>(ctx)->dspPaceWait(); }

    // ---------------------------------------------------------- the host's audio path
    // Option C10 Step 1.1: consume and drop what the host would have consumed while the
    // firmware boots, so the ARM is not parked on a full ring and the boot can reach settle.
    void consumeDrop(int _n)
    {
        int done = 0;
        while (done < _n)
        {
            const int k = std::min(_n - done, maxBlock);
            const int want = static_cast<int>((static_cast<int64_t>(k) * up.M()) / up.L()) + 1;
            const int avail = static_cast<int>(outRing.size());
            const int take = std::min(want, avail);
            if (take > 0)
            {
                outRing.read(engBuf.data(), static_cast<size_t>(take));
                outRingR.read(engBufR.data(), static_cast<size_t>(take));
            }
            // the ARM parks on a full ring and is only woken here while the firmware boots
            paceCv.notify_all();
            rtNotify(sh.mtx, sh.cvDsp);     // Option C12: the DSP may have ring room again
            done += k;
        }
    }

    // Returns true when the engine may play. Lifts the mute when the firmware has settled AND
    // the ring holds its target fill (the hardware is silent until then).
    bool maintainMute(int _n, bool _countUnderrun)
    {
        if (!muted.load(std::memory_order_acquire)) return true;
        const uint64_t frames = framesPub.load(std::memory_order_acquire);
        const bool settledNow = settledPub.load(std::memory_order_acquire);
        if (!settledNow)
        {
            consumeDrop(_n);
            if (frames > 0 && _countUnderrun)
                underBefore.fetch_add(static_cast<uint64_t>(_n), std::memory_order_relaxed);
            return false;
        }
        if (frames == 0 || outRing.size() < paceHigh.load(std::memory_order_relaxed))
        {
            paceCv.notify_all();
            rtNotify(sh.mtx, sh.cvDsp);     // Option C12: the DSP fills the ring for the unmute
            if (frames > 0 && _countUnderrun)
                underBefore.fetch_add(static_cast<uint64_t>(_n), std::memory_order_relaxed);
            return false;
        }
        muted.store(false, std::memory_order_release);
        muteEndedSec.store(nowSeconds() - startWall, std::memory_order_relaxed);
        framesAtUnmute.store(frames, std::memory_order_relaxed);
        lowWater.store(outRing.size(), std::memory_order_relaxed);
        lowWaterFrame.store(frames, std::memory_order_relaxed);
        // Option C12: from here on the DSP is gated on the host's input (before the unmute it
        // ran on ring room alone, so the boot could progress without the host feeding audio).
        // The input ring is NOT primed: the DSP consumes the host's samples as they arrive, so
        // the input ring adds no latency (C10 primed it because the DSP then read ahead of the
        // host by the input fill).
        inRing.clear();
        inLowWater.store(inRing.size(), std::memory_order_relaxed);
        latencyDebt.store(0, std::memory_order_relaxed);   // the latency is defined from here on
        padAccEng = 0.0;
        sh.prodReady.store(true, std::memory_order_release);
        std::fprintf(stderr, "[engine] unmute at frame %llu (%.3f s), ring %zu/%zu, input %zu\n",
                     (unsigned long long)frames, double(frames) / kSampleRate, outRing.size(),
                     paceHigh.load(std::memory_order_relaxed), inRing.size());
        rtNotify(sh.mtx, sh.cvDsp);
        return true;
    }

    // Wait (bounded) until the output ring holds target samples. Returns true when it does; false
    // on the deadline or when the DSP has nothing left to produce (the input ring ran dry and the
    // fill stopped moving). Waiting moves the input-ring backlog into the output ring; it does not
    // change how much audio is buffered in total, so it cannot add latency.
    bool waitForFill(size_t target, double until)
    {
        size_t last = outRing.size();
        double lastChange = nowSeconds();
        while (outRing.size() < target)
        {
            if (nowSeconds() > until) return false;
            paceCv.notify_all();
            rtNotify(sh.mtx, sh.cvDsp);
            {
                std::unique_lock<std::mutex> lk(paceMtx);
                paceCv.wait_for(lk, std::chrono::milliseconds(2));
            }
            const size_t now = outRing.size();
            if (now != last) { last = now; lastChange = nowSeconds(); }
            else if (nowSeconds() - lastChange > 0.010) return false;
        }
        return true;
    }

    // Fill hostOut/hostOutR up to _want samples from the output rings (both channels, so the
    // two up-converters stay in the same phase). Returns how many are ready. `offline` = the
    // host is rendering a bounce (it may wait for the emulator, as in the boot wait).
    //
    // The delay the host compensates IS the audio buffered in the engine (output ring + input
    // ring + converters), and latencySamples() reports the output ring's target, so this is where
    // report and reality are kept equal:
    //   * prepare() raised the target -> delayAdjust is the number of engine samples of silence
    //     the blocks still owe. Serving them keeps the host's input coming without consuming
    //     output, which grows the buffer by exactly the reported increase (FL's export: before the
    //     fix only the report grew, so PDC put the track 0.24 s early);
    //   * prepare() lowered it -> the excess is skipped from the ring, never below the new target
    //     (the fixed count could land below it when the fill was already short);
    //   * a bounce then waits for the DSP to move the backlog into the ring before reading: at an
    //     export's 4096-sample block the DSP lags the host, the ring was read half-filled and the
    //     measured delay stopped at 178.6 ms against a reported 257.5 ms.
    int pumpOut(int _want, bool offline)
    {
        for (;;)
        {
            const int have = static_cast<int>(hostOut.size());
            if (have >= _want) return _want;
            const size_t target = paceHigh.load(std::memory_order_relaxed);
            // a bounce: wait for the fill its block took out (a 4096-sample block is ~2666 engine
            // samples, more than a tenth of the ring). Small shortfalls are not worth a wait; real
            // time never waits here.
            if (offline && fillPending.load(std::memory_order_relaxed) &&
                !muted.load(std::memory_order_relaxed) &&
                delayAdjust.load(std::memory_order_relaxed) == 0)
            {
                if (outRing.size() + 128 < target) waitForFill(target, nowSeconds() + 2.0);
                fillPending.store(false, std::memory_order_relaxed);
            }

            // a shorter latency: skip the excess from the ring, but never below the new target
            int64_t adj = delayAdjust.load(std::memory_order_relaxed);
            bool adjChanged = false;
            while (adj < 0 && outRing.size() > target)
            {
                size_t s = std::min<size_t>(static_cast<size_t>(-adj), outRing.size() - target);
                s = std::min(s, engBuf.size());
                outRing.read(engBuf.data(), s);
                outRingR.read(engBufR.data(), s);
                adj += static_cast<int64_t>(s);
                adjChanged = true;
            }
            if (adj < 0) { adj = 0; adjChanged = true; }
            if (adjChanged) delayAdjust.store(adj, std::memory_order_relaxed);

            // Exact: the converter's own phase says how many input samples it needs, so the
            // engine's consumption matches the host's rate exactly.
            int needIn = up.inputNeeded(_want - have);
            if (needIn < 1) needIn = 1;
            if (needIn > static_cast<int>(engBuf.size())) needIn = static_cast<int>(engBuf.size());
            if (adj > 0)
            {
                // a longer latency: serve silence until the buffer has grown by adj
                if (needIn > adj) needIn = static_cast<int>(adj);
                std::fill(engBuf.begin(), engBuf.begin() + needIn, 0.0f);
                std::fill(engBufR.begin(), engBufR.begin() + needIn, 0.0f);
                delayAdjust.store(adj - needIn, std::memory_order_relaxed);
            }
            else
            {
                const int avail = static_cast<int>(outRing.size());
                if (avail <= 0) return have;
                if (needIn > avail) needIn = avail;
                outRing.read(engBuf.data(), static_cast<size_t>(needIn));
                outRingR.read(engBufR.data(), static_cast<size_t>(needIn));
            }
            const int pL = up.process(engBuf.data(), needIn, upBuf.data());
            const int pR = upR.process(engBufR.data(), needIn, upBufR.data());
            for (int i = 0; i < pL; ++i)
                if (!hostOut.push_back(upBuf[static_cast<size_t>(i)])) ++overrunSamples;
            for (int i = 0; i < pR; ++i)
                if (!hostOutR.push_back(upBufR[static_cast<size_t>(i)])) ++overrunSamples;
        }
    }

    // ---------------------------------------------------------- flash
    // Option C43: the part of serviceCtrl() that may run inside a rendezvous (see RtShared::ctrlRead)
    static bool ctrlReadOnly(int _kind) { return _kind == kCtrlSave || _kind == kCtrlPeek || _kind == kCtrlUart; }
    static void ctrlReadThunk(void* ctx)
    {
        auto* self = static_cast<Impl*>(ctx);
        if (ctrlReadOnly(self->ctrlKind.load(std::memory_order_acquire))) self->serviceCtrl();
    }
    void serviceCtrl()
    {
        const int kind = ctrlKind.exchange(kCtrlNone, std::memory_order_acq_rel);
        if (kind == kCtrlNone) return;
        std::vector<uint8_t> in;
        {
            std::lock_guard<std::mutex> lk(ctrlMtx);
            in = ctrlData;
        }
        bool ok = false;
        std::vector<uint8_t> data;
        if (kind == kCtrlTranscript)
        {
            std::string path;
            {
                std::lock_guard<std::mutex> lk(ctrlMtx);
                path = ctrlPath;
            }
            // written from the ARM thread: it owns the transaction list
            arm.writeTranscript(path);
            ok = true;
        }
        else if (kind == kCtrlSave)
        {
            data.resize(kPatchSize, 0xFF);
            ok = uc_mem_read(arm.uc, kPatchBase, data.data(), data.size()) == UC_ERR_OK;
        }
        else if (kind == kCtrlPeek)
        {
            // C26 Step 1.3: read the ARM's RAM while the ARM thread is parked here (it services
            // the request between emulated instructions, so the read is race-free).
            uint32_t addr = 0;
            size_t len = 0;
            {
                std::lock_guard<std::mutex> lk(ctrlMtx);
                addr = ctrlAddr;
                len = ctrlLen;
            }
            data.resize(len);
            ok = !data.empty() && uc_mem_read(arm.uc, addr, data.data(), data.size()) == UC_ERR_OK;
        }
        else if (kind == kCtrlUart)
        {
            // MIDI_CC_RETEST (test only): the firmware's UART0 TX bytes. Copied here, on the ARM
            // thread, because this is the thread that appends to the log; the control thread only
            // receives the copy. The audio path is not involved.
            data = arm.uartTxLog;
            ok = true;
        }
        else
        {
            if (in.size() == kPatchSize && arm.uc)
            {
                uc_mem_protect(arm.uc, FLASH_BASE, FLASH_SIZE, UC_PROT_ALL);
                ok = uc_mem_write(arm.uc, kPatchBase, in.data(), in.size()) == UC_ERR_OK;
                uc_mem_protect(arm.uc, FLASH_BASE, FLASH_SIZE, UC_PROT_READ | UC_PROT_EXEC);
            }
        }
        {
            std::lock_guard<std::mutex> lk(ctrlMtx);
            ctrlDone = true;
            ctrlOk = ok;
            if (ok && (kind == kCtrlSave || kind == kCtrlPeek || kind == kCtrlUart)) ctrlData = data;
        }
        ctrlCv.notify_all();
    }

    bool hostCtrl(int kind, std::vector<uint8_t>& data, const std::string& path = std::string(),
                  uint32_t addr = 0, size_t len = 0)
    {
        if (!arm.uc) return false;
        if (!running.load())
        {
            // not started: direct access, single-threaded
            if (kind == kCtrlSave)
            {
                data.assign(kPatchSize, 0xFF);
                return uc_mem_read(arm.uc, kPatchBase, data.data(), data.size()) == UC_ERR_OK;
            }
            if (kind == kCtrlPeek)
            {
                data.resize(len);
                return !data.empty() && uc_mem_read(arm.uc, addr, data.data(), data.size()) == UC_ERR_OK;
            }
            if (kind == kCtrlTranscript)
            {
                arm.writeTranscript(path);
                return true;
            }
            if (kind == kCtrlUart)
            {
                data = arm.uartTxLog;
                return true;
            }
            if (data.size() != kPatchSize) return false;
            uc_mem_protect(arm.uc, FLASH_BASE, FLASH_SIZE, UC_PROT_ALL);
            const bool ok = uc_mem_write(arm.uc, kPatchBase, data.data(), data.size()) == UC_ERR_OK;
            uc_mem_protect(arm.uc, FLASH_BASE, FLASH_SIZE, UC_PROT_READ | UC_PROT_EXEC);
            return ok;
        }
        {
            std::lock_guard<std::mutex> lk(ctrlMtx);
            ctrlDone = false;
            ctrlOk = false;
            ctrlData = data;
            ctrlPath = path;
            ctrlAddr = addr;
            ctrlLen = len;
        }
        ctrlKind.store(kind, std::memory_order_release);
        // Option C43 (POD_CTRL_READ=0 = the old behaviour)
        static const bool ctrlReadOn = [] { const char* v = std::getenv("POD_CTRL_READ"); return v == nullptr || std::atoi(v) != 0; }();
        if (ctrlReadOn && ctrlReadOnly(kind)) sh.ctrlRead.store(true, std::memory_order_release);
        sh.armEscape.store(true, std::memory_order_relaxed);   // Option C12: leave rtPaceWait
        rtNotify(sh.mtx, sh.cvArm);
        rtNotify(sh.mtx, sh.cvDsp);
        paceCv.notify_all();        // the ARM may be parked on the full output ring
        // The ARM's park predicate reads the ring size, which is not protected by paceMtx, so a
        // single notify can be lost if the ARM is between its predicate test and its wait. The
        // caller is about to stop feeding audio (a state save does exactly that), so re-notify
        // until the request is answered instead of waiting for a process() call that may never
        // come.
        std::unique_lock<std::mutex> lk(ctrlMtx);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!ctrlDone)
        {
            if (ctrlCv.wait_for(lk, std::chrono::milliseconds(20), [&] { return ctrlDone; })) break;
            if (std::chrono::steady_clock::now() > deadline) break;
            // Option C17 Step 3: what the ARM thread is doing while the request waits
            static const char* kStateNames[5] = {"?", "run", "R2 wait", "ring full", "ctrl"};
            const uint32_t st = armStatePub.load(std::memory_order_relaxed);
            std::fprintf(stderr, "[ctrl] waiting for kind %d: arm thread state %s, frames %llu, instr %llu, pc 0x%08X\n",
                         kind, st < 5 ? kStateNames[st] : "?",
                         (unsigned long long)framesPub.load(std::memory_order_relaxed),
                         (unsigned long long)armInstrPub.load(std::memory_order_relaxed), arm.pcOf());
            rtNotify(sh.mtx, sh.cvArm);
            rtNotify(sh.mtx, sh.cvDsp);
            // Option C12: the ARM waits behind the DSP (rtPaceWait); the escape makes it run the
            // request even when the host has stopped feeding audio.
            sh.armEscape.store(true, std::memory_order_relaxed);
            paceCv.notify_all();
        }
        if (!ctrlDone)
        {
            // Option C17 Step 3: say why a control request (saveFlash/loadFlash) failed instead
            // of leaving an empty vector behind: a timeout here is the user's presets not being
            // saved with the project.
            std::fprintf(stderr, "[ctrl] kind %d not serviced within the deadline (running %d, "
                                 "fatal %d, arm thread %s)\n",
                         kind, running.load() ? 1 : 0, fatalPub.load() ? 1 : 0,
                         armThread.joinable() ? "joinable" : "gone");
            return false;
        }
        const bool ok = ctrlOk;
        if (!ok)
            std::fprintf(stderr, "[ctrl] kind %d serviced but failed (running %d, fatal %d)\n",
                         kind, running.load() ? 1 : 0, fatalPub.load() ? 1 : 0);
        if (ok && (kind == kCtrlSave || kind == kCtrlPeek || kind == kCtrlUart)) data = ctrlData;
        return ok;
    }

    // ---------------------------------------------------------- the ARM thread
    void runArm()
    {
        podalloc::threadBegin(podalloc::kArm);      // Option C13: count this thread's allocations
        /*	Option C16 Step 3: bind this instance to its ARM thread. The co-simulator's instance
            pointers are thread_local, so every one of an instance's own threads points at that
            instance's machines: two engines in one host no longer overwrite each other's hooks
            (the C15 "second instance hangs" bug). The DSP thread does the same in RtDsp::run().
        */
        g_arm = &arm;
        g_dspm = &dsp;
        g_rtShared = &sh;
        g_panelLedObserver = &Impl::panelThunk;
        Impl::g_engine = this;
        const double cpu0 = threadCpuSeconds();
        const double wall0 = nowSeconds();
        armWall0 = wall0;
        armCpuWall0 = wall0;
        armCpu0 = cpu0;
        uint64_t nextSettleCheck = 0;
        while (!sh.stop.load(std::memory_order_relaxed))
        {
            armStatePub.store(kArmCtrl, std::memory_order_relaxed);
            serviceCtrl();
            armStatePub.store(kArmRun, std::memory_order_relaxed);
            if (sh.armEscape.exchange(false, std::memory_order_relaxed)) { /* the ctrl was taken */ }
            if (!sh.dspMaster.load(std::memory_order_relaxed))
            {
                // Option C10/C11 lockstep: demand pacing - stop producing while the host has not
                // consumed the queue. A predicate wait, not a poll: only process()/stop() can
                // change the condition, and a timed wait on Windows would sleep for a whole
                // timer tick (15.6 ms) - six blocks - which is exactly the underrun this is
                // supposed to avoid. C12: in the master mode this park is gone; the ARM is paced
                // by the DSP's lead instead (rtPaceWait), so audio production never waits for it.
                if (outRing.size() >= paceHigh.load(std::memory_order_relaxed))
                {
                    const double w0 = nowSeconds();
                    armStatePub.store(kArmRingPark, std::memory_order_relaxed);
                    std::unique_lock<std::mutex> lk(paceMtx);
                    paceCv.wait(lk, [&]
                    {
                        return sh.stop.load(std::memory_order_relaxed) ||
                               outRing.size() < paceHigh.load(std::memory_order_relaxed) ||
                               ctrlKind.load(std::memory_order_relaxed) != kCtrlNone;
                    });
                    paceWaitUs += static_cast<uint64_t>((nowSeconds() - w0) * 1e6);
                    ++paceWaits;
                    continue;
                }
            }
            const uint64_t r2us0 = arm.rtArmWaitUs;
            armStatePub.store(kArmR2Wait, std::memory_order_relaxed);
            arm.rtPaceWait(armSliceCycles(rtArmSlice), sh.aheadCycles.load(std::memory_order_relaxed));
            armStatePub.store(kArmRun, std::memory_order_relaxed);
            if (arm.rtArmWaitUs != r2us0) { r2WaitUs += arm.rtArmWaitUs - r2us0; ++r2Waits; }
            // Option C12: the ARM's distance behind the DSP (O) after every wait, in buckets.
            // The pass criterion is that it stays small: the ARM is only there to run the
            // firmware's control code, and falling behind it delays control changes, not audio.
            {
                const int64_t lead = static_cast<int64_t>(sh.tDsp.load(std::memory_order_relaxed)) -
                                     static_cast<int64_t>(armClockCycles(arm.armCycles));
                const double ms = double(lead) / 1e5;        // DSP cycles -> ms (100 MHz)
                const int bucket = ms < 0.0 ? 0 : (ms < 0.5 ? 1 : (ms < 1.0 ? 2 : (ms < 2.0 ? 3 : (ms < 4.0 ? 4 : 5))));
                leadHist[bucket].fetch_add(1, std::memory_order_relaxed);
                if (lead < leadWorstNeg.load(std::memory_order_relaxed))
                    leadWorstNeg.store(lead, std::memory_order_relaxed);
                if (static_cast<uint64_t>(lead) > leadMaxPub.load(std::memory_order_relaxed) && lead > 0)
                    leadMaxPub.store(static_cast<uint64_t>(lead), std::memory_order_relaxed);
            }
            const double sliceWall0 = nowSeconds();
            if (!arm.stepArm(rtArmSlice))
            {
                fatalPub.store(true, std::memory_order_release);
                fatalMsg = arm.fatalMsg;
                break;
            }
            // Option C10 Step 1.3: a slice normally costs microseconds. A slice that costs
            // milliseconds is the ARM waiting inside a rendezvous for the DSP to reach T_arm -
            // that is a production stall with a mechanism, not an OS hiccup.
            const double sliceMs = (nowSeconds() - sliceWall0) * 1000.0;
            if (sliceMs > armSliceMaxMs.load(std::memory_order_relaxed))
            {
                armSliceMaxMs.store(sliceMs, std::memory_order_relaxed);
                armSliceMaxPc.store(arm.pcOf(), std::memory_order_relaxed);
            }
            rdvWallPub.store(arm.rtRequestWall, std::memory_order_relaxed);
            rdvOpsPub.store(arm.rtRendezvous, std::memory_order_relaxed);
            rdvTimeoutPub.store(arm.rtRendezvousTimeouts, std::memory_order_relaxed);
            arm.rtPublishClock();
            armInstrPub.store(arm.instr, std::memory_order_relaxed);
            flashOpsPub.store(arm.flashOpsCount, std::memory_order_relaxed);
            armSpiWordsPub.store(arm.totalWords, std::memory_order_relaxed);
            if ((armLoopCount & 0xFF) == 0) podalloc::publish();
            if ((++armLoopCount & 0xFF) == 0)
            {
                // Option C13: a 0.25 s window (the C12 figure was the average since power-on,
                // boot included - see the same fix in tx()).
                const double now = nowSeconds();
                const double w = now - armCpuWall0;
                if (w > 0.25)
                {
                    const double nowCpu = threadCpuSeconds();
                    armCpuLive.store(100.0 * (nowCpu - armCpu0) / w, std::memory_order_relaxed);
                    armCpuWall0 = now;
                    armCpu0 = nowCpu;
                }
            }

            const uint64_t frames = sh.frames.load(std::memory_order_acquire);
            serviceButtons();                       // C39: before the next slice reads the panel
            serviceRamWatch(frames);                // C37: between slices, like serviceCtrl
            if (!arm.settled)
            {
                if (arm.instr >= nextSettleCheck)
                {
                    if (arm.settledNow())
                    {
                        arm.settled = true;
                        arm.settleInstr = arm.instr;
                        arm.settleFrame = frames;
                        arm.settleDspInstr = dsp.dsp.getInstructionCounter();
                        arm.settleWallSeconds = nowSeconds() - startWall;
                        arm.startWindow();
                        arm.dumpFrame = arm.settleFrame + static_cast<uint64_t>(kSampleRate);
                        settleFramePub.store(frames, std::memory_order_release);
                        settledPub.store(true, std::memory_order_release);
                        podalloc::reset();      // Option C13: from here on, allocations count
                        clockEvent("settle", "rt");
                        std::fprintf(stderr, "[engine] settle: ARM instr=%llu DSP frame=%llu (%.2f s)\n",
                                     (unsigned long long)arm.settleInstr,
                                     (unsigned long long)frames, double(frames) / kSampleRate);
                    }
                    nextSettleCheck = arm.instr + 20000ull;
                }
            }
        }
        armWall = nowSeconds() - wall0;
        armCpu = threadCpuSeconds() - cpu0;
        std::fprintf(stderr, "[engine] arm loop: wall %.2f s, cpu %.2f s; pace waits %llu (%.2f s), "
                             "R2 waits %llu (%.2f s), frames %llu\n",
                     armWall, armCpu, (unsigned long long)paceWaits, paceWaitUs / 1e6,
                     (unsigned long long)r2Waits, r2WaitUs / 1e6,
                     (unsigned long long)sh.frames.load(std::memory_order_relaxed));
    }

    // ---------------------------------------------------------- start/stop
    bool start(const std::string& _err)
    {
        startWall = nowSeconds();
#if defined(_WIN32)
        timeBeginPeriod(1);     // the engine's waits and the host's block pacing need 1 ms
#endif
        // the machinery's modes (main() does this from the command line)
        g_armClock = true;
        g_armHz = g_cclkHz;
        g_pclkHz = g_cclkHz;
        g_inputsLegacy = false;
        g_heldMask = 0;
        g_knobStart[0] = g_knobStart[1] = 0;
        g_jackLevels = kJackGuitar;
        g_diagPacing = false;
        g_heartbeat = false;
        g_gpioLog = false;
        rtArmSlice = 128;
        if (!g_armMips || g_armMips <= 0) g_armMips = 60.0;
        // Option C13 Step 1: the real-time-safe set. The emulation threads must not allocate
        // after the firmware has settled (C12 proved a 16 MB reallocation in the audio path
        // costs a 9.7 ms stall), so everything they could append to is bounded or off here:
        // the transcript keeps the first 4096 transactions (the boot, i.e. what the P2a
        // comparison needs), the per-frame cycle histograms and the frame log are the CLI
        // reports' material only, the audio capture vectors would grow for the whole session,
        // the flash log text and the UART TX log are report material.
        g_txnCap = 4096;
        g_frameStats = false;
        g_frameLogOn = false;
        g_captureAudio = false;
        g_flashLogText = false;
        // MIDI_CC_RETEST (test only): the UART TX log is capped at 512 bytes in a session; a test
        // that wants to see the firmware's whole MIDI-out traffic can raise the cap with this
        // environment variable (off by default, audio path untouched - the buffer is reserved
        // up front either way).
        g_uartLogCap = 512;
        if (const char* uartCap = std::getenv("PODSCHEME_UART_CAP"))
        {
            const long n = std::strtol(uartCap, nullptr, 10);
            if (n > 512 && n <= (1 << 20)) g_uartLogCap = static_cast<uint32_t>(n);
        }
        g_bootLogText = false;
        g_clockEventsOn = false;
        dbgPace = std::getenv("POD_DBG_PACE") != nullptr;
        dbgDebt = std::getenv("POD_DBG_DEBT") != nullptr;
        if (const char* v = std::getenv("POD_RX_WAIT")) rxWait = std::atoi(v) != 0;   // Option C42
        dbgGate = std::getenv("POD_DBG_GATE") != nullptr;
        dbgPark = std::getenv("POD_PARK_LOG") != nullptr;   // Option C18 Step 1
        gateSlot = std::getenv("POD_GATE_SLOT") != nullptr;   // Option C18 Step 2 (experimental, off)

        arm.realDsp = true;
        arm.dsp = &dsp;
        arm.rt = &sh;
        sh.ctrlCtx = this;                      // Option C43
        sh.ctrlFn = &Impl::ctrlReadThunk;
        g_arm = &arm;
        g_dspm = &dsp;
        if (!arm.initFromImage(image))
        {
            fatalMsg = arm.fatalMsg.empty() ? std::string("initialisation failed") : arm.fatalMsg;
            return false;
        }
        // A restarted engine must not keep the previous run's clock: initFromImage() rebuilds
        // the Unicorn context but leaves the run state, and the ARM clock is the scheduler's
        // time base - with a stale armCycles the first rtPaceWait() waits for a DSP clock that
        // will never come (this is what made the plugin's state restore a silent engine).
        arm.armCycles = 0;
        arm.instr = 0;
        arm.settled = false;
        arm.settleInstr = 0;
        arm.settleFrame = 0;
        arm.settleDspInstr = 0;
        arm.settleWallSeconds = 0.0;
        arm.audioFrames = 0;
        arm.dumpedX = false;
        arm.dumpFrame = 0;
        arm.totalWords = 0;
        arm.protoWords = 0;
        arm.bootBlobs = 0;
        arm.lastBlobWords = 0;
        arm.txns.clear();
        arm.txns.reserve(g_txnCap ? static_cast<size_t>(g_txnCap) + 8 : 0);
        arm.flashLog.clear();
        if (arm.flashFill.empty()) arm.flashFill.assign(0x10000, 0xFF);
        arm.audioIn.clear();
        arm.audioOut.clear();
        arm.spiWord = 0;
        arm.spiByteIdx = 0;
        arm.spiRespWord = 0;
        arm.spiPendingResp = 0;
        arm.rtReplyWord = 0;
        arm.lastExchangeTx = 0;
        arm.hreqWords = 0;
        arm.hreqPollsSum = 0;
        arm.hreqPollsMax = 0;
        arm.hreqPollsThisWord = 0;
        arm.hreqTimeouts = 0;
        arm.hreqAbandonedPolls = 0;     // Option C19 Step 3
        arm.hreqPolls = 0;
        arm.hreqBusy = 0;
        arm.spiWrites = 0;
        arm.dspResets = 0;
        arm.flState = 0;
        arm.pclkDiv = 1;
        arm.pllcon = 0;
        arm.hostPanelPressed = &hostPressed;
        arm.hostPanelKnob = hostKnob;
        arm.hostAdc = hostAdc;
        arm.hostJacks = &hostJacks;          // Option C11: the P3 jack-sense lines
        if (pendingFlash.size() == kPatchSize)
        {
            // the plugin restore path: loadFlash() before prepare()
            uc_mem_protect(arm.uc, FLASH_BASE, FLASH_SIZE, UC_PROT_ALL);
            const bool ok = uc_mem_write(arm.uc, kPatchBase, pendingFlash.data(), pendingFlash.size()) == UC_ERR_OK;
            uc_mem_protect(arm.uc, FLASH_BASE, FLASH_SIZE, UC_PROT_READ | UC_PROT_EXEC);
            if (!ok) std::fprintf(stderr, "[engine] loadFlash: writing the patch area failed\n");
        }
        pendingFlash.clear();
        arm.installAudio();
        applyCoreSwitches();

        {
            uint64_t ahead = static_cast<uint64_t>(rtAheadMs * 1e-3 * 1e8);
            const uint64_t minAhead = armClockCycles(rtArmSlice) * 2 + 2 * kDspCyclesPerFrame;
            if (ahead < minAhead) ahead = minAhead;
            sh.aheadCycles.store(ahead);
        }
        rt = new RtDsp();
        rt->dsp = &dsp;
        rt->arm = &arm;
        rt->sh = &sh;
        rt->blockFrames = 64;
        /*	Option C16 Step 3: this instance's host callbacks travel with the RtDsp, not in a
            process-wide pointer (see run(): the DSP thread binds them itself). The host-thread
            copies below are for prepare()/stop() on this thread only.
        */
        engineAudio.ctx = this;
        engineAudio.rx = &Impl::rxThunk;
        engineAudio.tx = &Impl::txThunk;
        engineAudio.pace = &Impl::dspPaceThunk;      // Option C12: the DSP's pacing gate
        rt->audio = &engineAudio;
        RtDsp::s_instance = rt;
        g_rtShared = &sh;
        g_rtEngineAudio = &engineAudio;
        // Option C11: the analog model at the host rate. The shelf and the dual-range ADC run
        // before the down-converter; U19 and the master volume after the up-converter (see
        // process()). analogIn holds the filter state, so a fresh boot starts clean; the
        // coefficients depend on the rate, so they are rebuilt for every run (a host may have
        // re-prepared at a different rate, which is exactly the offline-bounce case).
        analogIn.init(configuredRate);
        dcL.init(configuredRate);
        dcR.init(configuredRate);
        /*	Option C25: the 7.5 kHz split (input lift 1/L, output low-pass L). Both biquads run at
            the DSP rate, so they do not depend on the host rate; init() is where the legacy
            switch (POD_SPLIT_LEGACY) is read, i.e. on this thread, never on the audio path.
        */
        split.init();
        analogIn.setTrimDb(trimDb.load(std::memory_order_relaxed));
        outGainNow = analogLegacy.load(std::memory_order_relaxed)
                         ? 1.0
                         : AnalogOutput::gain(masterVol.load(std::memory_order_relaxed));
        g_panelLedObserver = &Impl::panelThunk;

        dsp.dsp.setInterpreterMode(true);           // bootstrap on the interpreter (C9 rules)
        if (COSIM_HAVE_JIT) dsp.dsp.clearOpcodeCache();

        // Option C10: a fresh boot starts muted (the hardware is silent until the firmware
        // reaches play mode); the start-up accounting starts clean.
        muted.store(true, std::memory_order_release);
        muteEndedSec.store(-1.0, std::memory_order_relaxed);
        framesAtUnmute.store(0, std::memory_order_relaxed);
        lowWater.store(~0ull, std::memory_order_relaxed);
        lowWaterFrame.store(0, std::memory_order_relaxed);
        inLowWater.store(~0ull, std::memory_order_relaxed);
        underBefore.store(0, std::memory_order_relaxed);
        underAfter.store(0, std::memory_order_relaxed);
        inputUnderrunAfter.store(0, std::memory_order_relaxed);
        inputUnderFirst.store(~0ull, std::memory_order_relaxed);
        inputUnderLast.store(0, std::memory_order_relaxed);
        convMismatch.store(0, std::memory_order_relaxed);
        underBlocksAfter.store(0, std::memory_order_relaxed);
        firstUnderAfter.store(~0ull, std::memory_order_relaxed);
        lastTxWall.store(0.0, std::memory_order_relaxed);
        lastTxSpi.store(0, std::memory_order_relaxed);
        armSpiWordsPub.store(0, std::memory_order_relaxed);
        armStatePub.store(0, std::memory_order_relaxed);
        {
            std::lock_guard<std::mutex> lk(stallMtx);
            stallLog.clear();
            stallLog.reserve(64);       // Option C13: never reallocates in the audio thread
            stallCountPub.store(0, std::memory_order_relaxed);
        }
        // The one clock and the rendezvous of the *previous* run are still in RtShared: stop()
        // leaves sh.stop set, and the new threads would exit at once - the engine would report
        // "started" and then produce nothing (this is what broke the plugin's state restore,
        // which stops and restarts the engine). Reset everything a run owns.
        sh.stop.store(false, std::memory_order_relaxed);
        sh.tArm.store(0, std::memory_order_relaxed);
        sh.tDsp.store(0, std::memory_order_relaxed);
        sh.reqSeq.store(0, std::memory_order_relaxed);
        sh.reqAck.store(0, std::memory_order_relaxed);
        sh.reqKind.store(0, std::memory_order_relaxed);
        sh.reqData.store(0, std::memory_order_relaxed);
        sh.reqTime.store(0, std::memory_order_relaxed);
        sh.reqResult.store(0, std::memory_order_relaxed);
        sh.frames.store(0, std::memory_order_relaxed);
        sh.dspInstr.store(0, std::memory_order_relaxed);
        sh.dspPc.store(0, std::memory_order_relaxed);
        sh.programLoaded.store(false, std::memory_order_relaxed);
        sh.dspIdleClock.store(true, std::memory_order_relaxed);
        sh.dspParked.store(false, std::memory_order_relaxed);
        // Option C12: the scheduling mode of this run. The DSP is the clock master (it produces
        // audio paced by the host and never waits for the ARM), the ARM follows O behind it, and
        // the host's input gate is closed until the firmware has settled (the boot runs as
        // before, on ring room alone). rtClockOffsetMs() is the offset the report measures.
        sh.dspMaster.store(true, std::memory_order_relaxed);
        sh.armOffset.store(static_cast<uint64_t>(kArmOffsetMs * 1e-3 * kDspHz), std::memory_order_relaxed);
        sh.prodReady.store(false, std::memory_order_release);
        sh.lastOpArm.store(0, std::memory_order_relaxed);
        sh.lastOpDsp.store(0, std::memory_order_relaxed);
        sh.leadMin.store(0, std::memory_order_relaxed);
        sh.leadMax.store(0, std::memory_order_relaxed);
        sh.spaceMin.store(~0ull, std::memory_order_relaxed);
        sh.armEscape.store(false, std::memory_order_relaxed);
        for (auto& b : leadHist) b.store(0, std::memory_order_relaxed);
        leadWorstNeg.store(0, std::memory_order_relaxed);
        leadMaxPub.store(0, std::memory_order_relaxed);
        dspParksLocal = 0;
        dspParkUsLocal = 0.0;
        dspParksPub.store(0, std::memory_order_relaxed);
        dspParkUsPub.store(0, std::memory_order_relaxed);
        framesPub.store(0, std::memory_order_relaxed);
        settledPub.store(false, std::memory_order_relaxed);
        settleFramePub.store(0, std::memory_order_relaxed);
        armInstrPub.store(0, std::memory_order_relaxed);
        blocksPub.store(0, std::memory_order_relaxed);
        fatalPub.store(false, std::memory_order_relaxed);
        fatalMsg.clear();
        procCount = 0;
        procHead = 0;
        outRing.clear();
        inRing.clear();
        hostOut.clear();
        latencyDebt.store(0, std::memory_order_relaxed);
        padAccEng = 0.0;

        resetButtons();                 // C39
        running.store(true);
        dsp56k::g_hostService = &RtDsp::hostServiceThunk;
        reloadSourceEngine(this);       // Option C20: the reload window's engine-side counters
        dspThread = std::thread([this] { ProAudioThread pro(1); rt->run(); });
        armThread = std::thread([this] { ProAudioThread pro(2); runArm(); });
        // Option C12: the DSP thread is the one the audio depends on now (it waits for the host
        // and must wake within one block), and the ARM thread runs flat out whenever it can -
        // at the same priority it could delay the DSP's wakeups by a millisecond or two, which is
        // exactly the dip the 60 s stress runs showed (a ring with 51 of 215 samples left, 94
        // samples padded once). Give the DSP thread the higher priority.
#if defined(_WIN32)
        SetThreadPriority(dspThread.native_handle(), THREAD_PRIORITY_HIGHEST);
        SetThreadPriority(armThread.native_handle(), THREAD_PRIORITY_ABOVE_NORMAL);
#endif
        ready.store(true, std::memory_order_release);
        started.store(true);
        return true;
    }

    void stop()
    {
        ready.store(false, std::memory_order_release);   // process() turns to silence at once
        if (!started.load())
        {
            arm.destroy();
            return;
        }
        sh.stop.store(true, std::memory_order_relaxed);
        rtNotify(sh.mtx, sh.cvDsp);
        rtNotify(sh.mtx, sh.cvArm);
        paceCv.notify_all();
        if (armThread.joinable()) { armThread.join(); std::fprintf(stderr, "[engine] stop: arm joined\n"); }
        if (dspThread.joinable()) { dspThread.join(); std::fprintf(stderr, "[engine] stop: dsp joined\n"); }
        /*	Option C18 Step 1: the park distribution, printed after the DSP thread has finished (so
            the plain counters are no longer being written).
        */
        if (dbgPark)
        {
            const uint32_t cps = cpsNow ? cpsNow : 1600;
            std::fprintf(stderr, "[park] %llu parks; instructions since the last ESAI slot (%u per slot): ",
                         (unsigned long long)parkTotal, cps);
            for (int i = 0; i < 8; ++i)
                std::fprintf(stderr, "%u-%u: %llu%s", (cps * i) / 8, (cps * (i + 1)) / 8,
                             (unsigned long long)parkHist[i], i == 7 ? "" : ", ");
            std::fprintf(stderr, "\n[park] why: room full %llu, no input %llu, both %llu; pending request "
                                 "at a park: %llu (t_op - T_dsp: <0 %llu, <1 frame %llu, <10 frames %llu, "
                                 "<100 frames %llu, more %llu)\n",
                         (unsigned long long)parkRoom, (unsigned long long)parkInput,
                         (unsigned long long)parkBoth, (unsigned long long)parkPend,
                         (unsigned long long)parkPendDelta[0], (unsigned long long)parkPendDelta[1],
                         (unsigned long long)parkPendDelta[2], (unsigned long long)parkPendDelta[3],
                         (unsigned long long)parkPendDelta[4]);
        }
        dsp56k::g_hostService = nullptr;
        g_rtEngineAudio = nullptr;
        g_panelLedObserver = nullptr;
        g_rtShared = nullptr;
        g_arm = nullptr;
        g_dspm = nullptr;
        started.store(false);
        running.store(false);
        std::fprintf(stderr, "[engine] stop: deleting the rt\n");
        if (rt) { dspCpu = rt->cpu; dspWall = rt->wall; dspInstr = rt->dsp ? rt->dsp->dsp.getInstructionCounter() : 0;
                   dspExecMaxUs = rt->execMaxUs; dspGateMaxUs = rt->gateMaxUs;
                   dspExecSpikes = rt->execSpikes; dspExecSpikeFrame = rt->execSpikeFrame; delete rt; rt = nullptr; }
        std::fprintf(stderr, "[engine] stop: destroying the arm\n");
        arm.destroy();
        std::fprintf(stderr, "[engine] stop: arm destroyed\n");
#if defined(_WIN32)
        timeEndPeriod(1);
#endif
    }

    /*	Option C16 Step 3: the instance a static thunk (the panel LED observer) belongs to. It is
        thread_local: each engine's ARM thread binds its own instance (runArm), so two engines in
        one host do not take each other's panel state. */
    static thread_local Impl* g_engine;
};
thread_local PodEngine::Impl* PodEngine::Impl::g_engine = nullptr;

/*	PODSCHEME (Option C20): the engine's reload-window counters. Everything here is a plain counter
	the emulation threads already keep; the reload window only reads them twice (at the RESET_DSP
	edge, on the ARM thread, and at the first non-zero output, on the DSP thread), so a stale read
	of a byte or two does not matter - it is a diagnostic, and the summary's whole-run totals are
	the authoritative figures.
*/
static PodEngine::Impl* s_reloadImpl = nullptr;
static RtDsp* s_reloadRt = nullptr;

static uint64_t reloadEmuEngine()
{
    return s_reloadRt ? s_reloadRt->tDspNow() : 0;
}
static uint64_t reloadFramesEngine()
{
    return s_reloadRt ? s_reloadImpl->sh.frames.load(std::memory_order_relaxed) : 0;
}
static uint64_t reloadPaddedEngine()
{
    return s_reloadImpl ? s_reloadImpl->underAfter.load(std::memory_order_relaxed) : 0;
}
static uint64_t reloadArmOpsEngine()
{
    return s_reloadImpl ? s_reloadImpl->arm.rtRendezvous : 0;
}
static uint64_t reloadArmWaitEngine()
{
    return s_reloadImpl ? s_reloadImpl->arm.rtRendezvousWaitUs : 0;
}
static uint64_t reloadExecEngine()
{
    return s_reloadRt ? s_reloadRt->execWallUs : 0;
}
static uint64_t reloadExecInterpEngine()
{
    return s_reloadRt ? s_reloadRt->execInterpUs : 0;
}
static uint64_t reloadGateEngine()
{
    return s_reloadRt ? s_reloadRt->gateWallUs : 0;
}
static uint64_t reloadIdleEngine()
{
    return s_reloadRt ? s_reloadRt->waitWorkUs : 0;
}
static uint64_t reloadAllocEngine()
{
    return podalloc::kindCounts(podalloc::kDsp).allocs;
}

static void reloadSourceEngine(PodEngine::Impl* _impl)
{
    s_reloadImpl = _impl;
    s_reloadRt = _impl ? _impl->rt : nullptr;
    g_reload.src.emu = &reloadEmuEngine;
    g_reload.src.frames = &reloadFramesEngine;
    g_reload.src.padded = &reloadPaddedEngine;
    g_reload.src.armOps = &reloadArmOpsEngine;
    g_reload.src.armWaitUs = &reloadArmWaitEngine;
    g_reload.src.execUs = &reloadExecEngine;
    g_reload.src.execInterpUs = &reloadExecInterpEngine;
    g_reload.src.gateUs = &reloadGateEngine;
    g_reload.src.idleUs = &reloadIdleEngine;
    g_reload.src.allocDsp = &reloadAllocEngine;
}

// ---------------------------------------------------------------- PodEngine: setup
PodEngine::PodEngine()
    : m_impl(new Impl())
{
    // Option C11: the defaults are the hardware's, i.e. the panel switch the user's POD has
    // (DIRECT / A.I.R. on) and the left direct output only (see FINDINGS_ANALOG_IO.md section 5).
    setAnalog(AnalogOptions());
}

PodEngine::~PodEngine()
{
    if (m_impl)
    {
        m_impl->stop();
        PodEngine::Impl::g_engine = nullptr;
        delete m_impl;
        m_impl = nullptr;
    }
}

bool PodEngine::loadFirmware(const std::string& path)
{
    std::vector<uint8_t> image;
    FirmwareInfo info;
    if (!loadMpf(path, image, info))
    {
        m_error = info.error.empty() ? std::string("cannot decode ") + path : info.error;
        return false;
    }
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "v%u.%02X, %u bytes image, SysEx %u bytes (%u per HEAD), %u blocks, "
                  "%u bad block checksums",
                  info.version >> 8, info.version & 0xFF, info.imageLen, info.sysexLen,
                  info.headSysexLen, info.blocks, info.blockChecksumBad);
    m_fwInfo = buf;
    return loadFirmwareImage(image);
}

bool PodEngine::loadFirmwareImage(const std::vector<uint8_t>& decoded)
{
    if (decoded.size() < 100000)
    {
        m_error = "decoded image too short";
        return false;
    }
    if (m_impl->started.load())
    {
        m_error = "loadFirmwareImage: engine already running (shutdown first)";
        return false;
    }
    m_impl->image = decoded;
    return true;
}

bool PodEngine::setHostSampleRate(double hz)
{
    if (hz < 8000.0 || hz > 384000.0)
    {
        m_error = "unsupported host sample rate";
        return false;
    }
    if (m_impl->started.load())
    {
        m_error = "setHostSampleRate: engine already running";
        return false;
    }
    m_hostRate = hz;
    return true;
}

void PodEngine::prepare(int maxBlock, double latencyMs)
{
    Impl& e = *m_impl;
    if (!e.image.size())
    {
        m_error = "prepare: no firmware loaded";
        return;
    }
    if (maxBlock <= 0) maxBlock = 128;
    // Option C12: the output ring is the engine's whole latency budget: the DSP fills it and
    // the host drains a block per process() call. The caller asks for it in ms (the plugin's
    // "Latency" parameter); the floor is one host block plus the up-converter's priming, or a
    // single process() call could outlast the whole ring.
    const double blockEng = double(maxBlock) * kSampleRate / m_hostRate;
    // Option C12: TWO host blocks, not one. The DSP can only produce from the input the host has
    // written, so within one process() call the host reads a block before the DSP has converted
    // the block it just wrote; the ring must therefore hold the in-flight block plus the one
    // being served, or every late block would starve. With two blocks the ring does not drain
    // during a host stall (nothing is produced AND nothing is consumed), which is why the old
    // 24 ms ring is no longer needed.
    // C40: this floor really is two blocks now (it was three, so the plugin's setting "2" did
    // nothing). Two blocks cover any host call that is late by less than a block; a paused DSP
    // thread, the reason for three, is prevented by the Pro Audio class (ProAudioThread).
    const size_t minFill = static_cast<size_t>(2.0 * blockEng + 0.5) + 20;
    size_t fill;
    // The default (latencyMs < 0) is three blocks, like the plugin's own default.
    if (latencyMs < 0.0) fill = static_cast<size_t>(3.0 * blockEng + 0.5) + 20;
    else                 fill = static_cast<size_t>(latencyMs * 1e-3 * kSampleRate + 0.5) + 20;
    if (fill < minFill) fill = minFill;
    if (const char* s = std::getenv("PODSCHEME_RING_SAMPLES")) fill = static_cast<size_t>(std::max(1, std::atoi(s)));   // C40: tests
    if (fill + 64 > 8192)
    {
        m_error = "prepare: the requested latency does not fit the ring (max 8192 samples)";
        return;
    }
    const size_t oldFill = e.paceHigh.load(std::memory_order_relaxed);
    e.paceHigh.store(fill, std::memory_order_relaxed);
    // Option C12: the input ring is a block buffer, not a latency budget. The DSP is gated on
    // the host's input (dspMayRun), so it consumes what the host writes as it arrives; priming
    // it (C10 did, with 10 ms of silence) would delay the audio by that much. inFill = 0 keeps
    // it out of latencySamples() too.
    e.inFill = 0;
    e.maxBlock = maxBlock;

    if (e.started.load())
    {
        // The host resized its blocks: rebuild what depends on the block size, keep the
        // firmware (and its presets) running. A rate change needs shutdown() first.
        if (std::fabs(e.configuredRate - m_hostRate) > 0.5)
        {
            m_error = "prepare: rate changed while running (shutdown first)";
            return;
        }
        // Export-latency fix: the real delay follows the reported one. A LOWER target is skipped
        // from the ring by pumpOut(); a HIGHER one is served there as silence. Both run on the
        // message thread inside the plugin's beginEngineChange(), so the audio thread is outside
        // process() here.
        if (fill > oldFill) e.fillPending.store(true, std::memory_order_relaxed);
        e.delayAdjust.fetch_add(static_cast<int64_t>(fill) - static_cast<int64_t>(oldFill),
                                std::memory_order_relaxed);
        e.downBuf.resize(e.down.maxOut(e.maxBlock) + 8);
        e.downBufHot.resize(e.downHot.maxOut(e.maxBlock) + 8);
        e.upBuf.resize(e.up.maxOut(e.maxBlock * 4) + 16);
        e.upBufR.resize(e.upR.maxOut(e.maxBlock * 4) + 16);
        e.cleanScratch.resize(static_cast<size_t>(e.maxBlock) + 8);
        e.hotScratch.resize(static_cast<size_t>(e.maxBlock) + 8);
        // Option C13: the host queue's capacity, sized for a block plus the converter's priming
        const size_t qcap = static_cast<size_t>(e.maxBlock) * 3 + 256;
        if (e.hostOut.buf.size() < qcap + 1) { e.hostOut.init(qcap); e.hostOutR.init(qcap); }
        return;
    }
    e.delayAdjust.store(0, std::memory_order_relaxed);
    e.fillPending.store(false, std::memory_order_relaxed);
    e.inRing.init(8192);
    e.pairScratch.resize(8192);
    e.outRing.init(8192);
    e.outRingR.init(8192);
    if (!e.down.init(static_cast<int>(m_hostRate + 0.5), static_cast<int>(kSampleRate), 32) ||
        !e.downHot.init(static_cast<int>(m_hostRate + 0.5), static_cast<int>(kSampleRate), 32) ||
        !e.up.init(static_cast<int>(kSampleRate), static_cast<int>(m_hostRate + 0.5), 32) ||
        !e.upR.init(static_cast<int>(kSampleRate), static_cast<int>(m_hostRate + 0.5), 32))
    {
        m_error = "resampler init failed";
        return;
    }
    e.configuredRate = m_hostRate;
    e.downBuf.resize(e.down.maxOut(e.maxBlock) + 8);
    e.downBufHot.resize(e.downHot.maxOut(e.maxBlock) + 8);
    e.upBuf.resize(e.up.maxOut(e.maxBlock * 4) + 16);
    e.upBufR.resize(e.upR.maxOut(e.maxBlock * 4) + 16);
    e.engBuf.resize(8192);
    e.engBufR.resize(8192);
    e.cleanScratch.resize(static_cast<size_t>(e.maxBlock) + 8);
    e.hotScratch.resize(static_cast<size_t>(e.maxBlock) + 8);
    e.hostOut.init(static_cast<size_t>(e.maxBlock) * 3 + 256);
    e.hostOutR.init(static_cast<size_t>(e.maxBlock) * 3 + 256);
    e.inScratch.assign(8192, 0.0f);      // Option C13: the trim path's buffer, allocated once
    e.procCount = 0;
    e.procHead = 0;
    Impl::g_engine = &e;
    if (!e.start(m_error)) return;
}

void PodEngine::shutdown()
{
    if (m_impl) m_impl->stop();
}

// ---------------------------------------------------------------- process
void PodEngine::process(const float* in, float* out, int n)
{
    processImpl(in, out, nullptr, n, false);
}

void PodEngine::process(const float* in, float* outL, float* outR, int n)
{
    processImpl(in, outL, outR, n, false);
}

void PodEngine::processOffline(const float* in, float* outL, float* outR, int n)
{
    processImpl(in, outL, outR, n, true);
}

void PodEngine::processImpl(const float* in, float* outL, float* outR, int n, bool offline)
{
    Impl& e = *m_impl;
    if (n <= 0) return;
    const double t0 = nowSeconds();
    // Option C13 Step 1: what this callback allocates is counted (and nothing else the host
    // thread does, e.g. the UI or the test harness's own bookkeeping).
    podalloc::BlockScope allocScope;
    e.blocksPub.fetch_add(1, std::memory_order_relaxed);
    auto finish = [&]
    {
        const float ms = static_cast<float>((nowSeconds() - t0) * 1000.0);
        e.procMs[e.procHead] = ms;
        e.procHead = (e.procHead + 1) % Impl::kProcCap;
        if (e.procCount < Impl::kProcCap) ++e.procCount;
        podalloc::publish();
    };
    auto silence = [&]
    {
        if (outL) for (int i = 0; i < n; ++i) outL[i] = 0.0f;
        if (outR) for (int i = 0; i < n; ++i) outR[i] = 0.0f;
    };

    if (!e.ready.load(std::memory_order_acquire))
    {
        silence();
        finish();
        return;
    }

    // Option C11: the analog model. The two continuous settings are atomics: setAnalog() only
    // stores them, the audio thread applies them here (the trim before the input model, the
    // output stage's gain target after the up-converter, ramped over 5 ms).
    const bool legacy = e.analogLegacy.load(std::memory_order_relaxed);
    const double gainTarget = legacy ? 1.0
                                     : AnalogOutput::gain(e.masterVol.load(std::memory_order_relaxed));
    if (!legacy) e.analogIn.setTrimDb(e.trimDb.load(std::memory_order_relaxed));
    const double gcoef = 1.0 - std::exp(-1.0 / (0.005 * m_hostRate));

    // Option C10 Step 1.1: the start-up mute. The hardware is silent while it boots: no audio
    // until the firmware has settled (play mode reached) and the output ring holds its target
    // fill. The samples the host asks for meanwhile are counted apart (underrunsBeforeSettle)
    // so that "0 underruns after settle" is a meaningful pass criterion.
    // Option C11 Step 0: an offline render waits for that boot instead, so a bounce starts in
    // play mode rather than with the seconds of boot silence (see processOffline()).
    if (offline && e.muted.load(std::memory_order_acquire))
    {
        e.offlineWaiters.fetch_add(1, std::memory_order_relaxed);
        const double w0 = nowSeconds();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
        while (e.muted.load(std::memory_order_acquire) &&
               !e.fatalPub.load(std::memory_order_acquire) &&
               std::chrono::steady_clock::now() < deadline)
        {
            e.maintainMute(e.maxBlock, false);      // keeps the engine running during the boot
            e.paceCv.notify_all();
            std::unique_lock<std::mutex> lk(e.paceMtx);
            e.paceCv.wait_for(lk, std::chrono::milliseconds(2));
        }
        e.offlineWaiters.fetch_sub(1, std::memory_order_relaxed);
        e.offlineWaits.fetch_add(1, std::memory_order_relaxed);
        e.offlineWaitUs.fetch_add(static_cast<uint64_t>((nowSeconds() - w0) * 1e6),
                                  std::memory_order_relaxed);
    }
    if (e.muted.load(std::memory_order_acquire) && !e.maintainMute(n, true))
    {
        if (offline) e.offlinePadded.fetch_add(static_cast<uint64_t>(n), std::memory_order_relaxed);
        silence();
        finish();
        return;
    }

    // C40: how late this call is, counted from the previous one
    if (!offline)
    {
        if (e.slackLastStart > 0.0) Impl::slackCount(e.slackLate, (t0 - e.slackLastStart) * 1000.0 - e.slackLastMs);
        e.slackLastStart = t0;
        e.slackLastMs = 1000.0 * n / e.configuredRate;
    }
    else e.slackLastStart = 0.0;

    // The host's block may be larger than the size prepare() was given: serve it in slices
    // that fit the converter buffers instead of going silent.
    bool under = false;
    const double engPerHost = double(e.up.M()) / double(e.up.L());
    int done = 0;
    while (done < n)
    {
        const int k = std::min(n - done, e.maxBlock);
        const float* pin = in ? in + done : nullptr;
        float* pl = outL ? outL + done : nullptr;
        float* pr = outR ? outR + done : nullptr;

        // ---- host -> engine ----
        // Option C11: the analog input is applied at the HOST rate, i.e. before the
        // down-converter (which then acts as the codec's anti-alias filter) - the shelf's
        // 2.67 kHz pole and the 5 Vpp clipping are far below the host Nyquist either way.
        if (pin)
        {
            const float* srcC = pin;
            const float* srcH = pin;
            if (!legacy)
            {
                for (int i = 0; i < k; ++i)
                {
                    const CodecIn ci = e.analogIn.process(pin[i]);
                    e.cleanScratch[static_cast<size_t>(i)] = ci.clean;
                    e.hotScratch[static_cast<size_t>(i)] = ci.hot;
                }
                e.clipSamples += static_cast<uint64_t>(k);
                srcC = e.cleanScratch.data();
                srcH = e.hotScratch.data();
            }
            const int gotC = e.down.process(srcC, k, e.downBuf.data());
            const int gotH = legacy ? gotC : e.downHot.process(srcH, k, e.downBufHot.data());
            const int got = legacy ? gotC : std::min(gotC, gotH);
            if (got > 0)
            {
                for (int i = 0; i < got; ++i)
                {
                    InPair pr;
                    pr.clean = e.downBuf[static_cast<size_t>(i)];
                    pr.hot = legacy ? pr.clean : e.downBufHot[static_cast<size_t>(i)];
                    e.pairScratch[static_cast<size_t>(i)] = pr;
                }
                size_t w = e.inRing.write(e.pairScratch.data(), static_cast<size_t>(got));
                // Export fix (Claude, 2026-12-04 17:45): a bounce must never drop input. Right
                // after a re-prepare raised the target, the host runs ahead of the DSP by the
                // whole new delay plus a block, which can exceed the 8192-sample input ring
                // (a 4096 block: 8020 + 2667): the dropped input came straight off the delay
                // (C26 fix report: 178.5 ms measured against 257.5 reported). Wait for room.
                if (offline && w < static_cast<size_t>(got))
                {
                    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
                    while (w < static_cast<size_t>(got) && !e.fatalPub.load(std::memory_order_acquire) &&
                           std::chrono::steady_clock::now() < deadline)
                    {
                        rtNotify(e.sh.mtx, e.sh.cvDsp);
                        e.paceCv.notify_all();
                        // (the output ring cannot be full here: it holds at most the target, and
                        // target + one block fits the two rings, so the DSP can always drain)
                        {
                            std::unique_lock<std::mutex> lk(e.paceMtx);
                            e.paceCv.wait_for(lk, std::chrono::milliseconds(1));
                        }
                        w += e.inRing.write(e.pairScratch.data() + w, static_cast<size_t>(got) - w);
                    }
                }
                if (w < static_cast<size_t>(got))
                {
                    const int64_t lost = static_cast<int64_t>(got) - static_cast<int64_t>(w);
                    e.inputDropped += static_cast<uint64_t>(lost);
                    if (e.sh.prodReady.load(std::memory_order_relaxed))
                    {
                        const int64_t d = std::max<int64_t>(0, e.latencyDebt.load(std::memory_order_relaxed));
                        const int64_t take = std::min(d, lost);
                        if (take > 0) e.latencyDebt.fetch_sub(take, std::memory_order_relaxed);
                        if (lost > take) e.delayAdjust.fetch_add(lost - take, std::memory_order_relaxed);
                    }
                }
                if (gotC != gotH)
                {
                    // the two converters must stay in step; a mismatch is a bug worth counting
                    e.convMismatch += static_cast<uint64_t>(std::abs(gotH - gotC));
                }
            }
        }
        else
        {
            static const float zero[512] = {0};
            int left = k;
            while (left > 0)
            {
                const int z = std::min(left, 512);
                const int got = e.down.process(zero, z, e.downBuf.data());
                if (got > 0)
                {
                    for (int i = 0; i < got; ++i)
                    {
                        InPair pr;
                        pr.clean = pr.hot = e.downBuf[static_cast<size_t>(i)];
                        e.pairScratch[static_cast<size_t>(i)] = pr;
                    }
                    e.inRing.write(e.pairScratch.data(), static_cast<size_t>(got));
                }
                left -= z;
            }
        }

        // Option C12: the DSP thread may now have input to consume (it is gated on it).
        rtNotify(e.sh.mtx, e.sh.cvDsp);

        // The input ring's depth is no longer trimmed by size (that read the ring from the producer's
        // thread and dropped input nobody owed): latencyDebt keeps the delay exact instead, and a
        // ring that overflows is accounted where it is written.
        if (e.inRing.size() < e.inLowWater.load(std::memory_order_relaxed))
            e.inLowWater.store(e.inRing.size(), std::memory_order_relaxed);

        // ---- engine -> host ----
        // Option C12: the low-water mark is the headroom the ring had BEFORE this block was
        // served - the margin the DSP left the host. (C11 read it after the read, where 0 only
        // means "this block used the last sample", which is what the user's "ring low 0.0 ms"
        // was; the underrun counter is what catches an actual dropout.)
        {
            const uint64_t r = e.outRing.size();
            if (!offline && e.delayAdjust.load(std::memory_order_relaxed) == 0)     // C40
                Impl::slackCount(e.slackBehind, (double(e.paceHigh.load(std::memory_order_relaxed)) - double(r)) / kSampleRate * 1000.0);
            if (r < e.lowWater.load(std::memory_order_relaxed))
            {
                e.lowWater.store(r, std::memory_order_relaxed);
                e.lowWaterFrame.store(e.framesPub.load(std::memory_order_relaxed),
                                      std::memory_order_relaxed);
            }
        }
        int have = e.pumpOut(k, offline);
        if (offline && have < k)
        {
            // the offline render's whole point: wait for the emulator instead of padding
            e.offlineWaiters.fetch_add(1, std::memory_order_relaxed);
            const double w0 = nowSeconds();
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
            while (have < k && !e.fatalPub.load(std::memory_order_acquire) &&
                   std::chrono::steady_clock::now() < deadline)
            {
                e.paceCv.notify_all();
                rtNotify(e.sh.mtx, e.sh.cvDsp);
                {
                    std::unique_lock<std::mutex> lk(e.paceMtx);
                    e.paceCv.wait_for(lk, std::chrono::milliseconds(2));
                }
                have = e.pumpOut(k, offline);
            }
            e.offlineWaiters.fetch_sub(1, std::memory_order_relaxed);
            e.offlineWaits.fetch_add(1, std::memory_order_relaxed);
            e.offlineWaitUs.fetch_add(static_cast<uint64_t>((nowSeconds() - w0) * 1e6),
                                      std::memory_order_relaxed);
        }
        // Option C12: the DSP may have room in its output ring again.
        rtNotify(e.sh.mtx, e.sh.cvDsp);
        for (int i = 0; i < k; ++i)
        {
            if (!e.hostOut.empty())
            {
                const float l = e.hostOut.front();
                e.hostOut.pop_front();
                float r = l;
                if (!e.hostOutR.empty()) { r = e.hostOutR.front(); e.hostOutR.pop_front(); }
                // Option C11: U19's differential stage (x4.435) and the master volume pot, with a
                // 5 ms one-pole ramp so automating the master volume does not click. In legacy
                // mode the target is exactly 1.0, so the multiply is the identity.
                if (e.outGainNow != gainTarget)
                {
                    e.outGainNow += (gainTarget - e.outGainNow) * gcoef;
                    if (std::fabs(gainTarget - e.outGainNow) < 1e-7) e.outGainNow = gainTarget;
                }
                const float g = static_cast<float>(e.outGainNow);
                // Option C13 Step 4.2: the AC coupling downstream of the POD (see DcBlocker).
                // Legacy mode keeps the C11 behaviour bit-exactly (its references were taken
                // without it).
                const float yl = legacy ? l * g : e.dcL.process(l * g);
                const float yr = legacy ? r * g : e.dcR.process(r * g);
                if (pl) pl[i] = yl;
                if (pr) pr[i] = yr;
            }
            else
            {
                if (pl) pl[i] = 0.0f;
                if (pr) pr[i] = 0.0f;
                if (e.dbgPace)
                {
                    static std::atomic<int> s_rt{0};
                    if (s_rt.fetch_add(1) < 40)
                        std::fprintf(stderr, "[under] wall %.3f frame %llu hostOut %zu ring %zu in %zu "
                                             "depth %zu slot %d\n",
                                     nowSeconds() - e.startWall,
                                     (unsigned long long)e.framesPub.load(std::memory_order_relaxed),
                                     e.hostOut.size(), e.outRing.size(), e.inRing.size(),
                                     e.paceHigh.load(std::memory_order_relaxed), i);
                }
                if (offline)
                {
                    e.offlinePadded.fetch_add(1, std::memory_order_relaxed);
                    static std::atomic<int> s_reported{0};
                    if (s_reported.fetch_add(1) < 8)
                        std::fprintf(stderr, "[engine] OFFLINE PAD: frame %llu, hostOut %zu/%d, "
                                             "ring %zu, slot %d\n",
                                     (unsigned long long)e.framesPub.load(std::memory_order_relaxed),
                                     e.hostOut.size(), k, e.outRing.size(), i);
                }
                if (e.underAfter.fetch_add(1, std::memory_order_relaxed) == 0)
                    e.firstUnderAfter.store(e.framesPub.load(std::memory_order_relaxed),
                                            std::memory_order_relaxed);
                under = true;
                // a host sample with no audio: the output timeline slipped by one host sample
                e.padAccEng += engPerHost;
                if (e.padAccEng >= 1.0)
                {
                    const int64_t whole = static_cast<int64_t>(e.padAccEng);
                    e.padAccEng -= double(whole);
                    e.latencyDebt.fetch_add(whole, std::memory_order_relaxed);
                }
            }
        }
        // the ARM thread may produce again (between slices too)
        e.paceCv.notify_all();
        done += k;
    }
    if (under) e.underBlocksAfter.fetch_add(1, std::memory_order_relaxed);
    if (!offline && e.sh.prodReady.load(std::memory_order_relaxed) &&
        !e.muted.load(std::memory_order_relaxed) && e.delayAdjust.load(std::memory_order_relaxed) == 0)
    {
        const int64_t inFlight = static_cast<int64_t>(e.inRing.size()) + static_cast<int64_t>(e.outRing.size());
        const int64_t owed = std::max<int64_t>(0, e.latencyDebt.load(std::memory_order_relaxed));
        const int64_t excess = inFlight - static_cast<int64_t>(e.paceHigh.load(std::memory_order_relaxed)) - owed;
        e.flightMin = std::min(e.flightMin, excess);
        e.flightMax = std::max(e.flightMax, excess);
        if (++e.flightBlocks >= 32)
        {
            constexpr int64_t kSlack = 4;          // the two converters' block phases
            if (e.flightMin > kSlack)
            {
                e.latencyDebt.fetch_add(e.flightMin, std::memory_order_relaxed);
                e.flightExcessFixed.fetch_add(static_cast<uint64_t>(e.flightMin), std::memory_order_relaxed);
            }
            else if (e.flightMax < -kSlack)
            {
                e.delayAdjust.fetch_add(-e.flightMax, std::memory_order_relaxed);
                e.flightShortFixed.fetch_add(static_cast<uint64_t>(-e.flightMax), std::memory_order_relaxed);
            }
            e.flightMin = INT64_MAX;
            e.flightMax = INT64_MIN;
            e.flightBlocks = 0;
        }
    }
    else
    {
        e.flightMin = INT64_MAX;
        e.flightMax = INT64_MIN;
        e.flightBlocks = 0;
    }
    finish();
}

// ---------------------------------------------------------------- control
void PodEngine::midiIn(const uint8_t* bytes, int n)
{
    if (!bytes || n <= 0) return;
    m_impl->arm.uartRxPush(0, bytes, static_cast<size_t>(n));
    m_impl->midiPushes.fetch_add(1, std::memory_order_seq_cst);   // C37: after the bytes are queued
}

// C28 Step 1: the audio thread's MIDI entry point (the lock-free receive ring). Call it only
// from the thread that runs process()/processOffline().
void PodEngine::midiInAudio(const uint8_t* bytes, int n)
{
    if (!bytes || n <= 0) return;
    m_impl->arm.uartRxPushAudio(bytes, static_cast<size_t>(n));
    m_impl->midiPushes.fetch_add(1, std::memory_order_seq_cst);   // C37: lock-free, no allocation
}

// C37: the RAM watch (see the header).
void PodEngine::setRamWatch(uint32_t addr, uint32_t len)
{
    if (!m_impl) return;
    if (len > uint32_t(kRamWatchMax)) len = 0;
    m_impl->watchLen.store(0, std::memory_order_release);
    m_impl->watchAddr.store(addr, std::memory_order_release);
    m_impl->watchLen.store(len, std::memory_order_release);
}

bool PodEngine::ramWatch(RamWatch& out) const
{
    if (!m_impl) return false;
    for (int attempt = 0; attempt < 4; ++attempt)
    {
        const uint32_t s0 = m_impl->watchSeq.load(std::memory_order_acquire);
        if (s0 == 0 || (s0 & 1u) != 0) continue;
        const uint32_t len = m_impl->watchLenPub.load(std::memory_order_relaxed);
        if (len == 0 || len > uint32_t(kRamWatchMax)) return false;
        for (uint32_t w = 0; w < (len + 3) / 4; ++w)
        {
            const uint32_t v = m_impl->watchWords[w].load(std::memory_order_relaxed);
            for (uint32_t k = 0; k < 4 && 4 * w + k < len; ++k) out.bytes[4 * w + k] = uint8_t(v >> (8 * k));
        }
        out.len = len;
        out.frame = m_impl->watchFramePub.load(std::memory_order_relaxed);
        out.stableFrom = m_impl->watchStablePub.load(std::memory_order_relaxed);
        out.sameFrom = m_impl->watchSamePub.load(std::memory_order_relaxed);
        out.pushes = m_impl->watchPushesPub.load(std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_acquire);
        if (m_impl->watchSeq.load(std::memory_order_relaxed) == s0) return true;
    }
    return false;
}

uint32_t PodEngine::midiInPushes() const
{
    return m_impl ? m_impl->midiPushes.load(std::memory_order_seq_cst) : 0u;
}

void PodEngine::setPot(int ch, float v)
{
    if (ch < 0 || ch > 7) return;
    if (v < 0.0f) v = 0.0f;
    if (v > 1.0f) v = 1.0f;
    m_impl->hostAdc[ch].store(static_cast<uint32_t>(v * 1023.0f + 0.5f), std::memory_order_relaxed);
}

void PodEngine::setKnob(bool amp, int pos)
{
    if (pos < 0) pos = 0;
    if (pos > 15) pos = 15;
    m_impl->hostKnob[amp ? 0 : 1].store(static_cast<uint32_t>(pos), std::memory_order_relaxed);
}

// Option C11: the analog I/O options. The trim and the master volume are audio-path settings
// (atomics read by the audio thread); the A.I.R. switch and "Outputs used" are the firmware's
// own inputs - ADC channel 7 and the P3 jack-sense lines - so the firmware's measured behaviour
// (mute, different cab, mono switch) is what the model reproduces.
void PodEngine::setAnalog(const AnalogOptions& o)
{
    Impl& e = *m_impl;
    e.analogLegacy.store(o.legacy, std::memory_order_relaxed);
    e.trimDb.store(o.inputTrimDb, std::memory_order_relaxed);
    e.masterVol.store(o.masterVolume, std::memory_order_relaxed);
    if (o.legacy)
    {
        e.hostAdc[7].store(0x200, std::memory_order_relaxed);    // the pre-C11 mid-scale read
        e.hostJacks.store(kJackGuitar, std::memory_order_relaxed);
        return;
    }
    e.hostAdc[7].store(o.directMode ? 0x3FFu : 0x000u, std::memory_order_relaxed);
    uint32_t jacks = kJackGuitar;                                 // the guitar is always plugged
    if (o.outputs == AnalogOptions::kLeftOnly) jacks |= kJackDirLeft;
    else if (o.outputs == AnalogOptions::kLeftRight) jacks |= kJackDirLeft | kJackDirRight;
    else jacks |= kJackHeadphone;
    e.hostJacks.store(jacks, std::memory_order_relaxed);
}

AnalogOptions PodEngine::analog() const
{
    AnalogOptions o;
    const Impl& e = *m_impl;
    o.legacy = e.analogLegacy.load(std::memory_order_relaxed);
    o.inputTrimDb = e.trimDb.load(std::memory_order_relaxed);
    o.masterVolume = e.masterVol.load(std::memory_order_relaxed);
    o.directMode = e.hostAdc[7].load(std::memory_order_relaxed) >= 0x200u;
    const uint32_t j = e.hostJacks.load(std::memory_order_relaxed);
    o.outputs = (j & kJackHeadphone) != 0 ? AnalogOptions::kHeadphones
                : ((j & kJackDirRight) != 0 ? AnalogOptions::kLeftRight
                                            : AnalogOptions::kLeftOnly);
    return o;
}

void PodEngine::setButton(const char* name, bool down)
{
    if (!name) return;
    const int scan = panelSwitchByName(std::string(name));
    if (scan < 0) return;
    if (scan >= Impl::kButtonScans) return;
    // C39: one more edge for the ARM thread to play, unless the switch is already (or is going to
    // be) in that state. Lock-free, any thread.
    std::atomic<uint32_t>& edges = m_impl->buttonEdges[scan];
    uint32_t v = edges.load(std::memory_order_acquire);
    while (((v & 1u) != 0) != down && !edges.compare_exchange_weak(v, v + 1u, std::memory_order_acq_rel)) {}
}

// C33 Step 1: the HOLD gestures' presses live in their own mask and are combined where the panel
// reads them. The user's presses and a gesture's presses on the same panel switch therefore cannot
// release each other (the C28/C32 gestures drive TAP while the user may be holding it).
void PodEngine::setGestureButton(const char* name, bool down)
{
    if (!name) return;
    const int scan = panelSwitchByName(std::string(name));
    if (scan < 0) return;
    const uint32_t bit = 1u << static_cast<uint32_t>(scan);
    if (down) m_impl->gesturePressed.fetch_or(bit, std::memory_order_acq_rel);
    else m_impl->gesturePressed.fetch_and(~bit, std::memory_order_acq_rel);
    m_impl->publishPressed();
}

PanelState PodEngine::panel() const
{
    PanelState s;
    for (int i = 0; i < 3; ++i)
    {
        const uint8_t seg = static_cast<uint8_t>(m_impl->panelSeg[i].load(std::memory_order_relaxed));
        s.segments[i] = seg;
        s.digits[i] = segToChar(seg);
    }
    s.leds = m_impl->panelLeds.load(std::memory_order_relaxed);
    s.frame = m_impl->panelFrame.load(std::memory_order_relaxed);
    return s;
}

// ---------------------------------------------------------------- state
std::vector<uint8_t> PodEngine::saveFlash()
{
    std::vector<uint8_t> data;
    if (!m_impl->hostCtrl(Impl::kCtrlSave, data)) m_error = "saveFlash failed";
    return data;
}

// C26 Step 1.3: a read-back of the emulated ARM's RAM (the firmware's edit buffer lives there).
// The request is serviced by the ARM thread between emulated instructions, exactly like the flash
// save, so it is race-free; control thread only.
bool PodEngine::readRam(uint32_t addr, size_t len, std::vector<uint8_t>& out)
{
    if (len == 0 || len > (1u << 20)) return false;
    std::vector<uint8_t> data;
    if (!m_impl->hostCtrl(Impl::kCtrlPeek, data, std::string(), addr, len))
    {
        m_error = "readRam failed";
        return false;
    }
    out = std::move(data);
    return out.size() == len;
}

// C26 Step 2.3: the last value the firmware wrote to a DSP X cell. The hidden hold-TAP values are
// DSP patch data (e.g. the reverb decay coefficient at X:0xC6), so this is the read-back the
// plugin uses after a preset load. The table is updated by the ARM thread with the transactions;
// it is atomic and lock-free. Control thread only.
bool PodEngine::lastDspWrite(uint32_t addr, uint32_t& value) const
{
    return m_impl->arm.lastWrite(addr, value);
}

// MIDI_CC_RETEST (2026-12-11, test only): the firmware's UART0 TX bytes, copied on the ARM thread
// (the thread that appends to the log) so the caller sees a consistent snapshot. Nothing in the
// engine reads this; the audio path and the emulation are unchanged.
bool PodEngine::uartTx(std::vector<uint8_t>& out)
{
    std::vector<uint8_t> data;
    if (!m_impl->hostCtrl(Impl::kCtrlUart, data))
    {
        m_error = "uartTx failed";
        return false;
    }
    out = std::move(data);
    return true;
}

// C28 (test only): the allocation counters without stats()'s copies and lock.
PodEngine::AllocCounts PodEngine::allocCounts() const
{
    AllocCounts c;
    c.trace = podalloc::enabled();
    c.host = podalloc::kindCounts(podalloc::kHost).allocs;
    c.arm = podalloc::kindCounts(podalloc::kArm).allocs;
    c.dsp = podalloc::kindCounts(podalloc::kDsp).allocs;
    return c;
}

// C28 Step 1: how many UART0 messages the audio thread's receive ring dropped (full ring).
uint32_t PodEngine::uartRxDrops() const
{
    if (!m_impl) return 0;
    return m_impl->arm.uartRxDrops.load(std::memory_order_relaxed);
}

// C27 Step 3: drain the firmware's MIDI-out ring (the ARM thread fills it from the UART0 THR
// write). Lock-free SPSC: the plugin's message thread is the consumer. No allocation.
int PodEngine::readMidiOut(uint8_t* dst, int max)
{
    if (!m_impl || dst == nullptr || max <= 0) return 0;
    return m_impl->arm.readMidiOut(dst, max);
}

bool PodEngine::loadFlash(const std::vector<uint8_t>& bytes)
{
    if (bytes.size() != 106496)
    {
        m_error = "loadFlash: the image must be the patch area's 106496 bytes";
        return false;
    }
    if (!m_impl->started.load() && !m_impl->arm.uc)
    {
        // restore before prepare(): applied when the firmware image is mapped
        m_impl->pendingFlash = bytes;
        return true;
    }
    std::vector<uint8_t> data = bytes;
    const bool ok = m_impl->hostCtrl(Impl::kCtrlLoad, data);
    if (!ok) m_error = "loadFlash failed";
    return ok;
}

PodEngine::InputClampInfo PodEngine::inputClamp() const
{
    InputClampInfo i;
    i.factor = m_impl->analogIn.clipFactor();
    i.cutoffHz = m_impl->analogIn.clipCutoffHz();
    i.clippedClean = m_impl->analogIn.clippedClean();
    i.clippedHot = m_impl->analogIn.clippedHot();
    i.samples = m_impl->clipSamples;
    return i;
}

// Option C25: the 7.5 kHz split's state (control-thread use only, like inputClamp()).
PodEngine::SplitInfo PodEngine::splitInfo() const
{
    SplitInfo i;
    i.active = m_impl->split.active();
    i.clippedClean = m_impl->split.clippedClean();
    i.clippedHot = m_impl->split.clippedHot();
    i.frames = m_impl->framesPub.load(std::memory_order_relaxed);
    return i;
}

double PodEngine::latencySamples() const
{
    // input ring fill + output ring fill (engine samples, expressed at the host rate) + the
    // converters' group delay. The input ring's fill is part of the path: the DSP reads its
    // input from it, so the host's sample enters the engine that much earlier than the
    // corresponding output sample leaves.
    const double rings = double(m_impl->inFill + m_impl->paceHigh.load(std::memory_order_relaxed)) * m_hostRate / kSampleRate;
    const double upLat = m_impl->up.latencyOutput();          // host samples, engine -> host
    const double downLat = m_impl->down.latencyInput();       // host samples, host -> engine
    // Option C21: the band-limited input clamp is a linear-phase pair, so it adds exactly
    // (N-1)/L model-rate samples (36 at 48 kHz, 0.75 ms) in front of the codec. The legacy
    // analog model does not use it.
    const double clipLat = m_impl->analogLegacy.load(std::memory_order_relaxed)
                               ? 0.0
                               : m_impl->analogIn.clipDelaySamples();
    return rings + upLat + downLat + clipLat;
}

bool PodEngine::settled() const { return m_impl->settledPub.load(std::memory_order_acquire); }

bool PodEngine::running() const { return m_impl->started.load(std::memory_order_acquire); }

bool PodEngine::muted() const { return m_impl->muted.load(std::memory_order_acquire); }

uint64_t PodEngine::underrunsAfterSettle() const
{
    return m_impl->underAfter.load(std::memory_order_relaxed);
}

PodEngine::SlackStats PodEngine::slackStats() const
{
    SlackStats s;
    for (int b = 0; b < kSlackBins; ++b)
    {
        s.behind[b] = m_impl->slackBehind[b].load(std::memory_order_relaxed);
        s.late[b] = m_impl->slackLate[b].load(std::memory_order_relaxed);
    }
    s.ringMs = double(m_impl->paceHigh.load(std::memory_order_relaxed)) / kSampleRate * 1000.0;
    return s;
}

uint64_t PodEngine::frames() const { return m_impl->framesPub.load(std::memory_order_acquire); }

double PodEngine::uptimeSeconds() const
{
    const Impl& e = *m_impl;
    if (e.startWall <= 0.0) return 0.0;
    return nowSeconds() - e.startWall;
}

std::vector<StallEvent> PodEngine::stalls() const
{
    const Impl& e = *m_impl;
    std::lock_guard<std::mutex> lk(const_cast<Impl&>(e).stallMtx);
    return e.stallLog;
}

bool PodEngine::fatal() const
{
    if (m_impl->fatalPub.load(std::memory_order_acquire)) return true;
    return !m_impl->fatalMsg.empty();
}

void PodEngine::setDumpXPath(const std::string& path)
{
    g_dumpXPath = path;      // read by the DSP thread's frame callback (cosim/main.cpp)
}

EngineStats PodEngine::stats() const
{
    EngineStats s;
    const Impl& e = *m_impl;
    s.frames = e.framesPub.load(std::memory_order_acquire);
    s.blocks = e.blocksPub.load(std::memory_order_relaxed);
    s.underrunsBeforeSettle = e.underBefore.load(std::memory_order_relaxed);
    s.underrunsAfterSettle = e.underAfter.load(std::memory_order_relaxed);
    s.underruns = s.underrunsAfterSettle;          // "underruns" means real dropouts now
    s.underrunBlocksAfterSettle = e.underBlocksAfter.load(std::memory_order_relaxed);
    s.underrunBlocks = s.underrunBlocksAfterSettle;
    s.firstUnderrunAfterSettleFrame = e.firstUnderAfter.load(std::memory_order_relaxed);
    s.firstUnderrunFrame = s.firstUnderrunAfterSettleFrame;
    s.overruns = e.overrunSamples.load(std::memory_order_relaxed);
    s.inputUnderruns = e.inputUnderrunFrames.load(std::memory_order_relaxed);
    s.armInstr = e.armInstrPub.load(std::memory_order_relaxed);
    // both counters are published by their own thread: reading the DSP object or the flash
    // log from the host thread while the engine runs would be a data race
    s.dspInstr = e.sh.dspInstr.load(std::memory_order_relaxed);
    if (!e.started.load()) s.dspInstr = e.dsp.dsp.getInstructionCounter();
    s.settleFrame = e.settleFramePub.load(std::memory_order_acquire);
    s.settled = e.settledPub.load(std::memory_order_acquire);
    s.fatal = e.fatalPub.load(std::memory_order_acquire);
    s.fatalMsg = e.fatalMsg;
    s.ringDepth = e.paceHigh.load(std::memory_order_relaxed);
    s.ringLatencyMs = double(e.paceHigh.load(std::memory_order_relaxed)) / kSampleRate * 1000.0;
    const uint64_t lw = e.lowWater.load(std::memory_order_relaxed);
    s.ringLowWater = lw == ~0ull ? 0 : lw;
    s.ringLowWaterFrame = e.lowWaterFrame.load(std::memory_order_relaxed);
    s.ringLowWaterMs = double(s.ringLowWater) / kSampleRate * 1000.0;
    s.muteEndedSec = e.muteEndedSec.load(std::memory_order_relaxed);
    s.framesAtUnmute = e.framesAtUnmute.load(std::memory_order_relaxed);
    s.inputFill = e.inFill;
    // Option C12: the DSP-as-clock-master numbers - the ARM's distance behind the DSP, the DSP
    // thread's own waiting, and the tightest spacing the C6 rule achieved.
    s.leadMinCycles = e.leadWorstNeg.load(std::memory_order_relaxed);
    s.leadMaxCycles = static_cast<int64_t>(e.leadMaxPub.load(std::memory_order_relaxed));
    for (int i = 0; i < 6; ++i) s.leadHist[i] = e.leadHist[i].load(std::memory_order_relaxed);
    s.dspParks = e.dspParksPub.load(std::memory_order_relaxed);
    s.dspExecMaxUs = e.dspExecMaxUs;
    s.dspGateMaxUs = e.dspGateMaxUs;
    s.dspExecSpikes = e.dspExecSpikes;
    s.dspExecSpikeFrame = e.dspExecSpikeFrame;
    s.dspParkMs = double(e.dspParkUsPub.load(std::memory_order_relaxed)) / 1000.0;
    s.spaceMinCycles = e.sh.spaceMin.load(std::memory_order_relaxed);
    s.armOffsetMs = double(e.sh.armOffset.load(std::memory_order_relaxed)) / kDspHz * 1000.0;
    s.dspLeadAtOpMinMs = double(e.sh.leadMin.load(std::memory_order_relaxed)) / kDspHz * 1000.0;
    s.dspLeadAtOpMaxMs = double(e.sh.leadMax.load(std::memory_order_relaxed)) / kDspHz * 1000.0;
    {
        const uint64_t ilw = e.inLowWater.load(std::memory_order_relaxed);
        s.inputLowWater = ilw == ~0ull ? 0 : ilw;
    }
    s.inputDropped = e.inputDropped.load(std::memory_order_relaxed);
    s.inputUnderrunsAfterSettle = e.inputUnderrunAfter.load(std::memory_order_relaxed);
    s.inputUnderrunFirstFrame = e.inputUnderFirst.load(std::memory_order_relaxed);
    s.inputUnderrunLastFrame = e.inputUnderLast.load(std::memory_order_relaxed);
    s.converterMismatch = e.convMismatch.load(std::memory_order_relaxed);
    // Option C17 Step 1: the HREQ handshake (written by the ARM thread only)
    s.hreqWords = e.arm.hreqWords;
    s.hreqPolls = e.arm.hreqPolls;
    s.hreqMax = e.arm.hreqPollsMax;
    s.hreqTimeouts = e.arm.hreqTimeouts;
    s.hreqAbandonedPolls = e.arm.hreqAbandonedPolls;   // Option C19 Step 3
    s.hreqBusy = e.arm.hreqBusy;
    s.hreqStarved = e.arm.rtHreqStarved;
    s.stallCount = e.stallCountPub.load(std::memory_order_relaxed);
    s.armSliceMaxMs = e.armSliceMaxMs.load(std::memory_order_relaxed);
    s.armSliceMaxPc = e.armSliceMaxPc.load(std::memory_order_relaxed);
    s.rendezvousWaitMs = e.rdvWallPub.load(std::memory_order_relaxed) * 1000.0;
    s.rendezvousOps = e.rdvOpsPub.load(std::memory_order_relaxed);
    s.rendezvousTimeouts = e.rdvTimeoutPub.load(std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lk(const_cast<Impl&>(e).stallMtx);
        if (!e.stallLog.empty())
        {
            s.stallMaxMs = e.stallLog.front().ms;
            s.stallMaxFrame = e.stallLog.front().frame;
        }
    }
    double sum = 0.0;
    for (size_t i = 0; i < e.procCount; ++i) sum += e.procMs[i];
    s.processMeanMs = e.procCount ? sum / double(e.procCount) : 0.0;
    if (e.procCount)
    {
        std::vector<float> v(e.procMs, e.procMs + e.procCount);
        std::sort(v.begin(), v.end());
        auto q = [&](double p) { return double(v[std::min(v.size() - 1, size_t(p * v.size()))]); };
        s.processWorstMs = double(v.back());
        s.processP50Ms = q(0.50);
        s.processP99Ms = q(0.99);
        s.processP999Ms = q(0.999);
    }
    const double wall = e.armWall;
    s.armCpuPercent = wall > 0 ? 100.0 * e.armCpu / wall : 0.0;
    s.dspCpuPercent = e.dspWall > 0 ? 100.0 * e.dspCpu / e.dspWall : 0.0;
    s.paceWaitMs = e.paceWaitUs / 1000.0;
    s.r2WaitMs = e.r2WaitUs / 1000.0;
    s.paceWaits = e.paceWaits;
    s.offlineWaits = e.offlineWaits.load(std::memory_order_relaxed);
    s.offlineWaitsMs = e.offlineWaitUs.load(std::memory_order_relaxed) / 1000.0;
    s.offlinePadded = e.offlinePadded.load(std::memory_order_relaxed);
    s.flashOps = e.started.load() ? e.flashOpsPub.load(std::memory_order_relaxed)
                                  : e.arm.flashOpsCount;
    // Option C13 Step 1: the zero-allocation proof's numbers
    s.allocTrace = podalloc::enabled();
    {
        const podalloc::Counts a = podalloc::kindCounts(podalloc::kArm);
        const podalloc::Counts d = podalloc::kindCounts(podalloc::kDsp);
        const podalloc::Counts h = podalloc::kindCounts(podalloc::kHost);
        s.allocArm = a.allocs; s.allocDsp = d.allocs; s.allocHost = h.allocs;
        s.freeArm = a.frees; s.freeDsp = d.frees;
        s.allocBytesArm = a.bytes; s.allocBytesDsp = d.bytes;
    }
    s.latencyMs = latencySamples() * 1000.0 / m_hostRate;
    return s;
}

// Option C10: the cheap status polled by a UI at 30 Hz. Atomics only, no allocation.
PodEngine::Status PodEngine::status() const
{
    Status s;
    const Impl& e = *m_impl;
    s.running = e.started.load(std::memory_order_acquire);
    s.settled = e.settledPub.load(std::memory_order_acquire);
    s.muted = e.muted.load(std::memory_order_acquire);
    s.fatal = e.fatalPub.load(std::memory_order_acquire);
    s.fatalMsg = e.fatalMsg;
    s.frames = e.framesPub.load(std::memory_order_acquire);
    s.blocks = e.blocksPub.load(std::memory_order_relaxed);
    s.underrunsAfterSettle = e.underAfter.load(std::memory_order_relaxed);
    s.underrunsBeforeSettle = e.underBefore.load(std::memory_order_relaxed);
    s.overruns = e.overrunSamples.load(std::memory_order_relaxed);
    s.inputUnderruns = e.inputUnderrunFrames.load(std::memory_order_relaxed);
    s.inputDropped = e.inputDropped.load(std::memory_order_relaxed);
    s.inputUnderrunsAfterSettle = e.inputUnderrunAfter.load(std::memory_order_relaxed);
    s.inputUnderrunFirstFrame = e.inputUnderFirst.load(std::memory_order_relaxed);
    s.inputUnderrunLastFrame = e.inputUnderLast.load(std::memory_order_relaxed);
    s.converterMismatch = e.convMismatch.load(std::memory_order_relaxed);
    s.armCpuPercent = e.armCpuLive.load(std::memory_order_relaxed);
    s.dspCpuPercent = e.dspCpuLive.load(std::memory_order_relaxed);
    s.ringDepthMs = double(e.paceHigh.load(std::memory_order_relaxed)) / kSampleRate * 1000.0;
    const uint64_t lw = e.lowWater.load(std::memory_order_relaxed);
    s.ringLowWaterMs = lw == ~0ull ? 0.0 : double(lw) / kSampleRate * 1000.0;
    s.inputFillMs = double(e.inFill) / kSampleRate * 1000.0;
    const uint64_t ilw = e.inLowWater.load(std::memory_order_relaxed);
    s.inputLowWaterMs = ilw == ~0ull ? 0.0 : double(ilw) / kSampleRate * 1000.0;
    s.muteEndedSec = e.muteEndedSec.load(std::memory_order_relaxed);
    s.armInstr = e.armInstrPub.load(std::memory_order_relaxed);
    s.dspInstr = e.sh.dspInstr.load(std::memory_order_relaxed);
    s.flashOps = e.flashOpsPub.load(std::memory_order_relaxed);
    s.offlinePadded = e.offlinePadded.load(std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lk(const_cast<Impl&>(e).stallMtx);
        if (!e.stallLog.empty()) s.stallMaxMs = e.stallLog.front().ms;
    }
    s.latencyMs = latencySamples() * 1000.0 / m_hostRate;
    return s;
}

bool PodEngine::writeTranscript(const std::string& path)
{
    if (!m_impl->arm.uc)
    {
        m_error = "writeTranscript: engine not prepared";
        return false;
    }
    std::vector<uint8_t> none;
    if (!m_impl->hostCtrl(Impl::kCtrlTranscript, none, path))
    {
        m_error = "writeTranscript: the engine thread did not answer";
        return false;
    }
    return true;
}

} // namespace pod



















