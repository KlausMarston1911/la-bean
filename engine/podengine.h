// Option C9 Step 2: the headless POD 2.0 engine -- the library the plugin wraps.
//
// The engine owns the ARM (Unicorn) and DSP (dsp56300 core) threads and the emulated clock
// between them (the C6 rendezvous design); the host thread calls process() once per audio
// block and only moves samples: the resampler, the lock-free rings and the panel decode are
// inside. Firmware: the user supplies Line 6's .mpf file; loadFirmware() decodes it in
// process (engine/poddecode.cpp) -- no decoded.bin is needed.
//
// Sample rates: the DSP runs at 31,250 Hz; setHostSampleRate() picks the host rate and the
// rational resampler (engine/podresample.cpp, L/M = host/31250 reduced).
//
// Option C10 (Step 1): the start-up mute and the ring depth.
//   * process() outputs silence until the firmware has settled and the output ring holds its
//     target fill (the hardware is silent while it boots). Samples the host asked for while
//     muted are counted apart from the samples lost after the mute lifted.
//   * prepare(maxBlock, latencyMs) sets the ring's target fill: the engine's own latency in
//     milliseconds of 31.25 kHz audio. -1 selects the default (24 ms, see the C10 report).
//   * The engine measures the production stalls (gaps between produced frames) with the SPI
//     traffic the ARM did during them, so a "no audio for 18 ms" event has a mechanism.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace pod
{

// The front-panel display, decoded from the LED matrix (schematic sheet 6): three 7-segment
// digits multiplexed by LED_GROUP0..2 and eight discrete LEDs driven by LED_IMAGE8..15.
struct PanelState
{
    char digits[3] = {' ', ' ', ' '};   // '0'..'9' and letters the firmware shows ('P','o','d'..)
    uint8_t segments[3] = {0, 0, 0};    // raw segment bits per digit: bit0=a .. bit6=g, bit7=DP
    uint32_t leds = 0;                  // bit i = discrete LED i lit (see kLedNames)
    uint64_t frame = 0;                 // engine frame at which the state was last latched
};

// The eight discrete LEDs, in the order of schematic sheet 6 (LED_IMAGE8..15).
extern const char* const kLedNames[8];

// One gap in the engine's frame production (Option C10 Step 1.3): no frame was handed to the
// ring for `ms` of wall time. `spiWords` is how many ARM<->DSP protocol words the ARM
// transferred during the gap (a preset load is hundreds of them; idle play is a handful).
struct StallEvent
{
    double sec = 0.0;           // wall seconds since prepare(), at the end of the gap
    double ms = 0.0;            // the gap's wall duration
    uint64_t frame = 0;         // engine frame of the first frame after the gap
    uint64_t gapFrames = 0;     // ms * 31.25: engine frames of audio that went unproduced
    uint64_t ringAtEnd = 0;     // output ring level when production resumed (engine samples)
    uint64_t depth = 0;         // the ring's target fill at that moment
    uint64_t spiWords = 0;      // ARM->DSP words transferred during the gap
    uint64_t armInstr = 0;      // ARM instructions executed during the gap (0 = the ARM was
                                // blocked: a rendezvous or a descheduled thread)
    uint64_t dspInstr = 0;      // DSP instructions executed during the gap
    uint32_t armState = 0;      // what the ARM thread was doing when production resumed
    uint32_t dspOvershoot = 0;  // cycles the DSP ran past T_arm at its last stop (R1 overshoot)
};

struct EngineStats
{
    uint64_t frames = 0;            // engine frames produced (31.25 kHz), since power-on
    uint64_t blocks = 0;            // process() calls
    uint64_t underruns = 0;         // process() had to pad: the ring was short (both phases)
    uint64_t underrunBlocks = 0;    // process() calls with at least one padded sample
    uint64_t firstUnderrunFrame = ~0ull;  // engine frame at the first padded sample
    // Option C10: the two phases of an engine's life, counted apart. "Before settle" is the
    // start-up mute: the firmware is booting or the ring is still filling, and the hardware
    // would be silent too. "After settle" is a real dropout and the pass criterion.
    uint64_t underrunsBeforeSettle = 0;      // samples the host got as silence while muted
    uint64_t underrunsAfterSettle = 0;       // samples lost after the mute lifted
    uint64_t underrunBlocksAfterSettle = 0;
    uint64_t firstUnderrunAfterSettleFrame = ~0ull;
    uint64_t overruns = 0;          // the DSP produced while the ring was full (samples lost)
    uint64_t inputUnderruns = 0;    // the DSP read a frame with no host input queued
    // Option C15: the same, counted only after the start-up mute lifted (the PASS criterion of
    // Step 2: in play mode the DSP must never produce a frame from input the host did not give),
    // and a converter step mismatch (the clean and hot down-converters must stay in step; the
    // Step 3 counter that would catch a channel shift).
    uint64_t inputUnderrunsAfterSettle = 0;
    uint64_t inputUnderrunFirstFrame = ~0ull, inputUnderrunLastFrame = 0;
    uint64_t converterMismatch = 0;
    // Option C17 Step 1: the firmware's HREQ handshake. The ARM asks "may I send a word?"
    // (dsp_spi_xfer_word, 2000 retries with a short delay each); a word that never sees HREQ
    // ready is dropped by the firmware and the rest of its command is skipped. Counted per
    // word: the mean/max polls, the words over the 2000-retry limit and the not-ready polls.
    uint64_t hreqWords = 0, hreqPolls = 0, hreqMax = 0, hreqTimeouts = 0, hreqBusy = 0;
    // Option C19 Step 3: the polls the firmware spent on the words it abandoned (moved out of
    // the per-word counter when the 2000-retry limit is hit), so hreqWords/hreqPolls describe
    // the COMPLETED words alone and hreqTimeouts/hreqAbandonedPolls the dropped ones.
    uint64_t hreqAbandonedPolls = 0;
    // Option C18: HREQ polls whose rendezvous timed out inside the 5 ms cap. Zero in normal
    // play; non-zero only while the host stops feeding audio (a state save) or the DSP is held
    // at a slot it cannot serve.
    uint64_t hreqStarved = 0;
    double processWorstMs = 0.0;    // worst process() wall time
    double processMeanMs = 0.0;
    double processP50Ms = 0.0, processP99Ms = 0.0, processP999Ms = 0.0;
    double armCpuPercent = 0.0;     // of one core, over the run
    double dspCpuPercent = 0.0;
    double latencyMs = 0.0;         // resampler + ring latency, at the host rate
    // Option C10: the ring (the engine's latency budget) and the health of its fill
    uint64_t ringDepth = 0;         // target fill, engine samples (31.25 kHz)
    double ringLatencyMs = 0.0;     // ringDepth at 31.25 kHz
    uint64_t ringLowWater = 0;      // lowest ring level seen by process() after the mute lifted
    uint64_t ringLowWaterFrame = 0;
    double ringLowWaterMs = 0.0;
    uint64_t inputFill = 0;         // the input ring's target fill (engine samples)
    uint64_t inputLowWater = 0;     // its lowest level after the mute lifted
    uint64_t inputDropped = 0;      // input samples dropped to hold the fill (a deep ring)
    double muteEndedSec = -1.0;     // wall seconds from prepare() to the mute lifting
    uint64_t framesAtUnmute = 0;
    double stallMaxMs = 0.0;        // longest frame-production gap after the mute lifted
    uint64_t stallMaxFrame = 0;
    uint64_t stallCount = 0;        // gaps > 1.0 ms after the mute lifted
    // Option C10 Step 1.3: where the ARM thread's wall time went (a slice that takes
    // milliseconds is the ARM inside a rendezvous, waiting for the DSP to reach T_arm)
    double armSliceMaxMs = 0.0;
    uint64_t armSliceMaxPc = 0;
    double rendezvousWaitMs = 0.0;
    uint64_t rendezvousOps = 0;
    uint64_t rendezvousTimeouts = 0;
    uint64_t armInstr = 0;
    uint64_t dspInstr = 0;
    uint64_t settleFrame = 0;
    bool settled = false;
    bool fatal = false;
    std::string fatalMsg;
    // where the ARM thread's wall time went (the pacing of the two-thread scheduler)
    double paceWaitMs = 0.0;        // waiting for the host to consume the ring
    double r2WaitMs = 0.0;          // waiting for the DSP to catch up (R2)
    uint64_t paceWaits = 0;
    uint64_t flashOps = 0;
    // Option C12: the DSP as the clock master. lead* is the ARM's distance behind the DSP's
    // emulated clock (DSP cycles at 100 MHz) after each of its waits; leadHist buckets it as
    // <0, 0-0.5, 0.5-1, 1-2, 2-4, >4 ms. dspParks/dspParkMs is how long the DSP thread spent
    // waiting for the host (its input and its ring room) - the price of not waiting for the ARM.
    // spaceMinCycles is the tightest DSP-time spacing between two ARM operations (the C6 rule
    // needs it to be >= the ARM-time spacing; zero would be the C5 bug).
    int64_t leadMinCycles = 0, leadMaxCycles = 0;
    uint64_t leadHist[6] = {0, 0, 0, 0, 0, 0};
    uint64_t dspParks = 0;
    double dspParkMs = 0.0;
    uint64_t spaceMinCycles = 0;
    double armOffsetMs = 0.0;          // O, the ARM's target distance behind the DSP
    double dspLeadAtOpMinMs = 0.0, dspLeadAtOpMaxMs = 0.0;   // T_dsp - T_arm at an operation
    // Option C12: the longest single DSP-thread exec() and pacing-gate call (a JIT spike shows here)
    uint64_t dspExecMaxUs = 0, dspGateMaxUs = 0;
    uint64_t dspExecSpikes = 0, dspExecSpikeFrame = 0;   // exec() calls > 1 ms and where the last was
    // Option C11 Step 0: the offline render (processOffline()). offlineWaitsMs is the wall time
    // the host thread spent waiting for the emulator to produce; offlinePadded must be 0, since
    // a padded sample in an offline render is the chopped export this step fixes.
    double offlineWaitsMs = 0.0;    // the wall time the host waited for the emulator
    uint64_t offlineWaits = 0;
    uint64_t offlinePadded = 0;     // must be 0: a padded offline sample is the C11 bug
    // Option C13 Step 1: the allocation proof (POD_ALLOC_TRACE=1). ::operator new/delete calls
    // on the ARM and DSP threads, counted from the moment the firmware settled; the host's audio
    // callback is counted from its first block. allocArm and allocDsp must read 0.
    bool allocTrace = false;
    uint64_t allocArm = 0, allocDsp = 0, allocHost = 0;
    uint64_t freeArm = 0, freeDsp = 0;
    uint64_t allocBytesArm = 0, allocBytesDsp = 0;
};

// Option C11: the analog I/O around the codec (service manual sheets 4/5; the circuit is in
// engine/podanalog.h). The default is the hardware; legacy is the pre-C11 behaviour the old
// references were taken with (same sample in both codec input slots, no gain, mono out).
struct AnalogOptions
{
    bool legacy = false;
    double inputTrimDb = 0.0;      // "Input level": dB applied before the dual-range ADC
    double masterVolume = 10.0;    // "Master Volume": 0..10, 10 = the analog stage's full gain
    bool directMode = true;        // A.I.R. MODE switch: true = DIRECT (A.I.R. on) = AIN7 0x3FF
    enum Outputs { kLeftOnly = 0, kLeftRight = 1, kHeadphones = 2 };
    int outputs = kLeftOnly;       // "Outputs used": drives the P3 jack-sense lines
};

class PodEngine
{
public:
    PodEngine();
    ~PodEngine();
    PodEngine(const PodEngine&) = delete;
    PodEngine& operator=(const PodEngine&) = delete;

    // Option C10: the cheap status a UI can poll at 30 Hz (atomics only; stats() copies and
    // sorts the process() timings and is meant for the end of a run).
    struct Status
    {
        bool running = false, settled = false, muted = false, fatal = false;
        uint64_t frames = 0, blocks = 0;
        uint64_t underrunsAfterSettle = 0, underrunsBeforeSettle = 0;
        uint64_t overruns = 0, inputUnderruns = 0, inputDropped = 0;
           uint64_t inputUnderrunsAfterSettle = 0, converterMismatch = 0;   // Option C15
           uint64_t inputUnderrunFirstFrame = ~0ull, inputUnderrunLastFrame = 0;
        double armCpuPercent = 0.0, dspCpuPercent = 0.0;
        double ringDepthMs = 0.0, ringLowWaterMs = 0.0;
        double inputFillMs = 0.0, inputLowWaterMs = 0.0;
        double stallMaxMs = 0.0;
        double muteEndedSec = -1.0;
        double latencyMs = 0.0;
        uint64_t armInstr = 0, dspInstr = 0;
        uint64_t flashOps = 0;
        uint64_t offlinePadded = 0;
        std::string fatalMsg;
    };

    // ---- setup ----
    // Decode Line 6's .mpf firmware into the engine's flash image. Returns false and sets
    // lastError() on a wrong/foreign file.
    bool loadFirmware(const std::string& path);
    // The same from an already decoded image (8-byte transfer header + ARM image).
    bool loadFirmwareImage(const std::vector<uint8_t>& decoded);
    bool setHostSampleRate(double hz);          // 44100, 48000, ... (31.25k <-> host)
    // Start the ARM and DSP threads. latencyMs = the output ring's target fill in ms of
    // 31.25 kHz audio (-1 = the default, 24 ms); latencySamples() reports the
    // total, ring + converters. Called again while running (the host may resize its blocks):
    // the block size and the fill are updated, the firmware is NOT rebooted. A rate change
    // needs shutdown() first.
    void prepare(int maxBlock, double latencyMs = -1.0);
    void shutdown();

    // ---- the audio callback path ----
    // Mono in, stereo out at the host rate. Never blocks on the engine beyond the ring copy.
    // process() with one output buffer writes the left channel (the C10 behaviour).
    void process(const float* in, float* out, int n);
    void process(const float* in, float* outL, float* outR, int n);
    // Option C11 Step 0: the offline render. A host that renders faster than real time must not
    // be served padded silence: this waits for the emulator's own threads to produce what the
    // call needs (and for the boot to finish, so an export starts in play mode instead of with
    // seconds of boot silence). No input-ring trimming and no catch-up drops happen here.
    void processOffline(const float* in, float* outL, float* outR, int n);
    // Option C11: the analog I/O model (any thread; the trim and master volume are audio-path
    // attenuators and are read per audio block).
    void setAnalog(const AnalogOptions& o);
    AnalogOptions analog() const;

    // ---- control, from any thread ----
    // UART0, as the MIDI jack. NOT from the audio thread: this path takes a mutex and can
    // allocate (the cosim deque). Use midiInAudio() there.
    void midiIn(const uint8_t* bytes, int n);
    // C28 Step 1: the same, from the audio thread only (processBlock): a bounded lock-free ring,
    // no lock and no allocation. A message that does not fit is dropped whole and counted.
    void midiInAudio(const uint8_t* bytes, int n);
    // Whole UART0 messages dropped because the receive ring was full (unsigned wrap of the
    // counter returns the total; 0 is the expected value).
    uint32_t uartRxDrops() const;
    void setPot(int ch, float v);               // ch 0..6 (Drive..Effect Tweak), v 0..1
    void setKnob(bool amp, int pos);            // encoder position 0..15 (amp = E1, fx = E2)
    void setButton(const char* name, bool down); // "TAP/HOLD","SAVE","NOISE GATE","MIDI",
    // C33 Step 1: the HOLD gestures' own mask, combined with the user's at the panel.
    void setGestureButton(const char* name, bool down);
                                                 // "TUNER","DOWN","MANUAL","UP"
    PanelState panel() const;

    // ---- state ----
    // The patch area (flash 0x80065000..0x8007EFFF, the four patch devices of sheet 1):
    // what the firmware's SAVE writes and the boot loads.
    std::vector<uint8_t> saveFlash();
    bool loadFlash(const std::vector<uint8_t>& bytes);
    // C26 Step 1.3: read the emulated ARM's RAM (the firmware's edit buffer is there). Control
    // thread only; serviced by the ARM thread between instructions, like saveFlash().
    bool readRam(uint32_t addr, size_t len, std::vector<uint8_t>& out);
    // C26 Step 2.3: the last value the firmware wrote to a DSP X cell (the hidden hold-TAP values
    // are DSP patch data). Control thread only; a lock-free table the ARM thread maintains.
    bool lastDspWrite(uint32_t addr, uint32_t& value) const;

    // C37: a watched piece of the ARM's RAM (the firmware's edit buffer), copied by the ARM thread
    // between instruction slices about every 0.5 ms of emulated time and published lock-free. The
    // copy carries the emulated frame it was taken at and the frame since which neither the bytes
    // changed nor anything waited in the POD's MIDI in (so the firmware has had that long to take
    // what it was sent). `pushes` is the MIDI-in push count the ARM thread saw before it checked
    // the receive queues: a copy whose `pushes` is not midiInPushes() may predate a message.
    static constexpr int kRamWatchMax = 128;
    struct RamWatch
    {
        uint32_t len = 0;
        uint64_t frame = 0;          // 31.25 kHz frame of the copy
        uint64_t stableFrom = 0;     // the frame since which bytes and MIDI in were quiet
        uint64_t sameFrom = 0;       // C41: the frame since which the bytes alone did not change
        uint32_t pushes = 0;
        uint8_t bytes[kRamWatchMax] = {};
    };
    // Any thread; len 0 stops the watch. The first copy follows within a slice.
    void setRamWatch(uint32_t addr, uint32_t len);
    // Any thread, no lock, no allocation: false until the first copy (or after a torn read retry).
    bool ramWatch(RamWatch& out) const;
    // Messages pushed into the POD's MIDI in so far (midiIn and midiInAudio), any thread.
    uint32_t midiInPushes() const;

    // MIDI_CC_RETEST (2026-12-11, test only): the bytes the firmware has sent on UART0 (the
    // emulated MIDI out). Control thread only; serviced by the ARM thread, like readRam(), so the
    // copy is race-free. The log is the engine's bounded uartTxLog (PODSCHEME_LOG diagnostics).
    bool uartTx(std::vector<uint8_t>& out);

    // C28 (test only): the allocation counters POD_ALLOC_TRACE=1 publishes, read directly (no
    // stats() walk, no lock): the host audio thread's processBlock, the ARM thread and the DSP
    // thread. kHost is not reset by anyone (only a thread can reset its own counters), so a
    // measurement of the audio callback uses the difference between two reads.
    struct AllocCounts
    {
        bool trace = false;
        uint64_t host = 0, arm = 0, dsp = 0;
    };
    AllocCounts allocCounts() const;

    // C27 Step 3: the firmware's UART0 TX bytes since the last call, from a lock-free single
    // producer/single consumer ring (the ARM thread pushes, this drains). Any one thread may
    // consume; no allocation, no lock, never blocks the emulation. Returns the byte count.
    int readMidiOut(uint8_t* dst, int max);

    // Option C21: the band-limited input clamp - the factor, its cutoff, and how many high-rate
    // samples it clamped (Option C21 Step 2's measurement). Control-thread use only.
    struct InputClampInfo
    {
        int factor = 1;          // 1 = the pre-C21 hard clip at the model rate
        double cutoffHz = 0.0;   // the anti-alias filter's passband edge (0 when factor is 1)
        uint64_t clippedClean = 0;   // high-rate samples clamped in the clean slot
        uint64_t clippedHot = 0;     // high-rate samples clamped in the hot (x16) slot
        uint64_t samples = 0;        // model-rate samples processed (for percentages)
    };
    InputClampInfo inputClamp() const;

    // Option C25: the 7.5 kHz split (input lift 1/L on both slots, output low-pass L). `active`
    // is false with POD_SPLIT_LEGACY=1; the clip counters are the codec-range limits applied
    // after the lift (the hardware's lift is analog and the codec clips its result).
    struct SplitInfo
    {
        bool active = true;
        uint64_t clippedClean = 0;
        uint64_t clippedHot = 0;
        uint64_t frames = 0;         // 31.25 kHz frames the model has run (for percentages)
    };
    SplitInfo splitInfo() const;

    double latencySamples() const;
    double hostSampleRate() const { return m_hostRate; }
    EngineStats stats() const;
    Status status() const;          // cheap: atomics only, safe from the message thread
    // The short gaps of the last few minutes, longest first (Option C10 Step 1.3).
    std::vector<StallEvent> stalls() const;
    bool settled() const;
    bool running() const;           // prepare() has started the two emulation threads
    // Cheap, from any thread: the audio callback uses them.
    bool muted() const;
    uint64_t underrunsAfterSettle() const;
    // C40: how far the emulation was behind each time the host asked for sound, and how late the
    // host's own calls came, in 0.25 ms bins (the last bin: that much or more). Real time only.
    // The smallest output ring that would have played without a gap = one host block + the worst
    // "behind"; one run answers that for every ring size.
    static constexpr int kSlackBins = 120;
    struct SlackStats
    {
        uint64_t behind[kSlackBins] = {}, late[kSlackBins] = {};
        double ringMs = 0.0;
    };
    SlackStats slackStats() const;
    uint64_t frames() const;
    double uptimeSeconds() const;   // wall seconds since prepare()
    bool fatal() const;
    const std::string& lastError() const { return m_error; }
    std::string firmwareInfo() const { return m_fwInfo; }
    // The DSP X:0..0x1FF dump one second after settle (the C8 rule), for the flash roundtrip.
    void setDumpXPath(const std::string& path);
    // The ARM->DSP transcript (the P2a evidence): writes the same text format as cosim.
    bool writeTranscript(const std::string& path);

    struct Impl;
private:
    void processImpl(const float* in, float* outL, float* outR, int n, bool offline);
    Impl* m_impl = nullptr;
    double m_hostRate = 48000.0;
    std::string m_error;
    std::string m_fwInfo;
};

} // namespace pod
