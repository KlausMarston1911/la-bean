// Option C10 Step 2: the POD 2.0 emulator plugin -- the AudioProcessor that wraps PodEngine.
//
// Threads, in one place:
//   * the emulator's own two threads (ARM/Unicorn + DSP core) live inside pod::PodEngine;
//     processBlock() only moves samples through the engine's lock-free rings and resamplers
//     and never waits for them (the engine pads and counts an underrun instead);
//   * the message thread owns the editor, the firmware choice and the state;
//   * the only cross-thread control is atomics: the pot/knob values, the panel buttons and
//     the MIDI bytes (the engine's setPot/setKnob/setButton/midiIn are atomic pushes).
//
// Firmware: Line 6's .mpf is never embedded. The user chooses it once; the path is stored in
// the user settings file (PodSettings.h), not in the DAW project.
#pragma once

#include <juce_audio_processors/juce_audio_processors.h>
#include <juce_data_structures/juce_data_structures.h>
#include <juce_gui_basics/juce_gui_basics.h>


#include <array>
#include <atomic>
#include <memory>
#include <thread>
#include <cstdio>
#include <vector>
#include <limits>

#include "PodCrashReport.h"

namespace pod { class PodEngine; }

namespace podscheme
{

class PodAudioProcessor : public juce::AudioProcessor, private juce::Timer
{
public:
    enum FirmwareState { kNone = 0, kLoaded = 1, kRunning = 2, kError = 3 };
    // C38: what the window's firmware message is about (kFwOk: no message).
    enum FirmwareProblem { kFwOk = 0, kFwNotChosen, kFwGone, kFwCannotOpen, kFwNotFirmware, kFwDamaged, kFwOtherVersion };

    PodAudioProcessor();
    ~PodAudioProcessor() override;

    // ---- AudioProcessor ----
    void prepareToPlay(double sampleRate, int samplesPerBlock) override;
    void releaseResources() override;
    bool isBusesLayoutSupported(const BusesLayout&) const override;
    void processBlock(juce::AudioBuffer<float>&, juce::MidiBuffer&) override;

    juce::AudioProcessorEditor* createEditor() override;
    bool hasEditor() const override { return true; }

    const juce::String getName() const override { return "La BEAN"; }
    bool acceptsMidi() const override { return true; }
    bool producesMidi() const override { return false; }
    bool isMidiEffect() const override { return false; }
    double getTailLengthSeconds() const override { return 0.0; }

    int getNumPrograms() override { return 1; }
    int getCurrentProgram() override { return 0; }
    void setCurrentProgram(int) override {}
    const juce::String getProgramName(int) override { return {}; }
    void changeProgramName(int, const juce::String&) override {}

    void getStateInformation(juce::MemoryBlock& destData) override;
    void setStateInformation(const void* data, int sizeInBytes) override;

    juce::AudioProcessorParameter* getBypassParameter() const override;

    // ---- firmware ----
    // Decodes the .mpf (in process) and (re)boots the engine if the host has prepared us.
    // Returns false and sets a message the UI shows when the file is not a MOTO POD update.
    bool loadFirmwareFile(const juce::File& file);
    // Loads the path remembered in the settings file, if any. Called from the constructor.
    bool ensureFirmwareFromSettings();
    // C38: an image is in the engine (an error state used to count as loaded too).
    bool isFirmwareLoaded() const { return m_fwHaveImage.load(std::memory_order_acquire); }
    // Message thread: "Close" on a message that does not stop the plugin; a file that came back.
    void dismissFirmwareProblem();
    void retryMissingFirmware();
    juce::String getFirmwarePath() const;
    juce::String getFirmwareMessage() const;
    int firmwareState() const { return m_fwState.load(std::memory_order_acquire); }
    // C38: called once per instance, before it is built (createPluginFilter).
    static void startCrashReport();
    // Asks the user for the .mpf (asynchronous chooser; `done` runs on the message thread).
    void chooseFirmwareFile(std::function<void(bool)> done = {});
    void closeFirmwareChooser() { m_chooser.reset(); }

    // ---- controls the UI drives (momentary buttons, encoder positions, MIDI) ----
    void setPanelButton(const char* name, bool down);
    // C33 Step 1: the editor's panel buttons as time-stamped events. The message thread pushes,
    // the audio thread applies them at the start of its block (in order, stretching only too-short
    // presses/gaps). `index` is the editor's button order (TAP/HOLD, SAVE, ..., UP).
    void queuePanelButton(int index, bool down, double eventMs);
    // C33 test hook (hosttest --taps): the active instance, for the exported test entry point.
    // The window path does not use it.
    static std::atomic<PodAudioProcessor*> s_testInstance;

    // C33 Step 3: the window's drawing cost, logged every 10 s (message thread).
    void logWindowStats(double maxTimerGapMs, double paintMeanMs, double paintMaxMs);
    void setEncoderPosition(bool amp, int pos);
    void sendMidiProgram(int program);
    void sendMidiBytes(const uint8_t* bytes, int n);

    // ---- what the UI shows (atomics only; 30 Hz is fine) ----
    // Option C12: apply the "Latency" parameter (message thread only: it re-sizes the engine's
    // output ring with the audio thread parked). The editor's timer calls it.
    void applyLatencySetting();
    struct UiStatus    {
        int firmwareState = kNone;
        int firmwareProblem = kFwOk;
        juce::String problemTitle, problemText;
        bool haveFirmware = false;
        bool running = false, settled = false, muted = false, fatal = false;
        juce::String message;
        juce::String digits = "   ";
        uint8_t segments[3] = {0, 0, 0};
        uint32_t leds = 0;
        double latencyMs = 0.0, cpuArm = 0.0, cpuDsp = 0.0;
        double stallMs = 0.0, ringDepthMs = 0.0, ringLowMs = 0.0, inputLowMs = 0.0;
        double muteEndedSec = -1.0;
        uint64_t underAfter = 0, underBefore = 0, frames = 0, programChanges = 0;
        uint64_t overruns = 0, inputUnderruns = 0, inputDropped = 0;   // Option C12
    };
    UiStatus uiStatus() const;


    // ---- the parameter ids, shared with the editor and the tests ----
    static constexpr int kNumPots = 7;
    static const char* potId(int i);
    static const char* potName(int i);
    // Option C11: the analog I/O around the codec (engine/podanalog.h). These four are the
    // hardware's own settings: the input calibration, the master volume pot, the rear A.I.R.
    // Mode switch and which outputs are plugged in.
    static const char* inputLevelId();
    static const char* masterVolumeId();
    static const char* airSwitchId();
    static const char* outputsUsedId();
    // Option C12: the output buffer in host blocks (the plugin's latency budget, default 2).
    static const char* latencyId();
    // C26 Step 2.2: the ten hold-TAP functions (the second function of each front-panel control).
    // Drive each through the emulated panel (hold TAP + move the pot/knob), which is what the
    // hardware does; Step 1 established that the 2.54 firmware has no per-parameter MIDI CC and
    // that the main function is protected while TAP is held.
    static const char* boostId();          // DRIVE + TAP: drive boost on/off
    static const char* presenceId();       // TREBLE + TAP: presence on/off
    static const char* volBoostId();       // CHAN VOL + TAP: volume boost on/off
    static const char* ampBankId();        // AMP MODELS + TAP: models 17-32 (the second bank)
    static const char* delayFdbkId();      // BASS + TAP: delay feedback 0-10
    static const char* delayLevelId();     // MIDDLE + TAP: delay level 0-10
    static const char* reverbDecayId();    // REVERB + TAP: reverb decay 0-10
    static const char* fxSpeedId();        // EFFECT TWEAK + TAP: effect/tap speed 0-10
    static const char* cabId();            // EFFECTS + TAP: cab select, 16 positions
    static const char* tunerRefId();       // MIDDLE in tuner mode: 436-445 Hz
    // C27 Step 4: the "Advanced" hidden functions, applied by MIDI CC only (the firmware accepts
    // CC 23 / 24 / 37 / 72 for them and no panel gesture reaches them).
    static const char* gateThresholdId();
    static const char* gateDecayId();
    static const char* reverbTypeId();
    static const char* airRoomId();
    // C44: MASTER, the plugin's own output gain in dB after the whole emulated unit (-48 = silence).
    // Not the unit's OUTPUT LEVEL knob, which is masterVolumeId().
    static const char* masterGainId();
    static constexpr float kMasterOffDb = -48.0f;

    // ---- C44: what the new window needs (message thread) ----
    // The program on the display, 1 = 1A ... 36 = 9D, -1 = not known yet.
    int program() const { return m_program.load(std::memory_order_acquire); }
    // The loudest input sample since the last call, before the Input level gain.
    float takeInputPeak() { return m_inputPeak.exchange(0.0f, std::memory_order_acq_rel); }
    // Undo / redo / A-B / sound files (PodSounds.cpp). They act once the POD has settled.
    void undoSound();
    void redoSound();
    void compareSound();
    int compareSlot() const { return m_compareSlot; }
    void chooseSoundFile(bool save);
    bool loadSoundFile(const juce::File& f);
    void saveSoundFile(const juce::File& f);
    void setWindowHolding(bool b) { m_windowHolding = b; }     // a control is held with the mouse
    const juce::String& windowNote(uint32_t& seq) const { seq = m_windowNoteSeq; return m_windowNote; }
    // C32: the firmware's SysEx edit-buffer dump, decoded. The 151-byte dump carries 71 patch
    // bytes, each as two nibbles (high first); FINDINGS_EDIT_BUFFER.md maps them to the controls.
    static constexpr int kPatchBytes = 71;
    static bool decodePatch(const std::vector<uint8_t>& dump, std::array<int, kPatchBytes>& patch);
    static juce::StringArray cabChoices();
    static juce::StringArray airSwitchChoices();
    static juce::StringArray outputsUsedChoices();

    // The automatable parameters (7 pots + 2 selectors + 4 analog); the editor attaches to them.
    crash::Ref m_crashRef;      // C38: first member = released last (taken in createPluginFilter)
    juce::AudioProcessorValueTreeState apvts;

    // Option C11 Step 0: true while the host renders faster than real time (a bounce/export).
    // processBlock then waits for the engine instead of padding silence.
    bool isOfflineRender() const;

private:
    // C44 (PodSounds.cpp)
    static constexpr int kSoundAround = 5;
    static const char* soundAroundId(int i);
    static constexpr int kSoundFine = 7 + 14;    // the pots, then the CC / gesture slots
    struct Sound;
    static juce::String soundToText(const Sound& s);
    static bool soundFromText(const juce::String& text, Sound& s);
    struct Sound
    {
        std::vector<uint8_t> dump;               // the POD's edit buffer
        int program = -1;
        bool edited = false;
        std::array<float, kSoundAround> around {};   // soundAroundId(), 0..1
        // C45: where the controls stood. The POD's buffer holds most of them in 64 steps only, so
        // CHAN VOL 5.0 would come back as 5.2. NaN = not known (a plain .syx).
        std::array<float, kSoundFine> fine {};
        juce::uint32 sync = 0;                   // the MIDI CC slots the POD was told exactly (m_ccSync)
    };
    void fineValues(Sound& s) const;
    void applyFineValues();                      // at the forced follow after loadSound
    enum class SoundWant { none, undo, redo, compare, load, save };
    bool captureSound(Sound& s, double now);
    void sendEditDump(std::vector<uint8_t> dump);      // C44: to the POD, its rounding allowed for
    void loadSound(const Sound& s, double now);
    void serviceSounds();
    void wantSound(SoundWant w);
    void sayToWindow(const juce::String& text);
    std::vector<Sound> m_undo, m_redo;
    Sound m_soundNow, m_compare[2];
    int m_compareSlot = 0;
    bool m_soundKnown = false, m_soundLoading = false, m_windowHolding = false;
    std::atomic<bool> m_soundsReset{false};      // a project was loaded: the steps are another sound's
    SoundWant m_soundWant = SoundWant::none, m_soundWantWas = SoundWant::none;
    double m_soundWantMs = 0.0, m_aroundMs = 0.0;
    std::array<float, kSoundAround> m_aroundSeen {};
    Sound m_soundFile;                           // the file waiting to be loaded
    std::array<float, kSoundFine> m_fineWant {};
    juce::uint32 m_fineSync = 0;
    bool m_fineWaiting = false, m_fineActive = false;
    juce::File m_soundFileTo;
    juce::String m_windowNote;
    uint32_t m_windowNoteSeq = 0;
    std::atomic<float> m_inputPeak{0.0f};
    std::atomic<float>* m_masterGainParam = nullptr;
    juce::RangedAudioParameter* m_masterGainObj = nullptr;
    float m_masterGainLast = 1.0f;               // audio thread: the gain the last block ended with
    // C46: silence while another sound file or project is on its way into the POD. Its volumes are set
    // at once, the POD's own sound follows up to a second later: the old sound at the new volume was
    // measured 20 dB louder than either sound.
    void muteForLoad();
    bool fadedForLoad(double now) const;         // silent now (or no audio is running)
    void serviceLoadMute(double now);            // opens again once everything has landed
    std::atomic<bool> m_loadMute{false};
    std::atomic<bool> m_loadSilent{false};       // audio thread: the fade-out is done
    std::atomic<double> m_loadMuteMs{0.0};       // the last moment something was still on its way
    std::atomic<double> m_loadReadyMs{0.0};      // since when the POD has been up during this mute (0 = not yet)
    float m_loadGain = 1.0f;                     // audio thread

    void startEngine();            // the engine's prepare(), message thread
    void stopEngine();
    void pushParametersToEngine(); // message thread, after a state restore
    void pushAnalogToEngine();     // Option C11: the four analog I/O parameters
    int outputsUsedValue() const;
    void applyPendingFlash();
    void beginEngineChange();
    void endEngineChange();
    void logOpen();
    void logClose();
    void logLoop();
    void runControlCommand(const juce::String& line);
    [[nodiscard]] double engineRingMs() const;

    std::unique_ptr<pod::PodEngine> m_engine;
    juce::AudioParameterBool* m_bypass = nullptr;
    std::atomic<float>* m_potParam[kNumPots] = {};
    std::atomic<float>* m_ampParam = nullptr;
    std::atomic<float>* m_fxParam = nullptr;
    std::atomic<float>* m_inputLevelParam = nullptr;
    std::atomic<float>* m_masterParam = nullptr;
    std::atomic<float>* m_airParam = nullptr;
    std::atomic<float>* m_outputsParam = nullptr;
    std::atomic<float>* m_latencyParam = nullptr;
    double m_appliedLatencyBlocks = -1.0;      // the value the engine was prepared with

    juce::String m_fwPath, m_fwMessage;
    std::atomic<int> m_fwState{kNone};
    std::atomic<bool> m_fwHaveImage{false};
    int m_fwProblem = kFwNotChosen;                      // C38, under m_msgMtx like the two texts
    juce::String m_fwProblemTitle, m_fwProblemText;
    void setFirmwareProblem(int problem, const juce::File& file, const juce::String& detail = {});
    std::unique_ptr<juce::FileChooser> m_chooser;        // C38: closed with the plugin
    std::atomic<int> m_testCrash{0};                     // C38 test hook: 1 audio, 2 timer, 3 audio stack
    void processAudio(juce::AudioBuffer<float>&, juce::MidiBuffer&);
    void timerTick();
    void prepareEngine(double sampleRate, int samplesPerBlock);
    void writeState(juce::MemoryBlock& destData);
    void readState(const void* data, int sizeInBytes);
    juce::String m_lastFwMessage;      // guarded by m_msgMtx
    mutable juce::CriticalSection m_msgMtx;

    // lifecycle guard: the audio callback must not touch the engine while it is being rebuilt
    std::atomic<bool> m_audioReady{false};
    std::atomic<int> m_inProcess{0};

    std::vector<uint8_t> m_pendingFlash;
    std::vector<uint8_t> m_lastFlash;       // C43: the presets as last read or loaded, if a save can't read them
    juce::CriticalSection m_lastFlashLock;
    std::vector<uint8_t> readFlash();
    double m_sampleRate = 48000.0;
    int m_maxBlock = 512;
    bool m_prepared = false;
    juce::AudioBuffer<float> m_monoIn, m_monoOut, m_monoOutR;
    juce::AudioBuffer<float> m_dryDelay;      // bypass: a fixed 4 s ring at the host rate
    int m_dryWrite = 0;
    std::atomic<int> m_dryLatency{0};

    // Option C11 Step 0: the offline render
    std::atomic<bool> m_forceOffline{false};  // PODSCHEME_FORCE_OFFLINE=1, the test hook
    std::atomic<bool> m_autoOffline{false};   // the host measurably renders faster than 1.15x
    std::atomic<uint64_t> m_offlinePadded{0};
    std::atomic<uint64_t> m_offlineBlocks{0};
    double m_offAudioSec = 0.0, m_offWallSec = 0.0, m_offLastWall = 0.0;   // audio thread only
    int m_offFastWindows = 0;      // consecutive 1 s windows above the offline threshold

    std::atomic<int> m_lastAmpPos{-1}, m_lastFxPos{-1};
    std::atomic<uint64_t> m_programChanges{0};

    // C26 Step 2.2: the hold-TAP gesture the parameters drive. The audio thread runs a small
    // time-based state machine (press TAP -> move the pot/knob -> wait -> release -> restore the
    // main function's pot), so a parameter change becomes the same panel gesture a hand makes.
    // The firmware's pickup (~10 ADC counts) is the reason the restore is safe: the pot ends at
    // the main parameter's own value.
    enum class Gesture : int { idle = 0, tapDown, moved, released, restore };
    Gesture m_gesture = Gesture::idle;
    double m_gestureSec = 0.0;                 // audio seconds spent in the current phase
    int m_gesturePot = -1;                     // the pot the gesture drives (-1: none)
    int m_gestureKnob = -1;                    // 0 = amp encoder, 1 = effects encoder
    float m_gestureValue = 0.5f;               // the raw value the gesture holds the pot at
    float m_gestureLimit[8] = {};              // per pot: the value the per-block push used before it
    int m_gestureKnobValue = 0;
    int m_gestureKnobSaved = 0;
    float m_gesturePotSaved = 0.5f;            // the knob's physical value, to restore
    // C35: the amp selector's TAP gesture (bank 17-32). It keeps the encoder at its target (the
    // knob stays where the hand left it); when the encoder already sits at the target it first
    // steps one position away and back during the hold.
    bool m_gestureAmp = false;
    int m_ampTapTarget = -1;
    bool m_ampTapStep = false;
    // C32 Step 4: the tuner reference is set with the firmware's own tuner running (MIDI program
    // 37, the Middle pot, back to the preset), which the plain TAP gesture cannot do.
    bool m_gestureTuner = false;
    bool m_gestureStepPending = false;         // effect speed: a step past the knob first (it was already there)
    int m_gestureProgram = 1;                  // the program the tuner returns to
    int m_gestureSlot = -1;                    // C34: the hidden slot the running gesture is for
    std::atomic<double> m_speedGestureEndMs{0.0};   // C34 Step 1: wall ms when the last speed gesture ended
    std::atomic<bool> m_speedWaiting{false};        // C34 Step 1: a speed change is not applied yet
    bool m_tunerDisplay = false;               // C34 Step 2: the display showed the tuner reference (tuner on)
    std::atomic<bool> m_tunerBusy{false};      // C34 Step 3: a tuner-reference change waits or runs
    float m_restoreTunerHz = -1.0f;            // C34 Step 3: wanted reference of a state saved mid-gesture
    std::atomic<bool> m_tunerRestorePending{false};  // C34 Step 3: run the tuner gesture once after a restore
    float m_appliedHidden[14] = {};            // the last value applied per hidden parameter (0..9)
                                               // and per Advanced parameter (10..13)
    bool m_hiddenInit = false;
    // C27 Step 2: the MIDI-CC route. A slot with cc != 0 is set by a CC instead of the gesture;
    // `pot` is the knob that function's gesture would drive (a queued CC waits while it moves).
    struct CcSlot { int cc = 0; int pot = -1; bool isSwitch = false; };
    CcSlot m_ccSlot[14] = {};
    juce::RangedAudioParameter* m_slotObj[14] = {};   // the parameter object per slot (C28)
    // C28 Step 4: a state restore arms a one-shot "re-send all" (the firmware came up with its
    // preset's values); the audio thread fires it once the restarted engine has settled.
    std::atomic<bool> m_resendPending{false};
    std::atomic<juce::int64> m_resendAtMs{0};
    // C65: the slots this re-send leaves out (bit i = slot i). The POD switches its delay on when it is
    // told a delay level, so a sound whose delay is off isn't told its delay settings again.
    std::atomic<juce::uint32> m_resendSkip{0};
    static constexpr juce::uint32 kDelaySlots = (1u << 1) | (1u << 3);   // feedback and level
    static juce::uint32 resendSkipFor(const std::vector<uint8_t>& dump);
    // C29 Step 2: which CC slots are known to match the firmware (bit i = slot i). Set when a CC for
    // the slot goes out, when the follow handles a report for it, and by the decay read-back;
    // cleared by a program change (the preset loads silently) and by an engine (re)start; carried in
    // the state, where a missing mask (old projects) reads 0 = nothing is known = nothing re-sent.
    std::atomic<juce::uint32> m_ccSync{0};
    std::atomic<bool> m_adoptPending{false};   // a restore: adopt the values, send nothing yet
    // C30: a restore leaves its mask here; the next startEngine() applies it (both host orders).
    std::atomic<juce::uint32> m_restoreMask{0};
    std::atomic<bool> m_restorePending{false};
    std::atomic<bool> m_ccMaskSaved{true};     // C29 test hook ("ccmask 0"): save without the mask
    bool m_ccPending[14] = {};
    int m_ccValue[14] = {};
    double m_ccLastMs[14] = {};
    int ccValueFor(int i, float v) const;       // the CC value a parameter's value maps to
    // C27 Step 3 / C28 Steps 2-3: the firmware's MIDI out. The engine's ring is drained here (the
    // message thread's 10 Hz timer) and every CC slot the firmware reports has its parameter set
    // from it, with no CC sent back. m_fwValue[i] is the value the firmware last reported for slot
    // i (NaN = unknown): C28 Step 2's no-echo test, written by both threads through the atomic.
    std::vector<uint8_t> m_midiOutBuf;
    std::atomic<float> m_fwValue[14];
    juce::String m_fwLog;                    // C28 Step 3: the parsed messages, for the tests
    // C33 Step 2.2: the firmware's CC block after an amp change starts with CC 12 and carries
    // the five tone knobs as CC 13..17. Those are followed into the pot parameters; a pot's
    // own sweep sends the same CCs without CC 12 and must not pull the knob out of the hand.
    bool m_ampCcBlock = false;
    uint8_t m_ampCcSeen = 0;                     // bits 0..4: CC 13..17 seen in this block
    double m_ampCcAtMs = 0.0;
    void followFirmwareMidi();
    juce::CriticalSection m_followLock;          // followFirmwareMidi: the timer vs a save/test hook
    // C31: the firmware's edit buffer - its SysEx edit-buffer dump (the manual's "send the active
    // sound" transfer), kept current while the plugin runs and saved with the project. A reload
    // sends it back after the boot, so amp, cab, effect, pots and the hidden functions return
    // exactly. Never touched by the audio thread except the fixed-size copy below.
    juce::CriticalSection m_editLock;
    std::vector<uint8_t> m_editBuf;              // the last complete dump (F0 .. F7), or empty
    std::vector<uint8_t> m_pendingEditBuf;       // a restored dump not yet loaded into the firmware
    uint32_t m_editSeq = 0;                      // dumps received from the firmware (tests)
    uint32_t m_editSeqAtRestore = 0;             // m_editSeq when a restored dump was loaded
    bool m_editDirty = true;                     // the edit buffer may have changed
    bool m_editRequestOut = false;
    double m_editChangedMs = 0.0, m_editRequestMs = 0.0;
    double m_editDumpReqMs = 0.0;               // C34 review: when the request the cached dump answers was sent
    std::vector<float> m_paramSnap;              // parameter values at the last check
    std::atomic<bool> m_editTouched{false};      // host MIDI / panel actions (any thread)
    std::atomic<bool> m_gestureBusy{false};      // a hold-TAP gesture is running (audio thread)
    std::atomic<int> m_dumpStage{0};             // runRestoreSteps: 0 = idle, 1..4 = the steps
    double m_dumpStageMs = 0.0;
    uint32_t m_dumpSeq0 = 0;
    int m_dumpAsks = 0;                    // restore: edit-buffer requests sent (a lost one is asked again)
    bool m_resendAfterDump = true;
    std::atomic<int> m_program{-1};              // the program on the display (1A = 1), -1 unknown
    // C33 Step 2.3: a program change sends no CC on the POD; only the dump decides. The edit-buffer
    // request's wait is therefore allowed to be shorter for that one case (measured).
    std::atomic<double> m_programChangeMs{0.0};
    std::atomic<bool> m_programChangePending{false};
    double m_programWaitMs = 200.0;              // C33 Step 2.3: 0 wrong in 40 at 200 ms (Step 400: 573 ms, 300: 453 ms)
    double m_editWaitMs = 400.0;
    // C36: the cab after an amp change shows only in a dump (the firmware sends the amp's knobs as
    // CCs, not its cab), so that dump is asked for sooner; see pollEditBuffer.
    double m_ampWaitMs = 90.0;                  // C36: the next tick; cab 0.31 s after the change (was 0.64 s), 0 wrong (_tmp/c36/cabspeed_*)
    double m_ampChangeMs = -1.0e9;
    float m_ampSeenForWait = std::numeric_limits<float>::quiet_NaN();
    bool m_paramMovedBeforeFollow = false;      // C36: set by the timer before the CC follow runs
    std::atomic<int> m_restoreProgram{-1};       // the saved one, selected on restore
    bool isRestoring() const;
    void trackProgram();
    void runRestoreSteps(double now);
    bool checkParamChanges();                    // true if any parameter moved since the last check
    void pollEditBuffer();                       // message thread: ask for a dump when dirty
    // C37: the settings read straight from the emulated POD's RAM, between dumps
    // (CONTEXT_v8 §0 item 1, NOTE_C37_TIMING_LOCK.md). The firmware's live settings block: one
    // byte per field; the dump's own buffer is only filled when a dump is built.
    static constexpr uint32_t kLiveBlockRam = 0x40000A90;
    static constexpr uint32_t kLiveBlockLen = 64;   // C41: 64 (was 42), the effect speed is in +28..+63
    static const int kLiveFields[];              // the patch bytes the block gives (the rest: dumps only)
    static const int kNumLiveFields;
    bool decodeLiveBlock(std::array<int, kPatchBytes>& live, bool settledOnly, uint64_t* sameFrom = nullptr);
    void pollRamSnapshot();                      // message thread: a settled block becomes the overlay
    bool holdCcFollow();                         // C41: the POD's CCs wait for the settled block (timer)
    double m_ccHoldSinceMs = -1.0;               // C41: since when they wait, < 0 = not waiting
    double m_ccHoldMost = 0.0;                   // C41: what for (its limit in ms), a new reason starts anew
    // C41: the amp 17-32 gesture, for the message thread: >= 0 the encoder stands at this position
    // (the POD loads that amp now), -2 on its way there, -1 no amp gesture
    std::atomic<int> m_ampGesturePos{-1};
    double m_ampTapSec = 0.06;                   // C41: TAP down before the encoder moves, in the POD's own time (was 0.15 of audio; PODSCHEME_AMP_TAP_MS)
    uint64_t m_ampTapFrame = 0;                  // C41: the POD's clock when TAP went down (audio thread)
    uint64_t podFrame() const;                   // C41: the POD's clock, 31.25 kHz frames; any thread, no lock
    uint64_t m_editReqFrame = 0;                 // C41: the POD's clock when the last dump was asked for
    void checkLiveAgainstDump(const std::vector<uint8_t>& dump);
    std::array<int, kPatchBytes> m_live {};      // the overlay (only kLiveFields are meaningful)
    bool m_liveValid = false;
    double m_liveMs = -1.0e9;                    // when the overlay was last read settled
    uint32_t m_liveSeq = 0, m_liveSeqFollowed = 0;
    std::array<int, kPatchBytes> m_followedPatch {};   // what the follow applied last (merged)
    bool m_followedValid = false;
    bool m_ramWatchOk = false;                   // a real dump matched the block: the layout is right
    bool m_ramWatchBroken = false;               // a real dump disagreed: the overlay is off for good
    bool m_snapEnabled = true;                   // PODSCHEME_NO_SNAPSHOT=1: off (the beta 9 behaviour)
    double m_snapStableMs = 30.0;                // PODSCHEME_SNAP_STABLE_MS
    uint32_t m_liveChecks = 0, m_liveMismatches = 0, m_liveFollows = 0;
    void requestEditBuffer();
    bool waitEditBuffer(double ms);              // parse the MIDI out until a new dump (or timeout)
    static bool isEditDump(const uint8_t* p, size_t n);
    void invalidateFwValue();                // NaN for all 14 slots
    void stripMaskProperty(juce::MemoryBlock& block) const;   // C29 test hook (state nomask)
    float paramFromCc(int i, int value) const;   // the parameter value a firmware CC reports
    std::atomic<float>* paramForSlot(int i) const;
    std::atomic<uint32_t> m_ccSent[128] = {};   // test hook: the CCs the plugin itself has sent
    juce::RangedAudioParameter* m_boostObj = nullptr;
    juce::RangedAudioParameter* m_presenceObj = nullptr;
    juce::RangedAudioParameter* m_volBoostObj = nullptr;
    std::atomic<float>* m_boostParam = nullptr;
    std::atomic<float>* m_presenceParam = nullptr;
    std::atomic<float>* m_volBoostParam = nullptr;
    std::atomic<float>* m_ampBankParam = nullptr;
    std::atomic<float>* m_delayFdbkParam = nullptr;
    std::atomic<float>* m_delayLevelParam = nullptr;
    std::atomic<float>* m_reverbDecayParam = nullptr;
    std::atomic<float>* m_fxSpeedParam = nullptr;
    std::atomic<float>* m_cabParam = nullptr;
    std::atomic<float>* m_tunerRefParam = nullptr;
    std::atomic<float>* m_gateThreshParam = nullptr;   // C27 Step 4 (CC 23)
    std::atomic<float>* m_gateDecayParam = nullptr;    // C27 Step 4 (CC 24)
    std::atomic<float>* m_reverbTypeParam = nullptr;   // C27 Step 4 (CC 37, 2 choices)
    std::atomic<float>* m_airRoomParam = nullptr;      // C27 Step 4 (CC 72)
    void serviceGesture(int n);                // audio thread, before the pot push
    void startGesture(int which);              // `which` = index into the hidden parameter list
    // ---- C32: the controls follow the firmware's edit buffer, and the panel keeps its knobs ----
    // The firmware's encodings (measured, hosttest --c32-encode): a pot's byte is adc*63/1023 of
    // the 10-bit ADC setPot() writes; a CC-set byte is round(v*12.7) >> 1; the gate threshold is
    // 96 - round(cc*95/127). The *FromByte functions give the centre of a byte's range, so a
    // followed parameter compares equal again (no ping-pong), and a value the patch holds more
    // coarsely keeps what it had whenever the byte agrees with it.
    static float potFromByte(int byte);
    static int potToByte(float v);
    static float tenFromByte(int byte);
    static int tenToByte(float v);
    static float gateThresholdFromByte(int byte);
    static int gateThresholdToByte(float v);
    static int fxSpeedToValue(float speed, int b46);   // C34 Step 1: the effect speed's curves
    static float fxSpeedFromValue(int value, int b46);
    static int effectFromByte(int b46);
    static int byteFromEffect(int pos);
    static int cabFromByte(int b44);
    static int byteFromCab(int cab);
    // C35: the POD's own order of amps 17-32 (knob position -> b8 with TAP held; probe35 amp2 C).
    static int ampBankPositionToByte(int pos);
    static int ampBankPositionFromByte(int b8);
    void followEditBuffer();                   // message thread: the newest dump -> the parameters
    void followSlotValue(int slot, float want);// m_fwValue first, then the parameter (no echo back)
    void trackPotMotion();                     // message thread: which parameters moved this tick
    void serviceDumpEdits();                   // message thread: the cab by dump load
    void applyDumpEdit();                      // the cab dump edit (b44)
    void pushPanelToEngine(int n);             // the per-block pot/encoder push (audio thread)
    void serviceAmpSelector();                 // C35: audio thread, the amp selector and the bank
    enum class SlotRoute : int { cc = 0, gesture = 1, dumpEdit = 2, none = 3 };
    // C33 Step 1: panel button events. The message thread is the only producer of m_panelQueue;
    // the audio thread is the only consumer. A release can never be dropped: a press is accepted
    // only when the queue has room for it AND for every release a queued press still owes
    // (m_panelQueuedDown). The audio thread keeps the events it cannot play yet (a hold-TAP gesture
    // is running) and shifts their times when it resumes, so the spacing is kept.
    struct PanelQueueEvent { uint8_t button = 0, down = 0; double eventMs = 0.0; };
    static constexpr int kPanelQueueCap = 256;
    PanelQueueEvent m_panelQueue[kPanelQueueCap] = {};
    std::atomic<uint32_t> m_panelQueueWrite{0}, m_panelQueueRead{0};
    uint8_t m_panelQueuedDown = 0;              // message thread only: the queued down state
    struct PanelPendingEvent { uint8_t button = 0, down = 0; double eventMs = 0.0; };
    static constexpr int kPanelPendingCap = 512;
    PanelPendingEvent m_panelPending[kPanelPendingCap] = {};
    int m_panelPendingCount = 0;                 // audio thread only
    uint8_t m_panelAppliedDown = 0;              // audio thread only: what the emulated panel sees
    bool m_panelGestureRunning = false;          // audio thread: the last block saw a gesture
    bool m_panelCheckLate = false;               // a late event may still belong to the gesture
    double m_panelLastGestureEndMs = -1.0;
    bool m_panelReplay = false;                  // replay epoch after a gesture (events shifted together)
    double m_panelReplayShiftMs = 0.0;
    double m_panelReplayLastMs = 0.0;            // last user-event activity (epoch quiet timer)
    // Every applied press/release with its mouse-event time and engine-apply time (audio thread
    // writes, the debug log and the test hook read). Fixed ring, no allocation.
    struct PanelDiagEvent { uint8_t button = 0, down = 0; double eventMs = 0.0, appliedMs = 0.0; };
    static constexpr int kPanelDiagCap = 4096;
    PanelDiagEvent m_panelDiag[kPanelDiagCap] = {};
    std::atomic<uint32_t> m_panelDiagSeq{0};
    uint32_t m_panelDiagLogged = 0;              // message thread: the debug log's position
    void servicePanelButtons();                  // audio thread
    static const char* panelButtonName(int index);
    void debugPanelButtons();                    // message thread: the debug log
    void debugSound(bool last);                  // C40: a line a minute: is the sound buffer big enough?
    uint64_t m_soundSeen[2][128] = {};           // message thread: the counts at the last line (behind, late)
    uint64_t m_soundUnder = 0;
    double m_soundLogMs = 0.0;
    SlotRoute m_slotRoute[14] = {};
    juce::RangedAudioParameter* m_potObj[kNumPots] = {};
    juce::RangedAudioParameter* m_ampObj = nullptr;
    juce::RangedAudioParameter* m_fxObj = nullptr;
    // C32 Step 2: the value the firmware's dump announced for a pot (NaN = none), so the audio
    // thread can take it without moving the emulated knob; the same for the two encoders.
    std::atomic<float> m_potFollowed[kNumPots];
    std::atomic<float> m_ampFollowed, m_fxFollowed;
    std::atomic<int> m_ampFwPos{-1}, m_fxFwPos{-1};   // the firmware's encoder positions
    float m_potParamLast[kNumPots] = {-1, -1, -1, -1, -1, -1, -1};   // the parameter the push saw
    float m_potPhysical[kNumPots] = {};        // the value last pushed with setPot()
    int m_potFwAdc[kNumPots] = {-1, -1, -1, -1, -1, -1, -1};   // the ADC the firmware adopted
    double m_potStableMs[kNumPots] = {};       // the last parameter change
    float m_potNudgeTarget[kNumPots] = {};
    double m_potNudgeAt[kNumPots] = {};
    bool m_potNudgeActive[kNumPots] = {};      // the step-past point is out; the target is due
    bool m_potNudgePending[kNumPots] = {};     // the parameter is too close to the knob: wait
    int m_fxParamLast = -1;
    int m_knobNudgeTarget = -1;
    double m_knobNudgeAt = 0.0;
    // C35: the amp selector's audio-thread state. (bank, position) the POD is known to be on;
    // -1 = not known yet. The follow announces the firmware's state once per taken dump (sequence
    // number, so a stale dump cannot be mistaken for the state after a later user move).
    int m_ampSelBank = -1, m_ampSelPos = -1;
    int m_ampNudgePos = -1;
    double m_ampNudgeAtMs = 0.0;
    std::atomic<int> m_ampFwBank{-1};          // the bank of the dump's b8 (with m_ampFwPos)
    std::atomic<uint32_t> m_ampFwSeq{0};       // bumped when the follow takes a dump's amp state
    std::atomic<uint32_t> m_ampFollowSeq{0};   // seqlock: odd while followEditBuffer writes the amp state
    uint32_t m_ampFwSeqSeen = 0;               // audio thread: the last adopted sequence
    std::atomic<bool> m_pushAllPots{true};     // an engine (re)start re-sends the whole panel
    float m_potPrev[kNumPots] = {};            // message thread: the last value seen per tick
    bool m_potMoving[kNumPots] = {};
    float m_potFollowSet[kNumPots] = {};       // the value the follow set (not a user's change)
    double m_potUserMs[kNumPots] = {};         // the last user/host change, per pot
    int m_ampPrev = -1, m_fxPrev = -1;
    bool m_ampMoving = false, m_fxMoving = false;
    int m_ampFollowSet = -1, m_fxFollowSet = -1;   // the encoder position the follow set
    double m_ampUserMs = 0.0, m_fxUserMs = 0.0;    // the last user/host change of an encoder
    // 2026-12-14: the same guard for the 14 HOLD/Advanced values. A dump asked for before a click
    // reached the POD still carries the old value; following it flipped the switch back and then
    // forth again (the "heartbeat", the tester's Drive boost; seen in the FL log at amp changes).
    float m_slotPrev[14] = {};
    float m_slotFollowSet[14] = {};            // C50: what the follow announced last; NAN: moved since by the user
    double m_slotUserMs[14] = {};              // the last user/host change, per value
    bool m_followForceNow = false;             // followEditBuffer: the restored state wins
    bool m_motionPrimed = false;               // trackPotMotion has seen the parameters once
    // Debug log (2026-12-12): with the flag file "La BEAN debug\debug-log" next to the firmware
    // file, the plugin writes "La BEAN debug\plugin_log.txt" there and the timer logs every HOLD/Advanced value
    // change (who made it) and the TAP gestures. Message thread only.
    // Beta 2 (2026-12-14): on by default while LABEAN_DEBUG_LOG is 1 (the CMake option); the
    // folder is next to the firmware, or the settings folder when no firmware is chosen yet. It
    // also logs the amp/effect/main knobs, MIDI from the host (counted on the audio thread, written
    // by the timer), which hidden function a gesture runs, and the start-up steps (a crash leaves
    // its last step as the last line).
    bool m_debugLog = false;
    float m_dbgPrev[14] = {};
    float m_dbgPrevKnob[kNumPots + 2] = {};
    bool m_dbgGesture = false;
    bool m_dbgSettled = false;
    bool m_dbgAudioSeen = false;
    uint32_t m_dbgSeen[4] = {};
    std::atomic<uint32_t> m_dbgHost[4] = {};          // host MIDI: CC, program, note, other
    std::atomic<uint32_t> m_dbgHostLastCc{0};          // channel << 16 | cc << 8 | value
    std::atomic<int> m_dbgGestureSlot{-1};
    std::atomic<bool> m_dbgAudioRunning{false};
    void debugTrack(const char* who);
    static std::FILE* debugFile(const juce::File& path);
    static juce::File debugFolder();
public:                    // the standalone app writes a line too
    static void dbgLog(const void* inst, const char* fmt, ...);
private:
    uint32_t m_editSeqFollowed = 0;            // the dump the follow last applied
    bool m_followEnabled = true;               // PODSCHEME_NO_FOLLOW=1: the test's control
    int m_dumpEditCab = -1;                    // pending cab dump edit (b44)
    int m_dumpEditCabArms = 0;                 // how many times the cab edit was armed (the follow test hook)
    double m_dumpEditCabArmedMs = 0.0;
    uint32_t m_dumpEditCabSeq0 = 0;
    int m_appliedCab = -1;                     // the cab the firmware has (followed or edited)
    int m_appliedAmpPos = -1, m_appliedAmpBank = -1;
    bool m_followAfterRestore = false;         // C32 review: the first dump after a restore decides everything
    // C26 Step 2.3: after a preset load, show the firmware's own hidden values. The DSP-cell
    // read-back runs on the message thread (the parameters are JUCE objects); a program change
    // arms it and a 100 ms timer performs it once the firmware has written the patch.
    void timerCallback() override;
    void readBackHiddenValues();
    std::atomic<bool> m_readBackPending{false};
    double m_readBackAt = 0.0;                 // wall seconds when the load was sent
    juce::RangedAudioParameter* m_decayParamObj = nullptr;
    std::atomic<int> m_hostBlock{0};      // largest block the host has asked for (the log)

    std::thread m_logThread;
    std::atomic<bool> m_logStop{false};
    juce::String m_logPath;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(PodAudioProcessor)
};

} // namespace podscheme






