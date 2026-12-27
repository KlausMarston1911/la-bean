// Option C10 Step 2: PodAudioProcessor -- the plugin around pod::PodEngine.
#include "PodAudioProcessor.h"
#include <cstdarg>

// Beta 2: the debug log is on by default (plugin/CMakeLists.txt, option LABEAN_DEBUG_LOG).
#ifndef LABEAN_DEBUG_LOG
#define LABEAN_DEBUG_LOG 0
#endif
#include "PodAudioProcessorEditor.h"
#include "PodSettings.h"

#include "podengine.h"
#include "poddecode.h"    // C38: a chosen file is checked before the engine is touched
#include "podalloc.h"     // C28 Step 0.4: the allocation instrument, around the whole callback

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <utility>

namespace podscheme
{


namespace
{
const char* const kPotIds[PodAudioProcessor::kNumPots] = {"drive", "bass", "mid", "treble", "vol", "reverb", "tweak"};
const char* const kPotNames[PodAudioProcessor::kNumPots] = {"Drive", "Bass", "Mid", "Treble", "Chan Vol", "Reverb",
                                         "Effect Tweak"};
constexpr const char* kAmpId = "ampModel";
constexpr const char* kFxId = "effect";
constexpr const char* kBypassId = "bypass";
// Option C11: the analog I/O around the codec (FINDINGS_ANALOG_IO.md, engine/podanalog.h)
constexpr const char* kInputLevelId = "inputLevel";
constexpr const char* kMasterVolumeId = "masterVolume";
constexpr const char* kAirSwitchId = "airSwitch";
constexpr const char* kOutputsUsedId = "outputsUsed";
// Option C12: the engine's output buffer in host blocks (the plugin's latency budget)
constexpr const char* kLatencyId = "latencyBlocks";
// C26 Step 2.2: the ten hold-TAP functions as normal, automatable parameters.
constexpr const char* kBoostId = "tapDriveBoost";
constexpr const char* kPresenceId = "tapPresence";
constexpr const char* kVolBoostId = "tapVolBoost";
constexpr const char* kAmpBankId = "tapAmpBank2";
constexpr const char* kDelayFdbkId = "tapDelayFdbk";
constexpr const char* kDelayLevelId = "tapDelayLevel";
constexpr const char* kReverbDecayId = "tapReverbDecay";
constexpr const char* kFxSpeedId = "tapFxSpeed";
constexpr const char* kCabId = "tapCab";
constexpr const char* kTunerRefId = "tunerRef";
constexpr double kTunerSettleSec = 1.0;    // C32 review: TUNER press -> the Middle knob sets the reference
// C27 Step 4: the "Advanced" hidden functions, which the firmware only takes by MIDI CC (no panel
// gesture reaches them). The editor doesn't show them yet; the host's generic view and automation do.
constexpr const char* kGateThresholdId = "advGateThreshold";
constexpr const char* kGateDecayId = "advGateDecay";
constexpr const char* kReverbTypeId = "advReverbType";
constexpr const char* kAirRoomId = "advAirRoom";
constexpr const char* kMasterGainId = "masterGain";   // C44: MASTER, the plugin's output gain in dB
constexpr const char* kFlashProperty = "podFlash";
constexpr const char* kCcSyncProperty = "podCcSync";   // C29 Step 2: the CC-sync mask
constexpr const char* kEditBufProperty = "podEditBuf"; // C31: the firmware's edit-buffer dump
constexpr const char* kProgramProperty = "podProgram";  // C31: the program the bean showed (1A = 1)
constexpr const char* kTunerPendingProperty = "podTunerPending";  // C34 Step 3: a tuner-reference change saved mid-gesture
// C31: the firmware's SysEx edit-buffer dump request, and the header of its answer.
constexpr uint8_t kEditRequest[8] = { 0xF0, 0x00, 0x01, 0x0C, 0x01, 0x00, 0x01, 0xF7 };
constexpr uint8_t kEditDumpHeader[7] = { 0xF0, 0x00, 0x01, 0x0C, 0x01, 0x01, 0x01 };
constexpr int kFlashBytes = 106496;      // the patch area (Option C8/C9)
// C32 Step 2: the firmware adopts a pot after a move of about this many ADC counts (C26's pickup
// measurement). A parameter change closer than this to the knob's position steps past it first.
constexpr int kPotAdoptCounts = 10;

// The emulator's ARM/DSP scheduler is process-wide (cosim/main.cpp's machine pointers), so
// one PodEngine can run per process. The plugin says so instead of clashing with itself.
std::atomic<int> g_engineInstances{0};

juce::String toBase64(const std::vector<uint8_t>& v)
{
    return juce::Base64::toBase64(v.data(), v.size());
}

std::vector<uint8_t> fromBase64(const juce::String& s)
{
    juce::MemoryOutputStream out;
    if (!juce::Base64::convertFromBase64(out, s)) return {};
    const auto* p = static_cast<const uint8_t*>(out.getData());
    return std::vector<uint8_t>(p, p + out.getDataSize());
}

// Option C12: the seven pots are 0..1 for the emulated ADC, but the panel's own scale is 0..10.
// The parameter reports the panel scale (JUCE's slider attachment takes its text from the
// parameter), so the editor and the DAW's automation show 0.0..10.0 like the hardware.
class PotParameter final : public juce::AudioParameterFloat
{
public:
    PotParameter(const char* id, const char* name)
        : juce::AudioParameterFloat(juce::ParameterID{id, 1}, name,
                                    juce::NormalisableRange<float>(0.0f, 1.0f, 0.001f), 0.5f) {}
    juce::String getText(float normalisedValue, int) const override
    {
        return juce::String(double(convertFrom0to1(normalisedValue)) * 10.0, 1);
    }
    float getValueForText(const juce::String& text) const override
    {
        return convertTo0to1(juce::jlimit(0.0f, 1.0f, text.getFloatValue() / 10.0f));
    }
};

juce::AudioProcessorValueTreeState::ParameterLayout makeLayout()
{
    juce::AudioProcessorValueTreeState::ParameterLayout layout;
    for (int i = 0; i < PodAudioProcessor::kNumPots; ++i)
        layout.add(std::make_unique<PotParameter>(kPotIds[i], kPotNames[i]));
    // Option C13: the choices are the panel's own numbering (1..16). The parameter's VALUE is
    // still the 0..15 position (MIDI programs and the engine's setKnob() use that), but every
    // text a host shows - the editor's readout, the DAW's automation list - comes from the
    // parameter (JUCE's SliderAttachment installs the parameter's text function), so the C12
    // editor showed the raw 0..15. This is why the PNG's readouts said 0.
    juce::StringArray positions;
    for (int i = 0; i < 16; ++i) positions.add(juce::String(i + 1));
    layout.add(std::make_unique<juce::AudioParameterChoice>(
        juce::ParameterID{kAmpId, 1}, "Amp Model", positions, 0));
    layout.add(std::make_unique<juce::AudioParameterChoice>(
        juce::ParameterID{kFxId, 1}, "Effect", positions, 0));
    layout.add(std::make_unique<juce::AudioParameterBool>(
        juce::ParameterID{kBypassId, 1}, "Bypass", false));
    // Option C11: the analog I/O. "Input level" is a calibration, not a tone control: 0 dB
    // means a DAW 0 dBFS sample is the clean channel's full scale (5 Vpp at the guitar jack,
    // +7.16 dBu). It is a gain in front of the ADC, so the value a user sets is
    // (their interface's instrument-input maximum in dBu - 7.16): +12 dBu -> +4.8 dB.
    // (C12: the C11 docs had this sign inverted.) "Master Volume" is the hardware's R101
    // audio-taper pot, 0..10. C26 Step 2.1: the default is 5.0 (-20 dB on the audio taper, the
    // hardware's knob at 5), not 10; a session saved with another value keeps it.
    layout.add(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{kInputLevelId, 1}, "Input level",
        juce::NormalisableRange<float>(-24.0f, 24.0f, 0.1f), 0.0f));
    layout.add(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{kMasterVolumeId, 1}, "Master Volume",
        juce::NormalisableRange<float>(0.0f, 10.0f, 0.01f), 5.0f));
    layout.add(std::make_unique<juce::AudioParameterChoice>(
        juce::ParameterID{kAirSwitchId, 1}, "A.I.R. switch",
        PodAudioProcessor::airSwitchChoices(), 1));      // DIRECT: the user's switch position
    layout.add(std::make_unique<juce::AudioParameterChoice>(
        juce::ParameterID{kOutputsUsedId, 1}, "Outputs used",
        PodAudioProcessor::outputsUsedChoices(), 0));    // left only: the user's rig
    // Option C12: the output buffer, in host blocks. The engine needs two blocks to run (one in
    // flight while the host reads one), and more only for hosts that call late or in bursts.
    // C40: 2 works since the emulation threads are in the Pro Audio class; 3 is still the default.
    layout.add(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{kLatencyId, 1}, "Latency (blocks)",
        juce::NormalisableRange<float>(2.0f, 16.0f, 1.0f), 3.0f));
    // C26 Step 2.2: the hold-TAP functions. Names are the panel's own (the brief's table): the
    // host knob in brackets, the function name. Amps 17-32 is a toggle because the second bank is
    // entered/left on the hardware; the cab is the effect knob's 16 positions (see cabChoices()).
    layout.add(std::make_unique<juce::AudioParameterBool>(
        juce::ParameterID{kBoostId, 1}, "Drive boost (TAP+DRIVE)", false));
    layout.add(std::make_unique<juce::AudioParameterBool>(
        juce::ParameterID{kPresenceId, 1}, "Presence (TAP+TREBLE)", false));
    layout.add(std::make_unique<juce::AudioParameterBool>(
        juce::ParameterID{kVolBoostId, 1}, "Volume boost (TAP+CHAN VOL)", false));
    layout.add(std::make_unique<juce::AudioParameterBool>(
        juce::ParameterID{kAmpBankId, 1}, "Amp models 17-32 (TAP+AMP)", false));
    layout.add(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{kDelayFdbkId, 1}, "Delay feedback (TAP+BASS)",
        juce::NormalisableRange<float>(0.0f, 10.0f, 0.1f), 5.0f));
    layout.add(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{kDelayLevelId, 1}, "Delay level (TAP+MIDDLE)",
        juce::NormalisableRange<float>(0.0f, 10.0f, 0.1f), 5.0f));
    layout.add(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{kReverbDecayId, 1}, "Reverb decay (TAP+REVERB)",
        juce::NormalisableRange<float>(0.0f, 10.0f, 0.1f), 5.0f));
    layout.add(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{kFxSpeedId, 1}, "Effect speed (TAP+TWEAK)",
        juce::NormalisableRange<float>(0.0f, 10.0f, 0.1f), 5.0f));
    layout.add(std::make_unique<juce::AudioParameterChoice>(
        juce::ParameterID{kCabId, 1}, "Cab (TAP+EFFECTS)", PodAudioProcessor::cabChoices(), 15));  // C32: 16 = OFF
    layout.add(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{kTunerRefId, 1}, "Tuner reference",
        juce::NormalisableRange<float>(436.0f, 445.0f, 0.5f), 440.0f));
    // C27 Step 4: the Advanced functions. The firmware takes these as MIDI CCs only (CC 23, 24, 37,
    // 72), so they are plain parameters that serviceGesture() pushes as CCs; see the C27 report for
    // the measured behaviour and the ASSUMPTION on the 0-10 mapping (cc = round(v * 12.7)).
    layout.add(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{kGateThresholdId, 1}, "Gate threshold",
        juce::NormalisableRange<float>(0.0f, 10.0f, 0.1f), 5.0f));
    layout.add(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{kGateDecayId, 1}, "Gate decay",
        juce::NormalisableRange<float>(0.0f, 10.0f, 0.1f), 5.0f));
    // The firmware's reverb type has two states (the DSP cell X:9 reads 1 = spring or 9 = room, C57:
    // the POD's own choice per amp set against the manual, hosttest --reverb-types); the measured CC
    // values and the mapping are in plugin/C27_REPORT.md.
    layout.add(std::make_unique<juce::AudioParameterChoice>(
        juce::ParameterID{kReverbTypeId, 1}, "Reverb type",
        juce::StringArray{ "Spring", "Room" }, 0));
    layout.add(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{kAirRoomId, 1}, "Room (A.I.R.)",
        juce::NormalisableRange<float>(0.0f, 10.0f, 0.1f), 5.0f));
    // C44: MASTER. Last, so the other parameters keep their places. The bottom of its way is silence.
    layout.add(std::make_unique<juce::AudioParameterFloat>(
        juce::ParameterID{kMasterGainId, 1}, "MASTER (output gain)",
        juce::NormalisableRange<float>(PodAudioProcessor::kMasterOffDb, 12.0f, 0.1f), 0.0f,
        juce::AudioParameterFloatAttributes()
            .withLabel("dB")
            .withStringFromValueFunction([](float v, int)
                { return v <= PodAudioProcessor::kMasterOffDb + 0.05f ? juce::String("-inf") : juce::String(double(v), 1); })
            .withValueFromStringFunction([](const juce::String& s)
                { return s.containsIgnoreCase("inf") ? PodAudioProcessor::kMasterOffDb : s.getFloatValue(); })));
    return layout;
}
} // namespace

const char* PodAudioProcessor::inputLevelId() { return kInputLevelId; }
const char* PodAudioProcessor::masterVolumeId() { return kMasterVolumeId; }
const char* PodAudioProcessor::airSwitchId() { return kAirSwitchId; }
const char* PodAudioProcessor::outputsUsedId() { return kOutputsUsedId; }
const char* PodAudioProcessor::latencyId() { return kLatencyId; }
const char* PodAudioProcessor::boostId() { return kBoostId; }
const char* PodAudioProcessor::presenceId() { return kPresenceId; }
const char* PodAudioProcessor::volBoostId() { return kVolBoostId; }
const char* PodAudioProcessor::ampBankId() { return kAmpBankId; }
const char* PodAudioProcessor::delayFdbkId() { return kDelayFdbkId; }
const char* PodAudioProcessor::delayLevelId() { return kDelayLevelId; }
const char* PodAudioProcessor::reverbDecayId() { return kReverbDecayId; }
const char* PodAudioProcessor::fxSpeedId() { return kFxSpeedId; }
const char* PodAudioProcessor::cabId() { return kCabId; }
const char* PodAudioProcessor::tunerRefId() { return kTunerRefId; }
const char* PodAudioProcessor::gateThresholdId() { return kGateThresholdId; }
const char* PodAudioProcessor::gateDecayId() { return kGateDecayId; }
const char* PodAudioProcessor::reverbTypeId() { return kReverbTypeId; }
const char* PodAudioProcessor::airRoomId() { return kAirRoomId; }
const char* PodAudioProcessor::masterGainId() { return kMasterGainId; }
juce::StringArray PodAudioProcessor::cabChoices()
{
    // C32 Step 3: the firmware's cabinet table order, measured. The manual's list (4-12) is
    // 1x8, four 1x12s, four 2x12s, two 4x10s, four 4x12s, and No Cab last; rendering every b44
    // (hosttest --c32-cab) gave b44 0 a strong mid bump and a steep top rolloff (a small speaker)
    // and b44 15 the only value without a speaker rolloff - No Cab - so b44 is the model's index
    // in that list, and the plugin's parameter index is the same number. The decals' grouping
    // (3 4x10, 4 4x12, 8 OFF, 2 1x8, 3 1x12, 3 2x12) cannot be the model list: it has no room for
    // four 1x12s and four 2x12s, and it puts OFF in the middle (see plugin/C32_REPORT.md).
    static const char* const kLabels[16] = {
        "1x8", "1x12", "1x12", "1x12", "1x12", "2x12", "2x12", "2x12",
        "2x12", "4x10", "4x10", "4x12", "4x12", "4x12", "4x12", "OFF" };
    juce::StringArray a;
    for (int i = 0; i < 16; ++i) a.add(juce::String(i + 1) + " " + kLabels[i]);
    return a;
}
// The panel's own labels: "A.I.R. MODE" with DIRECT to the left of AMP in the user's photo.
juce::StringArray PodAudioProcessor::airSwitchChoices()
{
    return {"AMP (A.I.R. off)", "DIRECT (A.I.R. on)"};
}
juce::StringArray PodAudioProcessor::outputsUsedChoices()
{
    return {"Left only (mono)", "Left + Right (stereo)", "Headphones"};
}

const char* PodAudioProcessor::potId(int i)
{
    return (i >= 0 && i < kNumPots) ? kPotIds[i] : "";
}
const char* PodAudioProcessor::potName(int i)
{
    return (i >= 0 && i < kNumPots) ? kPotNames[i] : "";
}

// ---------------------------------------------------------------- construction
std::atomic<PodAudioProcessor*> PodAudioProcessor::s_testInstance{nullptr};

// "La BEAN debug" next to the firmware file, or in the settings folder when there is none yet.
juce::File PodAudioProcessor::debugFolder()
{
    const juce::String fwPath = appSettings().getValue(kFirmwarePathKey);
    return (juce::File::isAbsolutePath(fwPath) ? juce::File(fwPath).getParentDirectory()
                                               : appSettings().getFile().getParentDirectory())
        .getChildFile("La BEAN debug");
}

void PodAudioProcessor::startCrashReport()
{
    // the log too, so a crash in the constructor still gets its line
    if (LABEAN_DEBUG_LOG) debugFile(debugFolder().getChildFile("plugin_log.txt"));
    crash::addRef(debugFolder(), appSettings().getFile().getParentDirectory().getChildFile("La BEAN debug"),
                  __DATE__ " " __TIME__, [](const char* line) { dbgLog(nullptr, "%s", line); });
}

PodAudioProcessor::PodAudioProcessor()
    : AudioProcessor(BusesProperties()
                         .withInput("Input", juce::AudioChannelSet::mono(), true)
                         .withOutput("Output", juce::AudioChannelSet::stereo(), true)),
      apvts(*this, nullptr, "PARAMS", makeLayout())
{
    s_testInstance.store(this, std::memory_order_release);
    {
        // The debug log, opened before anything else so a start-up crash still leaves a trace.
        const juce::String fwPath = appSettings().getValue(kFirmwarePathKey);
        const juce::File flagDir = debugFolder();
        if (LABEAN_DEBUG_LOG || flagDir.getChildFile("debug-log").existsAsFile())
        {
            m_debugLog = debugFile(flagDir.getChildFile("plugin_log.txt")) != nullptr ||
                         debugFile(appSettings().getFile().getParentDirectory()
                                       .getChildFile("La BEAN debug").getChildFile("plugin_log.txt")) != nullptr;
            dbgLog(this, "new instance: constructor starts (firmware %s)",
                   fwPath.isNotEmpty() ? "chosen" : "NOT chosen yet");
        }
    }
    m_engine = std::make_unique<pod::PodEngine>();
    // C37: the engine copies the firmware's live settings block out of the ARM's RAM between slices
    m_engine->setRamWatch(kLiveBlockRam, kLiveBlockLen);
    if (juce::SystemStats::getEnvironmentVariable("PODSCHEME_NO_SNAPSHOT", {}) == "1") m_snapEnabled = false;
    if (const int w = juce::SystemStats::getEnvironmentVariable("PODSCHEME_SNAP_STABLE_MS", {}).getIntValue();
        w >= 5 && w <= 500) m_snapStableMs = double(w);
    if (const int w = juce::SystemStats::getEnvironmentVariable("PODSCHEME_AMP_TAP_MS", {}).getIntValue();
        w >= 5 && w <= 500) m_ampTapSec = double(w) * 0.001;        // C41 test hook
    m_bypass = dynamic_cast<juce::AudioParameterBool*>(apvts.getParameter(kBypassId));
    for (int i = 0; i < PodAudioProcessor::kNumPots; ++i) m_potParam[i] = apvts.getRawParameterValue(kPotIds[i]);
    m_ampParam = apvts.getRawParameterValue(kAmpId);
    // C33 Step 2.3 test hook: the program-change dump wait in ms (300 / 200 in the brief's trial).
    if (const int w = juce::SystemStats::getEnvironmentVariable("PODSCHEME_PROGRAM_WAIT_MS", {}).getIntValue();
        w >= 100 && w <= 400) m_programWaitMs = double(w);
    // C36 test hook: the dump wait after an amp change in ms
    if (const juce::String w = juce::SystemStats::getEnvironmentVariable("PODSCHEME_AMP_WAIT_MS", {}); w.isNotEmpty())
        m_ampWaitMs = juce::jlimit(0.0, 400.0, w.getDoubleValue());
    m_fxParam = apvts.getRawParameterValue(kFxId);
    m_inputLevelParam = apvts.getRawParameterValue(kInputLevelId);
    m_masterParam = apvts.getRawParameterValue(kMasterVolumeId);
    m_airParam = apvts.getRawParameterValue(kAirSwitchId);
    m_outputsParam = apvts.getRawParameterValue(kOutputsUsedId);
    m_latencyParam = apvts.getRawParameterValue(kLatencyId);
    m_boostParam = apvts.getRawParameterValue(kBoostId);
    m_presenceParam = apvts.getRawParameterValue(kPresenceId);
    m_volBoostParam = apvts.getRawParameterValue(kVolBoostId);
    m_ampBankParam = apvts.getRawParameterValue(kAmpBankId);
    m_delayFdbkParam = apvts.getRawParameterValue(kDelayFdbkId);
    m_delayLevelParam = apvts.getRawParameterValue(kDelayLevelId);
    m_reverbDecayParam = apvts.getRawParameterValue(kReverbDecayId);
    m_fxSpeedParam = apvts.getRawParameterValue(kFxSpeedId);
    m_cabParam = apvts.getRawParameterValue(kCabId);
    m_tunerRefParam = apvts.getRawParameterValue(kTunerRefId);
    m_gateThreshParam = apvts.getRawParameterValue(kGateThresholdId);
    m_gateDecayParam = apvts.getRawParameterValue(kGateDecayId);
    m_reverbTypeParam = apvts.getRawParameterValue(kReverbTypeId);
    m_airRoomParam = apvts.getRawParameterValue(kAirRoomId);
    m_masterGainParam = apvts.getRawParameterValue(kMasterGainId);
    m_masterGainObj = apvts.getParameter(kMasterGainId);
    m_boostObj = apvts.getParameter(kBoostId);
    m_presenceObj = apvts.getParameter(kPresenceId);
    m_volBoostObj = apvts.getParameter(kVolBoostId);
    // C27 Step 2: which functions a MIDI CC can set (plugin/MIDI_CC_RETEST_REPORT.md, confirmed by
    // hosttest --c27-equiv). Indices 0..9 are the hidden-parameter order serviceGesture() uses,
    // 10..13 the Advanced parameters; cc = 0 keeps the panel gesture.
    m_ccSlot[0] = { 25, 0, true };      // drive boost      (CC 25, X:17)
    m_ccSlot[1] = { 32, 1, false };     // delay feedback   (CC 32, X:DA; Step 1 confirmed)
    m_ccSlot[2] = { 0, -1, false };     // amps 17-32: panel gesture (no CC found)
    m_ccSlot[3] = { 34, 2, false };     // delay level      (CC 34, X:EE; Step 1 confirmed)
    m_ccSlot[4] = { 27, 3, true };      // presence         (CC 27, X:157)
    m_ccSlot[5] = { 0, -1, false };     // cab: panel gesture
    m_ccSlot[6] = { 26, 4, true };      // volume boost     (CC 26, X:E2)
    m_ccSlot[7] = { 38, 5, false };     // reverb decay     (CC 38, X:C6)
    m_ccSlot[8] = { 0, -1, false };     // effect speed: panel gesture
    m_ccSlot[9] = { 0, -1, false };     // tuner reference: panel gesture
    m_ccSlot[10] = { 23, -1, false };   // gate threshold
    m_ccSlot[11] = { 24, -1, false };   // gate decay
    m_ccSlot[12] = { 37, -1, true };    // reverb type: 2 choices -> CC 0 / 127
    m_ccSlot[13] = { 72, -1, false };   // A.I.R. room
    m_decayParamObj = apvts.getParameter(kReverbDecayId);
    {
        // C28 Steps 2-3: the parameter object of every CC slot (the follow sets it) and the
        // "the firmware has not told us yet" state of the no-echo record.
        const char* slotIds[14] = { kBoostId, kDelayFdbkId, kAmpBankId, kDelayLevelId, kPresenceId, kCabId,
                                    kVolBoostId, kReverbDecayId, kFxSpeedId, kTunerRefId,
                                    kGateThresholdId, kGateDecayId, kReverbTypeId, kAirRoomId };
        for (int i = 0; i < 14; ++i) m_slotObj[i] = apvts.getParameter(slotIds[i]);
        invalidateFwValue();
        // C32: the objects the follow sets. The seven pots and the two encoders are not CC slots.
        for (int i = 0; i < kNumPots; ++i) m_potObj[i] = apvts.getParameter(kPotIds[i]);
        m_ampObj = apvts.getParameter(kAmpId);
        m_fxObj = apvts.getParameter(kFxId);
        for (auto& f : m_potFollowed) f.store(std::numeric_limits<float>::quiet_NaN());
        m_ampFollowed.store(std::numeric_limits<float>::quiet_NaN());
        m_fxFollowed.store(std::numeric_limits<float>::quiet_NaN());
        // C32 Step 3: how each hidden slot is applied - a MIDI CC (C27), the panel gesture (C26), a
        // dump edit (C32), or nothing. C35: the amp bank (slot 2) is back on the panel gesture -
        // the TAP + amp encoder gesture selects the POD's own 17-32 order and loads its settings.
        // Only the cab still goes through the firmware's edit-buffer transfer.
        for (int i = 0; i < 14; ++i)
            m_slotRoute[i] = (m_ccSlot[i].cc != 0) ? SlotRoute::cc : SlotRoute::gesture;
        m_slotRoute[5] = SlotRoute::dumpEdit;      // the cab: the TAP+EFFECTS gesture misfires
    }
    startTimerHz(30);                             // C26 Step 2.3: the hidden-value read-back; C41: 30 (was 10)
    if (m_debugLog)
    {
        for (int i = 0; i < 14; ++i)
        {
            auto* p = paramForSlot(i);
            m_dbgPrev[i] = p != nullptr ? p->load() : 0.0f;
        }
        for (int i = 0; i < kNumPots; ++i) m_dbgPrevKnob[i] = m_potParam[i] ? m_potParam[i]->load() : 0.0f;
        m_dbgPrevKnob[kNumPots] = m_ampParam ? m_ampParam->load() : 0.0f;
        m_dbgPrevKnob[kNumPots + 1] = m_fxParam ? m_fxParam->load() : 0.0f;
        dbgLog(this, "constructor done");
    }
    // Option C11 Step 0: a test hook for the DAW-free host test. JUCE's VST3 *host* never sets
    // ProcessData::processMode, so hosttest cannot ask the plugin for offline processing the way
    // a DAW does; this forces the same path.
    m_forceOffline.store(juce::SystemStats::getEnvironmentVariable("PODSCHEME_FORCE_OFFLINE", {}) == "1",
                         std::memory_order_relaxed);
    // C32 test hook: the control case of --c32-follow must be able to fail - with the follow
    // switched off the parameters keep the project's values after a preset change.
    m_followEnabled = juce::SystemStats::getEnvironmentVariable("PODSCHEME_NO_FOLLOW", {}) != "1";
    ensureFirmwareFromSettings();
    logOpen();
}

PodAudioProcessor::~PodAudioProcessor()
{
    PodAudioProcessor* expected = this;
    s_testInstance.compare_exchange_strong(expected, nullptr, std::memory_order_acq_rel);
    dbgLog(this, "instance closing");
    m_chooser.reset();                            // C38: an open file dialog closes with us
    stopTimer();
    std::fprintf(stderr, "[plugin] dtor: closing the log");
    logClose();
    std::fprintf(stderr, "[plugin] dtor: stopping the engine");
    stopEngine();
    std::fprintf(stderr, "[plugin] dtor: done");
}

// ---------------------------------------------------------------- lifecycle
void PodAudioProcessor::beginEngineChange()
{
    m_audioReady.store(false, std::memory_order_release);
    while (m_inProcess.load(std::memory_order_acquire) != 0)
        std::this_thread::sleep_for(std::chrono::microseconds(50));
}

void PodAudioProcessor::endEngineChange()
{
    m_audioReady.store(m_engine && m_engine->running(), std::memory_order_release);
}

double PodAudioProcessor::engineRingMs() const
{
    // Option C12: the output ring is the engine's latency budget, set by the "Latency" parameter
    // in host blocks. Audio production no longer waits for the ARM (the DSP is the clock master),
    // so the ring only has to cover the block in flight plus the one being served - the engine
    // enforces a two-block floor itself; this is the user's request in ms.
    const double blockMs = 1000.0 * double(m_maxBlock) / m_sampleRate;
    double blocks = m_latencyParam ? double(m_latencyParam->load()) : 3.0;
    if (const char* s = std::getenv("PODSCHEME_LATENCY_BLOCKS")) blocks = std::atof(s);   // C40: tests
    return juce::jmax(2.0, blocks) * blockMs;
}

void PodAudioProcessor::startEngine()
{
    if (!isFirmwareLoaded() || !m_prepared) return;
    auto* e = m_engine.get();
    if (e->running()) return;
    e->setHostSampleRate(m_sampleRate);
    applyPendingFlash();                       // the restored patch area, before the boot
    e->prepare(m_maxBlock, engineRingMs());
    if (e->fatal())
    {
        m_fwState.store(kError);
        juce::ScopedLock lk(m_msgMtx);
        m_fwMessage = "engine fatal: " + e->lastError();
        return;
    }
    m_fwState.store(kRunning);
    // C32: the emulated ADC and the two encoders are re-sent once the audio thread runs again;
    // the panel push otherwise only sends what a user or host changed (see pushPanelToEngine).
    m_pushAllPots.store(true, std::memory_order_release);
    invalidateFwValue();                                 // C28 Step 2.5: a (re)start is unknown
    m_ccSync.store(0, std::memory_order_release);        // C29 Step 2.2
    // C30: a state restore is applied at the engine start that follows it. Hosts usually call
    // setStateInformation() before prepareToPlay() when they open a project, so the restore can't
    // arm this itself: it leaves the mask pending, and whichever start boots the firmware next
    // (the restore's own reboot, or the first prepare) takes it.
    if (m_restorePending.exchange(false, std::memory_order_acq_rel))
    {
        muteForLoad();                                           // C46: until the project's sound is in
        m_ccSync.store(m_restoreMask.load(std::memory_order_acquire), std::memory_order_release);
        m_adoptPending.store(true, std::memory_order_release);   // C29 Step 2.4(a)
        m_resendAtMs.store(static_cast<juce::int64>(juce::Time::getMillisecondCounterHiRes()) + 600,
                           std::memory_order_relaxed);
        // Test hook (like PODSCHEME_FORCE_OFFLINE): PODSCHEME_NO_RESEND=1 keeps the C27 behaviour.
        const bool resend = juce::SystemStats::getEnvironmentVariable("PODSCHEME_NO_RESEND", {}) != "1";
        bool haveDump;
        {
            const juce::ScopedLock lk(m_editLock);
            haveDump = !m_pendingEditBuf.empty();
        }
        // C31: with a saved edit buffer, the message thread runs the restore steps first (program,
        // compare, load) and arms the CC re-send itself when they are done.
        m_resendAfterDump = resend;
        // C65: without a saved edit buffer only the effect knob tells whether the sound has a delay
        // (positions 9 to 16); with one, runRestoreSteps looks at the POD's own switch.
        m_resendSkip.store(m_fxParam != nullptr && m_fxParam->load() < 7.5f ? kDelaySlots : 0u, std::memory_order_release);
        m_dumpStage.store(resend && haveDump ? 1 : 0, std::memory_order_release);
        m_resendPending.store(resend && !haveDump, std::memory_order_release);
        std::fprintf(stderr, "[plugin] state: restore -> mask 0x%04X, re-sent after settle\n",
                     unsigned(m_restoreMask.load(std::memory_order_relaxed)));
    }
    if (m_soundLogMs <= 0.0) m_soundLogMs = juce::Time::getMillisecondCounterHiRes();   // C40
    setLatencySamples(static_cast<int>(std::lround(e->latencySamples())));
    m_dryLatency.store(getLatencySamples());
    m_appliedLatencyBlocks = m_latencyParam ? double(m_latencyParam->load()) : 3.0;
    std::fprintf(stderr, "[plugin] engine started: %.1f Hz, %d samples, ring %.1f ms, latency %.2f ms\n",
                 m_sampleRate, m_maxBlock, engineRingMs(), e->latencySamples() * 1000.0 / m_sampleRate);
}

void PodAudioProcessor::stopEngine()
{
    if (m_engine) m_engine->shutdown();
    const int st = m_fwState.load(std::memory_order_acquire);
    if (st == kRunning) m_fwState.store(kLoaded, std::memory_order_release);
}

void PodAudioProcessor::applyPendingFlash()
{
    if (m_pendingFlash.size() != static_cast<size_t>(kFlashBytes)) return;
    if (m_engine->loadFlash(m_pendingFlash))
    {
        const juce::ScopedLock sl(m_lastFlashLock);
        m_lastFlash = std::move(m_pendingFlash);
        m_pendingFlash.clear();
    }
    else
    {
        juce::ScopedLock lk(m_msgMtx);
        m_fwMessage = "loadFlash failed: " + m_engine->lastError();
    }
}

bool PodAudioProcessor::isBusesLayoutSupported(const BusesLayout& layout) const
{
    int ins = 0, outs = 0;
    for (const auto& b : layout.inputBuses) ins += b.size();
    for (const auto& b : layout.outputBuses) outs += b.size();
    if (ins > 2) return false;
    if (outs < 1 || outs > 2) return false;
    return true;
}

// C38: a guard reports a crash inside and passes it on to the host (PodCrashReport.h).
void PodAudioProcessor::prepareToPlay(double sampleRate, int samplesPerBlock)
{
    auto body = [&] { prepareEngine(sampleRate, samplesPerBlock); };
    crash::guarded("prepareToPlay", body);
}

void PodAudioProcessor::prepareEngine(double sampleRate, int samplesPerBlock)
{
    dbgLog(this, "prepareToPlay %.0f Hz, %d samples", sampleRate, samplesPerBlock);
    // Option C13: a one-line trace of every prepare (a DAW re-prepares when a bounce starts, and
    // the export test's re-prepare case is exactly that).
    std::fprintf(stderr, "[plugin] prepareToPlay: %.1f Hz, %d samples (was %.1f Hz, %d; engine %s)\n",
                 sampleRate, samplesPerBlock, m_sampleRate, m_maxBlock,
                 (m_engine && m_engine->running()) ? "running" : "stopped");
    m_sampleRate = sampleRate > 0.0 ? sampleRate : 48000.0;
    m_maxBlock = juce::jmax(1, samplesPerBlock);
    m_monoIn.setSize(1, m_maxBlock * 2 + 64);
    m_monoOut.setSize(1, m_maxBlock * 2 + 64);
    m_monoOutR.setSize(1, m_maxBlock * 2 + 64);
    // Option C11 Step 0: a new prepare (a DAW re-prepares when a bounce starts) restarts the
    // offline-rate detector; the block-size change itself is handled by the engine below.
    m_offAudioSec = m_offWallSec = 0.0;
    m_offLastWall = 0.0;
    m_offFastWindows = 0;
    m_autoOffline.store(false, std::memory_order_relaxed);
    m_dryDelay.setSize(juce::jmax(2, getTotalNumOutputChannels()),
                       static_cast<int>(4.0 * m_sampleRate) + 8);
    m_dryDelay.clear();
    m_dryWrite = 0;
    m_prepared = true;

    // Option C11: the analog I/O settings must reach the engine before it starts (the A.I.R.
    // switch and the jack sense are read when the firmware boots, not when audio flows).
    pushAnalogToEngine();
    beginEngineChange();
    if (!isFirmwareLoaded())
    {
        endEngineChange();
        setLatencySamples(0);
        return;
    }
    auto* e = m_engine.get();
    const bool running = e->running();
    if (running && std::fabs(e->hostSampleRate() - m_sampleRate) < 0.5)
    {
        // same rate: the block size may have changed, the firmware must NOT reboot
        e->prepare(m_maxBlock, engineRingMs());
    }
    else
    {
        std::vector<uint8_t> flash;
        if (running) flash = readFlash();
        e->shutdown();
        e->setHostSampleRate(m_sampleRate);
        if (!flash.empty()) e->loadFlash(flash);
        startEngine();
    }
    endEngineChange();
    setLatencySamples(static_cast<int>(std::lround(e->latencySamples())));
    m_dryLatency.store(getLatencySamples());
    dbgLog(this, "prepareToPlay done (latency %d samples)", getLatencySamples());
}

// ---------------------------------------------------------------- C26 Step 2.2: the gestures
// A hidden parameter's change becomes the panel gesture a hand makes: press TAP, move the pot or
// the encoder, release TAP, put the pot back where the main function wants it. The audio thread
// runs it as a time-based state machine (no waiting, no allocation); the per-block pot push skips
// the pot the gesture drives, and the restore puts it back at the main parameter's own value -
// Step 1 measured that the firmware adopts exactly that value after a move of ~10 ADC counts.
void PodAudioProcessor::startGesture(int which)
{
    m_dbgGestureSlot.store(which, std::memory_order_relaxed);   // the debug log names it
    // C34 Step 1: the firmware no longer holds the value it last reported for this slot: a value
    // the user sets back to that old value while the gesture is in flight must still run its own
    // gesture (otherwise the no-echo shortcut would mark it applied and the POD would keep the
    // gesture's value).
    m_fwValue[which].store(std::numeric_limits<float>::quiet_NaN(), std::memory_order_release);
    m_gestureSec = 0.0;
    m_gesturePot = -1;
    m_gestureKnob = -1;
    m_gestureAmp = false;
    m_ampTapStep = false;
    auto potMain = [&](int p) { return m_potParam[p] ? m_potParam[p]->load() : 0.5f; };
    auto ten = [&](std::atomic<float>* p) { return juce::jlimit(0.0f, 1.0f, p ? p->load() / 10.0f : 0.5f); };
    // the on/off ones: the firmware switches by which half of the pot's travel it is in while TAP
    // is held (plugin/NOTE_HOLD_ONOFF.md), so the WANTED state picks the position - on -> 0.85,
    // off -> 0.15, clear of the 0.4-0.6 hysteresis band - whichever way the main pot sits.
    auto switchMove = [](std::atomic<float>* p) { return (p != nullptr && p->load() >= 0.5f) ? 0.85f : 0.15f; };
    switch (which)
    {
        case 0: m_gesturePot = 0; m_gestureValue = switchMove(m_boostParam); break;              // drive boost
        case 1: m_gesturePot = 1; m_gestureValue = ten(m_delayFdbkParam); break;      // delay feedback
        case 2:                                                                      // amps 17-32
            // C35: TAP held, move the amp encoder to the target position (the POD's own 17-32
            // order); the encoder stays there afterwards. The firmware loads that amp's settings.
            m_gestureKnob = 0;
            m_gestureAmp = true;
            m_ampTapTarget = m_ampParam ? juce::jlimit(0, 15, int(std::lround(m_ampParam->load()))) : 0;
            m_gestureKnobValue = m_ampTapTarget;
            break;
        case 3: m_gesturePot = 2; m_gestureValue = ten(m_delayLevelParam); break;     // delay level
        case 4: m_gesturePot = 3; m_gestureValue = switchMove(m_presenceParam); break;           // presence
        case 5:                                                                       // cab
            m_gestureKnob = 1;
            m_gestureKnobValue = m_cabParam ? juce::jlimit(0, 15, int(std::lround(m_cabParam->load()))) : 7;
            break;
        case 6: m_gesturePot = 4; m_gestureValue = switchMove(m_volBoostParam); break;           // volume boost
        case 7: m_gesturePot = 5; m_gestureValue = ten(m_reverbDecayParam); break;    // reverb decay
        case 8: m_gesturePot = 6; m_gestureValue = ten(m_fxSpeedParam); break;        // effect speed
        case 9:                                                                       // tuner reference
            // C32 Step 4: the firmware only takes the reference while its tuner runs, so this is
            // its own gesture - MIDI program 37 (the manual's table), the Middle pot, the preset
            // again - measured on the emulator: 436 Hz at the pot's bottom, 445 at its top, and
            // the setting survives leaving the tuner.
            m_gesturePot = 2;
            m_gestureValue = m_tunerRefParam ? juce::jlimit(0.0f, 1.0f, (m_tunerRefParam->load() - 436.0f) / 9.0f) : 0.5f;
            m_gestureTuner = true;
            break;
        default: return;
    }
    // C32 Step 2.4: the pot goes back to where the emulated knob physically is, not to the
    // parameter's value: after a preset change those differ, and restoring to the parameter
    // would be a move the firmware would adopt.
    if (m_gesturePot >= 0) m_gesturePotSaved = m_potPhysical[m_gesturePot];
    if (m_gestureKnob == 0) m_gestureKnobSaved = juce::jmax(0, m_lastAmpPos.load());
    if (m_gestureKnob == 1) m_gestureKnobSaved = juce::jmax(0, m_lastFxPos.load());
    m_gestureSlot = which;                     // C34: the end of a speed gesture stamps the time
    m_ampTapFrame = podFrame();
    if (m_engine) m_engine->setGestureButton(m_gestureTuner ? "TUNER" : "TAP/HOLD", true);
    m_gesture = Gesture::tapDown;
}

// C27 Step 2: the CC value a parameter's own value maps to. The switches use 127/0 (Step 1: 64 and
// 127 both mean on), the two-choice reverb type uses 127/0, and the 0-10 controls use
// cc = round(v * 12.7) - the ASSUMPTION in the brief, and what the Step 1 scans agreed with
// (exact at 0 / 2.5 / 5 for the decay, at 2.5 for both delay parameters; see the C27 report).
// C28 Step 3: the parameter value the firmware's CC reports. Switches (and the two-choice reverb
// type) are 64 and up = on / Room; the 0-10 controls are value / 12.7, snapped to the 0.1 step
// of the parameter (Step 2's m_fwValue comparison is exact only if both sides quantize the same
// way, and the C27 report measured the mapping at 0 / 2.5 / 5).
float PodAudioProcessor::paramFromCc(int i, int value) const
{
    if (i < 0 || i >= 14) return 0.0f;
    if (m_ccSlot[i].isSwitch) return value >= 64 ? 1.0f : 0.0f;
    return std::round(float(value) / 12.7f * 10.0f) / 10.0f;
}

std::atomic<float>* PodAudioProcessor::paramForSlot(int i) const
{
    switch (i)
    {
        case 0: return m_boostParam;
        case 1: return m_delayFdbkParam;
        case 2: return m_ampBankParam;
        case 3: return m_delayLevelParam;
        case 4: return m_presenceParam;
        case 5: return m_cabParam;
        case 6: return m_volBoostParam;
        case 7: return m_reverbDecayParam;
        case 8: return m_fxSpeedParam;
        case 9: return m_tunerRefParam;
        case 10: return m_gateThreshParam;
        case 11: return m_gateDecayParam;
        case 12: return m_reverbTypeParam;
        default: return m_airRoomParam;
    }
}

// C29 Step 2 test hook: remove the CC-sync property from a state block (the raw JUCE format: an
// 8-byte header, the UTF-8 XML, a trailing 0). It produces the state a project saved before C29
// carries: no mask, so nothing is re-sent for it.
void PodAudioProcessor::stripMaskProperty(juce::MemoryBlock& block) const
{
    if (block.getSize() < 9) return;
    const juce::uint8* p = static_cast<const juce::uint8*>(block.getData());
    const int len = int(juce::ByteOrder::littleEndianInt(p + 4));
    if (len <= 0 || size_t(len) + 9 > block.getSize()) return;
    const juce::String text(reinterpret_cast<const char*>(p + 8), size_t(len));
    const juce::String key = juce::String(kCcSyncProperty) + "=\"";
    const int at = text.indexOf(key);
    if (at < 0) return;
    int start = at;
    if (start > 0 && text[start - 1] == ' ') --start;
    int close = at + key.length();
    while (close < text.length() && text[close] != '"') ++close;
    if (close >= text.length()) return;
    int end = close + 1;
    while (end < text.length() && text[end] == ' ') ++end;
    const juce::String out = text.substring(0, start) + text.substring(end);
    juce::MemoryBlock rebuilt;
    rebuilt.append(block.getData(), 8);
    rebuilt.append(out.toRawUTF8(), out.getNumBytesAsUTF8() + 1);
    *reinterpret_cast<juce::uint32*>(static_cast<juce::uint8*>(rebuilt.getData()) + 4) =
        juce::ByteOrder::swapIfBigEndian(static_cast<juce::uint32>(out.getNumBytesAsUTF8()));
    block = rebuilt;
}

// C28 Step 2.5: the firmware's state is unknown until it reports (a program change or an engine
// restart loads a preset behind the plugin's back).
void PodAudioProcessor::invalidateFwValue()
{
    for (auto& v : m_fwValue) v.store(std::numeric_limits<float>::quiet_NaN(), std::memory_order_release);
}

int PodAudioProcessor::ccValueFor(int i, float v) const
{
    if (i < 0 || i >= 14 || m_ccSlot[i].cc == 0) return 0;
    if (m_ccSlot[i].isSwitch) return v >= 0.5f ? 127 : 0;
    return juce::jlimit(0, 127, int(std::lround(double(v) * 12.7)));
}

// C35: the amp selector (Amp Model + the 17-32 bank) on the audio thread. With the bank on the
// POD only selects amps 17-32, in its own order, and loads the amp's own settings through the
// panel gesture: TAP held, the amp encoder moved to the position, TAP up (probe35 amp1 B, amp2 C).
// With the bank off the encoder alone does it, as before (a move to the wanted position, or away
// and back when it already sits there). The dump follow announces the firmware's amp state once
// per dump it takes; that state is adopted without moving the encoder (a preset change, a state
// restore), so an old project loads its dump's sound and no gesture runs on load.
void PodAudioProcessor::serviceAmpSelector()
{
    if (m_engine == nullptr || m_ampParam == nullptr || m_ampBankParam == nullptr) return;
    if (isRestoring()) return;                    // the restored dump is the truth: no gesture on load
    const uint32_t s1 = m_ampFollowSeq.load(std::memory_order_acquire);
    if (s1 & 1u) return;                          // followEditBuffer is in the middle of the amp block
    const int wantPos = juce::jlimit(0, 15, int(std::lround(m_ampParam->load())));
    const int wantBank = m_ampBankParam->load() >= 0.5f ? 1 : 0;
    const uint32_t fwSeq = m_ampFwSeq.load(std::memory_order_acquire);
    const int fwPos = m_ampFwPos.load(std::memory_order_acquire);
    const int fwBank = m_ampFwBank.load(std::memory_order_acquire);
    if (m_ampFollowSeq.load(std::memory_order_acquire) != s1) return;
    // The bank slot (2) is this function's: mark its value as taken so serviceGesture's hidden-slot
    // loop never starts a second TAP gesture for a bank change (bank off is a plain encoder move).
    m_appliedHidden[2] = m_ampBankParam->load();
    if (fwSeq != m_ampFwSeqSeen)
    {
        m_ampFwSeqSeen = fwSeq;
        m_ampSelBank = fwBank;
        m_ampSelPos = fwPos;
        m_ampNudgePos = -1;
        return;
    }
    if (m_ampSelBank < 0) return;                 // the resync in pushPanelToEngine sets it
    if (m_ampNudgePos >= 0)
    {
        // bank off: the encoder is one position away; the move back is due. Not while another
        // gesture holds TAP (an encoder move under a held TAP selects in the other bank).
        if (m_gesture == Gesture::idle && juce::Time::getMillisecondCounterHiRes() >= m_ampNudgeAtMs)
        {
            m_engine->setKnob(true, m_ampNudgePos);
            m_lastAmpPos.store(m_ampNudgePos, std::memory_order_relaxed);
            m_ampNudgePos = -1;
        }
        return;
    }
    if (wantBank == m_ampSelBank && wantPos == m_ampSelPos) return;   // the POD is already there
    if (m_gesture != Gesture::idle) return;       // an amp gesture retargets itself; others finish first
    if (wantBank == 1)
    {
        // TAP held plus the amp encoder move: the POD's own 17-32 order and that amp's settings.
        // Mark the bank slot applied so the hidden-slot loop does not start the same gesture twice.
        m_appliedHidden[2] = m_ampBankParam->load();
        startGesture(2);
        return;
    }
    // bank off: the encoder alone (no TAP). If it already sits at the wanted position, turn it
    // one position away and back so the firmware sees a move and loads the 1-16 amp's settings.
    const int enc = juce::jmax(0, m_lastAmpPos.load(std::memory_order_relaxed));
    if (enc != wantPos)
    {
        m_engine->setKnob(true, wantPos);
        m_lastAmpPos.store(wantPos, std::memory_order_relaxed);
    }
    else
    {
        const int away = (wantPos + 1) & 15;
        m_engine->setKnob(true, away);
        m_lastAmpPos.store(away, std::memory_order_relaxed);
        m_ampNudgePos = wantPos;
        m_ampNudgeAtMs = juce::Time::getMillisecondCounterHiRes() + 60.0;
    }
    m_ampSelBank = 0;
    m_ampSelPos = wantPos;
}

void PodAudioProcessor::serviceGesture(int n)
{
    if (!m_hiddenInit)
    {
        for (int i = 0; i < 14; ++i)
        {
            auto* p = paramForSlot(i);
            m_appliedHidden[i] = p ? p->load() : 0.0f;
        }
        m_hiddenInit = true;
    }
    // C28 Step 4: after a state restore the firmware came up with its preset's values while the
    // parameters hold the saved ones. Once the restarted engine has settled (and the wall-clock
    // margin has passed, like the read-back's 0.6 s), every CC slot is marked pending with the
    // value the parameter has now; the queue below sends them at its own rate limit. Only a
    // restore arms this - a fresh instance lets the firmware's preset win.
    if (m_resendPending.load(std::memory_order_acquire) && m_engine != nullptr &&
        juce::Time::getMillisecondCounterHiRes() >= double(m_resendAtMs.load(std::memory_order_relaxed)) &&
        m_engine->settled())
    {
        m_resendPending.store(false, std::memory_order_release);
        // C31: with a saved edit buffer this runs after the message thread has loaded it
        // (runRestoreSteps); the patch format holds some values more coarsely than a CC sets them
        // (the reverb decay, the gate threshold - which would creep one step per reload), so the
        // slots that were in sync are still re-sent.
        for (int i = 0; i < 14; ++i)
        {
            auto* p = paramForSlot(i);
            if (p == nullptr || m_ccSlot[i].cc == 0) continue;
            // C29 Step 2.4(b): only the slots the plugin and the firmware were known to share. A
            // slot whose parameter was never applied (a default the user never set) stays out, so
            // the preset's own value is not overwritten after a reload.
            if ((m_ccSync.load(std::memory_order_relaxed) & (1u << i)) == 0) continue;
            if ((m_resendSkip.load(std::memory_order_acquire) & (1u << i)) != 0) continue;   // C65
            const float v = p->load();
            m_appliedHidden[i] = v;
            m_ccValue[i] = ccValueFor(i, v);
            m_ccPending[i] = true;
        }
    }
    // C29 Step 2.4(a): a state restore adopts the restored parameter values as already applied, so
    // nothing goes out to a firmware that is still booting. The re-send below decides what the
    // firmware is finally told.
    if (m_adoptPending.exchange(false, std::memory_order_acq_rel))
    {
        for (int i = 0; i < 14; ++i)
        {
            auto* p = paramForSlot(i);
            if (p != nullptr) m_appliedHidden[i] = p->load();
        }
    }
    // C34 Step 3: a restore whose save caught a tuner-reference change waiting or running: the
    // firmware's flash still holds the old reference. Run the tuner gesture once now that the POD
    // has settled (never on a normal load: only that state's property sets this flag).
    if (m_tunerRestorePending.exchange(false, std::memory_order_acq_rel))
    {
        if (m_gesture == Gesture::idle && m_tunerRefParam != nullptr)
        {
            m_appliedHidden[9] = m_tunerRefParam->load();   // the gesture applies the restored value
            m_fwValue[9].store(std::numeric_limits<float>::quiet_NaN(), std::memory_order_release);
            startGesture(9);
        }
        else
            m_tunerRestorePending.store(true, std::memory_order_release);   // a gesture runs: later
    }
    // C28 Step 2: there is no "following" guard any more. The audio thread alone owns
    // m_appliedHidden, and a value the firmware itself reported (m_fwValue) is never sent back.
    // A parameter that moves at the same moment still goes out, which is the C27 bug this fixes.
    for (int i = 0; i < 14; ++i)
    {
        auto* p = paramForSlot(i);
        if (p == nullptr) continue;
        const float v = p->load();
        if (std::fabs(v - m_appliedHidden[i]) <= 1e-4f) continue;
        // C32 Step 1.4: a value the dump announced is already the firmware's; it must not go back
        // (no CC, no gesture, no encoder move). This now covers the gesture slots too.
        const float fw = m_fwValue[i].load(std::memory_order_acquire);
        if (!std::isnan(fw) && std::fabs(v - fw) <= 1e-4f) { m_appliedHidden[i] = v; continue; }   // the firmware has it
        if (m_slotRoute[i] == SlotRoute::cc)
        {
            m_appliedHidden[i] = v;
            m_ccValue[i] = ccValueFor(i, v);
            m_ccPending[i] = true;                         // the latest value wins
            continue;
        }
        // C32 Step 3: dumpEdit slots are applied by the message thread (the edit buffer); a "none"
        // slot is deliberately inert. Only a gesture slot runs the C26 panel gesture.
        if (m_slotRoute[i] != SlotRoute::gesture) { m_appliedHidden[i] = v; continue; }
        // C34 Step 1: a gesture slot counts as applied only when its gesture really starts. A value
        // changed while another gesture runs (or while this one still runs) used to be marked
        // applied and then dropped; now it waits and is retried on the next block, as the old
        // comment always said.
        if (m_gesture != Gesture::idle) continue;
        m_appliedHidden[i] = v;
        startGesture(i);
        break;
    }
    // C34 Step 1: is a speed change waiting for its gesture? (the parameter is not the value the
    // last gesture applied). The dump follow reads this and the request time before following speed.
    m_speedWaiting.store(m_fxSpeedParam != nullptr &&
                             std::fabs(m_fxSpeedParam->load() - m_appliedHidden[8]) > 1e-4f,
                         std::memory_order_release);
    // C34 Step 3: a tuner-reference change is waiting or running (a save must keep its value).
    m_tunerBusy.store((m_gesture != Gesture::idle && m_gestureSlot == 9) ||
                          (m_tunerRefParam != nullptr &&
                           std::fabs(m_tunerRefParam->load() - m_appliedHidden[9]) > 1e-4f),
                      std::memory_order_release);
    // The queue: at most one CC per function every 10 ms; never for the knob a running gesture is
    // moving (that one waits for the gesture to finish, then goes out on the next block).
    const double nowMs = juce::Time::getMillisecondCounterHiRes();
    for (int i = 0; i < 14; ++i)
    {
        if (!m_ccPending[i]) continue;
        if (m_gesture != Gesture::idle && m_ccSlot[i].pot >= 0 && m_ccSlot[i].pot == m_gesturePot) continue;
        // 2026-12-14 (the user's PC log): the tuner-reference gesture puts the POD in tuner mode,
        // where it drops a CC (a Delay feedback change made meanwhile was lost and the follow then
        // moved the knob back). Held until the gesture ends; the latest value still wins.
        if (m_gesture != Gesture::idle && m_gestureTuner) continue;
        if (nowMs - m_ccLastMs[i] < 10.0) continue;
        if (m_engine)
        {
            const uint8_t bytes[3] = { 0xB0u, static_cast<uint8_t>(m_ccSlot[i].cc),
                                       static_cast<uint8_t>(m_ccValue[i]) };
            m_engine->midiInAudio(bytes, 3);               // C28 Step 1: the audio thread's ring
            m_ccSent[m_ccSlot[i].cc].fetch_add(1, std::memory_order_relaxed);
            // C28 Step 2.4: pending until the firmware's echo arrives. Without this a quick
            // on -> off -> on could leave the last value unsent (the echo would look current).
            m_fwValue[i].store(std::numeric_limits<float>::quiet_NaN(), std::memory_order_release);
            m_ccSync.fetch_or(1u << i, std::memory_order_relaxed);   // C29: the firmware is told
            m_editTouched.store(true, std::memory_order_relaxed);   // the next dump comes after it
        }
        m_ccLastMs[i] = nowMs;
        m_ccPending[i] = false;
    }
    m_ampGesturePos.store(m_gesture == Gesture::idle || !m_gestureAmp ? -1
                              : (m_gesture == Gesture::tapDown || m_ampTapStep ? -2 : m_ampTapTarget),
                          std::memory_order_release);          // C41: before m_gestureBusy
    m_gestureBusy.store(m_gesture != Gesture::idle, std::memory_order_release);   // C31
    if (m_gesture == Gesture::idle) return;
    m_gestureSec += double(n) / m_sampleRate;
    // C34 Step 1: the end of a gesture. The time a speed gesture ends is what the speed follow
    // compares a dump's request time with (the stale-dump trap of the brief's section 4).
    auto toIdle = [this] {
        if (m_gestureSlot == 8)
            m_speedGestureEndMs.store(juce::Time::getMillisecondCounterHiRes(), std::memory_order_release);
        m_gestureSlot = -1;
        m_gesture = Gesture::idle;
    };
    if (m_gestureTuner)
    {
        // C32 review: what a hand does on the POD - press TUNER, turn the Middle knob, press TUNER
        // again - and the knob STAYS at the reference. Measured (hosttest --c32-tuner-edited):
        // leaving by a program change reloaded the stored preset (an unsaved edit was lost), and
        // moving the Middle knob back after leaving was taken as a Mid change; the TUNER button
        // route keeps the edit buffer byte for byte. The emulated knob's position is not shown
        // anywhere (the Mid parameter shows the patch's value), and the next Mid move is pushed.
        if (m_engine == nullptr) { toIdle(); m_gestureTuner = false; m_gesturePot = -1; return; }
        switch (m_gesture)
        {
            case Gesture::tapDown:                       // the TUNER press lasts a panel scan
                if (m_gestureSec < 0.15) return;
                m_engine->setGestureButton("TUNER", false);
                m_gesture = Gesture::moved;
                m_gestureSec = 0.0;
                return;
            case Gesture::moved:                         // the tuner is up: set the reference
                if (m_gestureSec < kTunerSettleSec) return;
                m_engine->setPot(m_gesturePot, m_gestureValue);
                m_gesture = Gesture::released;
                m_gestureSec = 0.0;
                return;
            case Gesture::released:                      // leave the tuner the same way
                if (m_gestureSec < 0.30) return;
                m_engine->setGestureButton("TUNER", true);
                m_gesture = Gesture::restore;
                m_gestureSec = 0.0;
                return;
            case Gesture::restore:
                if (m_gestureSec < 0.15) return;
                m_engine->setGestureButton("TUNER", false);
                m_potPhysical[m_gesturePot] = m_gestureValue;          // the knob stays there
                m_potFwAdc[m_gesturePot] = int(std::lround(double(m_gestureValue) * 1023.0));
                m_potNudgePending[m_gesturePot] = false;
                m_potNudgeActive[m_gesturePot] = false;
                toIdle();
                m_gesturePot = -1;
                m_gestureTuner = false;
                return;
            default:
                toIdle();
                m_gestureTuner = false;
                return;
        }
    }
    // The timing: the TAP press must be seen by the firmware's panel scan, the pot move must be
    // read after it, and the release must follow before the pot goes back.
    const double tapHold = 0.10, settle = 0.30, releaseWait = 0.10, restoreWait = 0.10;
    // C35: the amp selector's TAP gesture retargets itself while the knob is turned during the
    // hold: a fast spin ends on the last position (the hold stays down and the encoder follows).
    if (m_gestureAmp && (m_gesture == Gesture::tapDown || m_gesture == Gesture::moved) &&
        m_ampParam != nullptr)
    {
        const int want = juce::jlimit(0, 15, int(std::lround(m_ampParam->load())));
        if (want != m_ampTapTarget)
        {
            m_ampTapTarget = want;
            m_gestureKnobValue = want;
            if (m_gesture == Gesture::moved)
            {
                const int cur = juce::jmax(0, m_lastAmpPos.load(std::memory_order_relaxed));
                if (m_engine)
                {
                    if (cur != want)
                    {
                        m_engine->setKnob(true, want);
                        m_lastAmpPos.store(want, std::memory_order_relaxed);
                        m_ampTapStep = false;
                    }
                    else if (!m_ampTapStep)
                    {
                        const int away = (want + 1) & 15;
                        m_engine->setKnob(true, away);
                        m_lastAmpPos.store(away, std::memory_order_relaxed);
                        m_ampTapStep = true;
                    }
                }
                m_gestureSec = 0.0;
                return;
            }
        }
    }
    switch (m_gesture)
    {
        case Gesture::tapDown:
            if (m_gestureAmp)
            {
                // C35: TAP down, the panel scan must see it before the encoder moves. C41: counted on
                // the POD's clock (a host that works in bursts runs its blocks ahead of the POD), and
                // 0.15 s of audio is enough in any case, as before.
                if (m_gestureSec < 0.15 &&
                    (m_gestureSec < m_ampTapSec || double(podFrame() - m_ampTapFrame) < m_ampTapSec * 31250.0)) return;
                if (m_engine)
                {
                    const int want = m_ampTapTarget;
                    const int cur = juce::jmax(0, m_lastAmpPos.load(std::memory_order_relaxed));
                    if (cur != want)
                    {
                        m_engine->setKnob(true, want);
                        m_lastAmpPos.store(want, std::memory_order_relaxed);
                        m_ampTapStep = false;
                    }
                    else
                    {
                        // already at the target: a move is needed while TAP is held - step one
                        // position away first and come back in Gesture::moved
                        const int away = (want + 1) & 15;
                        m_engine->setKnob(true, away);
                        m_lastAmpPos.store(away, std::memory_order_relaxed);
                        m_ampTapStep = true;
                    }
                }
                m_gesture = Gesture::moved;
                m_gestureSec = 0.0;
                return;
            }
            if (m_gestureSec < tapHold) return;
            m_gestureStepPending = false;
            if (m_engine)
            {
                if (m_gesturePot >= 0)
                {
                    // Review fix: the firmware only takes a pot that MOVES (about 10 ADC counts). If
                    // the knob already sits at the target (the same value twice, or 5.0 with the
                    // knob in the middle), step two byte widths past it first - measured before
                    // this: speed 2.5 and 5.0 gave identical bytes.
                    const int tgt = int(std::lround(double(m_gestureValue) * 1023.0));
                    const int cur = int(std::lround(double(m_potPhysical[m_gesturePot]) * 1023.0));
                    if (std::abs(tgt - cur) < 16)
                    {
                        const float away = (m_gestureValue < 0.5f ? 1.0f : -1.0f) * (32.0f / 1023.0f);
                        m_engine->setPot(m_gesturePot, juce::jlimit(0.0f, 1.0f, m_gestureValue + away));
                        m_gestureStepPending = true;
                    }
                    else
                        m_engine->setPot(m_gesturePot, m_gestureValue);
                }
                if (m_gestureKnob >= 0) m_engine->setKnob(m_gestureKnob == 0, m_gestureKnobValue);
            }
            m_gesture = Gesture::moved;
            m_gestureSec = 0.0;
            return;
        case Gesture::moved:
            if (m_gestureAmp)
            {
                if (m_ampTapStep)
                {
                    if (m_gestureSec < 0.15) return;
                    if (m_engine) m_engine->setKnob(true, m_ampTapTarget);
                    m_lastAmpPos.store(m_ampTapTarget, std::memory_order_relaxed);
                    m_ampTapStep = false;
                    m_gestureSec = 0.0;
                    return;
                }
                if (m_gestureSec < settle) return;
                if (m_engine) m_engine->setGestureButton("TAP/HOLD", false);
                m_gesture = Gesture::released;
                m_gestureSec = 0.0;
                return;
            }
            if (m_gestureStepPending)
            {
                // the firmware averages its ADC over the panel scans: hold the step 150 ms
                if (m_gestureSec < 0.15) return;
                if (m_engine) m_engine->setPot(m_gesturePot, m_gestureValue);
                m_gestureStepPending = false;
                m_gestureSec = 0.0;
                return;
            }
            if (m_gestureSec < settle) return;
            if (m_engine) m_engine->setGestureButton("TAP/HOLD", false);
            m_gesture = Gesture::released;
            m_gestureSec = 0.0;
            return;
        case Gesture::released:
            if (m_gestureSec < releaseWait) return;
            if (m_gestureAmp)
            {
                // the amp encoder stays at its target - the hand left the knob there
                m_gesture = Gesture::restore;
                m_gestureSec = 0.0;
                return;
            }
            if (m_gesturePot >= 0)
            {
                // Review fix: the knob STAYS where the gesture left it, as a hand's would. Turning
                // it back after TAP was released was a Tweak move the firmware took (measured:
                // every speed change also changed Effect Tweak, b47). The Tweak parameter shows the
                // patch's value; its next move is pushed from here.
                m_potPhysical[m_gesturePot] = m_gestureValue;
                m_potFwAdc[m_gesturePot] = int(std::lround(double(m_gestureValue) * 1023.0));
                m_potNudgePending[m_gesturePot] = false;
                m_potNudgeActive[m_gesturePot] = false;
            }
            if (m_engine && m_gestureKnob >= 0) m_engine->setKnob(m_gestureKnob == 0, m_gestureKnobSaved);
            m_gesture = Gesture::restore;
            m_gestureSec = 0.0;
            return;
        case Gesture::restore:
            if (m_gestureSec < restoreWait) return;
            if (m_gestureAmp)
            {
                // C35: the POD is now on this amp: remember it and end the gesture
                m_ampSelBank = 1;
                m_ampSelPos = m_ampTapTarget;
                m_gestureAmp = false;
                m_ampTapStep = false;
                m_gestureKnob = -1;
                toIdle();
                return;
            }
            toIdle();
            m_gesturePot = -1;
            m_gestureKnob = -1;
            return;
        default:
            toIdle();
            return;
    }
}

// ---------------------------------------------------------------- C33 Step 1: the panel buttons
// The window pushes one event per press/release (message thread). The audio thread drains them at
// the start of each block and applies them to the engine in time order. A press is accepted into
// the ring only when there is room for it and for every release still owed by a queued press: a
// full ring therefore drops presses, never a release. Timing is the mouse event's time. C39: the engine
// makes every press and gap long enough for the firmware (PodEngine::setButton), not this code.
const char* PodAudioProcessor::panelButtonName(int index)
{
    static const char* const names[8] = { "TAP/HOLD", "SAVE", "NOISE GATE", "MIDI",
                                          "TUNER", "DOWN", "MANUAL", "UP" };
    return (index >= 0 && index < 8) ? names[index] : "";
}

void PodAudioProcessor::queuePanelButton(int index, bool down, double eventMs)
{
    if (index < 0 || index >= 8) return;
    const uint8_t bit = uint8_t(1u << index);
    const bool wasDown = (m_panelQueuedDown & bit) != 0;
    if (down == wasDown) return;                    // hover changes, duplicate callbacks
    const uint32_t w = m_panelQueueWrite.load(std::memory_order_relaxed);
    const uint32_t r = m_panelQueueRead.load(std::memory_order_acquire);
    const uint32_t used = w - r;
    int owed = 0;
    for (int b = 0; b < 8; ++b)
        if ((m_panelQueuedDown & uint8_t(1u << b)) != 0) ++owed;
    // a press needs its own slot plus one for its release (plus the slots the queued presses owe)
    if (down && used + uint32_t(owed) + 2u > uint32_t(kPanelQueueCap)) return;
    if (!down && used + 1u > uint32_t(kPanelQueueCap)) return;   // unreachable: the reservation
    m_panelQueue[w % uint32_t(kPanelQueueCap)] = PanelQueueEvent{ uint8_t(index), uint8_t(down ? 1 : 0), eventMs };
    if (down) m_panelQueuedDown |= bit; else m_panelQueuedDown = uint8_t(m_panelQueuedDown & ~bit);
    m_panelQueueWrite.store(w + 1u, std::memory_order_release);
    if (index == 5 || index == 7)                   // DOWN / UP step the preset: the dump decides,
        m_programChangePending.store(true, std::memory_order_release);   // asked for after the shorter wait
    m_editTouched.store(true, std::memory_order_release);   // C31: a button action is an edit
}

void PodAudioProcessor::servicePanelButtons()
{
    if (!m_engine) return;
    const double nowMs = juce::Time::getMillisecondCounterHiRes();
    uint32_t r = m_panelQueueRead.load(std::memory_order_relaxed);
    const uint32_t w = m_panelQueueWrite.load(std::memory_order_acquire);
    bool drainedAny = false;
    while (r != w)
    {
        const PanelQueueEvent& e = m_panelQueue[r % uint32_t(kPanelQueueCap)];
        if (m_panelPendingCount < kPanelPendingCap)
        {
            PanelPendingEvent& p = m_panelPending[m_panelPendingCount++];
            p.button = e.button;
            p.down = e.down;
            p.eventMs = e.eventMs;
        }
        drainedAny = true;
        ++r;
    }
    m_panelQueueRead.store(r, std::memory_order_release);
    if (drainedAny) m_panelReplayLastMs = nowMs;

    // While a HOLD gesture owns TAP the user's events wait in m_panelPending. When the gesture
    // ends, a replay epoch starts: every pending event and every event that arrives before the
    // stream goes quiet is shifted by the same amount, so their order and spacing are kept. The
    // epoch lasts through the burst (a 500 ms quiet gap ends it) so an event generated just after
    // the gesture cannot overtake the replayed ones.
    const bool gesture = m_gesture != Gesture::idle || m_gestureBusy.load(std::memory_order_acquire);
    if (gesture)
    {
        m_panelGestureRunning = true;
        return;
    }
    if (m_panelGestureRunning)
    {
        m_panelGestureRunning = false;
        m_panelLastGestureEndMs = nowMs;
        m_panelCheckLate = true;
        if (!m_panelReplay && m_panelPendingCount > 0)
        {
            double minRaw = m_panelPending[0].eventMs;
            for (int i = 1; i < m_panelPendingCount; ++i)
                minRaw = juce::jmin(minRaw, m_panelPending[i].eventMs);
            m_panelReplay = true;
            m_panelReplayShiftMs = nowMs - minRaw;
            m_panelReplayLastMs = nowMs;
            m_panelCheckLate = false;
        }
    }
    else if (!m_panelReplay && m_panelCheckLate && m_panelPendingCount > 0)
    {
        // An event generated during the gesture can be drained a block after it ended.
        bool anyBefore = false;
        double minRaw = 1.0e300;
        for (int i = 0; i < m_panelPendingCount; ++i)
            if (m_panelPending[i].eventMs <= m_panelLastGestureEndMs)
            {
                anyBefore = true;
                minRaw = juce::jmin(minRaw, m_panelPending[i].eventMs);
            }
        if (anyBefore)
        {
            m_panelReplay = true;
            m_panelReplayShiftMs = m_panelLastGestureEndMs - minRaw;
            m_panelReplayLastMs = nowMs;
            m_panelCheckLate = false;
        }
    }
    if (m_panelPendingCount == 0)
    {
        if (m_panelReplay && nowMs - m_panelReplayLastMs >= 500.0)
        {
            m_panelReplay = false;
            m_panelReplayShiftMs = 0.0;
            m_panelCheckLate = false;
        }
        return;
    }

    const double shift = m_panelReplay ? m_panelReplayShiftMs : 0.0;
    int keep = 0;
    for (int i = 0; i < m_panelPendingCount; ++i)
    {
        PanelPendingEvent& e = m_panelPending[i];
        if (e.eventMs + shift <= nowMs)
        {
            const int b = int(e.button & 7);
            const bool down = e.down != 0;
            if (down)
            {
                m_panelAppliedDown = uint8_t(m_panelAppliedDown | uint8_t(1u << b));
                m_engine->setButton(panelButtonName(b), true);
            }
            else
            {
                m_panelAppliedDown = uint8_t(m_panelAppliedDown & ~uint8_t(1u << b));
                m_engine->setButton(panelButtonName(b), false);
            }
            const uint32_t seq = m_panelDiagSeq.load(std::memory_order_relaxed);
            PanelDiagEvent& d = m_panelDiag[seq % uint32_t(kPanelDiagCap)];
            d.button = uint8_t(b);
            d.down = uint8_t(down ? 1 : 0);
            d.eventMs = e.eventMs;
            d.appliedMs = nowMs;
            m_panelDiagSeq.store(seq + 1u, std::memory_order_release);
        }
        else
        {
            if (keep != i) m_panelPending[keep] = m_panelPending[i];
            ++keep;
        }
    }
    m_panelPendingCount = keep;
    if (m_panelPendingCount > 0) m_panelReplayLastMs = nowMs;
}

// The debug log line for every applied press/release (message thread; the audio thread only fills
// the ring). "mouse->engine" is the applied time minus the mouse event's time.
void PodAudioProcessor::logWindowStats(double maxTimerGapMs, double paintMeanMs, double paintMaxMs)
{
    if (!m_debugLog) return;
    dbgLog(this, "window 10 s: longest timer gap %.1f ms, paint mean %.2f ms, longest %.2f ms",
           maxTimerGapMs, paintMeanMs, paintMaxMs);
}

void PodAudioProcessor::debugPanelButtons()
{
    const uint32_t seq = m_panelDiagSeq.load(std::memory_order_acquire);
    if (seq == m_panelDiagLogged) return;
    std::FILE* out = debugFile({});
    uint32_t start = m_panelDiagLogged;
    if (seq - start > uint32_t(kPanelDiagCap)) start = seq - uint32_t(kPanelDiagCap);
    if (out != nullptr)
    {
        for (uint32_t k = start; k < seq; ++k)
        {
            const PanelDiagEvent& d = m_panelDiag[k % uint32_t(kPanelDiagCap)];
            std::fprintf(out, "[dbg] %.3f %p button %s %s: mouse->engine %.1f ms (event %.3f, applied %.3f)\n",
                         juce::Time::getMillisecondCounterHiRes() / 1000.0, static_cast<void*>(this),
                         panelButtonName(int(d.button & 7)), d.down != 0 ? "down" : "up",
                         d.appliedMs - d.eventMs, d.eventMs, d.appliedMs);
        }
    }
    m_panelDiagLogged = seq;
}

// C40: what the sound buffer really needed in the last minute, in the user's own DAW. "behind" is
// how much sound the emulation still owed when the DAW asked for the next block; a gap needs
// behind + one block > buffer.
void PodAudioProcessor::debugSound(bool last)
{
    if (!m_debugLog || m_engine == nullptr) return;
    const double nowMs = juce::Time::getMillisecondCounterHiRes();
    if (m_soundLogMs <= 0.0) m_soundLogMs = nowMs;
    if (!last && nowMs - m_soundLogMs < 60000.0) return;
    const auto s = m_engine->slackStats();
    const uint64_t under = m_engine->underrunsAfterSettle();
    static constexpr int bins = pod::PodEngine::kSlackBins;
    static_assert(bins <= 128, "m_soundSeen is too small");
    uint64_t behind[bins], late[bins], total = 0, totalLate = 0;
    for (int b = 0; b < bins; ++b)
    {
        // a restarted engine counts from zero again
        behind[b] = s.behind[b] >= m_soundSeen[0][b] ? s.behind[b] - m_soundSeen[0][b] : s.behind[b];
        late[b] = s.late[b] >= m_soundSeen[1][b] ? s.late[b] - m_soundSeen[1][b] : s.late[b];
        m_soundSeen[0][b] = s.behind[b];
        m_soundSeen[1][b] = s.late[b];
        total += behind[b];
        totalLate += late[b];
    }
    auto upTo = [](const uint64_t* h, uint64_t n, double share) {   // the upper edge of the bin, ms
        const double want = double(n) * share;
        double sum = 0.0;
        for (int b = 0; b < bins; ++b)
            if ((sum += double(h[b])) >= want && sum > 0.0) return 0.25 * (b + 1);
        return 0.25 * bins;
    };
    if (total > 0)
        dbgLog(this, "sound %.0f s: %llu blocks (max %d samples, %.0f Hz), buffer %.2f ms, latency %.2f ms | "
                     "behind ms 99%% %.2f, 99.9%% %.2f, max %.2f | DAW late ms 99%% %.2f, 99.9%% %.2f, max %.2f | gaps %llu samples",
               (nowMs - m_soundLogMs) / 1000.0, (unsigned long long) total, m_maxBlock, m_sampleRate, s.ringMs,
               m_engine->latencySamples() * 1000.0 / m_sampleRate,
               upTo(behind, total, 0.99), upTo(behind, total, 0.999), upTo(behind, total, 1.0),
               upTo(late, totalLate, 0.99), upTo(late, totalLate, 0.999), upTo(late, totalLate, 1.0),
               (unsigned long long)(under >= m_soundUnder ? under - m_soundUnder : under));
    m_soundUnder = under;
    m_soundLogMs = nowMs;
}

void PodAudioProcessor::releaseResources()
{
    debugSound(true);                             // C40
    // The emulator keeps running: a host may call releaseResources() and prepareToPlay() again
    // for the same session, and a reboot would restart the firmware.
}

// ---------------------------------------------------------------- audio
bool PodAudioProcessor::isOfflineRender() const
{
    // isNonRealtime() is what a VST3 host sets for a bounce (ProcessData::processMode ==
    // kOffline); the two fallbacks cover hosts that do not (see the rate detector below) and
    // the DAW-free test host.
    return isNonRealtime() || m_forceOffline.load(std::memory_order_relaxed) ||
           m_autoOffline.load(std::memory_order_relaxed);
}

void PodAudioProcessor::processBlock(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midi)
{
    auto body = [&]
    {
        const int test = m_testCrash.load(std::memory_order_relaxed);
        if (test == 1 || test == 3) crash::crashNow(test == 3);
        processAudio(buffer, midi);
    };
    crash::guarded("the audio callback", body);
}

void PodAudioProcessor::processAudio(juce::AudioBuffer<float>& buffer, juce::MidiBuffer& midi)
{
    juce::ScopedNoDenormals noDenormals;
    // C28 Step 0.4: count this callback's allocations (POD_ALLOC_TRACE=1), including what the
    // pot/CC push and the host-MIDI path do before the engine's own scope. With the trace off
    // this is two thread_local operations and nothing else.
    podalloc::BlockScope allocScope;
    m_dbgAudioRunning.store(true, std::memory_order_relaxed);
    const int n = buffer.getNumSamples();
    if (n <= 0) return;
    if (n > m_hostBlock.load(std::memory_order_relaxed)) m_hostBlock.store(n, std::memory_order_relaxed);
    const int nIn = getTotalNumInputChannels();
    const int nOut = getTotalNumOutputChannels();
    static std::atomic<int> s_reported{0};
    if (s_reported.fetch_add(1) < 3)
        std::fprintf(stderr, "[plugin] block: buffer %d ch, in %d, out %d, n=%d\n",
                     buffer.getNumChannels(), nIn, nOut, n);

    // ---- Option C11 Step 0: is the host rendering faster than real time? ----
    // A bounce asks for audio as fast as it can; the engine must then be waited for instead of
    // padded. isNonRealtime() is the reliable signal; this is the fallback for a host that does
    // not report it. The thresholds are wide on purpose: a real offline render measured 2.8-4x
    // real time here, while a real-time device can only exceed 1.15x for a moment (a late block
    // that the host catches up on), so entering needs >1.5x over a full second of audio twice in
    // a row, and leaving needs <1.15x. A false positive would block a real-time block for as
    // long as the engine is behind, which is the one thing this must not do.
    const double nowWall = juce::Time::getMillisecondCounterHiRes() * 1e-3;
    if (m_offLastWall > 0.0)
    {
        m_offAudioSec += double(n) / m_sampleRate;
        m_offWallSec += juce::jmax(0.0, nowWall - m_offLastWall);
        if (m_offAudioSec >= 1.0)
        {
            const double ratio = m_offAudioSec / juce::jmax(1e-6, m_offWallSec);
            if (ratio > 1.5)
            {
                if (++m_offFastWindows >= 2) m_autoOffline.store(true, std::memory_order_relaxed);
            }
            else
            {
                m_offFastWindows = 0;
                if (ratio < 1.15) m_autoOffline.store(false, std::memory_order_relaxed);
            }
            m_offAudioSec = m_offWallSec = 0.0;
        }
    }
    m_offLastWall = nowWall;
    const bool offline = isOfflineRender();
    if (offline) m_offlineBlocks.fetch_add(1, std::memory_order_relaxed);

    // ---- MIDI -> the emulated UART0 (byte order is all the firmware's parser needs) ----
    if (!midi.isEmpty())
    {
        for (const auto meta : midi)
        {
            const juce::MidiMessage m = meta.getMessage();
            if (m.getRawDataSize() > 0) m_engine->midiInAudio(m.getRawData(), m.getRawDataSize());
            if (m.isController())
            {
                m_dbgHost[0].fetch_add(1, std::memory_order_relaxed);
                m_dbgHostLastCc.store(uint32_t(m.getChannel()) << 16 | uint32_t(m.getControllerNumber()) << 8 |
                                          uint32_t(m.getControllerValue()),
                                      std::memory_order_relaxed);
            }
            else if (m.isProgramChange()) m_dbgHost[1].fetch_add(1, std::memory_order_relaxed);
            else if (m.isNoteOnOrOff()) m_dbgHost[2].fetch_add(1, std::memory_order_relaxed);
            else m_dbgHost[3].fetch_add(1, std::memory_order_relaxed);
            if (m.isController() || m.isProgramChange() || m.isSysEx())
                m_editTouched.store(true, std::memory_order_relaxed);   // C31: host MIDI may edit
            if (m.isProgramChange())
            {
                m_programChangeMs.store(juce::Time::getMillisecondCounterHiRes(), std::memory_order_relaxed);
                m_programChangePending.store(true, std::memory_order_release);
                m_programChanges.fetch_add(1, std::memory_order_relaxed);
                invalidateFwValue();                         // C28 Step 2.5: the preset's values win
                m_ccSync.store(0, std::memory_order_release); // C29 Step 2.2: the preset wins
                // C26 Step 2.3: a host-sent preset change reloads the firmware's patch, so arm the
                // hidden-value read-back the same way the plugin's own preset buttons do.
                m_readBackAt = juce::Time::getMillisecondCounterHiRes() / 1000.0;
                m_readBackPending.store(true, std::memory_order_relaxed);
            }
        }
        midi.clear();
    }

    // ---- the dry path is fed every block, so a bypass switch does not click ----
    const int dryLen = m_dryDelay.getNumSamples();
    const int dryLat = juce::jlimit(0, juce::jmax(0, dryLen - n - 2), m_dryLatency.load());
    if (dryLen > 0 && m_dryDelay.getNumChannels() >= nOut)
    {
        const int w = m_dryWrite;
        for (int ch = 0; ch < nOut; ++ch)
        {
            const float* src = buffer.getReadPointer(ch < nIn ? ch : 0);
            float* dst = m_dryDelay.getWritePointer(ch);
            for (int i = 0; i < n; ++i) dst[(w + i) % dryLen] = src[i];
        }
        m_dryWrite = (w + n) % dryLen;
    }

    // ---- Option C11: the analog I/O settings of this block ----
    const int outputsMode = outputsUsedValue();
    pushAnalogToEngine();

    // ---- the engine, in pieces no larger than prepareToPlay() was told ----
    // (a host is not supposed to exceed that size, but a buffer overrun is not an option)
    const int piece = juce::jmax(1, m_maxBlock);
    const bool bypassed = m_bypass != nullptr && m_bypass->get();
    for (int done = 0; done < n; done += piece)
    {
        const int k = juce::jmin(piece, n - done);
        float* in = m_monoIn.getWritePointer(0);
        if (nIn == 1) std::memcpy(in, buffer.getReadPointer(0) + done, sizeof(float) * size_t(k));
        else if (nIn > 1)
        {
            for (int i = 0; i < k; ++i)
            {
                float s = 0.0f;
                for (int ch = 0; ch < nIn; ++ch) s += buffer.getReadPointer(ch)[done + i];
                in[i] = s / float(nIn);
            }
        }
        else
            std::memset(in, 0, sizeof(float) * size_t(k));
        {
            const auto r = juce::FloatVectorOperations::findMinAndMax(in, k);   // C44: the window's meter
            const float peak = juce::jmax(-r.getStart(), r.getEnd());
            if (peak > m_inputPeak.load(std::memory_order_relaxed)) m_inputPeak.store(peak, std::memory_order_relaxed);
        }

        float* outL = m_monoOut.getWritePointer(0);
        float* outR = m_monoOutR.getWritePointer(0);
        bool worked = false;
        if (m_audioReady.load(std::memory_order_acquire))
        {
            m_inProcess.fetch_add(1, std::memory_order_acq_rel);
            if (m_audioReady.load(std::memory_order_acquire))
            {
                // the automatable values are atomics: push them into the emulated panel
                // C26 Step 2.2: a hold-TAP gesture owns one pot (or one encoder) while it runs;
                // the push must not fight it, and the restore sets the pot back to its parameter.
                serviceAmpSelector();                // C35: the amp selector / the 17-32 bank
                serviceGesture(k);
                servicePanelButtons();              // C33: the window's buttons, in order
                pushPanelToEngine(k);              // C32 Step 2: only what a user/host changed
                // Option C11 Step 0: an offline render waits for the emulator; a real-time one
                // keeps the C10 behaviour (pad and count) so a slow block can never become a
                // stuck audio thread.
                if (offline) m_engine->processOffline(in, outL, outR, k);
                else         m_engine->process(in, outL, outR, k);
                m_offlinePadded.store(m_engine->status().offlinePadded, std::memory_order_relaxed);
                worked = true;
            }
            m_inProcess.fetch_sub(1, std::memory_order_acq_rel);
        }
        if (!worked)
        {
            std::memset(outL, 0, sizeof(float) * size_t(k));
            std::memset(outR, 0, sizeof(float) * size_t(k));
        }

        for (int ch = 0; ch < nOut; ++ch)
        {
            float* dst = buffer.getWritePointer(ch) + done;
            if (bypassed && dryLen > 0)
            {
                const float* d = m_dryDelay.getReadPointer(ch);
                for (int i = 0; i < k; ++i) dst[i] = d[(m_dryWrite + i - dryLat + dryLen) % dryLen];
            }
            else
            {
                // "Left only (mono)": the LEFT OUTPUT signal on both plugin channels (the user's
                // rig has only the left direct out plugged); "Left + Right": L = TX slot 0,
                // R = TX slot 1; "Headphones": the same two codec signals (the headphone amp
                // U21/U22 sits after the master volume, so it adds nothing but A.I.R. forcing,
                // which the firmware does itself through P3.21).
                const float* src = (outputsMode == 0 || ch == 0) ? outL : outR;
                std::memcpy(dst, src, sizeof(float) * size_t(k));
            }
        }
    }

    // ---- C44: MASTER, after the whole unit. At 0 dB the samples are not touched at all; a change
    // ramps over the block. A bypassed plugin passes the input through as it is.
    const float masterDb = m_masterGainParam != nullptr ? m_masterGainParam->load(std::memory_order_relaxed) : 0.0f;
    const float master = masterDb <= kMasterOffDb + 0.05f ? 0.0f
                       : std::fabs(masterDb) < 0.05f      ? 1.0f
                                                          : std::pow(10.0f, masterDb * 0.05f);
    if (!bypassed && (master != 1.0f || m_masterGainLast != 1.0f))
        for (int ch = 0; ch < nOut; ++ch) buffer.applyGainRamp(ch, 0, n, m_masterGainLast, master);
    m_masterGainLast = master;

    // ---- C46: silence while another sound loads: out in 5 ms, back in 40 ms. Never in an export.
    const bool quiet = m_loadMute.load(std::memory_order_acquire) && !offline;
    if (quiet || m_loadGain != 1.0f)
    {
        const float step = quiet ? float(-1.0 / (0.005 * m_sampleRate)) : float(1.0 / (0.040 * m_sampleRate));
        float g = m_loadGain;
        for (int i = 0; i < n; ++i)
        {
            g = juce::jlimit(0.0f, 1.0f, g + step);
            if (!bypassed)
                for (int ch = 0; ch < nOut; ++ch) buffer.getWritePointer(ch)[i] *= g;
        }
        m_loadGain = g;
    }
    m_loadSilent.store(m_loadGain == 0.0f, std::memory_order_release);
}

// ---------------------------------------------------------------- firmware
juce::String PodAudioProcessor::getFirmwarePath() const
{
    juce::ScopedLock lk(m_msgMtx);
    return m_fwPath;
}

juce::String PodAudioProcessor::getFirmwareMessage() const
{
    juce::ScopedLock lk(m_msgMtx);
    return m_fwMessage;
}

// C38: one plain message per case; the decoder's own words go into the debug log.
void PodAudioProcessor::setFirmwareProblem(int problem, const juce::File& file, const juce::String& detail)
{
    static const char* const need = "Choose the real unit's firmware file, version 2.54. Its name ends in .mpf.";
    const juce::String name = file.getFileName();
    juce::String title, text;
    switch (problem)
    {
        case kFwNotChosen:
            title = "La BEAN needs the firmware file";
            text << "The sound comes from the real unit's own software, which is not included.\n\n" << need
                 << "\nYou only do this once.";
            break;
        case kFwGone:
            title = "The firmware file is gone";
            text << "It is no longer here:\n" << file.getFullPathName() << "\n\nPut it back, or choose it again.";
            break;
        case kFwCannotOpen:
            title = "The firmware file can't be opened";
            text << file.getFullPathName() << "\n\nAnother program may be using it, or Windows does not let "
                 << "you read it. Try again, or copy the file to another folder and choose it there.";
            break;
        case kFwNotFirmware:
            title = "That is not the firmware file";
            text << name << " is a different kind of file.\n\n" << need;
            break;
        case kFwDamaged:
            title = "That firmware file can't be used";
            text << name << " is damaged, or made for a different unit.\n\n" << need;
            break;
        case kFwOtherVersion:
            title = "This is not version 2.54";
            text << name << " is version " << detail << ". La BEAN is only tested with version 2.54, so some "
                 << "controls may not work properly.";
            break;
        default: break;
    }
    const bool have = isFirmwareLoaded();
    if (have && (problem == kFwGone || problem == kFwCannotOpen || problem == kFwNotFirmware || problem == kFwDamaged))
        text << "\n\nThe firmware you already had is still in use.";
    if (problem != kFwOk)
        dbgLog(this, "firmware message: %s (%s)", title.toRawUTF8(), detail.toRawUTF8());
    const juce::ScopedLock lk(m_msgMtx);
    m_fwProblem = problem;
    m_fwProblemTitle = title;
    m_fwProblemText = text;
    if (!have) m_fwMessage = title + ".";
}

void PodAudioProcessor::dismissFirmwareProblem()
{
    if (isFirmwareLoaded()) setFirmwareProblem(kFwOk, {});
}

void PodAudioProcessor::retryMissingFirmware()
{
    int problem;
    {
        const juce::ScopedLock lk(m_msgMtx);
        problem = m_fwProblem;
    }
    if (isFirmwareLoaded() || (problem != kFwGone && problem != kFwCannotOpen)) return;
    if (const juce::File f(getFirmwarePath()); f.existsAsFile()) loadFirmwareFile(f);
}

bool PodAudioProcessor::loadFirmwareFile(const juce::File& file)
{
    const juce::String path = file.getFullPathName();
    // C38: the file is checked before anything is stopped, so a wrong pick changes nothing.
    int problem = kFwOk;
    pod::FirmwareInfo info;
    if (!file.existsAsFile()) problem = kFwGone;
    else if (juce::FileInputStream in(file); !in.openedOk()) problem = kFwCannotOpen;
    else if (in.getTotalLength() > 32 * 1024 * 1024) problem = kFwNotFirmware;   // the real one is far smaller
    else
    {
        char head[12] = {};
        const bool container = in.read(head, 12) == 12 && std::memcmp(head, "FORM", 4) == 0 &&
                               std::memcmp(head + 8, "L6FF", 4) == 0;
        std::vector<uint8_t> image;
        if (!container) problem = kFwNotFirmware;
        else if (!pod::loadMpf(path.toStdString(), image, info)) problem = kFwDamaged;
    }
    if (problem != kFwOk)
    {
        if (!isFirmwareLoaded())
        {
            {
                const juce::ScopedLock lk(m_msgMtx);
                m_fwPath = path;
            }
            m_fwState.store(kError);
        }
        setFirmwareProblem(problem, file, juce::String(info.error));
        return false;
    }
    dbgLog(this, "loading the firmware file");
    beginEngineChange();
    stopEngine();
    if (!m_engine->loadFirmware(path.toStdString()))
    {
        // it was decoded just above, so only a file that changed in between ends here
        m_fwHaveImage.store(false, std::memory_order_release);
        m_fwState.store(kError);
        setFirmwareProblem(kFwDamaged, file, juce::String(m_engine->lastError()));
        endEngineChange();
        return false;
    }
    {
        juce::ScopedLock lk(m_msgMtx);
        m_fwPath = path;
        m_fwMessage = m_engine->firmwareInfo();
    }
    m_fwHaveImage.store(true, std::memory_order_release);
    m_fwState.store(kLoaded);
    setFirmwareProblem(info.version == 0x0254 ? kFwOk : kFwOtherVersion, file,
                       juce::String(info.version >> 8) + "." + juce::String::toHexString(int(info.version & 0xFF)).paddedLeft('0', 2));
    appSettings().setValue(kFirmwarePathKey, path);
    appSettings().saveIfNeeded();
    dbgLog(this, "firmware loaded%s", m_prepared ? ", starting the engine" : "");
    if (m_prepared) startEngine();
    endEngineChange();
    return true;
}

bool PodAudioProcessor::ensureFirmwareFromSettings()
{
    const juce::String remembered = appSettings().getValue(kFirmwarePathKey);
    std::fprintf(stderr, "[plugin] settings file %s -> firmware '%s'\n",
                 appSettings().getFile().getFullPathName().toRawUTF8(), remembered.toRawUTF8());
    if (remembered.isEmpty() || !juce::File::isAbsolutePath(remembered))
    {
        m_fwState.store(kNone);
        setFirmwareProblem(kFwNotChosen, {});
        return false;
    }
    return loadFirmwareFile(juce::File(remembered));
}

void PodAudioProcessor::chooseFirmwareFile(std::function<void(bool)> done)
{
    const juce::File known(getFirmwarePath().isNotEmpty() ? juce::File(getFirmwarePath()) : juce::File());
    const juce::File start = known.existsAsFile() ? known
                                                  : juce::File::getSpecialLocation(juce::File::userDocumentsDirectory);
    dbgLog(this, "opening the firmware file chooser");
    // C38: a member, so the dialog (and its callback) cannot outlive the plugin.
    m_chooser = std::make_unique<juce::FileChooser>("Choose the firmware file (.mpf, version 2.54)", start, "*.mpf");
    m_chooser->launchAsync(juce::FileBrowserComponent::openMode |
                               juce::FileBrowserComponent::canSelectFiles,
                           [this, done](const juce::FileChooser& fc)
                           {
                               auto chosen = [&]
                               {
                                   const juce::File f = fc.getResult();
                                   dbgLog(this, "file chooser closed (%s)", f != juce::File() ? "a file" : "cancelled");
                                   const bool ok = f != juce::File() && loadFirmwareFile(f);
                                   if (done) done(ok);
                               };
                               crash::guarded("loading a chosen firmware file", chosen);
                           });
}

// ---------------------------------------------------------------- controls
void PodAudioProcessor::setPanelButton(const char* name, bool down)
{
    if (m_engine) m_engine->setButton(name, down);
    m_editTouched.store(true, std::memory_order_release);   // C31
}

void PodAudioProcessor::setEncoderPosition(bool amp, int pos)
{
    m_editTouched.store(true, std::memory_order_release);   // C31
    if (!m_engine) return;
    m_engine->setKnob(amp, juce::jlimit(0, 15, pos));
    (amp ? m_lastAmpPos : m_lastFxPos).store(juce::jlimit(0, 15, pos));
}

void PodAudioProcessor::sendMidiProgram(int program)
{
    const uint8_t b[2] = {0xC0, static_cast<uint8_t>(juce::jlimit(0, 127, program))};
    if (m_engine) m_engine->midiIn(b, 2);                        // a control thread: the deque path
    m_editTouched.store(true, std::memory_order_release);        // C31
    invalidateFwValue();                                         // C28 Step 2.5
    m_ccSync.store(0, std::memory_order_release);                // C29 Step 2.2: the preset wins
    m_programChanges.fetch_add(1, std::memory_order_relaxed);
    m_programChangeMs.store(juce::Time::getMillisecondCounterHiRes(), std::memory_order_relaxed);
    m_programChangePending.store(true, std::memory_order_release);
    // C26 Step 2.3: the firmware will load the preset and write its patch to the DSP; the timer
    // reads the hidden values back once that has happened.
    m_readBackAt = juce::Time::getMillisecondCounterHiRes() / 1000.0;
    m_readBackPending.store(true, std::memory_order_relaxed);
}

// C26 Step 2.3: the firmware's own hidden values, read from the last DSP write to the function's
// cell (Step 1.3 mapped them: the reverb decay is X:0xC6). The coefficient-to-control calibration
// was measured with hosttest --c26-cells; the nearest entry wins (the firmware's decay table is
// coarse at some points). C28 Step 2.3: the value goes into m_fwValue (what the firmware reported),
// which is what keeps it from being sent back - m_appliedHidden belongs to the audio thread.
void PodAudioProcessor::readBackHiddenValues()
{
    if (!m_engine) return;
    // C62: the follow has the exact value (the POD's own settings, C31/C37), and this guess, the nearest
    // of 11 steps, overwrote it: after a preset change by the title bar, the list or the host the decay
    // showed 6.0 for 7.9. The guess is only for a run without the follow (PODSCHEME_NO_FOLLOW).
    if (m_followEnabled)
    {
        m_ccSync.fetch_or(1u << 7, std::memory_order_relaxed);    // C29: known, as after the read-back
        return;
    }
    juce::uint32 v = 0;
    if (!m_engine->lastDspWrite(0xC6, v)) return;
    static const juce::uint32 kDecayCoeff[11] = {
        0x5DBB76, 0x60182F, 0x64F1E2, 0x68F1E2, 0x6AD5AB, 0x6AD5AB,
        0x6F8F1D, 0x72AD5A, 0x72AD5A, 0x78A141, 0x7FFFFF};
    int best = 0;
    juce::int64 bestDiff = 0x7FFFFFFF;
    for (int i = 0; i < 11; ++i)
    {
        const juce::int64 d = std::abs(juce::int64(v) - juce::int64(kDecayCoeff[i]));
        if (d < bestDiff) { bestDiff = d; best = i; }
    }
    m_fwValue[7].store(float(best), std::memory_order_release);   // the firmware's own value
    m_ccSync.fetch_or(1u << 7, std::memory_order_relaxed);        // C29: known after the read-back
    if (m_decayParamObj != nullptr)
        m_decayParamObj->setValueNotifyingHost(m_decayParamObj->convertTo0to1(float(best)));
    std::fprintf(stderr, "[plugin] read-back: X:0xC6 = %06X -> decay %.1f\n", v, double(best));
}

// The debug log's file, opened once per process (all instances share it); nullptr if it cannot
// be opened. Unbuffered, so a crash loses nothing.
std::FILE* PodAudioProcessor::debugFile(const juce::File& path)
{
    static std::FILE* f = nullptr;
    if (f == nullptr && path != juce::File())
    {
        const juce::File dir = path.getParentDirectory();
        if (!dir.isDirectory()) dir.createDirectory();
        if (path.getSize() > 5 * 1024 * 1024)        // keep one older file, never grow without end
            path.moveFileTo(dir.getChildFile("plugin_log_old.txt"));
        f = _wfopen(path.getFullPathName().toWideCharPointer(), L"a");
        if (f != nullptr)
        {
            std::setvbuf(f, nullptr, _IONBF, 0);
            std::fprintf(f, "\n[dbg] ===== %s | %s | plugin built %s %s | %s =====\n",
                         juce::Time::getCurrentTime().toString(true, true, true, true).toRawUTF8(),
                         juce::File::getSpecialLocation(juce::File::hostApplicationPath).getFileName().toRawUTF8(),
                         __DATE__, __TIME__, juce::SystemStats::getOperatingSystemName().toRawUTF8());
        }
    }
    return f;
}

void PodAudioProcessor::dbgLog(const void* inst, const char* fmt, ...)
{
    std::FILE* f = debugFile({});
    if (f == nullptr) return;
    char line[512];
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);
    std::fprintf(f, "[dbg] %.3f %p %s\n", juce::Time::getMillisecondCounterHiRes() / 1000.0, inst, line);
}

void PodAudioProcessor::debugTrack(const char* who)
{
    std::FILE* out = debugFile({});
    if (out == nullptr) return;
    static const char* const names[14] = { "drive boost", "delay fdbk", "amps 17-32", "delay level",
                                           "presence", "cab", "vol boost", "reverb decay", "fx speed",
                                           "tuner ref", "gate thresh", "gate decay", "reverb type", "room" };
    const double t = juce::Time::getMillisecondCounterHiRes() / 1000.0;
    for (int i = 0; i < 14; ++i)
    {
        auto* p = paramForSlot(i);
        if (p == nullptr) continue;
        const float v = p->load();
        if (std::fabs(v - m_dbgPrev[i]) > 1e-4f)
        {
            const float fw = m_fwValue[i].load(std::memory_order_relaxed);
            std::fprintf(out, "[dbg] %.3f %p %s: %s %.2f -> %.2f (fw %.2f, applied %.2f)\n", t,
                         static_cast<void*>(this), who, names[i], double(m_dbgPrev[i]), double(v),
                         double(fw), double(m_appliedHidden[i]));
            m_dbgPrev[i] = v;
        }
    }
    for (int i = 0; i < kNumPots + 2; ++i)
    {
        std::atomic<float>* p = i < kNumPots ? m_potParam[i] : (i == kNumPots ? m_ampParam : m_fxParam);
        juce::RangedAudioParameter* o = i < kNumPots ? m_potObj[i] : (i == kNumPots ? m_ampObj : m_fxObj);
        if (p == nullptr) continue;
        const float v = p->load();
        if (std::fabs(v - m_dbgPrevKnob[i]) <= 1e-4f) continue;
        const juce::String name = o != nullptr ? o->getName(24) : juce::String(i);
        if (i >= kNumPots)                              // the encoders: positions 1..16
            std::fprintf(out, "[dbg] %.3f %p %s: %s %d -> %d\n", t, static_cast<void*>(this), who,
                         name.toRawUTF8(), int(std::lround(m_dbgPrevKnob[i])) + 1, int(std::lround(v)) + 1);
        else
            std::fprintf(out, "[dbg] %.3f %p %s: %s %.2f -> %.2f\n", t, static_cast<void*>(this), who,
                         name.toRawUTF8(), double(m_dbgPrevKnob[i]), double(v));
        m_dbgPrevKnob[i] = v;
    }
    {
        static const char* const kinds[4] = { "controller (CC)", "program change", "note", "other" };
        for (int k = 0; k < 4; ++k)
        {
            const uint32_t n = m_dbgHost[k].load(std::memory_order_relaxed);
            if (n == m_dbgSeen[k]) continue;
            if (k == 0)
            {
                const uint32_t last = m_dbgHostLastCc.load(std::memory_order_relaxed);
                std::fprintf(out, "[dbg] %.3f %p MIDI from the host: %u x %s, last: channel %u CC %u = %u\n", t,
                             static_cast<void*>(this), n - m_dbgSeen[k], kinds[k], (last >> 16) & 0xFF,
                             (last >> 8) & 0xFF, last & 0xFF);
            }
            else
                std::fprintf(out, "[dbg] %.3f %p MIDI from the host: %u x %s\n", t, static_cast<void*>(this),
                             n - m_dbgSeen[k], kinds[k]);
            m_dbgSeen[k] = n;
        }
    }
    const bool g = m_gestureBusy.load(std::memory_order_relaxed);
    if (g != m_dbgGesture)
    {
        const int slot = m_dbgGestureSlot.load(std::memory_order_relaxed);
        std::fprintf(out, "[dbg] %.3f %p gesture %s%s\n", t, static_cast<void*>(this), g ? "STARTS: " : "ends",
                     g && slot >= 0 && slot < 14 ? names[slot] : "");
        m_dbgGesture = g;
    }
    if (m_engine != nullptr && m_engine->settled() != m_dbgSettled)
    {
        m_dbgSettled = !m_dbgSettled;
        std::fprintf(out, "[dbg] %.3f %p the emulated POD %s\n", t, static_cast<void*>(this),
                     m_dbgSettled ? "has booted" : "is restarting");
    }
    if (!m_dbgAudioSeen && m_dbgAudioRunning.load(std::memory_order_relaxed))
    {
        m_dbgAudioSeen = true;
        std::fprintf(out, "[dbg] %.3f %p audio is running\n", t, static_cast<void*>(this));
    }
}

void PodAudioProcessor::timerCallback()
{
    auto body = [&]
    {
        if (m_testCrash.load(std::memory_order_relaxed) == 2) crash::crashNow(false);
        timerTick();
    };
    crash::guarded("the plugin's timer", body);
}

void PodAudioProcessor::timerTick()
{
    if (m_debugLog) debugTrack("host/window");  // changed since the last tick, not by this timer
    if (m_debugLog) debugPanelButtons();         // C33: one line per press/release, message thread
    debugSound(false);                           // C40
    // C27 Step 3: follow the firmware's MIDI out first (it is a lock-free drain of the engine's
    // ring, so it is safe even before the firmware has settled), then the C26 read-back.
    // C36: the parameters that moved before the follow runs are the user's / the host's
    if (checkParamChanges()) m_paramMovedBeforeFollow = true;
    if (!holdCcFollow()) followFirmwareMidi();     // C41: the CCs and the rest land on the same tick
    if (m_debugLog) debugTrack("POD's MIDI out (CC follow)");
    pollEditBuffer();                             // C31
    trackPotMotion();                             // C32: which parameters are moving right now
    serviceDumpEdits();                           // C32 Step 3: arm the cab / amp dump edits
    pollRamSnapshot();                            // C37: the settings straight from the POD's RAM
    followEditBuffer();                           // C32 Step 1: the dump -> the parameters
    serviceSounds();                              // C44: undo / redo / compare
    serviceLoadMute(juce::Time::getMillisecondCounterHiRes());   // C46
    if (m_debugLog) debugTrack("dump follow");
    // C34 Step 3: after a restore saved while a tuner-reference change was waiting or running,
    // once the POD has settled and the restore is done, run that gesture once for the saved value.
    if (m_restoreTunerHz >= 0.0f && m_engine != nullptr && m_engine->settled() && !isRestoring() &&
        !m_gestureBusy.load(std::memory_order_acquire))
    {
        if (m_tunerRefParam != nullptr && m_slotObj[9] != nullptr &&
            std::fabs(m_tunerRefParam->load() - m_restoreTunerHz) > 1e-4f)
            m_slotObj[9]->setValueNotifyingHost(m_slotObj[9]->convertTo0to1(m_restoreTunerHz));
        else
            m_tunerRestorePending.store(true, std::memory_order_release);
        std::fprintf(stderr, "[plugin] restore: tuner-reference gesture armed for %.1f Hz\n", double(m_restoreTunerHz));
        m_restoreTunerHz = -1.0f;
    }
    if (!m_readBackPending.load(std::memory_order_relaxed)) return;
    const double now = juce::Time::getMillisecondCounterHiRes() / 1000.0;
    if (now - m_readBackAt < 0.6) return;         // let the firmware load and write the patch
    m_readBackPending.store(false, std::memory_order_relaxed);
    readBackHiddenValues();
}

// C27 Step 3 / C28 Step 3: the firmware tells the plugin what it did - CC 25/26/27 on every
// flag change (by the plugin's CC, by automation, or by hand on the bean with HOLD held), the
// whole block after an amp change (CC 23, 24, 37, 38), and the other CCs as they change. The
// plugin's parameters follow, so the UI and a restored session agree with the firmware. The
// `F0 02 01 00` groups the firmware writes around its messages are framing, not MIDI, and are
// skipped. C28 Step 2: this function NEVER writes m_appliedHidden and needs no guard - it stores
// what the firmware reported in m_fwValue[], which is what serviceGesture() compares against (so
// the echo of the plugin's own CC is not sent back, while a change automation made at the same
// moment still goes out). C28 Step 3: every CC slot the firmware reports is followed, and the
// parsed messages are kept in m_fwLog for the tests ("fwlog <file>").
void PodAudioProcessor::followFirmwareMidi()
{
    if (!m_engine) return;
    const juce::ScopedLock followLock(m_followLock);   // C31: a save may parse here too
    uint8_t buf[256];
    for (int guard = 0; guard < 16; ++guard)          // bounded per tick: never spin here
    {
        const int n = m_engine->readMidiOut(buf, int(sizeof(buf)));
        if (n <= 0) break;
        m_midiOutBuf.insert(m_midiOutBuf.end(), buf, buf + n);
    }
    // The firmware sends the 4-byte group F0 02 01 00 before each transmission, and a message it
    // sends in several bursts (the 151-byte edit dump goes out in 30-byte bursts) carries one
    // between the bursts. It is not MIDI data: it is removed wherever it stands. A dump cut by one
    // used to be dropped as "interrupted", and the restore then saw no answer (about one restore
    // in three in hosttest --c31-editbuf). A group's start at the very end is held back until the
    // rest of it arrives.
    static constexpr uint8_t kGroup[4] = { 0xF0, 0x02, 0x01, 0x00 };
    {
        std::vector<uint8_t>& b = m_midiOutBuf;
        size_t w = 0, r = 0;
        while (r < b.size())
        {
            if (r + 4 <= b.size() && std::equal(kGroup, kGroup + 4, b.begin() + long(r))) { r += 4; continue; }
            b[w++] = b[r++];
        }
        b.resize(w);
    }
    size_t held = 0;
    for (size_t k = 3; k >= 1; --k)
        if (m_midiOutBuf.size() >= k && std::equal(kGroup, kGroup + k, m_midiOutBuf.end() - long(k))) { held = k; break; }
    m_midiOutBuf.resize(m_midiOutBuf.size() - held);   // parsed next time, with the rest
    size_t i = 0;
    while (i < m_midiOutBuf.size())
    {
        const uint8_t s = m_midiOutBuf[i];
        if (s == 0xF0)
        {
            if (i + 4 <= m_midiOutBuf.size() && m_midiOutBuf[i + 1] == 0x02 &&
                m_midiOutBuf[i + 2] == 0x01 && m_midiOutBuf[i + 3] == 0x00)
            { i += 4; continue; }                     // the firmware's framing group
            // C31: a SysEx message runs to its F7. The edit-buffer dump is kept; anything else
            // is skipped. An unfinished one waits for the rest (the dump is ~150 bytes).
            size_t j = i + 1;
            while (j < m_midiOutBuf.size() && (m_midiOutBuf[j] & 0x80) == 0) ++j;
            if (j >= m_midiOutBuf.size()) break;      // wait for the rest of the message
            if (m_midiOutBuf[j] == 0xF7)
            {
                if (isEditDump(m_midiOutBuf.data() + i, j + 1 - i))
                {
                    checkLiveAgainstDump(std::vector<uint8_t>(m_midiOutBuf.begin() + long(i),
                                                              m_midiOutBuf.begin() + long(j) + 1));   // C37
                    const juce::ScopedLock lk(m_editLock);
                    m_editBuf.assign(m_midiOutBuf.begin() + long(i), m_midiOutBuf.begin() + long(j) + 1);
                    ++m_editSeq;
                    m_editDumpReqMs = m_editRequestMs;   // C34 review: the request this dump answers
                    m_editRequestOut = false;
                }
                i = j + 1;
            }
            else
                i = j;                                // interrupted by a status byte: drop it
            continue;
        }
        if (s >= 0xF0) { ++i; continue; }             // a stray status byte (real-time etc.)
        const int len = ((s & 0xF0) == 0xC0 || (s & 0xF0) == 0xD0) ? 2 : 3;
        if (i + size_t(len) > m_midiOutBuf.size()) break;   // wait for the rest of the message
        // C31: the firmware reports a change (a knob on the bean, an amp change...): the edit
        // buffer has moved, so a fresh dump is due.
        m_editDirty = true;
        m_editChangedMs = juce::Time::getMillisecondCounterHiRes();
        if ((s & 0xF0) == 0xB0)
        {
            const int cc = m_midiOutBuf[i + 1] & 0x7F;
            const int value = m_midiOutBuf[i + 2] & 0x7F;
            if (m_fwLog.length() < 8192)
                m_fwLog << "CC " << juce::String(cc) << " " << juce::String(value) << "\n";
            // C33 Step 2.2: the amp-change block (CC 12 first, then CC 13..17) carries the tone
            // knobs. Follow those five into the pot parameters with the pots' own rules: not while
            // a knob is moving or was moved by the user/host in the last 900 ms, and mark the value
            // as the follow's so the audio thread does not push the emulated knob (the same
            // m_potFollowed / m_potFollowSet pair followEditBuffer() uses). A pot's own sweep sends
            // the same CCs without CC 12; those stay unfollowed.
            if (cc == 12)
            {
                // C33 Step 2.2: the block is not contiguous in CC 13..17: the measured order is
                // 12, 13, 14, 15, 16, 21, 17, 24, ... 71. Keep the block open until all five are
                // seen (or the block's last CC 71, or a half-second guard for a truncated block).
                m_ampCcBlock = true;
                m_ampCcSeen = 0;
                m_ampCcAtMs = juce::Time::getMillisecondCounterHiRes();
                // C33 review: a dump that stands before this block in the POD's output has the old
                // amp's knobs. Both can arrive in one tick, and the dump is followed after the CCs:
                // the knobs jumped back for half a second. The change asks for a new dump anyway.
                if (!m_followAfterRestore)
                {
                    const juce::ScopedLock lk(m_editLock);
                    m_editSeqFollowed = m_editSeq;
                }
            }
            else if (m_ampCcBlock && juce::Time::getMillisecondCounterHiRes() - m_ampCcAtMs > 500.0)
                m_ampCcBlock = false;
            else if (cc >= 13 && cc <= 17)
            {
                if (m_ampCcBlock)
                {
                    const int pot = cc - 13;
                    auto* prm = m_potParam[pot];
                    auto* obj = m_potObj[pot];
                    if (prm != nullptr && obj != nullptr)
                    {
                        const double nowMs = juce::Time::getMillisecondCounterHiRes();
                        // C35 review: this runs before trackPotMotion in the timer tick, so a move
                        // made since the last tick is not in m_potMoving yet. A parameter that
                        // differs from the value the last tick saw, and is not the follow's own, is that move: leave it (a knob
                        // turned within ~0.1 s of an amp change was overwritten by the new amp's
                        // value; hosttest --amp-tweak).
                        const bool freshMove = std::fabs(prm->load() - m_potPrev[pot]) > 1e-4f &&
                                               std::fabs(prm->load() - m_potFollowSet[pot]) > 5e-4f;
                        if (!freshMove && !m_potMoving[pot] && nowMs - m_potUserMs[pot] >= 900.0)
                        {
                            const float want = float(value) / 127.0f;
                            if (std::fabs(prm->load() - want) > 1e-4f)
                            {
                                m_potFollowed[pot].store(want, std::memory_order_release);
                                m_potFollowSet[pot] = want;
                                obj->setValueNotifyingHost(obj->convertTo0to1(want));
                                std::fprintf(stderr, "[plugin] follow: CC %d = %d -> pot %d = %.3f\n",
                                             cc, value, pot, double(want));
                            }
                        }
                    }
                    m_ampCcSeen = uint8_t(m_ampCcSeen | (1u << pot));
                    if (m_ampCcSeen == 0x1F) m_ampCcBlock = false;
                }
            }
            else if (cc == 71)
                m_ampCcBlock = false;
            for (int slot = 0; slot < 14; ++slot)
            {
                if (m_ccSlot[slot].cc == 0 || m_ccSlot[slot].cc != cc) continue;
                if (m_slotObj[slot] == nullptr) continue;
                const float want = paramFromCc(slot, value);
                m_fwValue[slot].store(want, std::memory_order_release);   // even when equal
                m_ccSync.fetch_or(1u << slot, std::memory_order_relaxed); // C29: both sides agree
                std::atomic<float>* p = paramForSlot(slot);
                if (p != nullptr && std::fabs(p->load() - want) > 1e-4f)
                {
                    m_slotObj[slot]->setValueNotifyingHost(m_slotObj[slot]->convertTo0to1(want));
                    m_slotPrev[slot] = p->load();     // trackPotMotion: not a user's change
                    std::fprintf(stderr, "[plugin] follow: CC %d = %d -> parameter [%d] = %.2f\n",
                                 cc, value, slot, double(want));
                }
            }
        }
        else if ((s & 0xF0) == 0xC0 && m_fwLog.length() < 8192)
        {
            m_fwLog << "PC " << juce::String(int(m_midiOutBuf[i + 1] & 0x7F)) << "\n";
        }
        i += size_t(len);
    }
    if (i > 0) m_midiOutBuf.erase(m_midiOutBuf.begin(), m_midiOutBuf.begin() + long(i));
    m_midiOutBuf.insert(m_midiOutBuf.end(), kGroup, kGroup + held);
    if (m_midiOutBuf.size() > 2048) m_midiOutBuf.clear();  // garbage must never grow this
}

// ---------------------------------------------------------------- C31: the edit buffer
bool PodAudioProcessor::isEditDump(const uint8_t* p, size_t n)
{
    if (p == nullptr || n < sizeof(kEditDumpHeader) + 2 || n > 512) return false;
    if (std::memcmp(p, kEditDumpHeader, sizeof(kEditDumpHeader)) != 0) return false;
    if (p[n - 1] != 0xF7) return false;
    for (size_t i = 1; i + 1 < n; ++i)
        if (p[i] & 0x80) return false;
    return true;
}

uint64_t PodAudioProcessor::podFrame() const
{
    pod::PodEngine::RamWatch w;
    return m_engine && m_engine->ramWatch(w) ? w.frame : 0;
}

bool PodAudioProcessor::checkParamChanges()
{
    const auto& ps = getParameters();
    bool changed = false;
    if (m_paramSnap.size() != size_t(ps.size()))
    {
        m_paramSnap.assign(size_t(ps.size()), -1.0f);
        changed = true;
    }
    for (int i = 0; i < ps.size(); ++i)
    {
        if (ps[i] == m_masterGainObj) continue;   // C44: MASTER is not the POD's, no dump is due for it
        const float v = ps[i]->getValue();
        if (v != m_paramSnap[size_t(i)]) { m_paramSnap[size_t(i)] = v; changed = true; }
    }
    return changed;
}

void PodAudioProcessor::requestEditBuffer()
{
    if (!m_engine) return;
    m_editReqFrame = podFrame();
    m_engine->midiIn(kEditRequest, int(sizeof(kEditRequest)));   // not the audio thread: deque path
    m_editRequestOut = true;
    m_editRequestMs = juce::Time::getMillisecondCounterHiRes();
    m_editDirty = false;
}

// The firmware answers in ~50 ms (151 bytes at 31.25 kbaud) while the engine runs.
bool PodAudioProcessor::waitEditBuffer(double ms)
{
    const uint32_t seq0 = m_editSeq;
    const double t0 = juce::Time::getMillisecondCounterHiRes();
    while (juce::Time::getMillisecondCounterHiRes() - t0 < ms)
    {
        followFirmwareMidi();
        if (m_editSeq != seq0) return true;
        juce::Thread::sleep(5);
    }
    return false;
}

// Message thread (the 10 Hz timer). A dump is asked for 0.4 s after the last change (sooner after an
// amp change or a program change), never while a hold-TAP gesture runs or a restore is still
// being loaded; an unanswered request is retried.
void PodAudioProcessor::pollEditBuffer()
{
    if (!m_engine || !isFirmwareLoaded()) return;
    const juce::ScopedLock followLock(m_followLock);   // a save may run on another thread
    const double now = juce::Time::getMillisecondCounterHiRes();
    if (m_dumpStage.load(std::memory_order_acquire) != 0) runRestoreSteps(now);
    const bool restoring = isRestoring();
    if (!restoring) trackProgram();
    {
        // a restored dump the audio thread has loaded becomes the cache; the next dump verifies it
        const juce::ScopedLock lk(m_editLock);
        if (!restoring && !m_pendingEditBuf.empty())
        {
            m_editBuf = m_pendingEditBuf;
            m_pendingEditBuf.clear();
            m_editSeqAtRestore = m_editSeq;
            m_editDirty = true;
            m_editChangedMs = now;
        }
    }
    // C36: after an amp change the firmware sends the new amp's knobs as CCs (the follow takes them on
    // the next tick) but not its cab, which only the dump shows. So the dump is asked for
    // m_ampWaitMs after the tick that saw the amp change, and the follow's own changes in the next
    // 350 ms (taking those knobs) don't start the 400 ms wait again. Any other change does, as
    // before: a user's move must reach the firmware before the dump is asked for, or the cached
    // dump (the one a save keeps) misses it (hosttest --c28-restore caught that). The timer checks
    // the parameters once before the follow runs (m_paramMovedBeforeFollow), so what moves here
    // after it is the follow's.
    const float ampNow = m_ampParam != nullptr ? m_ampParam->load() : 0.0f;
    bool ampChanged = false;
    if (ampNow != m_ampSeenForWait)
    {
        ampChanged = !std::isnan(m_ampSeenForWait);   // the first look is no change
        m_ampSeenForWait = ampNow;
        if (ampChanged) m_ampChangeMs = now;
    }
    const bool userSide = std::exchange(m_paramMovedBeforeFollow, false) | m_editTouched.exchange(false);
    const bool followSide = checkParamChanges();
    if (userSide || followSide)
    {
        m_editDirty = true;
        if (ampChanged)
        {
            m_editChangedMs = now;
            m_editWaitMs = m_ampWaitMs;
        }
        else if (userSide || now - m_ampChangeMs > 350.0)
        {
            m_editChangedMs = now;
            m_editWaitMs = 400.0;
        }
        // C33 Step 2.3: only the wait is shorter for a program change. It still starts at the tick
        // that notices the change: the host can block the message thread while it renders, and a
        // wait measured from the raw event time would then send the dump request immediately and
        // race a change the user made in between (hosttest --c27's presence check caught that).
        if (m_programChangePending.exchange(false, std::memory_order_acq_rel))
        {
            m_editChangedMs = now;
            m_editWaitMs = m_programWaitMs;
        }
    }
    if (m_editRequestOut && now - m_editRequestMs > 1500.0)
    {
        m_editRequestOut = false;                  // no answer (the tuner, a boot): ask again
        m_editDirty = true;
    }
    if (!m_editDirty || m_editRequestOut || restoring) return;
    if (now - m_editChangedMs < m_editWaitMs) return;   // let a knob turn finish first
    if (!m_engine->settled() || m_gestureBusy.load(std::memory_order_acquire)) return;
    requestEditBuffer();
}

// ---------------------------------------------------------------- C37: the live settings block
//
// The firmware keeps the current settings in a block in its RAM (kLiveBlockRam), one byte per
// field, and builds the 151-byte dump from it only when asked. The engine copies the block between
// ARM slices (PodEngine::setRamWatch); the plugin reads that copy every tick. Mapped on the emulator
// (_tmp/c37/ram_map*.py, 55 states): patch byte -> block offset and encoding. The knobs and the 0-10
// values are 8-bit there (the dump keeps the top 6 bits); the gate threshold is inverted as in the
// dump. C41: the effect speed's bytes are further along in the block (187 of 187 states agree, all 36
// presets and every effect at 5 speeds: hosttest --ram-map with RAM_MAP_FX, _tmp/c41/map.py): the
// delay time at +28..30, the chorus rate at +48, the tremolo rate at +62, the rotary's switch at +56.
const int PodAudioProcessor::kLiveFields[] = { 0, 1, 2, 8, 9, 11, 12, 13, 15, 16, 17, 27, 28, 29, 34, 36, 38, 39, 43, 44, 45, 46, 47, 48, 49 };
const int PodAudioProcessor::kNumLiveFields = int(sizeof(kLiveFields) / sizeof(kLiveFields[0]));

// settledOnly: only a copy taken after everything sent to the POD's MIDI in was taken in, with the
// block and the MIDI in quiet for m_snapStableMs of emulated time, so the firmware has finished
// what it was doing (an amp change loading its settings, a dump load, a CC).
bool PodAudioProcessor::decodeLiveBlock(std::array<int, kPatchBytes>& live, bool settledOnly, uint64_t* sameFrom)
{
    if (!m_engine) return false;
    pod::PodEngine::RamWatch w;
    if (!m_engine->ramWatch(w) || w.len != kLiveBlockLen) return false;
    const double quiet = w.frame >= w.stableFrom ? double(w.frame - w.stableFrom) / 31.25 : 0.0;
    if (sameFrom != nullptr) *sameFrom = w.sameFrom;
    if (settledOnly && (w.pushes != m_engine->midiInPushes() || quiet < m_snapStableMs)) return false;
    const auto at = [&](int off) { return int(w.bytes[off]); };
    live.fill(-1);
    live[0] = at(0);                     // drive boost
    live[1] = at(1);                     // volume boost
    live[2] = at(2);                     // presence
    live[8] = at(8);                     // amp model (16-31: amps 17-32)
    for (int b : { 9, 11, 12, 13, 15, 17 }) live[size_t(b)] = at(b) >> 2;   // the knobs, the gate decay
    live[16] = 96 - at(16) * 96 / 255;   // the gate threshold, inverted (measured: hosttest --gate-map)
    live[34] = at(25) >> 2;              // delay feedback
    live[36] = at(26) >> 2;              // delay level
    live[39] = at(32) >> 2;              // reverb decay
    live[43] = at(35) >> 2;              // reverb level knob
    live[38] = at(37);                   // reverb type
    live[45] = at(38) >> 2;              // A.I.R. room
    live[44] = at(39);                   // cab
    live[46] = at(40);                   // effect
    live[47] = at(41) >> 2;              // effect tweak knob
    live[27] = at(30);                   // C41: the delay time, 24 bits, low byte first in the block
    live[28] = at(29);
    live[29] = at(28);
    switch (live[46])                    // C41: the modulation rate, 16 bits, kept per kind of effect
    {
        case 0: case 1: case 3: case 4: case 8: case 12: case 13: case 15:   // chorus and flanger kinds
            live[48] = at(49); live[49] = at(48); break;
        case 5: case 9:                                                      // tremolo kinds
            live[48] = at(63); live[49] = at(62); break;
        case 2:                                                              // rotary: slow / fast
            live[48] = at(56); live[49] = 0; break;
        default: break;                  // no rate (compressor, delays alone): left to the dump (-1)
    }
    return true;
}

// A real dump arrives: if the block has not changed since before the dump was asked for, the two
// must agree on every field the block gives. The first agreement switches the overlay on; any
// disagreement switches it off for this instance (the beta 9 behaviour, dumps only), and says so.
void PodAudioProcessor::checkLiveAgainstDump(const std::vector<uint8_t>& dump)
{
    if (m_ramWatchBroken || !m_snapEnabled) return;
    std::array<int, kPatchBytes> d {}, live {};
    if (!decodePatch(dump, d)) return;
    // C41: both times on the POD's clock, and the settings alone count. The request itself is MIDI in,
    // so the old check (nothing at all since before the request) passed only when the watch happened
    // not to see it: the overlay came on 1 to 25 s after the start (12.6 s in the user's FL).
    uint64_t sameFrom = 0;
    if (!decodeLiveBlock(live, true, &sameFrom)) return;
    if (sameFrom + 3125 > m_editReqFrame) return;       // it moved later than 100 ms before the request: no verdict
    juce::String diff;
    for (int i = 0; i < kNumLiveFields; ++i)
    {
        const int b = kLiveFields[i];
        if (live[size_t(b)] >= 0 && live[size_t(b)] != d[size_t(b)])
            diff << " b" << b << " (memory " << live[size_t(b)] << ", dump " << d[size_t(b)] << ")";
    }
    ++m_liveChecks;
    if (diff.isEmpty())
    {
        if (!m_ramWatchOk)
            dbgLog(this, "the settings are read from the POD's memory from now on (checked against a dump)");
        m_ramWatchOk = true;
        return;
    }
    ++m_liveMismatches;
    m_ramWatchOk = false;
    m_ramWatchBroken = true;
    m_liveValid = false;
    std::fprintf(stderr, "[plugin] c37: the memory block disagrees with a dump at%s: overlay off\n", diff.toRawUTF8());
    dbgLog(this, "the POD's memory disagrees with its dump (%s); reading dumps only from now on", diff.toRawUTF8());
}

// C37: the user's "timing lock". Every tick, a settled copy of the block becomes the overlay the
// follow applies over the last dump, so the amp, the knobs, the cab, the effect and the hold values
// arrive together, about a tick after the POD has them (not a dump round trip later). Not before a
// dump has proved the layout, not during a restore or a gesture.
void PodAudioProcessor::pollRamSnapshot()
{
    if (!m_snapEnabled || !m_ramWatchOk || m_ramWatchBroken || !m_engine || !isFirmwareLoaded()) return;
    if (!m_engine->running() || !m_engine->settled() || isRestoring() || m_followAfterRestore) return;
    const bool busy = m_gestureBusy.load(std::memory_order_acquire);
    // C41: during the amp 17-32 gesture the POD loads the amp as soon as the encoder has moved, long
    // before the gesture ends (TAP up, a pause): the block counts once it shows the wanted amp
    const int ampPos = m_ampGesturePos.load(std::memory_order_acquire);
    if (busy && ampPos < 0) return;
    std::array<int, kPatchBytes> live {};
    if (!decodeLiveBlock(live, true)) return;
    if (busy && (live[8] < 16 || ampBankPositionFromByte(live[8]) != ampPos)) return;
    m_liveMs = juce::Time::getMillisecondCounterHiRes();
    bool news = !m_liveValid || !m_followedValid;
    for (int i = 0; i < kNumLiveFields && !news; ++i)
    {
        const size_t b = size_t(kLiveFields[i]);
        news = live[b] >= 0 && (live[b] != m_live[b] || live[b] != m_followedPatch[b]);
    }
    m_live = live;
    m_liveValid = true;
    if (news) ++m_liveSeq;
}

// C41: after an amp change the POD sends the knobs as CCs while it is still writing the rest (the
// cab, the speed) into its settings. Followed at once they moved one tick before the others. So while
// the block is moving the CCs stay in the engine's ring, for 100 ms at the most (what the old 10 Hz
// timer took anyway), and during the amp 17-32 gesture until the encoder stands at the wanted amp
// (stepping one past it and back loads a neighbour's knobs first).
bool PodAudioProcessor::holdCcFollow()
{
    const double now = juce::Time::getMillisecondCounterHiRes();
    const auto settled = [&] { std::array<int, kPatchBytes> live {}; return decodeLiveBlock(live, true); };
    double most = 0.0;                           // 0: nothing to wait for
    if (m_snapEnabled && m_ramWatchOk && !m_ramWatchBroken && m_engine && m_engine->running() &&
        m_engine->settled() && !isRestoring() && !m_followAfterRestore)
    {
        const bool busy = m_gestureBusy.load(std::memory_order_acquire);
        const int ampPos = m_ampGesturePos.load(std::memory_order_acquire);
        if (busy && ampPos == -2) most = 500.0;
        else if ((!busy || ampPos >= 0) && !settled()) most = 100.0;
    }
    if (most > 0.0 && (m_ccHoldSinceMs < 0.0 || most != m_ccHoldMost)) m_ccHoldSinceMs = now;
    m_ccHoldMost = most;
    if (most > 0.0 && now - m_ccHoldSinceMs < most) return true;
    m_ccHoldSinceMs = -1.0;
    return false;
}

bool PodAudioProcessor::isRestoring() const
{
    return m_restorePending.load() || m_dumpStage.load() != 0 || m_resendPending.load();
}

// The program the bean shows ("5b", "12A"): the firmware never reports it, and it boots into 1A,
// so it is read off the display and saved with the project. Anything else on the display (a knob
// value, the tuner) leaves the last one in place.
void PodAudioProcessor::trackProgram()
{
    if (!m_engine || !m_engine->settled()) return;
    const pod::PanelState panel = m_engine->panel();
    juce::String d = juce::String::charToString(panel.digits[0]) + juce::String::charToString(panel.digits[1]) +
                     juce::String::charToString(panel.digits[2]);
    d = d.trim();
    // C34 Step 2: while the tuner is on, its display shows the reference as three digits, 436 to
    // 445, for about a second after it opens and while the Middle knob turns (tuner1.txt). It is
    // the only thing on this display that is a three-digit number in that range: a program name
    // is "1A".."9D", the tuner's note display is letters ("t?n", "t40", ...), and the value a
    // knob shows is one digit with a decimal point or at most two digits. Follow it into the
    // Tuner reference parameter (whole Hz: the parameter has 0.5 steps, so a value within 0.6 Hz
    // is left alone) unless the plugin's own gesture is running. m_tunerDisplay remembers that
    // the tuner is open (until the display shows a program name again): the Middle knob is the
    // tuner reference then, not Mid.
    if (d.length() == 3 && d.containsOnly("0123456789"))
    {
        const int hz = d.getIntValue();
        if (hz >= 436 && hz <= 445)
        {
            m_tunerDisplay = true;
            if (!m_gestureBusy.load(std::memory_order_acquire) && m_tunerRefParam != nullptr)
            {
                const float cur = m_tunerRefParam->load();
                if (std::fabs(cur - float(hz)) <= 0.6f)
                    m_fwValue[9].store(cur, std::memory_order_release);   // the firmware keeps whole Hz
                else
                    followSlotValue(9, float(hz));
            }
            return;
        }
    }
    if (d.length() < 2 || d.length() > 3) return;
    const juce::juce_wchar ch = juce::CharacterFunctions::toUpperCase(d.getLastCharacter());
    const juce::String bank = d.dropLastCharacters(1);
    if (ch < 'A' || ch > 'D' || !bank.containsOnly("0123456789") || bank[0] == '0') return;
    const int b = bank.getIntValue();
    const int pc = (b - 1) * 4 + int(ch - 'A') + 1;           // 1A = program change 1 (C26)
    if (b >= 1 && pc <= 127)
    {
        m_program.store(pc, std::memory_order_release);
        m_tunerDisplay = false;                    // a program name is on the display: the tuner is closed
    }
}

// C31: the restore of a project saved with the edit buffer, step by step on the message thread
// (the 10 Hz timer), once the rebooted firmware has settled:
//   1. select the saved program (the reboot comes up in 1A), let it load;
//   2. ask for the firmware's edit buffer;
//   3. the same as the saved one (an unedited preset): nothing to load, nothing to re-send, so the
//      bean doesn't show EDITED; otherwise load the saved one (one SysEx message);
//   4. a moment later, arm the CC re-send (the audio thread sends the slots that were in sync).
void PodAudioProcessor::runRestoreSteps(double now)
{
    const int stage = m_dumpStage.load(std::memory_order_acquire);
    if (stage == 1)
    {
        if (!m_engine->settled() || now < double(m_resendAtMs.load(std::memory_order_relaxed))) return;
        const int pc = m_restoreProgram.load(std::memory_order_acquire);
        if (pc >= 1 && pc <= 127)
        {
            const uint8_t b[2] = { 0xC0, uint8_t(pc) };
            m_engine->midiIn(b, 2);
            m_program.store(pc, std::memory_order_release);
        }
        m_dumpStageMs = now;
        m_dumpStage.store(2, std::memory_order_release);
        std::fprintf(stderr, "[plugin] restore: program %d\n", pc);
    }
    else if (stage == 2)
    {
        if (now - m_dumpStageMs < 600.0) return;              // the preset loads
        m_dumpSeq0 = m_editSeq;
        m_dumpAsks = 1;
        requestEditBuffer();
        m_dumpStageMs = now;
        m_dumpStage.store(3, std::memory_order_release);
    }
    else if (stage == 3)
    {
        const bool answered = m_editSeq != m_dumpSeq0;
        if (!answered && now - m_dumpStageMs < 1500.0) return;
        // An answer can still be lost (the cut dumps that caused it are fixed in
        // followFirmwareMidi): ask twice more before falling back to the saved copy, which would
        // light EDITED on a preset that is not edited.
        if (!answered && m_dumpAsks < 3)
        {
            ++m_dumpAsks;
            m_dumpSeq0 = m_editSeq;
            requestEditBuffer();
            m_dumpStageMs = now;
            std::fprintf(stderr, "[plugin] restore: no answer to the edit-buffer request, asking again (%d)\n",
                         m_dumpAsks);
            return;
        }
        bool same = false;
        std::vector<uint8_t> dump;
        {
            const juce::ScopedLock lk(m_editLock);
            dump = m_pendingEditBuf;
            same = answered && m_editBuf == m_pendingEditBuf;
            if (same) m_pendingEditBuf.clear();               // the cache already holds it
            else if (answered && m_editBuf.size() == m_pendingEditBuf.size())
            {
                juce::String d;                               // which bytes (message thread: stdio is fine)
                for (size_t i = 0; i < m_editBuf.size(); ++i)
                    if (m_editBuf[i] != m_pendingEditBuf[i])
                        d << " [" << int(i) << "] " << juce::String::toHexString(m_editBuf[i]) << "->"
                          << juce::String::toHexString(m_pendingEditBuf[i]);
                std::fprintf(stderr, "[plugin] restore: the fresh dump differs from the saved one at%s\n", d.toRawUTF8());
            }
        }
        if (same)
        {
            m_dumpStage.store(0, std::memory_order_release);
            std::fprintf(stderr, "[plugin] restore: the preset is unedited, nothing to load\n");
            return;
        }
        if (!dump.empty()) sendEditDump(dump);
        m_resendSkip.store(resendSkipFor(dump), std::memory_order_release);   // C65
        m_dumpStageMs = now;
        m_dumpStage.store(4, std::memory_order_release);
        std::fprintf(stderr, "[plugin] restore: edit buffer loaded (%d bytes)\n", int(dump.size()));
    }
    else if (stage == 4)
    {
        if (now - m_dumpStageMs < 300.0) return;              // the dump is in (48 ms on the wire)
        m_resendAtMs.store(static_cast<juce::int64>(now), std::memory_order_relaxed);
        m_resendPending.store(m_resendAfterDump, std::memory_order_release);
        m_dumpStage.store(0, std::memory_order_release);
    }
}

// ---------------------------------------------------------------- C32: the edit-buffer follow
//
// The POD's edit buffer is the truth about every control (FINDINGS_EDIT_BUFFER.md). The plugin
// decodes each dump it receives and sets its parameters from it; it never sends a followed value
// back. The comparison is made in the firmware's own byte encoding, and a value that disagrees is
// set to the centre of the byte's range, so a followed value always encodes to the same byte
// again (no ping-pong) and a value the patch format holds more coarsely keeps what it had when
// the byte agrees (the CC-set reverb decay, an amp's default gate threshold).
bool PodAudioProcessor::decodePatch(const std::vector<uint8_t>& dump, std::array<int, kPatchBytes>& patch)
{
    if (!isEditDump(dump.data(), dump.size())) return false;
    if (dump.size() != 151) return false;                 // 8 header bytes + 71 x 2 nibbles + F7
    for (int k = 0; k < kPatchBytes; ++k)
        patch[size_t(k)] = (int(dump[size_t(8 + 2 * k)]) << 4) | int(dump[size_t(9 + 2 * k)]);
    return true;
}

// C65: b3 is the POD's delay switch. A tester's projects came back with the delay on: the re-send after
// the load told the POD the delay level, and that switches the delay on (hosttest --delay-off).
juce::uint32 PodAudioProcessor::resendSkipFor(const std::vector<uint8_t>& dump)
{
    std::array<int, kPatchBytes> p;
    return decodePatch(dump, p) && p[3] == 0 ? kDelaySlots : 0u;
}

// A pot's byte, measured (hosttest --c32-encode): the firmware writes byte = round(adc / 16) of
// the 10-bit ADC setPot() writes (0.25 -> 16, 0.50 -> 32, 0.75 -> 48, 0.55 -> 35, 0.80 -> 51).
// The firmware's own pot state has one byte of hysteresis: the same ADC 818 read 51 on a jump and
// 50 at the end of a ramp, so the follow treats a difference of one byte as agreement.
// ASSUMPTION: the same law for all seven pots (one was swept).
int PodAudioProcessor::potToByte(float v)
{
    const unsigned adc = static_cast<unsigned>(juce::jlimit(0.0f, 1.0f, v) * 1023.0f + 0.5f);
    return int(juce::jmin(63u, (adc + 8u) >> 4));
}

float PodAudioProcessor::potFromByte(int b)
{
    b = juce::jlimit(0, 63, b);
    const double adc = (double(b) + 0.5) * 1023.0 / 63.0;   // the centre of the byte's range
    return juce::jlimit(0.0f, 1.0f, float(std::round(adc) / 1023.0));
}

// The 0-10 controls set by MIDI CC: cc = round(v * 12.7), byte = cc >> 1 (C27's mapping).
int PodAudioProcessor::tenToByte(float v)
{
    const int cc = juce::jlimit(0, 127, int(std::lround(double(juce::jlimit(0.0f, 10.0f, v)) * 12.7)));
    return cc >> 1;
}

float PodAudioProcessor::tenFromByte(int b)
{
    const double cc = 2.0 * double(juce::jlimit(0, 63, b)) + 0.5;
    return juce::jlimit(0.0f, 10.0f, float(std::round(cc / 12.7 * 10.0) / 10.0));
}

// The gate threshold is inverted in the patch: byte = 96 - round(cc * 95 / 127).
int PodAudioProcessor::gateThresholdToByte(float v)
{
    const int cc = juce::jlimit(0, 127, int(std::lround(double(juce::jlimit(0.0f, 10.0f, v)) * 12.7)));
    return 96 - int(std::lround(double(cc) * 95.0 / 127.0));
}

float PodAudioProcessor::gateThresholdFromByte(int b)
{
    const int rr = juce::jlimit(0, 95, 96 - juce::jlimit(0, 96, b));
    const int cc = juce::jlimit(0, 127, int(std::lround(double(rr) * 127.0 / 95.0)));
    return juce::jlimit(0.0f, 10.0f, float(std::round(double(cc) / 12.7 * 10.0) / 10.0));
}

// C34 Step 1: the effect-speed curves, next to the other encoders. `b46` is the effect's byte in
// the patch (effectFromByte's table): the measured knob position (0, 0.25 ... 10, 41 points) ->
// the value the firmware stores. The delays' 24-bit time is b27<<16 | b28<<8 | b29 for effect
// positions 1, 2 and 9-16 (b46 10, 11, 6, 7, 5, 4, 12, 13, 15, 14); the tremolo's 16-bit rate is
// b48<<8 | b49 (position 3, b46 9); the chorus/flanger rate is the same pair for positions 4-7
// (b46 8, 0, 1, 3) and is flat at 200 from about 9 up; the rotary (position 8, b46 2) is the one
// byte b48: 0 below about 5.5, 1 above. Straight lines between the points; the measured curves
// are _tmp/c34/prep/curves.txt (speed1.txt). Out of the curve: speed 0 or 10. The speed comes back
// rounded to the parameter's 0.1 steps. b48..b54 on effects 10-16 are the Effect Tweak bytes,
// not a speed, so only the delay's own b27..b29 are read there.
namespace
{
const int kC34DelayCurve[41] = { 2343, 2468, 2593, 2718, 2843, 2968, 3250, 3531, 3843, 4093, 4375, 4781, 5125, 5468, 5875, 6250, 7250, 8125, 9031, 10031, 10781, 12093, 13281, 14437, 15812, 16968, 18937, 20687, 22437, 24500, 26250, 30343, 34156, 37968, 42406, 46218, 56062, 65281, 74468, 85218, 95968 };
const int kC34TremoloCurve[41] = { 2000, 1759, 1553, 1312, 1106, 900, 834, 778, 712, 656, 600, 572, 549, 525, 498, 475, 453, 434, 415, 393, 378, 359, 343, 327, 308, 295, 280, 267, 256, 243, 231, 216, 203, 190, 175, 162, 141, 125, 106, 81, 60 };
const int kC34ChorusCurve[41] = { 13000, 11686, 10562, 9250, 8124, 7000, 6300, 5700, 5000, 4400, 3800, 3406, 3068, 2730, 2336, 2000, 1802, 1634, 1464, 1268, 1128, 1006, 912, 818, 708, 614, 546, 494, 442, 380, 328, 296, 274, 252, 226, 202, 200, 200, 200, 200, 200 };
}
int PodAudioProcessor::fxSpeedToValue(float speed, int b46)
{
    const int pos = effectFromByte(b46);
    if (pos == 7) return speed >= 5.5f ? 1 : 0;                  // rotary: slow below about 5.5
    const int* c = pos == 2 ? kC34TremoloCurve : ((pos >= 3 && pos <= 6) ? kC34ChorusCurve : kC34DelayCurve);
    const double x = double(juce::jlimit(0.0f, 10.0f, speed)) * 4.0;   // 41 points, 0.25 apart
    const int i = juce::jlimit(0, 39, int(std::floor(x)));
    const double f = juce::jlimit(0.0, 1.0, x - double(i));
    return int(std::lround(double(c[i]) + f * double(c[i + 1] - c[i])));
}
float PodAudioProcessor::fxSpeedFromValue(int value, int b46)
{
    const int pos = effectFromByte(b46);
    if (pos == 7) return value == 0 ? 2.5f : 7.5f;               // rotary: slow or fast only
    const bool tremolo = (pos == 2), chorus = (pos >= 3 && pos <= 6);
    const int* c = tremolo ? kC34TremoloCurve : (chorus ? kC34ChorusCurve : kC34DelayCurve);
    double points = -1.0;
    if (!tremolo && !chorus)                                  // the delay times rise with the knob
    {
        if (value < c[0]) return 0.0f;
        if (value > c[40]) return 10.0f;
        for (int i = 0; i < 40; ++i)
            if (value >= c[i] && value <= c[i + 1])
            { points = i + double(value - c[i]) / double(c[i + 1] - c[i]); break; }
    }
    else                                                      // the rates fall with the knob
    {
        if (value > c[0]) return 0.0f;
        if (value < c[40]) return 10.0f;
        for (int i = 0; i < 40; ++i)
            if (value <= c[i] && value >= c[i + 1])
            { points = i + double(c[i] - value) / double(c[i] - c[i + 1]); break; }
    }
    if (points < 0.0) return 0.0f;
    return float(std::round(points * 0.25 * 10.0) / 10.0);
}

// The effect knob: position -> b46, measured (FINDINGS_EDIT_BUFFER.md's table), and its inverse.
int PodAudioProcessor::byteFromEffect(int pos)
{
    static const int kTable[16] = { 10, 11, 9, 8, 0, 1, 3, 2, 6, 7, 5, 4, 12, 13, 15, 14 };
    return kTable[juce::jlimit(0, 15, pos)];
}

int PodAudioProcessor::effectFromByte(int b46)
{
    for (int pos = 0; pos < 16; ++pos)
        if (byteFromEffect(pos) == b46) return pos;
    return -1;
}

// The cab: verified by rendering each b44 (hosttest --c32-cab, Step 3). b44 is the model's index
// in the manual's cabinet list, the plugin's parameter index is the same number, and OFF (No Cab)
// is index 15 - so the mapping is the identity and only the labels had to change.
int PodAudioProcessor::cabFromByte(int b44) { return juce::jlimit(0, 15, b44); }
int PodAudioProcessor::byteFromCab(int cab) { return juce::jlimit(0, 15, cab); }

// C35: the POD's own order of amps 17-32: knob position -> b8 with TAP held (probe35 amp2 C,
// _tmp/c35/prep/amp2.txt; the factory presets 6A-9D step through the same order, amp3.txt F).
int PodAudioProcessor::ampBankPositionToByte(int pos)
{
    static const int kTable[16] = { 16, 28, 29, 30, 31, 21, 23, 22, 20, 19, 24, 25, 17, 26, 27, 18 };
    return kTable[juce::jlimit(0, 15, pos)];
}

int PodAudioProcessor::ampBankPositionFromByte(int b8)
{
    static const int kTable[16] = { 16, 28, 29, 30, 31, 21, 23, 22, 20, 19, 24, 25, 17, 26, 27, 18 };
    for (int pos = 0; pos < 16; ++pos)
        if (kTable[pos] == b8) return pos;
    return juce::jlimit(0, 15, b8);
}

// A followed hidden value: record what the firmware has (m_fwValue is the no-echo record the
// audio thread compares against), then move the parameter - only if it really differs.
void PodAudioProcessor::followSlotValue(int slot, float want)
{
    // Changed by the user/host in the last 900 ms: this dump may predate the change (the pots' rule).
    if (!m_followForceNow && juce::Time::getMillisecondCounterHiRes() - m_slotUserMs[slot] < 900.0) return;
    m_fwValue[slot].store(want, std::memory_order_release);
    m_slotFollowSet[slot] = want;
    auto* obj = m_slotObj[slot];
    auto* prm = paramForSlot(slot);
    if (obj == nullptr || prm == nullptr) return;
    if (std::fabs(prm->load() - want) > 1e-4f)
    {
        obj->setValueNotifyingHost(obj->convertTo0to1(want));
        m_slotPrev[slot] = prm->load();            // trackPotMotion: not a user's change
    }
}

// Which parameters moved since the last tick: while one is moving (a hand, a ramp) the follow
// leaves it alone, so a dump that arrives mid-move cannot snap the value back.
void PodAudioProcessor::trackPotMotion()
{
    const double now = juce::Time::getMillisecondCounterHiRes();
    if (!m_motionPrimed)
    {
        // The first tick only records where everything is. It used to compare against "nothing
        // seen yet", so a new instance's default Amp model counted as a user's move for 900 ms;
        // a first dump inside that window (a host whose message thread starts late, FL) was not
        // followed, and serviceDumpEdits then wrote the default amp into the POD (hosttest
        // --fresh, case F; the user's "new instance is EDITED and sounds wrong", 2026-12-12).
        for (int i = 0; i < kNumPots; ++i)
        {
            m_potPrev[i] = m_potParam[i] ? m_potParam[i]->load() : 0.0f;
            m_potMoving[i] = false;
        }
        m_ampPrev = m_ampParam ? juce::jlimit(0, 15, int(std::lround(m_ampParam->load()))) : 0;
        m_fxPrev = m_fxParam ? juce::jlimit(0, 15, int(std::lround(m_fxParam->load()))) : 0;
        m_ampMoving = m_fxMoving = false;
        for (int i = 0; i < 14; ++i)
        {
            auto* p = paramForSlot(i);
            m_slotPrev[i] = p != nullptr ? p->load() : 0.0f;
            m_slotFollowSet[i] = NAN;
        }
        m_motionPrimed = true;
        return;
    }
    for (int i = 0; i < 14; ++i)
    {
        auto* p = paramForSlot(i);
        if (p == nullptr) continue;
        const float v = p->load();
        // The follow's own changes already moved m_slotPrev (followSlotValue, the CC follow), so any
        // other change is the user's or the host's. (Beta 4 compared with the value the follow set
        // last instead: a click back to that value was not seen as the user's and went unguarded.)
        if (std::fabs(v - m_slotPrev[i]) > 1e-4f) { m_slotUserMs[i] = now; m_slotFollowSet[i] = NAN; }
        m_slotPrev[i] = v;
    }
    for (int i = 0; i < kNumPots; ++i)
    {
        const float v = m_potParam[i] ? m_potParam[i]->load() : 0.0f;
        m_potMoving[i] = std::fabs(v - m_potPrev[i]) > 1e-4f;
        if (m_potMoving[i] && std::fabs(v - m_potFollowSet[i]) > 5e-4f) m_potUserMs[i] = now;
        m_potPrev[i] = v;
    }
    const int ampPos = m_ampParam ? juce::jlimit(0, 15, int(std::lround(m_ampParam->load()))) : 0;
    const int fxPos = m_fxParam ? juce::jlimit(0, 15, int(std::lround(m_fxParam->load()))) : 0;
    m_ampMoving = (ampPos != m_ampPrev);
    m_fxMoving = (fxPos != m_fxPrev);
    if (m_ampMoving && ampPos != m_ampFollowSet) m_ampUserMs = now;
    if (m_fxMoving && fxPos != m_fxFollowSet) m_fxUserMs = now;
    m_ampPrev = ampPos;
    m_fxPrev = fxPos;
}

void PodAudioProcessor::followEditBuffer()
{
    if (!m_followEnabled || !m_engine || isRestoring()) return;
    // A dump is 50-100 ms old when it arrives and the request itself waits 400 ms after the last
    // change, so a dump can still carry a value from before a user's move. A parameter the user
    // moved in the last 900 ms is therefore not followed: the dump the firmware sends once it has
    // taken the move decides.
    const double nowMs = juce::Time::getMillisecondCounterHiRes();
    // C41: during the amp 17-32 gesture only a block that shows the wanted amp (pollRamSnapshot)
    const bool busy = m_gestureBusy.load(std::memory_order_acquire);
    if (busy && (m_liveSeq == m_liveSeqFollowed || m_ampGesturePos.load(std::memory_order_acquire) < 0)) return;
    std::vector<uint8_t> dump;
    bool dumpNew = false;
    double dumpReqMs = 0.0;
    {
        const juce::ScopedLock lk(m_editLock);
        if (m_editBuf.empty()) return;
        dumpNew = !busy && m_editSeq != m_editSeqFollowed;   // C41: a dump waits for the gesture's end
        if (!dumpNew && m_liveSeq == m_liveSeqFollowed) return;
        dump = m_editBuf;
        dumpReqMs = m_editDumpReqMs;
        if (!busy) m_editSeqFollowed = m_editSeq;
    }
    m_liveSeqFollowed = m_liveSeq;
    std::array<int, kPatchBytes> pd;
    if (!decodePatch(dump, pd)) return;
    // C37: the live block is newer than the dump when it was read after the dump's request went out
    // (a dump shows the POD at its request). Then its fields win, the effect speed's too (C41).
    std::array<int, kPatchBytes> p = pd;
    const bool liveWins = m_liveValid && m_ramWatchOk && !m_ramWatchBroken && m_snapEnabled &&
                          !m_followAfterRestore && m_liveMs > dumpReqMs;
    if (busy && !liveWins) return;               // C41: never a dump's old values during the gesture
    if (liveWins)
    {
        for (int i = 0; i < kNumLiveFields; ++i)
            if (const int v = m_live[size_t(kLiveFields[i])]; v >= 0) p[size_t(kLiveFields[i])] = v;
        ++m_liveFollows;
    }
    m_followedPatch = p;
    m_followedValid = true;
    const bool force = m_followAfterRestore;     // the restored state: no "user moved it" windows
    m_followAfterRestore = false;
    m_followForceNow = force;
    if (force) applyFineValues();                // C45: an undo step or a sound file knows more than the buffer
    // 1. the seven pots
    static const int kPotPatch[kNumPots] = { 9, 11, 12, 13, 15, 43, 47 };
    for (int i = 0; i < kNumPots; ++i)
    {
        auto* prm = m_potParam[i];
        auto* obj = m_potObj[i];
        if (prm == nullptr || obj == nullptr) continue;
        // C34 review: DeepSeek's skip of Mid while the tuner is on is gone. The POD answers no dump
        // request in tuner mode, and its Mid does not change there, so a dump's Mid is right anyway;
        // the flag it used was only cleared by a program name, so in manual mode ("ALL") it stayed on.
        if (!force && (m_potMoving[i] || nowMs - m_potUserMs[i] < 900.0)) continue;
        const int b = juce::jlimit(0, 63, p[size_t(kPotPatch[i])]);
        const float want = potFromByte(b);
        const int mine = potToByte(prm->load());
        if (juce::jmax(mine, b) - juce::jmin(mine, b) <= 1) continue;   // one byte of hysteresis
        m_potFollowed[i].store(want, std::memory_order_release);   // the audio thread: no move
        m_potFollowSet[i] = want;
        obj->setValueNotifyingHost(obj->convertTo0to1(want));
    }
    // 2. the on/off functions: b0 drive boost, b1 volume boost, b2 presence
    {
        static const int kSlot[3] = { 0, 6, 4 };
        static const int kByte[3] = { 0, 1, 2 };
        for (int k = 0; k < 3; ++k)
        {
            auto* prm = paramForSlot(kSlot[k]);
            if (prm == nullptr) continue;
            const float want = (p[size_t(kByte[k])] != 0) ? 1.0f : 0.0f;
            if ((prm->load() >= 0.5f) != (want >= 0.5f)) followSlotValue(kSlot[k], want);
            else m_fwValue[kSlot[k]].store(want, std::memory_order_release);
        }
    }
    // C50: a control within the patch's resolution of the dump is left alone. If it still stands where
    // the follow put it (an undo step knows the exact value), the audio thread is told that value and
    // not the dump's coarser one: it may not have looked since, and would send the control to the POD
    // as the user's move (reverb decay 5.0 against 4.9; the POD then stored 32 instead of 31).
    const auto known = [this](int slot, float now, float coarse)
    {
        return m_fineActive || std::fabs(now - m_slotFollowSet[slot]) <= 1e-4f ? now : coarse;
    };
    // 3. the 0-10 controls: b34 delay feedback, b36 delay level, b39 reverb decay, b17 gate
    //    decay, b45 A.I.R. room
    {
        static const int kSlot[5] = { 1, 3, 7, 11, 13 };
        static const int kByte[5] = { 34, 36, 39, 17, 45 };
        for (int k = 0; k < 5; ++k)
        {
            auto* prm = paramForSlot(kSlot[k]);
            if (prm == nullptr) continue;
            const int b = juce::jlimit(0, 63, p[size_t(kByte[k])]);
            const int mine = tenToByte(prm->load());
            if (juce::jmax(mine, b) - juce::jmin(mine, b) <= 1)   // one byte of the patch's resolution
                m_fwValue[kSlot[k]].store(known(kSlot[k], prm->load(), tenFromByte(b)), std::memory_order_release);
            else followSlotValue(kSlot[k], tenFromByte(b));
        }
    }
    // 4. the gate threshold (inverted) and the two-choice reverb type
    if (m_gateThreshParam != nullptr)
    {
        const int b = juce::jlimit(0, 96, p[16]);
        const int mine = gateThresholdToByte(m_gateThreshParam->load());
        if (juce::jmax(mine, b) - juce::jmin(mine, b) <= 1)   // the patch byte is finer than 0.1 steps
            m_fwValue[10].store(known(10, m_gateThreshParam->load(), gateThresholdFromByte(b)), std::memory_order_release);
        else followSlotValue(10, gateThresholdFromByte(b));
    }
    if (m_reverbTypeParam != nullptr)
    {
        const float want = (p[38] != 0) ? 1.0f : 0.0f;
        if ((m_reverbTypeParam->load() >= 0.5f) != (want >= 0.5f)) followSlotValue(12, want);
        else m_fwValue[12].store(want, std::memory_order_release);
    }
    // 5. the cab (b44) and the second amp bank (b8 >= 16). While the cab's dump edit is pending
    //    the follow leaves the cab alone: that edit is what will make them agree.
    if (m_dumpEditCab < 0 && m_cabParam != nullptr)
    {
        const int want = cabFromByte(p[44]);
        m_appliedCab = want;
        if (juce::jlimit(0, 15, int(std::lround(m_cabParam->load()))) != want) followSlotValue(5, float(want));
        else m_fwValue[5].store(float(want), std::memory_order_release);
    }
    // C35: b8 >= 16 is the POD's own order of amps 17-32 - not 16..31 in knob order (probe35
    // amp2 C; the factory presets 6A-9D follow it). The seqlock lets the audio thread adopt the
    // announced state only when the whole amp block is consistent.
    if (m_ampParam != nullptr)
    {
        const uint32_t seq0 = m_ampFollowSeq.load(std::memory_order_relaxed);
        m_ampFollowSeq.store(seq0 + 1u, std::memory_order_release);
        const int b8 = juce::jlimit(0, 31, p[8]);
        const int pos = (b8 >= 16) ? ampBankPositionFromByte(b8) : b8;
        const bool bank = (b8 >= 16);
        m_ampFwPos.store(pos, std::memory_order_release);
        m_ampFwBank.store(bank ? 1 : 0, std::memory_order_release);
        // A bank change is the user's too: a dump from before it must not be followed (the same
        // 900 ms rule as for the amp knob).
        const bool takeAmp = force || (!m_ampMoving && nowMs - m_ampUserMs >= 900.0 &&
                                       nowMs - m_slotUserMs[2] >= 900.0);
        if (takeAmp)
        {
            // Only a followed value is "applied": while the user moves the knob/bank the dump may
            // be stale.
            m_appliedAmpPos = pos;
            m_appliedAmpBank = bank ? 1 : 0;
        }
        if (takeAmp && std::fabs(m_ampParam->load() - float(pos)) > 0.5f)
        {
            m_ampFollowed.store(float(pos), std::memory_order_release);   // the encoder stays
            m_ampFollowSet = pos;
            if (m_ampObj != nullptr) m_ampObj->setValueNotifyingHost(m_ampObj->convertTo0to1(float(pos)));
        }
        const float want = bank ? 1.0f : 0.0f;
        if (m_ampBankParam != nullptr && (m_ampBankParam->load() >= 0.5f) != bank) followSlotValue(2, want);
        else m_fwValue[2].store(want, std::memory_order_release);
        if (takeAmp) m_ampFwSeq.store(m_ampFwSeq.load(std::memory_order_relaxed) + 1u, std::memory_order_release);
        m_ampFollowSeq.store(seq0 + 2u, std::memory_order_release);
    }
    // 6. the effect encoder: b46 -> the knob position
    if (m_fxParam != nullptr && (force || (!m_fxMoving && nowMs - m_fxUserMs >= 900.0)))
    {
        const int pos = effectFromByte(p[46]);
        if (pos >= 0)
        {
            m_fxFwPos.store(pos, std::memory_order_release);
            if (std::fabs(m_fxParam->load() - float(pos)) > 0.5f)
            {
                m_fxFollowed.store(float(pos), std::memory_order_release);
                m_fxFollowSet = pos;
                if (m_fxObj != nullptr) m_fxObj->setValueNotifyingHost(m_fxObj->convertTo0to1(float(pos)));
            }
        }
    }
    // 7. C34 Step 1: the effect speed follows the dump. b46 chooses the curve: the delays' 24-bit
    //    time is b27..b29, the tremolo's and chorus's 16-bit rate is b48..b49 (b48 alone for the
    //    rotary). The speed is followed only from a dump requested after the last speed gesture
    //    ended, with no speed change waiting: a dump requested before a change can arrive while
    //    the gesture runs (followEditBuffer returns early then and that dump is still "new"
    //    afterwards), showing the old speed. The restore's forced follow is the exception.
    //    C41: or from the live block, read after that gesture ended (it changes with the effect, so
    //    the speed lands with the other controls and not a dump round trip, ~0.5 s, later).
    if (m_fxSpeedParam != nullptr && (dumpNew || liveWins))
    {
        const bool speedFresh = force ||
            // C34 review: the time of the request THIS dump answers. pollEditBuffer runs before this
            // in the same tick and may send a new request, so m_editRequestMs could already be newer
            // than a dump that arrived during the gesture.
            ((liveWins ? m_liveMs : m_editDumpReqMs) > m_speedGestureEndMs.load(std::memory_order_acquire) &&
             !m_speedWaiting.load(std::memory_order_acquire));
        if (speedFresh)
        {
            const int b46 = juce::jlimit(0, 15, p[46]);
            const int fxPos = effectFromByte(b46);
            if (fxPos >= 0)
            {
                const bool rotary = (fxPos == 7);
                const bool rate = (fxPos == 2 || (fxPos >= 3 && fxPos <= 6));
                const int value = rotary ? p[48] : (rate ? ((p[48] << 8) | p[49])
                                                         : ((p[27] << 16) | (p[28] << 8) | p[29]));
                const float cur = m_fxSpeedParam->load();
                if (rotary)
                {
                    // Compare slow or fast only; when it differs, show 2.5 or 7.5.
                    if ((cur >= 5.5f) == (value != 0))
                        m_fwValue[8].store(cur, std::memory_order_release);
                    else
                        followSlotValue(8, value != 0 ? 7.5f : 2.5f);
                }
                else
                {
                    const int* c = fxPos == 2 ? kC34TremoloCurve
                                               : ((fxPos >= 3 && fxPos <= 6) ? kC34ChorusCurve : kC34DelayCurve);
                    const bool rising = (fxPos != 2 && !(fxPos >= 3 && fxPos <= 6));
                    const bool beyondLow = rising ? (value < c[0]) : (value > c[0]);    // knob at 0
                    const bool beyondHigh = rising ? (value > c[40]) : (value < c[40]); // knob at 10
                    const bool flatEnd = (fxPos >= 3 && fxPos <= 6) && value == c[40];  // chorus 200 from 9 up
                    const float want = fxSpeedFromValue(value, b46);
                    // Leave the parameter alone when it already stands for the dump's value; still
                    // record the parameter's value in m_fwValue[8] so nothing is sent back.
                    const bool leave = flatEnd ? (cur >= 8.85f)
                                     : beyondLow ? (cur <= 0.15f)
                                     : beyondHigh ? (cur >= 9.85f)
                                     : (std::fabs(cur - want) <= 0.15f);
                    if (leave) m_fwValue[8].store(cur, std::memory_order_release);
                    else followSlotValue(8, want);
                }
            }
        }
    }
    // C45: what the buffer holds too coarsely is told to the POD again, as after a project load
    if (std::exchange(m_fineActive, false) && m_fineSync != 0)
    {
        m_ccSync.store(m_fineSync, std::memory_order_release);
        m_resendSkip.store(p[3] == 0 ? kDelaySlots : 0u, std::memory_order_release);   // C65
        m_resendAtMs.store(static_cast<juce::int64>(nowMs) + 300, std::memory_order_relaxed);
        m_resendPending.store(true, std::memory_order_release);
    }
}

// C32 Step 3: the cab is set by loading a dump with one patch byte changed (the firmware's own
// transfer, which sets it reliably). C35: the second amp bank (w == 1) is gone - it is the TAP +
// amp encoder gesture now (serviceAmpSelector). The cab's route is unchanged. A change by a user
// or the host arms the edit; it is applied to the first dump newer than the arm, never during a
// restore or a gesture. A fresh dump is asked for after.
void PodAudioProcessor::serviceDumpEdits()
{
    if (!m_engine || !isFirmwareLoaded()) return;
    if (m_followAfterRestore) return;              // nothing is known until the restored dump is followed
    const double now = juce::Time::getMillisecondCounterHiRes();
    if (m_slotRoute[5] == SlotRoute::dumpEdit && m_dumpEditCab < 0 && m_cabParam != nullptr &&
        m_appliedCab >= 0)
    {
        const int want = juce::jlimit(0, 15, int(std::lround(m_cabParam->load())));
        if (want != m_appliedCab)
        {
            m_dumpEditCab = byteFromCab(want);
            // 2026-12-14 (the laptop's heartbeat): the edit counts as applied when it is armed, as
            // the amp's does. Without this the check above ran again right after the edit went in -
            // the follow is paused by the re-send that every dump edit arms, so m_appliedCab still
            // held the old cab - and armed the same edit again: a cab change was re-sent every 0.4 s
            // for as long as the instance lived, each time loading the cached dump, so values the
            // user changed since (Reverb type, the boosts, the gate) flipped back and forth. The
            // follow corrects m_appliedCab from the next dump.
            m_appliedCab = want;
            ++m_dumpEditCabArms;
            m_dumpEditCabArmedMs = now;
            {
                const juce::ScopedLock lk(m_editLock);
                m_dumpEditCabSeq0 = m_editSeq;
            }
            m_editDirty = true;
            m_editChangedMs = now - 400.0;             // ask for a dump on the next tick
            std::fprintf(stderr, "[plugin] c32: cab -> b44 %d, dump edit armed\n", m_dumpEditCab);
            dbgLog(this, "cab change goes to the POD (cab %d)", want + 1);
        }
    }
    if (m_dumpEditCab < 0) return;
    if (isRestoring() || m_gestureBusy.load(std::memory_order_acquire)) return;
    uint32_t seq = 0;
    {
        const juce::ScopedLock lk(m_editLock);
        seq = m_editSeq;
    }
    if (seq == m_dumpEditCabSeq0 && now - m_dumpEditCabArmedMs < 4000.0) return;
    applyDumpEdit();
    m_dumpEditCab = -1;
}

void PodAudioProcessor::applyDumpEdit()
{
    if (!m_engine) return;
    const int patchByte = 44;
    const int value = m_dumpEditCab;
    std::vector<uint8_t> dump;
    {
        const juce::ScopedLock lk(m_editLock);
        dump = m_editBuf;
    }
    if (value < 0 || !isEditDump(dump.data(), dump.size()))
    {
        std::fprintf(stderr, "[plugin] c32: cab dump edit dropped (no dump)\n");
        return;
    }
    const int before = (int(dump[size_t(8 + 2 * patchByte)]) << 4) | int(dump[size_t(9 + 2 * patchByte)]);
    const bool sent = before != value;
    if (sent)
    {
        dump[size_t(8 + 2 * patchByte)] = uint8_t((value >> 4) & 15);
        dump[size_t(9 + 2 * patchByte)] = uint8_t(value & 15);
        sendEditDump(dump);                                // a message-thread push: the deque path
        std::fprintf(stderr, "[plugin] c32: cab dump edit: b%d %d -> %d sent\n", patchByte, before, value);
    }
    {
        const juce::ScopedLock lk(m_editLock);
        m_editBuf = dump;                                  // the cache is what just went in
    }
    m_editDirty = true;                                    // and a fresh dump confirms it
    m_editChangedMs = juce::Time::getMillisecondCounterHiRes();
    // C33 Step 2.1: only a dump that was really loaded can need the re-send. When the firmware
    // already has this amp (before == value) nothing was sent and nothing was loaded; arming the
    // 300 ms re-send here paused the follow (isRestoring) for no reason and was a third of the
    // 0.9 s the knobs took after an amp change.
    if (!sent) return;
    // A dump load re-derives the values the patch format holds more coarsely than a CC (the gate
    // threshold by one patch step, the reverb decay's coefficient), so the slots the plugin knows
    // are in sync are re-sent - the same fix the C31 restore uses. Without it a project saved after
    // a cab change came back one patch byte different (--c31-editbuf, X:c6 and b16).
    m_resendAtMs.store(static_cast<juce::int64>(m_editChangedMs) + 300, std::memory_order_relaxed);
    m_resendPending.store(true, std::memory_order_release);
}

// C32 Step 2: the panel push. On the real POD a preset change does not move the knobs, so the
// plugin's parameter follows the preset while the emulated knob stays where it is: a pot is sent
// only when a user or the host moved it, and the firmware adopts a move of about 10 ADC counts.
// A change closer than that to where the knob is would never be taken, so the push first steps
// past the target and then sends it; a value the dump announced is taken without a push.
void PodAudioProcessor::pushPanelToEngine(int n)
{
    juce::ignoreUnused(n);
    const double nowMs = juce::Time::getMillisecondCounterHiRes();
    const auto adcDist = [](int a, int b) { return a > b ? a - b : b - a; };
    const bool resync = m_pushAllPots.exchange(false, std::memory_order_acq_rel);
    // C35 review: while a hold-TAP gesture runs, a pot or the effects encoder moved by the user or
    // the host waits until it ends. Under the held TAP the firmware takes such a move as that
    // control's hold function (Drive -> drive boost, Bass -> delay feedback, Effects -> the cab)
    // and drops the knob's own value (hosttest --amp-tweak: Drive turned 0.05 s after an amp 17-32
    // change switched drive boost on and was lost). The gesture is under a second; the parameter
    // is unchanged, so the move goes out as soon as the gesture is idle.
    const bool holdOff = !resync && m_gesture != Gesture::idle;
    for (int i = 0; i < kNumPots; ++i)
    {
        auto* prm = m_potParam[i];
        if (prm == nullptr || i == m_gesturePot) continue;
        if (holdOff) continue;
        const float v = prm->load();
        const int adc = int(std::lround(double(v) * 1023.0));
        if (resync || m_potParamLast[i] < 0.0f)
        {
            m_engine->setPot(i, v);
            m_potParamLast[i] = v;
            m_potPhysical[i] = v;
            m_potFwAdc[i] = adc;
            m_potStableMs[i] = nowMs;
            m_potNudgeActive[i] = false;
            continue;
        }
        const float fw = m_potFollowed[i].load(std::memory_order_acquire);
        if (!std::isnan(fw) && std::fabs(v - fw) <= 5e-4f)
        {
            m_potFollowed[i].store(std::numeric_limits<float>::quiet_NaN(), std::memory_order_release);
            m_potParamLast[i] = v;                 // the firmware's own value: the knob does not move
            m_potNudgePending[i] = false;
            m_potNudgeActive[i] = false;
            continue;
        }
        if (std::fabs(v - m_potParamLast[i]) > 1e-6f)
        {
            m_potParamLast[i] = v;
            m_potStableMs[i] = nowMs;
            m_potNudgeActive[i] = false;
            if (m_potFwAdc[i] >= 0 && adcDist(adc, m_potFwAdc[i]) < kPotAdoptCounts)
            {
                // the firmware would not see this move (about 10 ADC counts): once the parameter
                // has settled, step past the target first and then send it
                m_potNudgePending[i] = true;
                continue;
            }
            m_potNudgePending[i] = false;
            m_engine->setPot(i, v);
            m_potPhysical[i] = v;
            if (m_potFwAdc[i] < 0 || adcDist(adc, m_potFwAdc[i]) >= kPotAdoptCounts) m_potFwAdc[i] = adc;
            continue;
        }
        // the parameter has stopped: a step-past is due, or a step-past is already out
        if (m_potNudgeActive[i] || !m_potNudgePending[i] || nowMs - m_potStableMs[i] < 60.0) continue;
        {
            // The firmware averages the ADC over its panel scans, so a step-past has to hold
            // longer than that average to be seen: two byte widths for 150 ms (measured: a
            // 25-count step held for 30 ms was not taken).
            const float step = 16.0f / 1023.0f;
            bool sent = false;
            for (int d = 0; d < 4 && !sent; ++d)
            {
                const float cand = v + ((d & 1) ? -1.0f : 1.0f) * ((d < 2) ? 2.0f * step : 3.0f * step);
                if (cand < 0.0f || cand > 1.0f) continue;
                const int cadc = int(std::lround(double(cand) * 1023.0));
                if (adcDist(cadc, m_potFwAdc[i]) < kPotAdoptCounts) continue;
                if (adcDist(cadc, adc) < kPotAdoptCounts) continue;
                m_engine->setPot(i, cand);
                m_potPhysical[i] = cand;
                m_potFwAdc[i] = cadc;
                m_potNudgeTarget[i] = v;
                m_potNudgeAt[i] = nowMs + 150.0;
                m_potNudgeActive[i] = true;
                m_potNudgePending[i] = false;
                sent = true;
            }
            if (!sent)
            {
                m_potFwAdc[i] = adc;               // nothing to gain: treat it as taken
                m_potNudgePending[i] = false;
            }
        }
    }
    for (int i = 0; i < kNumPots; ++i)
    {
        if (holdOff || !m_potNudgeActive[i] || nowMs < m_potNudgeAt[i]) continue;
        m_engine->setPot(i, m_potNudgeTarget[i]);
        m_potPhysical[i] = m_potNudgeTarget[i];
        m_potFwAdc[i] = int(std::lround(double(m_potNudgeTarget[i]) * 1023.0));
        m_potNudgeActive[i] = false;
    }
    // C35: the amp selector (the encoder push, the 17-32 bank and its TAP gesture) is serviced by
    // serviceAmpSelector(). An engine (re)start still re-sends the encoder's position once and
    // adopts the parameter state as the selector's state; no gesture runs (a restore loads its
    // dump).
    if (resync && m_ampParam != nullptr)
    {
        const int pos = juce::jlimit(0, 15, int(std::lround(m_ampParam->load())));
        const int bank = (m_ampBankParam != nullptr && m_ampBankParam->load() >= 0.5f) ? 1 : 0;
        m_engine->setKnob(true, pos);
        m_lastAmpPos.store(pos, std::memory_order_relaxed);
        m_ampFwPos.store(pos, std::memory_order_release);
        m_ampSelBank = bank;
        m_ampSelPos = pos;
    }
    // the effects encoder: a change is what the firmware sees; a request for the position the knob
    // is already at is stepped past it first (only when the firmware is somewhere else).
    if (m_fxParam != nullptr && m_gestureKnob != 1 && !holdOff)
    {
        const int pos = juce::jlimit(0, 15, int(std::lround(m_fxParam->load())));
        const float fw = m_fxFollowed.load(std::memory_order_acquire);
        const bool followed = !std::isnan(fw) && std::fabs(float(pos) - fw) < 0.5f;
        if (followed) m_fxFollowed.store(std::numeric_limits<float>::quiet_NaN(), std::memory_order_release);
        if (resync) { m_engine->setKnob(false, pos); m_lastFxPos.store(pos); m_fxFwPos.store(pos); m_fxParamLast = pos; }
        else if (pos != m_fxParamLast)
        {
            m_fxParamLast = pos;
            if (!followed)
            {
                if (pos != m_lastFxPos.load(std::memory_order_relaxed))
                {
                    m_engine->setKnob(false, pos);
                    m_lastFxPos.store(pos);
                    m_fxFwPos.store(pos);
                }
                else if (m_fxFwPos.load(std::memory_order_relaxed) != pos)
                {
                    const int step = (pos + 1) & 15;
                    m_engine->setKnob(false, step);
                    m_lastFxPos.store(step);
                    m_knobNudgeTarget = pos;
                    m_knobNudgeAt = nowMs + 30.0;
                }
            }
        }
    }
    if (m_knobNudgeTarget >= 0 && nowMs >= m_knobNudgeAt && !holdOff)
    {
        m_engine->setKnob(false, m_knobNudgeTarget);
        m_lastFxPos.store(m_knobNudgeTarget);
        m_fxFwPos.store(m_knobNudgeTarget);
        m_knobNudgeTarget = -1;
    }
}

void PodAudioProcessor::sendMidiBytes(const uint8_t* bytes, int n)
{
    if (m_engine && bytes != nullptr && n > 0) m_engine->midiIn(bytes, n);
    m_editTouched.store(true, std::memory_order_release);   // C31
}

juce::AudioProcessorEditor* PodAudioProcessor::createEditor()
{
    dbgLog(this, "window opens");
    juce::AudioProcessorEditor* editor = nullptr;
    auto body = [&]
    {
        retryMissingFirmware();                   // C38: the file may be back by now
        editor = new PodAudioProcessorEditor(*this);
    };
    crash::guarded("opening the window", body);
    return editor;
}

// ---------------------------------------------------------------- state
int PodAudioProcessor::outputsUsedValue() const
{
    return m_outputsParam ? juce::jlimit(0, 2, int(std::lround(m_outputsParam->load()))) : 0;
}

void PodAudioProcessor::pushAnalogToEngine()
{
    if (!m_engine) return;
    pod::AnalogOptions ao;
    ao.inputTrimDb = m_inputLevelParam ? double(m_inputLevelParam->load()) : 0.0;
    ao.masterVolume = m_masterParam ? double(m_masterParam->load()) : 10.0;
    ao.directMode = m_airParam ? (int(std::lround(m_airParam->load())) == 1) : true;
    ao.outputs = outputsUsedValue();
    m_engine->setAnalog(ao);
}

// Option C12: the "Latency" parameter. Changing it re-sizes the engine's output ring, which is a
// re-prepare of a running engine (message thread, with the audio thread parked).
void PodAudioProcessor::applyLatencySetting()
{
    if (!m_prepared || !m_engine || !isFirmwareLoaded()) return;
    const double blocks = m_latencyParam ? double(m_latencyParam->load()) : 3.0;
    if (std::abs(blocks - m_appliedLatencyBlocks) < 0.5) return;
    m_appliedLatencyBlocks = blocks;
    beginEngineChange();
    if (m_engine->running()) m_engine->prepare(m_maxBlock, engineRingMs());
    endEngineChange();
    setLatencySamples(static_cast<int>(std::lround(m_engine->latencySamples())));
    m_dryLatency.store(getLatencySamples());
    std::fprintf(stderr, "[plugin] latency setting: %.0f blocks -> %.2f ms reported (%.1f samples)\n",
                 blocks, m_engine->latencySamples() * 1000.0 / m_sampleRate, m_engine->latencySamples());
}

void PodAudioProcessor::pushParametersToEngine()
{
    if (!m_engine) return;
    // C32: the audio thread re-sends the whole panel (the restored parameter values are where the
    // emulated knobs go) instead of a setPot from this thread; it also keeps its own copies of the
    // physical positions in step.
    m_pushAllPots.store(true, std::memory_order_release);
    if (m_ampParam != nullptr) setEncoderPosition(true, static_cast<int>(std::lround(m_ampParam->load())));
    if (m_fxParam != nullptr) setEncoderPosition(false, static_cast<int>(std::lround(m_fxParam->load())));
    pushAnalogToEngine();
}

juce::AudioProcessorParameter* PodAudioProcessor::getBypassParameter() const
{
    return m_bypass;
}

void PodAudioProcessor::getStateInformation(juce::MemoryBlock& destData)
{
    auto body = [&]
    {
        const double t0 = juce::Time::getMillisecondCounterHiRes();
        writeState(destData);
        dbgLog(this, "the host saved the state: %d bytes in %.0f ms", int(destData.getSize()),
               juce::Time::getMillisecondCounterHiRes() - t0);       // C47
    };
    crash::guarded("saving the project", body);
}

// C43: the user's presets. If the engine can't be read in time, the last known ones are far better than
// a project saved without any.
std::vector<uint8_t> PodAudioProcessor::readFlash()
{
    std::vector<uint8_t> flash = m_engine->saveFlash();
    const juce::ScopedLock sl(m_lastFlashLock);
    if (flash.size() == static_cast<size_t>(kFlashBytes)) m_lastFlash = flash;
    else
    {
        dbgLog(this, "reading the presets FAILED (%d bytes): using the last known ones (%d bytes)",
               int(flash.size()), int(m_lastFlash.size()));
        flash = m_lastFlash;
    }
    return flash;
}

void PodAudioProcessor::writeState(juce::MemoryBlock& destData)
{
    auto state = apvts.copyState();
    if (m_engine && isFirmwareLoaded())
    {
        // The user's presets live in the emulated patch-area flash: they travel with the
        // project so a session on another machine (with the same firmware) sounds the same.
        const std::vector<uint8_t> flash = readFlash();
        std::fprintf(stderr, "[plugin] state: saveFlash %zu bytes\n", flash.size());
        if (flash.size() == static_cast<size_t>(kFlashBytes))
            state.setProperty(kFlashProperty, toBase64(flash), nullptr);
    }
    // C38: a project opened while the firmware file is missing still owns its presets and its edit
    // buffer. Saving it again in that state used to drop both.
    const bool waiting = !isFirmwareLoaded() && m_restorePending.load(std::memory_order_acquire);
    if (waiting && m_pendingFlash.size() == static_cast<size_t>(kFlashBytes))
        state.setProperty(kFlashProperty, toBase64(m_pendingFlash), nullptr);
    // C29 Step 2.3: the slots that were in sync when the project was saved. A project from before
    // C29 has no property, and a missing mask reads 0 (nothing is re-sent for it); the test hook
    // "ccmask 0" writes exactly such a state.
    // C30: a restore whose engine hasn't started yet still owns the mask.
    const juce::uint32 mask = m_restorePending.load(std::memory_order_acquire)
                                  ? m_restoreMask.load(std::memory_order_acquire)
                                  : m_ccSync.load(std::memory_order_relaxed);
    if (m_ccMaskSaved.load(std::memory_order_relaxed))
        state.setProperty(kCcSyncProperty, static_cast<int>(mask), nullptr);
    // C34 Step 3: a tuner-reference change that is waiting or running when the project is saved is
    // not in the firmware's flash yet (it is written when the tuner closes). Save the wanted value
    // as one extra property; a restore runs the gesture once for it.
    if (m_tunerRefParam != nullptr && m_tunerBusy.load(std::memory_order_acquire) &&
        m_ccMaskSaved.load(std::memory_order_relaxed))
        state.setProperty(kTunerPendingProperty, double(m_tunerRefParam->load()), nullptr);
    // C31: the firmware's edit buffer, current at save time. If something changed since the last
    // dump (or none has come yet), ask now and wait briefly; if the engine isn't running (a host
    // with audio stopped), the last dump is saved. A restore not yet loaded saves its own dump.
    if (m_ccMaskSaved.load(std::memory_order_relaxed))
    {
        const bool restoring = isRestoring() || waiting;
        // C36: a dump from before a change the firmware hasn't answered for yet is not saved. A
        // restore trusts the saved dump (an unchanged one loads nothing and re-sends nothing), so a
        // stale one would bring back the old values; without one the restore re-sends the CCs, as
        // before C31. hosttest --c28-restore case 5 (a save with no audio running, so no answer).
        bool stale = false;
        if (!restoring && m_engine && isFirmwareLoaded() && m_engine->running() && m_engine->settled())
        {
            const juce::ScopedLock followLock(m_followLock);
            if (checkParamChanges()) m_paramMovedBeforeFollow = true;
            followFirmwareMidi();
            if (checkParamChanges() || m_editTouched.exchange(false) || std::exchange(m_paramMovedBeforeFollow, false))
            {
                m_editDirty = true;
                m_editChangedMs = juce::Time::getMillisecondCounterHiRes();
            }
            bool empty;
            {
                const juce::ScopedLock lk(m_editLock);
                empty = m_editBuf.empty();
            }
            // C47: asking clears m_editDirty, so while the answer is still out the cached dump can be from
            // before the change although nothing is "dirty" (a second save with the audio stopped always
            // kept the old sound). Wait for that answer; if something changed after it was asked for, it
            // is too old as well: ask once more.
            const bool asked = m_editRequestOut;
            if ((m_editDirty || empty || asked) && !m_gestureBusy.load())
            {
                if (asked) stale = !waitEditBuffer(300.0);
                if (!stale && (m_editDirty || !asked))
                {
                    // the audio thread passes a change on, the request goes straight to the POD: a save in
                    // the same moment as the change would overtake it
                    const double since = juce::Time::getMillisecondCounterHiRes() - m_editChangedMs;
                    // (a knob's big jump takes the POD longest)
                    constexpr double settle = 250.0;     // measured: 160 is too short, 200 enough
                    if (m_editDirty && since < settle) juce::Thread::sleep(int(settle - juce::jmax(0.0, since)) + 1);
                    requestEditBuffer();
                    stale = !waitEditBuffer(300.0);
                }
            }
            else if (m_editDirty || asked)
                stale = true;
        }
        const juce::ScopedLock lk(m_editLock);
        const std::vector<uint8_t>& eb = (restoring && !m_pendingEditBuf.empty()) ? m_pendingEditBuf : m_editBuf;
        if (stale && !eb.empty()) dbgLog(this, "save: the cached dump is older than the last change and no fresh one came; not saved");
        if (!eb.empty() && !stale) state.setProperty(kEditBufProperty, toBase64(eb), nullptr);
        const int pc = restoring ? m_restoreProgram.load() : m_program.load();
        if (pc >= 1) state.setProperty(kProgramProperty, pc, nullptr);
    }
    if (auto xml = state.createXml()) copyXmlToBinary(*xml, destData);
}

void PodAudioProcessor::setStateInformation(const void* data, int sizeInBytes)
{
    auto body = [&] { readState(data, sizeInBytes); };
    crash::guarded("loading the project", body);
}

void PodAudioProcessor::readState(const void* data, int sizeInBytes)
{
    dbgLog(this, "the host loads a saved state (%d bytes)", sizeInBytes);
    auto xml = getXmlFromBinary(data, sizeInBytes);
    if (xml == nullptr) return;
    auto tree = juce::ValueTree::fromXml(*xml);
    if (!tree.isValid()) return;
    if (isFirmwareLoaded() && m_prepared && m_engine != nullptr && m_engine->running())
    {
        // C46: the parameters below change at once, so the old sound fades out first
        muteForLoad();
        for (int i = 0; i < 12 && !m_loadSilent.load(std::memory_order_acquire); ++i) juce::Thread::sleep(2);
    }
    // C29 Step 2.3: the mask the state carries. A project from before C29 has no property: 0 means
    // "nothing is known", so nothing is re-sent for it.
    const juce::uint32 syncMask =
        static_cast<juce::uint32>(juce::jlimit(0, (1 << 14) - 1, static_cast<int>(tree.getProperty(kCcSyncProperty, 0))));

    // C30: the mask is not a parameter; keep it out of the APVTS tree (like the flash), or the next
    // save writes it in a different attribute order and the state is no longer byte-identical.
    tree.removeProperty(kCcSyncProperty, nullptr);
    // C34 Step 3: the wanted tuner reference of a state saved while that change was waiting or
    // running. Not a parameter: take it out of the tree, as kCcSyncProperty, so a normal state
    // stays byte-identical; a state without it loads exactly as before.
    float pendingTuner = -1.0f;
    if (tree.hasProperty(kTunerPendingProperty))
    {
        const double v = double(tree.getProperty(kTunerPendingProperty, 0.0));
        if (v >= 436.0 && v <= 445.0) pendingTuner = float(v);
        tree.removeProperty(kTunerPendingProperty, nullptr);
    }
    m_restoreTunerHz = pendingTuner;
    {
        // C31: the saved edit buffer (a project from before C31 has none: the C29 mask re-send
        // is then the fallback)
        const juce::ScopedLock lk(m_editLock);
        m_pendingEditBuf.clear();
        m_editBuf.clear();                         // the firmware reboots: the old cache is void
        m_editDirty = true;
        if (tree.hasProperty(kEditBufProperty))
        {
            auto eb = fromBase64(tree.getProperty(kEditBufProperty).toString());
            if (isEditDump(eb.data(), eb.size())) m_pendingEditBuf = std::move(eb);
            tree.removeProperty(kEditBufProperty, nullptr);
        }
        m_restoreProgram.store(int(tree.getProperty(kProgramProperty, -1)), std::memory_order_release);
        tree.removeProperty(kProgramProperty, nullptr);
    }
    // C32 review: the cab and the amp bank are known again only from the restored firmware's dump.
    // Without this a running instance compared the restored parameters with the OLD preset's values
    // and armed a dump edit, so a state whose Cab parameter disagreed with its saved dump (a C31
    // project: the cab gesture never worked) had its cab overwritten after the restore.
    m_appliedCab = -1;
    m_appliedAmpPos = -1;
    m_appliedAmpBank = -1;
    m_dumpEditCab = -1;
    // and the restore's own parameter changes are not a user's moves: the first dump after it sets
    // every followed parameter (measured with the user's pre-C31 presets loaded into a running
    // instance: the amp parameter changed within the follow's 900 ms "user moved it" window, so
    // the follow left it, and the dump edit then pushed the stale amp into the firmware).
    m_followAfterRestore = true;

    m_pendingFlash.clear();
    if (tree.hasProperty(kFlashProperty))
    {
        auto bytes = fromBase64(tree.getProperty(kFlashProperty).toString());
        if (bytes.size() == static_cast<size_t>(kFlashBytes)) m_pendingFlash = std::move(bytes);
        tree.removeProperty(kFlashProperty, nullptr);
    }
    apvts.replaceState(tree);
    m_soundsReset.store(true, std::memory_order_release);   // C44
    pushParametersToEngine();
    // C28 Step 4 / C29 / C30: the firmware boots with its preset's values while the parameters hold
    // the saved ones, so the slots known to match at save time (the mask) are re-sent once the
    // engine has settled. startEngine() arms it, so it works in both host orders: state before
    // prepareToPlay (the usual one when a project opens) and state into a running instance.
    m_restoreMask.store(syncMask, std::memory_order_release);
    m_restorePending.store(true, std::memory_order_release);

    if (!isFirmwareLoaded() || !m_prepared) return;
    // The firmware reads the patch area when it boots, so the restore reboots the emulator
    // (about a second of silence) instead of leaving the old presets in RAM.
    beginEngineChange();
    stopEngine();
    startEngine();
    endEngineChange();
}

// ---------------------------------------------------------------- status
PodAudioProcessor::UiStatus PodAudioProcessor::uiStatus() const
{
    UiStatus s;
    s.firmwareState = m_fwState.load(std::memory_order_acquire);
    {
        juce::ScopedLock lk(m_msgMtx);
        s.message = m_fwMessage;
        s.firmwareProblem = m_fwProblem;
        s.problemTitle = m_fwProblemTitle;
        s.problemText = m_fwProblemText;
    }
    s.haveFirmware = isFirmwareLoaded();
    s.programChanges = m_programChanges.load(std::memory_order_relaxed);
    if (!m_engine) return s;
    const pod::PodEngine::Status st = m_engine->status();
    const pod::PanelState panel = m_engine->panel();
    s.running = st.running;
    s.settled = st.settled;
    s.muted = st.muted;
    s.fatal = st.fatal;
    s.digits = juce::String::charToString(panel.digits[0]) +
               juce::String::charToString(panel.digits[1]) +
               juce::String::charToString(panel.digits[2]);
    for (int i = 0; i < 3; ++i) s.segments[i] = panel.segments[i];
    s.leds = panel.leds;
    s.latencyMs = st.latencyMs;
    s.cpuArm = st.armCpuPercent;
    s.cpuDsp = st.dspCpuPercent;
    s.stallMs = st.stallMaxMs;
    s.ringDepthMs = st.ringDepthMs;
    s.ringLowMs = st.ringLowWaterMs;
    s.inputLowMs = st.inputLowWaterMs;
    s.muteEndedSec = st.muteEndedSec;
    s.underAfter = st.underrunsAfterSettle;
    s.underBefore = st.underrunsBeforeSettle;
    s.frames = st.frames;
    // Option C12: the three counters that say whether audio was actually moved correctly
    s.overruns = st.overruns;
    s.inputUnderruns = st.inputUnderruns;
    s.inputDropped = st.inputDropped;
    return s;
}


// ---------------------------------------------------------------- the diagnostics log
// PODSCHEME_LOG=<file> writes a 2 Hz status line. It is how a DAW session (or the test host)
// can be checked without a GUI, and it is what plugin/tests/hosttest reads.
void PodAudioProcessor::logOpen()
{
    const juce::String path = juce::SystemStats::getEnvironmentVariable("PODSCHEME_LOG", {});
    if (path.isEmpty()) return;
    m_logPath = path;
    m_logStop.store(false);
    m_logThread = std::thread([this] { logLoop(); });
}

void PodAudioProcessor::logClose()
{
    if (!m_logThread.joinable()) return;
    m_logStop.store(true);
    m_logThread.join();
}

void PodAudioProcessor::logLoop()
{
    FILE* f = std::fopen(m_logPath.toRawUTF8(), "wb");
    if (f == nullptr) return;
    std::fprintf(f, "# POD 2.0 emulator plugin status, 2 Hz (PODSCHEME_LOG)\n");
    std::fprintf(f, "t_s,firmware,running,settled,muted,frames,under_after,under_before,digits,leds,"
                    "latency_ms,arm_cpu,dsp_cpu,stall_ms,ring_low_ms,ring_depth_ms,input_low_ms,"
                    "program_changes,host_block,offline,offline_padded,overruns,input_underruns,input_dropped\n");
    std::fflush(f);
    const juce::File controlFile(m_logPath + ".ctl");
    int64_t controlPos = 0;
    int ticks = 0;
    const double t0 = juce::Time::getMillisecondCounterHiRes();
    char digits[8];
    while (!m_logStop.load(std::memory_order_relaxed))
    {
        // ---- the control file (a test hook, like the log: PODSCHEME_LOG + ".ctl") ----
        // Commands, one per line: "button SAVE 1", "button SAVE 0", "program 5".
        if (controlFile.existsAsFile())
        {
            juce::FileInputStream in(controlFile);
            if (in.openedOk())
            {
                in.setPosition(controlPos);
                for (;;)
                {
                    const juce::String line = in.readNextLine().trim();
                    if (line.isEmpty() && in.isExhausted()) break;
                    if (line.isNotEmpty()) runControlCommand(line);
                }
                controlPos = in.getPosition();
            }
        }
        if (++ticks >= 10)      // the log itself: 2 Hz
        {
            ticks = 0;
            const UiStatus s = uiStatus();
            const double t = (juce::Time::getMillisecondCounterHiRes() - t0) / 1000.0;
            std::snprintf(digits, sizeof(digits), "\"%s\"", s.digits.toRawUTF8());
            std::fprintf(f, "%.3f,%d,%d,%d,%d,%llu,%llu,%llu,%s,0x%02X,%.3f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%llu,%d,%d,%llu,%llu,%llu,%llu\n",
                         t, s.firmwareState, s.running ? 1 : 0, s.settled ? 1 : 0, s.muted ? 1 : 0,
                         (unsigned long long)s.frames, (unsigned long long)s.underAfter,
                         (unsigned long long)s.underBefore, digits, s.leds, s.latencyMs, s.cpuArm,
                         s.cpuDsp, s.stallMs, s.ringLowMs, s.ringDepthMs, s.inputLowMs,
                         (unsigned long long)s.programChanges, m_hostBlock.load(std::memory_order_relaxed),
                         isOfflineRender() ? 1 : 0,
                         (unsigned long long)m_offlinePadded.load(std::memory_order_relaxed),
                         (unsigned long long)s.overruns, (unsigned long long)s.inputUnderruns,
                         (unsigned long long)s.inputDropped);
            std::fflush(f);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::fclose(f);
}

void PodAudioProcessor::runControlCommand(const juce::String& line)
{
    juce::StringArray f;
    f.addTokens(line, " \t", "");
    f.removeEmptyStrings();
    if (f.size() >= 3 && f[0].equalsIgnoreCase("button"))
    {
        // "button NOISE GATE 1": the last token is the state, the rest is the name
        const bool down = f[f.size() - 1].getIntValue() != 0;
        juce::String name;
        for (int i = 1; i < f.size() - 1; ++i) name << (i > 1 ? " " : "") << f[i];
        setPanelButton(name.toRawUTF8(), down);
        std::fprintf(stderr, "[plugin] control: button %s %d\n", name.toRawUTF8(), down ? 1 : 0);
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("program"))
    {
        sendMidiProgram(f[1].getIntValue());
        std::fprintf(stderr, "[plugin] control: program %d\n", f[1].getIntValue());
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("pot"))
    {
        // "pot drive 0.8" (the host's automation normally does this)
        const juce::String id = f[1].toLowerCase();
        for (int i = 0; i < kNumPots; ++i)
            if (id == kPotIds[i]) m_engine->setPot(i, f[2].getFloatValue());
    }
    else if (f.size() >= 3 && f[0].equalsIgnoreCase("peek"))
    {
        // C26 Step 1.3 test hook: "peek 40000000 16384 <file>" dumps the emulated ARM's RAM
        // (readRam() is serviced by the ARM thread between instructions, so it is race-free).
        const juce::uint32 addr = static_cast<juce::uint32>(f[1].getHexValue64());
        const int len = juce::jlimit(1, 1 << 20, f[2].getIntValue());
        std::vector<uint8_t> bytes;
        const bool ok = m_engine && m_engine->readRam(addr, static_cast<size_t>(len), bytes);
        juce::String path = f.size() > 3 ? f[3] : juce::String();
        if (ok && path.isNotEmpty())
        {
            juce::File out(path);
            out.replaceWithData(bytes.data(), bytes.size());
        }
        std::fprintf(stderr, "[plugin] control: peek 0x%08X %d -> %s (%s)\n", addr, len,
                     path.toRawUTF8(), ok ? "ok" : "FAILED");
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("transcript"))
    {
        // C26 Step 1 test hook: "transcript <file>" writes the ARM->DSP command list (the same
        // format as cosim), so a panel gesture's DSP writes can be read back.
        const juce::String path = f[1];
        const bool ok = m_engine && m_engine->writeTranscript(path.toStdString());
        std::fprintf(stderr, "[plugin] control: transcript -> %s (%s)\n", path.toRawUTF8(),
                     ok ? "ok" : "FAILED");
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("panel"))
    {
        // C31 test hook: "panel <file>" writes the display (three characters) and whether the
        // EDITED marker (digit 2's decimal point) is lit: "<digits> edited=0|1".
        juce::String text("none");
        if (m_engine)
        {
            const pod::PanelState panel = m_engine->panel();
            text = juce::String::charToString(panel.digits[0]) + juce::String::charToString(panel.digits[1]) +
                   juce::String::charToString(panel.digits[2]) + " edited=" +
                   juce::String((panel.segments[2] & 0x80) != 0 ? 1 : 0);
        }
        juce::File(f[1]).replaceWithText(text);
        std::fprintf(stderr, "[plugin] control: panel -> %s\n", text.toRawUTF8());
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("allcells"))
    {
        // C31 test hook: "allcells <file>" writes every DSP X cell the firmware has written, as
        // "addr value" lines - the whole patch state, for comparing a reload with the original.
        juce::String text;
        int n = 0;
        for (juce::uint32 a = 0; a < 0x2000 && m_engine; ++a)
        {
            juce::uint32 v = 0;
            if (!m_engine->lastDspWrite(a, v)) continue;
            text << juce::String::toHexString(static_cast<juce::int64>(a)) << " "
                 << juce::String::toHexString(static_cast<juce::int64>(v)).paddedLeft('0', 6) << "\n";
            ++n;
        }
        juce::File(f[1]).replaceWithText(text);
        std::fprintf(stderr, "[plugin] control: allcells -> %s (%d cells)\n", f[1].toRawUTF8(), n);
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("cell"))
    {
        // C26 Step 2.3 test hook: "cell <hexaddr> <file>" writes the last value the firmware wrote
        // to that DSP X cell ("none" if never written). It is how the calibration maps a hidden
        // function's coefficient to its control value.
        const juce::uint32 addr = static_cast<juce::uint32>(f[1].getHexValue64());
        juce::uint32 v = 0;
        const bool ok = m_engine && m_engine->lastDspWrite(addr, v);
        juce::String text = ok ? juce::String::toHexString(static_cast<juce::int64>(v)).paddedLeft('0', 6)
                               : juce::String("none");
        if (f.size() > 2)
        {
            juce::File out(f[2]);
            out.replaceWithText(text);
        }
        std::fprintf(stderr, "[plugin] control: cell X:%s = %s\n", f[1].toRawUTF8(), text.toRawUTF8());
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("uart"))
    {
        // MIDI_CC_RETEST test hook (2026-12-11): "uart <file>" writes the bytes the firmware has
        // sent on UART0 (the emulated MIDI out) as hex, one line, plus its length. Test-only, like
        // "transcript"/"cell"; the audio path is not involved.
        std::vector<uint8_t> bytes;
        const bool ok = m_engine && m_engine->uartTx(bytes);
        juce::String text = ok ? juce::String("n=") + juce::String(int(bytes.size())) + " "
                               : juce::String("error ");
        for (uint8_t b : bytes) text << juce::String::toHexString(int(b)).paddedLeft('0', 2) << " ";
        juce::File out(f[1]);
        out.replaceWithText(text.trimEnd());
        std::fprintf(stderr, "[plugin] control: uart -> %s (%s, %d bytes)\n", f[1].toRawUTF8(),
                     ok ? "ok" : "FAILED", int(bytes.size()));
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("ccout"))
    {
        // C27 test hook: "ccout <file>" writes how many CCs the plugin itself has sent, per
        // controller ("cc=n" lines). It is how --c27 proves that following the firmware does not
        // send anything back, and how the automation-storm rate limit is counted.
        juce::String text;
        for (int cc = 0; cc < 128; ++cc)
        {
            const uint32_t n = m_ccSent[cc].load(std::memory_order_relaxed);
            if (n > 0) text << "cc" << cc << "=" << int(n) << "\n";
        }
        if (text.isEmpty()) text = "none\n";
        juce::File out(f[1]);
        out.replaceWithText(text);
        std::fprintf(stderr, "[plugin] control: ccout -> %s\n", f[1].toRawUTF8());
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("ccmask"))
    {
        // C29 Step 2 test hook: "ccmask 0" makes the next state save look like a project from before
        // C29 (no CC-sync property); "ccmask 1" restores the normal behaviour.
        m_ccMaskSaved.store(f[1].getIntValue() != 0, std::memory_order_release);
        std::fprintf(stderr, "[plugin] control: ccmask %d\n", f[1].getIntValue() != 0 ? 1 : 0);
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("state"))
    {
        // C29 Step 2 test hook: "state <file> [nomask]" writes the plugin's own state block (the raw
        // JUCE XML - what a host stores, not the VST3 wrapper's envelope around it) and, with
        // nomask, without the CC-sync property: the state of a project saved before C29.
        juce::MemoryBlock block;
        getStateInformation(block);
        const bool nomask = f.size() > 2 && f[2].equalsIgnoreCase("nomask");
        if (nomask) stripMaskProperty(block);
        juce::File out(f[1]);
        out.replaceWithData(block.getData(), block.getSize());
        std::fprintf(stderr, "[plugin] control: state -> %s (%d bytes%s)\n", f[1].toRawUTF8(),
                     int(block.getSize()), nomask ? ", nomask" : "");
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("editbuf"))
    {
        // C31 test hook: "editbuf touch" marks the edit buffer changed (the timer asks for a dump
        // 0.4 s later); "editbuf <file>" writes the cached dump as hex with its counters.
        if (f[1].equalsIgnoreCase("touch"))
        {
            m_editTouched.store(true, std::memory_order_release);
            std::fprintf(stderr, "[plugin] control: editbuf touch\n");
        }
        else
        {
            juce::String text;
            {
                const juce::ScopedLock lk(m_editLock);
                text << "seq=" << int(m_editSeq) << " restoreSeq=" << int(m_editSeqAtRestore)
                     << " n=" << int(m_editBuf.size()) << "\n";
                for (uint8_t b : m_editBuf) text << juce::String::toHexString(int(b)).paddedLeft('0', 2) << " ";
            }
            juce::File out(f[1]);
            out.replaceWithText(text.trimEnd());
            std::fprintf(stderr, "[plugin] control: editbuf -> %s\n", f[1].toRawUTF8());
        }
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("follow"))
    {
        // C32 test hook: "follow <file>" writes the follow's state - the dump sequence it has
        // applied, what the firmware is known to have, and where the emulated knobs are.
        juce::String text;
        uint32_t seq = 0;
        {
            const juce::ScopedLock lk(m_editLock);
            seq = m_editSeq;
        }
        text << "enabled=" << (m_followEnabled ? 1 : 0) << "\n"
             << "editSeq=" << juce::String(static_cast<juce::int64>(seq)) << "\n"
             << "followedSeq=" << juce::String(static_cast<juce::int64>(m_editSeqFollowed)) << "\n"
             << "appliedCab=" << m_appliedCab << " ampPos=" << m_appliedAmpPos
             << " ampBank=" << m_appliedAmpBank << "\n"
             << "ampFwPos=" << m_ampFwPos.load() << " fxFwPos=" << m_fxFwPos.load() << "\n"
             << "ampSelBank=" << m_ampSelBank << " ampSelPos=" << m_ampSelPos
             << " ampFwBank=" << m_ampFwBank.load() << " ampFwSeq=" << m_ampFwSeq.load() << "\n"
             << "dumpEditCab=" << m_dumpEditCab << "\n"
             << "dumpEditArms=" << m_dumpEditCabArms << " 0\n"
             << "liveOk=" << (m_ramWatchOk ? 1 : 0) << " liveBroken=" << (m_ramWatchBroken ? 1 : 0)
             << " liveChecks=" << int(m_liveChecks) << " liveMismatches=" << int(m_liveMismatches)
             << " liveFollows=" << int(m_liveFollows) << "\n";
        for (int i = 0; i < kNumPots; ++i)
            text << "pot" << i << "= param " << juce::String(m_potParamLast[i], 4)
                 << " phys " << juce::String(m_potPhysical[i], 4)
                 << " adc " << m_potFwAdc[i]
                 << " marker " << juce::String(m_potFollowed[i].load(), 5)
                 << " set " << juce::String(m_potFollowSet[i], 5) << "\n";
        juce::File(f[1]).replaceWithText(text);
        std::fprintf(stderr, "[plugin] control: follow -> %s (%d chars, pot0 last %.4f phys %.4f adc %d)\n",
                     f[1].toRawUTF8(), text.length(), double(m_potParamLast[0]), double(m_potPhysical[0]), m_potFwAdc[0]);
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("fwlog"))
    {
        // C28 Step 3 test hook: "fwlog <file>" writes the MIDI-out messages the follow parsed
        // ("CC <cc> <value>" / "PC <n>" lines) and clears the record. Message thread only.
        juce::File out(f[1]);
        out.replaceWithText(m_fwLog.isEmpty() ? juce::String("none\n") : m_fwLog);
        m_fwLog.clear();
        std::fprintf(stderr, "[plugin] control: fwlog -> %s\n", f[1].toRawUTF8());
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("slack"))
    {
        // C40 test hook: the raw counts behind the "sound" log line, one 0.25 ms bin per line
        juce::String text;
        if (m_engine)
        {
            const auto s = m_engine->slackStats();
            text << "ring " << juce::String(s.ringMs, 3) << " under " << juce::String(juce::int64(m_engine->underrunsAfterSettle())) << "\n";
            for (int b = 0; b < pod::PodEngine::kSlackBins; ++b)
                text << juce::String(juce::int64(s.behind[b])) << " " << juce::String(juce::int64(s.late[b])) << "\n";
        }
        juce::File(f[1]).replaceWithText(text);
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("buttontimes"))
    {
        // C33 test hook: the C33 button events the audio thread has applied (the last 256), with
        // the mouse-event time and the engine-apply time. Message thread? No: the control file is
        // polled by the log thread; the ring is written by the audio thread and read here only.
        const uint32_t seq = m_panelDiagSeq.load(std::memory_order_acquire);
        const uint32_t start = seq > uint32_t(kPanelDiagCap) ? seq - uint32_t(kPanelDiagCap) : 0u;
        struct Row { uint32_t seq; int btn, down; double ev, ap; };
        std::vector<Row> rows;
        for (uint32_t k = start; k < seq; ++k)
        {
            const PanelDiagEvent& d = m_panelDiag[k % uint32_t(kPanelDiagCap)];
            rows.push_back(Row{ k, int(d.button & 7), int(d.down), d.eventMs, d.appliedMs });
        }
        std::vector<double> lat;
        for (const auto& row : rows) lat.push_back(row.ap - row.ev);
        std::sort(lat.begin(), lat.end());
        juce::String text;
        const double med = lat.empty() ? 0.0 : lat[lat.size() / 2];
        const double p95 = lat.empty() ? 0.0 : lat[(lat.size() * 95) / 100];
        const double mx = lat.empty() ? 0.0 : lat.back();
        text << "count " << int(rows.size()) << "\nmedian_ms " << juce::String(med, 3) << "\np95_ms "
             << juce::String(p95, 3) << "\nmax_ms " << juce::String(mx, 3) << "\n";
        for (const auto& row : rows)
            text << "seq " << juce::String(static_cast<juce::int64>(row.seq)) << " btn " << row.btn
                 << " down " << row.down << " event_ms " << juce::String(row.ev, 3) << " applied_ms "
                 << juce::String(row.ap, 3) << " latency_ms " << juce::String(row.ap - row.ev, 3) << "\n";
        juce::File out(f[1]);
        out.replaceWithText(text);
        std::fprintf(stderr, "[plugin] control: buttontimes -> %s (%d events, median %.2f ms, max %.2f ms)\n",
                     f[1].toRawUTF8(), int(rows.size()), med, mx);
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("crash"))
    {
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("fwstatus"))
    {
        // C38 test hook: "fwstatus <file>" - what the window says about the firmware
        const UiStatus s = uiStatus();
        juce::String text;
        text << "state=" << s.firmwareState << "\nproblem=" << s.firmwareProblem << "\nhave=" << (s.haveFirmware ? 1 : 0)
             << "\nrunning=" << (s.running ? 1 : 0) << "\ntitle=" << s.problemTitle << "\nmessage=" << s.message
             << "\ntext=" << s.problemText.replace("\n", " | ") << "\n";
        juce::File(f[1]).replaceWithText(text);
    }
    else if (f.size() == 1 && f[0].equalsIgnoreCase("choose"))
    {
        juce::MessageManager::callAsync([this] { chooseFirmwareFile(); });   // C38 test hook: the button
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("firmware"))
    {
        // C38 test hook: "firmware <path>" - as if the user chose this file (message thread)
        const juce::File file(line.fromFirstOccurrenceOf(" ", false, false).trim());
        juce::MessageManager::callAsync([this, file] { loadFirmwareFile(file); });
    }
    else if (f.size() >= 2 && f[0].equalsIgnoreCase("alloc"))
    {
        // C28 Step 0.4/1 test hook: "alloc <file>" writes the allocation counters the engine
        // publishes (POD_ALLOC_TRACE=1): the host audio thread's processBlock, the ARM thread and
        // the DSP thread. Read-only; nothing in the audio path depends on it.
        const pod::PodEngine::AllocCounts a = m_engine ? m_engine->allocCounts() : pod::PodEngine::AllocCounts();
        juce::String text;
        text << "allocTrace=" << (a.trace ? 1 : 0) << "\n"
             << "host=" << juce::String(static_cast<juce::int64>(a.host)) << "\n"
             << "arm=" << juce::String(static_cast<juce::int64>(a.arm)) << "\n"
             << "dsp=" << juce::String(static_cast<juce::int64>(a.dsp)) << "\n"
             << "uartRxDrops=" << juce::String(static_cast<juce::int64>(m_engine ? m_engine->uartRxDrops() : 0u)) << "\n";
        juce::File out(f[1]);
        out.replaceWithText(text);
        std::fprintf(stderr, "[plugin] control: alloc -> %s (host %llu, arm %llu)\n",
                     f[1].toRawUTF8(), (unsigned long long)a.host, (unsigned long long)a.arm);
    }
}

} // namespace podscheme

// The entry point JUCE's VST3/Standalone wrappers call to make the processor.
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter()
{
    // C38: the crash report is ready before the first instance starts; the instance gives it back.
    podscheme::PodAudioProcessor::startCrashReport();
    juce::AudioProcessor* p = nullptr;
    auto body = [&]
    {
        p = new podscheme::PodAudioProcessor();
    };
    podscheme::crash::guarded("starting the plugin", body);
    return p;
}




