#include "PodAudioProcessorEditor.h"
#include "PodSettings.h"

#include <algorithm>
#include <cmath>

namespace podscheme
{

namespace
{
// ---------------------------------------------------------------- the 5 x 7 dot matrix
// one byte per column, bit 0 = the top dot, five columns per character, ' ' to '~'
const char* const kFont =
    "000000000000005F00000007000700147F147F14242A7F2A12231308646236495522500005030000001C2241000041221C0014083E081408083E0808005030"
    "0000080808080800606000002010080402"
    "3E5149453E00427F400042615149462141454B311814127F1027454545393C4A49493001710905033649494936064949291E0036360000005636000008142241"
    "00141414141400412214080201510906324979413E"
    "7E1111117E7F494949363E414141227F4141221C7F494949417F090909013E4149497A7F0808087F00417F41002040413F017F081422417F404040407F020C02"
    "7F7F0408107F3E4141413E7F090909063E4151215E7F09192946464949493101017F01013F4040403F1F2040201F3F4038403F63140814630708700807615149"
    "4543"
    "007F41410002040810200041417F0004020102044040404040000102040020545454787F484444383844444420384444487F3854545418087E0901020C525252"
    "3E7F0804047800447D40002040443D007F1028440000417F40007C041804787C0804047838444444387C14141408081414187C7C080404084854545420043F44"
    "40203C4040207C1C2040201C3C4030403C44281028440C5050503C4464544C44000836410000007F000000413608001008081008";

int hexDigit(char c) { return c <= '9' ? c - '0' : c - 'A' + 10; }
uint8_t glyphColumn(juce::juce_wchar ch, int col)
{
    int i = int(ch) - 32;
    if (i < 0 || i > 94) i = 31;
    const char* p = kFont + i * 10 + col * 2;
    return uint8_t(hexDigit(p[0]) << 4 | hexDigit(p[1]));
}

// C45: running text has small letters, and these reach two dots below the line (bit 7 and 8).
uint16_t smallColumn(juce::juce_wchar ch, int col)
{
    static const std::map<juce::juce_wchar, std::array<uint16_t, 5>> below {
        { 'g', { 0x038, 0x144, 0x144, 0x144, 0x0FC } }, { 'j', { 0x000, 0x100, 0x104, 0x0FD, 0x000 } },
        { 'p', { 0x1FC, 0x044, 0x044, 0x044, 0x038 } }, { 'q', { 0x038, 0x044, 0x044, 0x044, 0x1FC } },
        { 'y', { 0x03C, 0x140, 0x140, 0x140, 0x0FC } }, { ',', { 0x000, 0x100, 0x0C0, 0x000, 0x000 } } };
    const auto it = below.find(ch);
    return it != below.end() ? it->second[size_t(col)] : uint16_t(glyphColumn(ch, col));
}

// The display's amber, and the light around it.
constexpr float kAmber[3] = { 255.0f, 164.0f, 58.0f }, kGlow[3] = { 255.0f, 120.0f, 20.0f };

// ---------------------------------------------------------------- the lists
// In the order of the parameters (= the POD's own numbers). On the bean's print, position 0 of both
// selectors stands at 6 o'clock: detent = (number + 8) % 16.
const char* const kAmps[16] = { "Tube pre", "Bean clean", "Bean crunch", "Bean drive", "Bean layer", "Tiny tweed",
                                "Bluesy tweed", "Dark panel", "Neo class A", "Brit chime", "Brit bluez", "Brit vintage",
                                "Brit hot gain", "Diamond plate", "Neo higain", "Fuzz bean" };
// C57: amps 17-32 at the same places of the knob (the manual's fold-out: "hold TAP and turn to this position").
// Most are a relative of the amp above them in the list; the three roasts are the manual's three "boutique" amps.
const char* const kHiAmps[16] = { "Jazz bean", "Bean twang", "Bean crunch 2", "Bean blues", "Bean insane", "Tiny tweed 2",
                                  "Medium roast", "Dark panel 2", "Brit chime 3", "Brit chime 2", "Cali bean clean", "Cali bean drive",
                                  "Light roast", "Diamond plate 2", "Neo higain 2", "Dark roast" };
const char* const kEffects[16] = { "Bypass", "Compressor", "Tremolo", "Chorus 1", "Chorus 2", "Flanger 1", "Flanger 2",
                                   "Rotary", "Delay", "Delay/compressor", "Delay/tremolo", "Delay/chorus 1",
                                   "Delay/chorus 2", "Delay/flanger 1", "Delay/flanger 2", "Delay/swell" };
// The firmware's own cab order, measured (PodAudioProcessor::cabChoices): OFF is the last one and stands
// at 6 o'clock, so detent = (number + 9) % 16.
const char* const kCabs[16] = { "1x8", "1x12 A", "1x12 B", "1x12 C", "1x12 D", "2x12 A", "2x12 B", "2x12 C", "2x12 D",
                                "4x10 A", "4x10 B", "4x12 A", "4x12 B", "4x12 C", "4x12 D", "Off" };

// The bean's buttons: the picture's name, the panel index (queuePanelButton) and the lamp's bit.
struct BeanButton { const char* id; int index; int led; const char* tip; };
const BeanButton kBean[8] = {
    { "b_tap", 0, 5, "TAP: tap the tempo. Right-click = HOLD: the knobs then turn their second functions." },
    { "b_save", 1, 2, "SAVE: press, choose a place with the arrows, press again. It is saved with your project." },
    { "b_gate", 2, 4, "The noise gate, on or off." },
    { "b_midi", 3, 1, "MIDI: as on the unit." },
    { "b_tuner", 4, 3, "The tuner. MIDDLE then sets the reference pitch." },
    { "b_down", 5, 6, "The preset below." },
    { "b_manual", 6, 0, "Manual mode: the sound is what the knobs show." },
    { "b_up", 7, 7, "The preset above." } };
const BeanButton* beanButton(const juce::String& id)
{
    for (const auto& b : kBean)
        if (id == b.id) return &b;
    return nullptr;
}

constexpr double kDragPerUnit = 22.0, kDragPerDetent = 14.0;     // points of mouse travel
constexpr double kInputFullScaleDbu = 7.16;                      // 0 dBFS at Input level 0
constexpr double kMeterDb[11] = { -48.0, -41.0, -35.0, -29.0, -24.0, -19.0, -15.0, -11.0, -8.0, -5.0, -2.5 };

juce::String signedText(double v) { return (v > 0.04 ? "+" : "") + juce::String(std::abs(v) < 0.05 ? 0.0 : v, 1); }
juce::String padded(const char* name, int cells, const juce::String& value)
{
    return juce::String(name).paddedRight(' ', cells) + value;
}
// a key's picture has a margin for its shadow; the keys of the panel stand closer than that
UnitBox handOf(const juce::String& id, const UnitBox& b) { return id.startsWith("b_") ? b : b.reduced(2.0); }
double nowMs() { return juce::Time::getMillisecondCounterHiRes(); }

// ---------------------------------------------------------------- C45: the help, page by page
struct HelpLine { const char* key; const char* text; };
struct HelpPage { const char* title; std::vector<HelpLine> lines; };
const std::vector<HelpPage>& helpPages()
{
    static const std::vector<HelpPage> pages {
        { "THE KNOBS", {
            { "Drag", "Up and down turns a knob. Hold Ctrl for finer steps." },
            { "Wheel", "Turns the knob under the mouse, step by step." },
            { "Double-click", "Back to the middle." },
            { "Right-click", "Your DAW's own menu for that knob, if it has one." },
            { "The bean", "It works like the real unit: every knob and button on it is the emulated one." } } },
        { "SECOND FUNCTIONS", {
            { "HOLD", "The bean's knobs now turn the functions in brackets. Press HOLD again to go back." },
            { "Quicker", "Hold Shift while you turn a knob, or right-click TAP to switch HOLD on and off." },
            { "PANEL", "The same functions have their own knobs and switches below the bean." },
            { "Amps 17-32", "Turn AMP MODELS while HOLD is on, or pick them in the AMP list." } } },
        { "LEVELS", {
            { "INPUT", "Drag the number in the bar until the last lamp only lights on your hardest notes." },
            { "Input max", "In SETUP: the largest signal your interface's instrument input takes (see its manual)." },
            { "CLIP", "The lamp in the bean's display is the unit's own: it lights when the unit itself clips." },
            { "OUTPUT LEVEL", "The knob of the real unit." },
            { "MASTER", "The plugin's own volume, after everything." },
            { "DIRECT/AMP", "The switch on the back edge. DIRECT = with the cabinet, for recording. AMP = without, for a real amp." } } },
        { "YOUR SOUNDS", {
            { "SAVE", "On the bean: keeps the sound in one of the 36 presets. They travel with your project." },
            { "SAVE AS", "In the bar: writes the whole sound, with all its levels, into a file of your own." },
            { "Load", "PRESETS, Load a sound: brings such a file back." },
            { "UNDO, REDO", "Step through your changes." },
            { "A / B", "Compares two sounds: change one, switch, change the other." } } },
        { "SETUP", {
            { "Latency", "Fewer blocks are quicker, more are safer against dropouts." },
            { "Outputs", "Which of the bean's outputs are plugged in. It changes the sound, as on the unit." },
            { "Gate, Room", "Settings the unit itself has no knob for." },
            { "Firmware", "Choose the firmware file again, for example after moving it." },
            { "Crackling?", "On a laptop: plug it in and don't use a battery-saving power mode. A bigger buffer doesn't help there." } } } };
    return pages;
}

// Lines of at most `cols` characters. A path too long for one line breaks after a backslash.
juce::StringArray wrapped(const juce::String& text, int cols)
{
    juce::StringArray out;
    for (const auto& para : juce::StringArray::fromLines(text))
    {
        juce::String line;
        for (auto word : juce::StringArray::fromTokens(para, " ", ""))
        {
            if (line.isNotEmpty() && line.length() + 1 + word.length() <= cols) { line << " " << word; continue; }
            if (line.isNotEmpty()) { out.add(line); line.clear(); }
            while (word.length() > cols)
            {
                const int slash = word.substring(0, cols).lastIndexOfChar('\\');
                const int n = slash > 8 ? slash + 1 : cols;
                out.add(word.substring(0, n));
                word = word.substring(n);
            }
            line = word;
        }
        out.add(line);
    }
    return out;
}
} // namespace

// ---------------------------------------------------------------- the few things JUCE draws itself
void PodAudioProcessorEditor::Look::drawCornerResizer(juce::Graphics& g, int w, int h, bool over, bool dragging)
{
    g.setColour(juce::Colours::white.withAlpha(over || dragging ? 0.55f : 0.22f));
    for (const float k : { 0.45f, 0.72f })
        g.drawLine(float(w) * k, float(h) - 2.0f, float(w) - 2.0f, float(h) * k, 1.2f);
}

// ---------------------------------------------------------------- construction
std::atomic<PodAudioProcessorEditor*> PodAudioProcessorEditor::s_testEditor{nullptr};

PodAudioProcessorEditor::PodAudioProcessorEditor(PodAudioProcessor& p)
    : juce::AudioProcessorEditor(&p), m_proc(p)
{
    s_testEditor.store(this, std::memory_order_release);
    using A = PodAudioProcessor;
    const char* const ids[pCount] = {
        A::masterVolumeId(), A::potId(0), A::potId(1), A::potId(2), A::potId(3), A::potId(4), A::potId(5), A::potId(6),
        "ampModel", "effect", A::boostId(), A::presenceId(), A::volBoostId(), A::delayFdbkId(), A::delayLevelId(),
        A::fxSpeedId(), A::reverbDecayId(), A::ampBankId(), A::cabId(), A::tunerRefId(), A::gateThresholdId(),
        A::gateDecayId(), A::reverbTypeId(), A::airRoomId(), A::masterGainId(), A::inputLevelId(), A::airSwitchId(),
        A::outputsUsedId(), A::latencyId() };
    for (int i = 0; i < pCount; ++i)
    {
        m_param[size_t(i)] = m_proc.apvts.getParameter(ids[i]);
        jassert(m_param[size_t(i)] != nullptr);
    }
    m_knobNow.assign(m_pics->knobs.size(), 0.0);
    m_knobClick.assign(m_pics->knobs.size(), 0.0);
    m_knobPieces.resize(m_pics->knobs.size());

    setLookAndFeel(&m_look);
    setOpaque(true);
    // The size of the last window; at first as large as fits comfortably, at most 1 point per unit.
    m_panelOpen = appSettings().getBoolValue("windowPanelOpen", true);
    const double w = m_pics->ok() ? m_pics->window.getWidth() : 1252.0;
    double width = appSettings().getDoubleValue("windowWidth", 0.0);
    if (width < 100.0)
    {
        width = w;
        if (auto* d = juce::Desktop::getInstance().getDisplays().getPrimaryDisplay())
            width = juce::jmin(w, 0.86 * double(d->userArea.getHeight()) * w / 944.0, 0.95 * double(d->userArea.getWidth()));
    }
    setResizable(true, true);
    const auto snapDir = juce::SystemStats::getEnvironmentVariable("PODSCHEME_SNAPSHOT_DIR", {});
    if (snapDir.isNotEmpty()) { m_snapshotDir = juce::File(snapDir); width = w; m_panelOpen = true; }
    if (auto* c = getConstrainer())
    {
        c->setFixedAspectRatio(w / unitsHigh());
        c->setSizeLimits(int(w * 0.5), int(unitsHigh() * 0.5), int(w * 2.0), int(unitsHigh() * 2.0));
    }
    width = juce::jlimit(w * 0.5, w * 2.0, width);
    setSize(juce::roundToInt(width), juce::roundToInt(width * unitsHigh() / w));
    m_status = m_proc.uiStatus();
    m_proc.windowNote(m_noteSeq);
    m_proc.takeInputPeak();
    startTimerHz(60);
}

PodAudioProcessorEditor::~PodAudioProcessorEditor()
{
    PodAudioProcessorEditor* expected = this;
    s_testEditor.compare_exchange_strong(expected, nullptr, std::memory_order_acq_rel);
    stopTimer();
    endEdits();
    m_proc.setWindowHolding(false);
    // C33 Step 1.5: closing the window while a button is held must not leave it down in the POD.
    for (int i = 0; i < 8; ++i)
        if (((m_buttonsHeld | m_buttonsLatched) & (1u << i)) != 0) m_proc.queuePanelButton(i, false, nowMs());
    if (m_snapshotDir == juce::File())
    {
        appSettings().setValue("windowWidth", getWidth());
        appSettings().setValue("windowPanelOpen", m_panelOpen);
        appSettings().saveIfNeeded();
    }
    setLookAndFeel(nullptr);
}

double PodAudioProcessorEditor::unitsHigh() const
{
    if (!m_pics->ok()) return 944.0;
    return m_panelOpen ? m_pics->window.getHeight() : m_pics->panelTop - m_pics->window.getY() + m_pics->rim;
}

// ---------------------------------------------------------------- values
double PodAudioProcessorEditor::get(P p) const
{
    if (p < 0 || p >= pCount) return 0.0;
    auto* prm = m_param[size_t(p)];
    const double v = double(prm->convertFrom0to1(prm->getValue()));
    return p >= pDrive && p <= pTweak ? v * 10.0 : v;
}

void PodAudioProcessorEditor::beginEdit(P p)
{
    if (std::find(m_editing.begin(), m_editing.end(), p) != m_editing.end()) return;
    m_param[size_t(p)]->beginChangeGesture();
    m_editing.push_back(p);
}

void PodAudioProcessorEditor::endEdits()
{
    for (const P p : m_editing) m_param[size_t(p)]->endChangeGesture();
    m_editing.clear();
}

void PodAudioProcessorEditor::set(P p, double v)
{
    if (p < 0 || p >= pCount) return;
    auto* prm = m_param[size_t(p)];
    const float n = prm->convertTo0to1(float(p >= pDrive && p <= pTweak ? v / 10.0 : v));
    if (std::abs(n - prm->getValue()) < 1.0e-6f) return;
    if (m_isDown) beginEdit(p);                       // the gesture lasts until the mouse is released
    else prm->beginChangeGesture();
    prm->setValueNotifyingHost(n);
    if (!m_isDown) prm->endChangeGesture();
}

void PodAudioProcessorEditor::change(P p, double v) { set(p, v); }

PodAudioProcessorEditor::P PodAudioProcessorEditor::mainOf(int knob) const
{
    static const std::map<juce::String, P> m {
        { "output", pOutput }, { "drive", pDrive }, { "bass", pBass }, { "middle", pMiddle }, { "treble", pTreble },
        { "chanvol", pChanVol }, { "reverb", pReverb }, { "tweak", pTweak }, { "amp", pAmp }, { "effects", pFx },
        { "fdbk", pFdbk }, { "dlvl", pDlvl }, { "speed", pSpeed }, { "decay", pDecay }, { "ref", pRef } };
    const auto it = m.find(m_pics->knobs[size_t(knob)].id);
    return it != m.end() ? it->second : pNone;
}

PodAudioProcessorEditor::P PodAudioProcessorEditor::secondOf(int knob) const
{
    switch (mainOf(knob))
    {
        case pDrive: return pBoost;
        case pBass: return pFdbk;
        case pMiddle: return pDlvl;
        case pTreble: return pPres;
        case pChanVol: return pVBoost;
        case pReverb: return pDecay;
        case pTweak: return pSpeed;
        case pAmp: return pHi;
        case pFx: return pCab;
        default: return pNone;
    }
}

// HOLD gives the bean's knobs their second function, the tuner gives MIDDLE the reference pitch.
PodAudioProcessorEditor::P PodAudioProcessorEditor::shownBy(int knob) const
{
    const P main = mainOf(knob), second = secondOf(knob);
    if (main == pMiddle && tunerOn()) return pRef;
    const bool shift = m_shiftHold && m_isDown && m_down.what == What::knob && m_down.knob == knob;
    return second != pNone && (m_hold || shift) ? second : main;
}

// The on/off functions: as on the POD, the upper half of the knob's way is on.
double PodAudioProcessorEditor::standOf(P p)
{
    const auto it = m_stand.find(p);
    if (it == m_stand.end() || (it->second >= 5.0) != on(p)) m_stand[p] = on(p) ? 8.5 : 1.5;
    return m_stand[p];
}

int PodAudioProcessorEditor::detentOf(P p) const
{
    switch (p)
    {
        case pCab: return (juce::roundToInt(get(pCab)) + 9) % 16;
        case pFx: return (juce::roundToInt(get(pFx)) + 8) % 16;
        default: return (juce::roundToInt(get(pAmp)) + 8) % 16;          // amps 1-16 and 17-32 share the knob
    }
}

void PodAudioProcessorEditor::setAmpBank(bool second) { set(pHi, second ? 1.0 : 0.0); }

void PodAudioProcessorEditor::setDetent(P p, int detent)
{
    detent = ((detent % 16) + 16) % 16;
    if (p == pCab) set(pCab, (detent + 7) % 16);
    else if (p == pFx) set(pFx, (detent + 8) % 16);
    else
    {
        // as on the POD: with HOLD the selector picks 17-32, without it 1-16
        setAmpBank(p == pHi);
        set(pAmp, (detent + 8) % 16);
    }
}

double PodAudioProcessorEditor::frameOf(int knob)
{
    const P p = shownBy(knob);
    const bool selector = m_pics->knobs[size_t(knob)].selector;
    if (selector) return detentOf(p);
    double v = get(p);
    if (isSwitch(p)) v = standOf(p);
    if (p == pRef)
    {
        v = (v - 436.0) / 0.9;
        // the tuner takes the new pitch a moment after the hand: the knob stays in the hand
        if (m_isDown && m_down.what == What::knob && m_down.knob == knob && m_moved) v = m_downValue;
    }
    return juce::jlimit(0.0, 10.0, v) * 12.0;
}

double PodAudioProcessorEditor::startValue(P p)
{
    if (isSelector(p)) return detentOf(p);
    if (isSwitch(p)) return standOf(p);
    if (p == pRef) return (get(pRef) - 436.0) / 0.9;
    return get(p);
}

juce::String PodAudioProcessorEditor::describe(P p) const
{
    static const std::map<int, const char*> names {
        { pOutput, "Output" }, { pDrive, "Drive" }, { pBass, "Bass" }, { pMiddle, "Middle" }, { pTreble, "Treble" },
        { pChanVol, "Chan vol" }, { pReverb, "Reverb" }, { pTweak, "Tweak" }, { pFdbk, "Feedback" }, { pDlvl, "Delay lv" },
        { pSpeed, "Speed" }, { pDecay, "Decay" }, { pGateThr, "Gate thr" }, { pGateDec, "Gate dec" }, { pRoom, "Room" } };
    switch (p)
    {
        case pBoost: return on(p) ? "Boost on" : "Boost off";
        case pPres: return on(p) ? "Presence on" : "Presence off";
        case pVBoost: return on(p) ? "Vol boost on" : "Vol boost off";
        case pRef: return "A = " + juce::String(juce::roundToInt(get(pRef))) + " Hz";
        case pLevel: return "Input " + signedText(get(pLevel)) + " dB";
        case pMaster: return "Master " + (get(p) <= -47.95 ? juce::String("-inf") : signedText(get(p)));
        case pAmp:
        case pHi: return ampName();
        case pFx: return kEffects[juce::jlimit(0, 15, juce::roundToInt(get(pFx)))];
        case pCab: return juce::String("Cab ") + kCabs[juce::jlimit(0, 15, juce::roundToInt(get(pCab)))];
        case pAir: return on(pAir) ? "Cab: Direct" : "Cab: Amp";
        default: break;
    }
    const auto it = names.find(p);
    return (it != names.end() ? juce::String(it->second) + " " : juce::String()) + juce::String(get(p), 1);
}

// `value` = where the hand has brought it: 0..10, or detents (not wrapped) for a selector
void PodAudioProcessorEditor::turn(int knob, P p, double start, double value, bool)
{
    juce::ignoreUnused(knob);
    if (isSelector(p))
    {
        // only a real turn counts: a click on AMP MODELS without HOLD must not leave 17-32
        if (juce::roundToInt(value) == juce::roundToInt(start) && !m_moved) return;
        m_moved = true;
        setDetent(p, juce::roundToInt(value));
        m_page = p == pCab ? Page::cab : p == pFx ? Page::fx : Page::amp;
        return;
    }
    value = juce::jlimit(0.0, 10.0, value);
    m_moved = m_moved || std::abs(value - start) > 1.0e-6;
    if (!m_moved) return;
    if (isSwitch(p))
    {
        m_stand[p] = value;
        set(p, value >= 5.0 ? 1.0 : 0.0);
    }
    else if (p == pRef)
    {
        // With the tuner on, the unit's own MIDDLE knob sets the pitch and the display tells it back
        // (the preset's Middle stays what it was). Without it, the plugin opens the tuner for a moment.
        if (tunerOn()) set(pMiddle, value);
        else set(pRef, std::round(436.0 + value * 0.9));
        say("A = " + juce::String(juce::roundToInt(436.0 + value * 0.9)) + " Hz");
        return;
    }
    else
        set(p, value);
    say(describe(p));
}

// ---------------------------------------------------------------- the big display
juce::String PodAudioProcessorEditor::ampName() const
{
    const int i = juce::jlimit(0, 15, juce::roundToInt(get(pAmp)));
    return on(pHi) ? kHiAmps[i] : kAmps[i];
}

juce::String PodAudioProcessorEditor::programName() const
{
    const int p = m_proc.program();
    if (p < 1 || p > 36) return "--";
    return juce::String((p - 1) / 4 + 1) + juce::String::charToString(juce::juce_wchar('A' + (p - 1) % 4));
}

std::vector<PodAudioProcessorEditor::Item> PodAudioProcessorEditor::pageItems()
{
    std::vector<Item> v;
    auto put = [&v](const juce::String& s, double col, double row, std::function<void()> f = {}, bool lit = false,
                    int cells = 0, float alpha = 0.86f)
    {
        Item i;
        i.text = s;
        i.x = 17.0 + col * 9.0;
        i.y = 704.5 + row * 13.9 + (row > 0.0 ? 3.0 : 0.0);
        i.w = double(cells > 0 ? cells : s.length()) * 9.0;
        i.lit = lit;
        i.cells = cells;
        i.alpha = alpha;
        i.click = std::move(f);
        v.push_back(std::move(i));
        return &v.back();
    };
    auto title = [&](const char* s) { put(s, 0, 0, {}, false, 0, 0.62f); };
    auto spot = [](int i) { return std::pair<double, double>(1.0 + double(i / 8) * 22.0, 1.0 + double(i % 8)); };
    switch (m_page)
    {
        case Page::presets:
            title("PRESETS");
            for (int i = 0; i < 36; ++i)
                put(" " + juce::String(i / 4 + 1) + juce::String::charToString(juce::juce_wchar('A' + i % 4)) + " ",
                    1.0 + double(i / 4) * 4.7, 1.0 + double(i % 4), [this, i] { m_proc.sendMidiProgram(i + 1); },
                    m_proc.program() == i + 1);
            put("Load a sound...", 1, 6, [this] { m_proc.chooseSoundFile(false); });
            put("Save this sound...", 1, 7, [this] { m_proc.chooseSoundFile(true); });
            break;
        case Page::amp:
        {
            title("AMP");
            const bool hi = on(pHi);
            put(" 1-16 ", 23, 0, [this] { setAmpBank(false); }, !hi);
            put(" 17-32 ", 31, 0, [this] { setAmpBank(true); }, hi);
            for (int i = 0; i < 16; ++i)
            {
                const auto [c, r] = spot(i);
                put(hi ? kHiAmps[i] : kAmps[i], c, r, [this, i] { set(pAmp, i); },
                    juce::roundToInt(get(pAmp)) == i, 19);
            }
            break;
        }
        case Page::cab:
            title("CAB");
            for (int i = 0; i < 16; ++i)
            {
                const auto [c, r] = spot(i);
                put(kCabs[i], c, r, [this, i] { set(pCab, i); }, juce::roundToInt(get(pCab)) == i, 19);
            }
            break;
        case Page::fx:
            title("EFFECT");
            for (int i = 0; i < 16; ++i)
            {
                const auto [c, r] = spot(i);
                put(kEffects[i], c, r, [this, i] { set(pFx, i); }, juce::roundToInt(get(pFx)) == i, 19);
            }
            break;
        case Page::setup:
        {
            title("SETUP");
            static const char* const outs[3] = { "Left only", "Stereo", "Phones" };
            auto tip = [&v](const char* t) { v.back().tip = t; };
            put(padded("Cab mode", 10, on(pAir) ? "Direct" : "Amp"), 1, 1, [this] { change(pAir, on(pAir) ? 0.0 : 1.0); }, false, 20);
            tip("The DIRECT/AMP switch on the bean's back edge. Direct = with the cabinet. Amp = without, for a real amp.");
            put(padded("Outputs", 10, outs[juce::jlimit(0, 2, juce::roundToInt(get(pOuts)))]), 1, 2,
                [this] { change(pOuts, double((juce::roundToInt(get(pOuts)) + 1) % 3)); }, false, 20);
            tip("Which of the bean's outputs are plugged in. It changes how the bean sounds, as on the unit.");
            put(padded("Latency", 10, juce::String(juce::roundToInt(get(pLat))) + " blocks"), 1, 3, [this]
                {
                    static const int steps[7] = { 2, 3, 4, 6, 8, 12, 16 };
                    int next = steps[0];
                    for (const int s : steps)
                        if (double(s) > get(pLat) + 0.5) { next = s; break; }
                    change(pLat, next);
                }, false, 20);
            tip("The plugin's sound buffer, in blocks of your DAW. Fewer = quicker, more = safer against dropouts.");
            put(padded("Input max", 10, signedText(get(pLevel) + kInputFullScaleDbu) + " dBu"), 1, 4, [this]
                {
                    static const double steps[8] = { 7.2, 9.2, 10.0, 12.0, 13.0, 15.0, 18.0, 21.0 };
                    const double at = get(pLevel) + kInputFullScaleDbu;
                    double next = steps[0];
                    for (const double s : steps)
                        if (s > at + 0.06) { next = s; break; }
                    change(pLevel, juce::jlimit(-24.0, 24.0, next - kInputFullScaleDbu));
                    say(describe(pLevel));
                }, false, 20);
            tip("The largest signal your interface's instrument input takes (see its manual). It sets the input level.");
            const struct { const char* name; P p; const char* tip; } values[3] = {
                { "Gate thr", pGateThr, "How loud the signal must be to open the noise gate. Drag, or use the wheel." },
                { "Gate dec", pGateDec, "How slowly the noise gate closes. Drag, or use the wheel." },
                { "Room", pRoom, "How much room the cabinet's microphone hears (Direct only). Drag, or use the wheel." } };
            for (int i = 0; i < 3; ++i)
            {
                put(padded(values[i].name, 10, juce::String(get(values[i].p), 1)), 1, 5.0 + i, {}, false, 20);
                v.back().value = values[i].p;
                tip(values[i].tip);
            }
            put(padded("Reverb", 10, on(pRevType) ? "Room" : "Spring"), 1, 8, [this] { change(pRevType, on(pRevType) ? 0.0 : 1.0); }, false, 20);
            tip("The bean's two reverbs, a spring and a room. Each amp brings its own; pick the other one here.");
            put("Firmware...", 23, 1, [this] { chooseFirmware(); }, false, 19);
            tip("Choose the firmware file (.mpf). The plugin remembers where it is.");
            put("Help...", 23, 2, [this] { showHelp(); }, false, 19);
            if (AppHost::current() != nullptr)
            {
                put("Audio...", 23, 3, [this] { showAudio(true); }, false, 19);
                tip("The sound devices of the app.");
            }
            if (m_status.haveFirmware)
            {
                const float dim = 0.5f;
                put("Delay     " + juce::String(m_status.latencyMs, 1) + " ms", 23, 6, {}, false, 0, dim);
                put("CPU       " + juce::String(juce::roundToInt(m_status.cpuArm)) + "+" +
                        juce::String(juce::roundToInt(m_status.cpuDsp)) + " %", 23, 7, {}, false, 0, dim);
                put("Dropouts  " + juce::String(static_cast<juce::int64>(m_status.underAfter)), 23, 8, {}, false, 0, dim);
            }
            break;
        }
    }
    return v;
}

// ---------------------------------------------------------------- hands
PodAudioProcessorEditor::UnitPoint PodAudioProcessorEditor::toUnits(juce::Point<float> p) const
{
    const double k = m_pics->window.getWidth() / double(juce::jmax(1, getWidth()));
    return { double(p.x) * k + m_pics->window.getX(), double(p.y) * k + m_pics->window.getY() };
}

PodAudioProcessorEditor::Hit PodAudioProcessorEditor::hitAt(UnitPoint u)
{
    Hit h;
    const auto& g = *m_pics;
    if (!g.ok()) return h;
    if (const auto card = g.cards.find(cardName()); card != g.cards.end())      // nothing under a plate can be worked
    {
        for (const auto& [id, box] : card->second.keys)
            if (box.contains(u)) { h.what = What::card; h.id = id; }
        if (h.what == What::nothing && cardName() == "audio")
            for (auto& i : audioItems())
                if (i.click && UnitBox(i.x - 4.0, i.y - 6.0, i.w, 24.0).contains(u))
                {
                    h.what = What::item;
                    h.item = i;
                    break;
                }
        return h;
    }
    if (u.y > g.panelTop && !m_panelOpen) return h;
    for (size_t i = 0; i < g.knobs.size(); ++i)
        if (u.getDistanceFrom(g.knobs[i].centre) < g.knobs[i].radius)
        {
            h.what = What::knob;
            h.knob = int(i);
            h.param = shownBy(h.knob);
            return h;
        }
    for (const auto& [id, box] : g.keys)
        if (handOf(id, box).contains(u)) { h.what = What::key; h.id = id; return h; }
    const std::pair<const char*, P> rockers[3] = { { "boost", pBoost }, { "pres", pPres }, { "vboost", pVBoost } };
    for (const auto& [id, p] : rockers)
        if (g.rockers.at(id).contains(u) || g.lcds.at(juce::String("v_") + id).contains(u))
        {
            h.what = What::rocker;
            h.id = id;
            h.param = p;
            return h;
        }
    if (g.air.contains(u) || UnitBox(200, 76, 86, 46).contains(u)) { h.what = What::air; h.param = pAir; return h; }
    if (g.lcds.at("level").contains(u)) { h.what = What::level; h.param = pLevel; return h; }
    if (std::abs(u.x - g.capCentre.x) < g.capTravel / 2.0 + 8.0 && std::abs(u.y - g.capCentre.y) < 15.0)
    {
        h.what = What::fader;
        h.param = pMaster;
        return h;
    }
    for (auto& i : pageItems())
        if ((i.click || i.value != pNone) && UnitBox(i.x - 2.0, i.y - 1.7, i.w, 13.9).contains(u))
        {
            h.what = i.value != pNone ? What::value : What::item;
            h.param = i.value;
            h.item = i;
            return h;
        }
    if (g.lcds.at("preset").contains(u)) { h.what = What::key; h.id = "presets"; }
    return h;
}

void PodAudioProcessorEditor::beanButton(int index, bool down)
{
    const uint8_t bit = uint8_t(1u << index);
    if (down) m_buttonsHeld |= bit; else m_buttonsHeld = uint8_t(m_buttonsHeld & ~bit);
    m_proc.queuePanelButton(index, down, nowMs());
}

void PodAudioProcessorEditor::press(UnitPoint u, juce::ModifierKeys mods)
{
    // A new press while one is still down (a lost release) ends the old one first.
    if (m_isDown) release({ -1.0e6, 0.0 });
    const Hit h = hitAt(u);
    if (h.what == What::nothing)
    {
        if (cardName() == "help" && !m_pics->cards.at("help").box.contains(u)) { m_helpPage = -1; refresh(); }     // a click beside it
        if (cardName() == "audio" && !m_pics->cards.at("audio").box.contains(u)) showAudio(false);
        return;
    }
    if (mods.isPopupMenu()) { rightClick(h); return; }
    m_down = h;
    m_isDown = true;
    m_moved = false;
    m_downAt = u;
    m_proc.setWindowHolding(true);
    switch (h.what)
    {
        case What::knob:
            m_shiftHold = mods.isShiftDown();
            m_down.param = shownBy(h.knob);
            m_downValue = startValue(m_down.param);
            break;
        case What::key:
            if (const auto* b = podscheme::beanButton(h.id))
            {
                if ((m_buttonsLatched & (1u << b->index)) != 0) m_buttonsLatched = uint8_t(m_buttonsLatched & ~(1u << b->index));
                beanButton(b->index, true);           // pressed with the mouse button, released with it
            }
            break;
        case What::rocker: set(h.param, on(h.param) ? 0.0 : 1.0); say(describe(h.param)); break;
        case What::air: set(pAir, on(pAir) ? 0.0 : 1.0); say(describe(pAir)); break;
        case What::level: m_downValue = get(pLevel); say(describe(pLevel)); break;
        case What::value: m_downValue = get(h.param); say(describe(h.param)); break;
        case What::fader: drag(u, mods); break;
        case What::item: h.item.click(); break;
        case What::card:                              // works when it is let go
        case What::nothing: break;
    }
    refresh();
}

void PodAudioProcessorEditor::drag(UnitPoint u, juce::ModifierKeys mods)
{
    if (!m_isDown) return;
    const double pointsPerUnit = double(getWidth()) / m_pics->window.getWidth();
    const double up = (m_downAt.y - u.y) * pointsPerUnit * (mods.isCtrlDown() ? 0.1 : 1.0);
    switch (m_down.what)
    {
        case What::knob:
        case What::value:
        {
            const P p = m_down.param;
            m_downAt = u;                             // step by step, so Ctrl can come and go
            const double was = m_downValue;
            const bool sel = isSelector(p);
            m_downValue += up / (sel ? kDragPerDetent : kDragPerUnit);
            if (!sel) m_downValue = juce::jlimit(0.0, 10.0, m_downValue);
            turn(m_down.knob, p, was, m_downValue, false);
            break;
        }
        case What::level:
            m_downAt = u;
            m_downValue = juce::jlimit(-24.0, 24.0, m_downValue + up * 0.1);
            if (up != 0.0) { set(pLevel, m_downValue); say(describe(pLevel)); }
            break;
        case What::fader:
        {
            const double f = (u.x - m_pics->capCentre.x) / (m_pics->capTravel - 16.0) + 0.5;
            set(pMaster, juce::jlimit(-48.0, 12.0, std::round(f * 120.0) / 2.0 - 48.0));
            break;
        }
        default: break;
    }
}

void PodAudioProcessorEditor::release(UnitPoint u)
{
    if (!m_isDown) return;
    const Hit h = m_down;
    if (h.what == What::key)
        if (const auto* b = podscheme::beanButton(h.id)) beanButton(b->index, false);
    endEdits();
    m_isDown = false;
    m_shiftHold = false;
    m_proc.setWindowHolding(false);
    if (h.what == What::key && podscheme::beanButton(h.id) == nullptr)
    {
        const Hit now = hitAt(u);
        if (now.what == What::key && now.id == h.id) keyClicked(h.id);
    }
    if (h.what == What::card)
    {
        const Hit now = hitAt(u);
        if (now.what == What::card && now.id == h.id) cardClicked(h.id);
    }
    refresh();
}

void PodAudioProcessorEditor::keyClicked(const juce::String& id)
{
    if (id == "prev") stepProgram(-1);
    else if (id == "next") stepProgram(1);
    else if (id == "hold") setHold(!m_hold);
    else if (id == "ab") m_proc.compareSound();
    else if (id == "undo") m_proc.undoSound();
    else if (id == "redo") m_proc.redoSound();
    else if (id == "save") m_proc.chooseSoundFile(true);
    else if (id == "panel") setPanelOpen(!m_panelOpen);
    else
    {
        m_page = id == "presets" ? Page::presets : id == "amp" ? Page::amp : id == "cab" ? Page::cab
               : id == "fx" ? Page::fx : Page::setup;
        if (!m_panelOpen) setPanelOpen(true);
    }
}

void PodAudioProcessorEditor::setHold(bool hold)
{
    m_hold = hold;
    say(hold ? "HOLD on" : "HOLD off");
}

void PodAudioProcessorEditor::stepProgram(int by)
{
    const int p = m_proc.program();
    m_proc.sendMidiProgram(p < 1 || p > 36 ? 1 : (p - 1 + by + 36) % 36 + 1);
}

void PodAudioProcessorEditor::setPanelOpen(bool open)
{
    if (open == m_panelOpen) return;
    m_panelOpen = open;
    const double w = m_pics->window.getWidth(), h = unitsHigh();
    if (auto* c = getConstrainer())
    {
        c->setFixedAspectRatio(w / h);
        c->setSizeLimits(int(w * 0.5), int(h * 0.5), int(w * 2.0), int(h * 2.0));
    }
    setSize(getWidth(), juce::roundToInt(double(getWidth()) * h / w));
    m_resizedMs = -1.0e9;                             // the same scale: nothing has to be made again
    m_drawn = m_px > 0.0 ? build() : std::vector<Drawn>();
    repaint();
}

void PodAudioProcessorEditor::rightClick(const Hit& h)
{
    if (const auto* b = podscheme::beanButton(h.id); h.what == What::key && b != nullptr)
    {
        if (b->index == 0) { setHold(!m_hold); refresh(); return; }
        // the others: held until the next click
        const uint8_t bit = uint8_t(1u << b->index);
        m_buttonsLatched ^= bit;
        m_proc.queuePanelButton(b->index, (m_buttonsLatched & bit) != 0, nowMs());
        refresh();
        return;
    }
    const P p = paramOf(h);
    if (p == pNone) return;
    if (auto* host = getHostContext())                // the DAW's own menu: automation and so on
        if (auto menu = host->getContextMenuForParameter(m_param[size_t(p)]))
            menu->showNativeMenu(getMouseXYRelative());
}

PodAudioProcessorEditor::P PodAudioProcessorEditor::paramOf(const Hit& h) const
{
    if (h.what == What::knob && h.param == pHi) return pAmp;
    return h.param;
}

void PodAudioProcessorEditor::doubleClick(UnitPoint u)
{
    const Hit h = hitAt(u);
    const P p = h.param;
    if (p == pNone || isSwitch(p) || isSelector(p) || p == pAir || h.what == What::item) return;
    if (p == pRef)
    {
        if (tunerOn()) set(pMiddle, (440.0 - 436.0) / 0.9); else set(pRef, 440.0);
        m_downValue = (440.0 - 436.0) / 0.9;
    }
    else
        set(p, p == pMaster || p == pLevel ? 0.0 : 5.0);
    if (h.what != What::knob || p != pRef) m_downValue = get(p);
    say(p == pRef ? juce::String("A = 440 Hz") : describe(p));
    refresh();
}

void PodAudioProcessorEditor::wheel(UnitPoint u, double steps, juce::ModifierKeys mods)
{
    if (m_isDown || steps == 0.0) return;
    if (cardName().isNotEmpty())
    {
        if (cardName() == "help") cardClicked(steps > 0.0 ? "back" : "next");
        if (cardName() == "audio") m_audioPage += steps > 0.0 ? -1 : 1;      // audioItems keeps it in range
        refresh();
        return;
    }
    const Hit h = hitAt(u);
    const double fine = mods.isCtrlDown() ? 0.2 : 1.0;
    switch (h.what)
    {
        case What::knob:
        case What::value:
        {
            P p = h.param;
            if (h.what == What::knob && mods.isShiftDown() && p == mainOf(h.knob) && secondOf(h.knob) != pNone) p = secondOf(h.knob);
            m_moved = false;
            const double start = startValue(p);
            const double by = isSelector(p) ? (steps > 0.0 ? 1.0 : -1.0) : p == pRef ? steps / 0.9 : steps * 0.25 * fine;
            turn(h.knob, p, start, isSwitch(p) ? (steps > 0.0 ? 8.5 : 1.5) : start + by, true);
            m_moved = false;
            break;
        }
        case What::level: set(pLevel, juce::jlimit(-24.0, 24.0, get(pLevel) + steps * 0.5 * fine)); say(describe(pLevel)); break;
        case What::fader: set(pMaster, juce::jlimit(-48.0, 12.0, get(pMaster) + steps * 0.5 * fine)); break;
        default: break;
    }
    refresh();
}

void PodAudioProcessorEditor::mouseDown(const juce::MouseEvent& e) { press(toUnits(e.position), e.mods); }
void PodAudioProcessorEditor::mouseDrag(const juce::MouseEvent& e)
{
    m_hoverAt = toUnits(e.position);
    drag(m_hoverAt, e.mods);
    refresh();
}
void PodAudioProcessorEditor::mouseUp(const juce::MouseEvent& e) { release(toUnits(e.position)); }
void PodAudioProcessorEditor::mouseExit(const juce::MouseEvent&) { m_hoverAt = { -1.0e6, 0.0 }; }
void PodAudioProcessorEditor::mouseDoubleClick(const juce::MouseEvent& e)
{
    if (!e.mods.isPopupMenu()) doubleClick(toUnits(e.position));
}
void PodAudioProcessorEditor::mouseMove(const juce::MouseEvent& e)
{
    m_hoverAt = toUnits(e.position);
    const Hit h = hitAt(m_hoverAt);
    using C = juce::MouseCursor;
    setMouseCursor(h.what == What::nothing ? C::NormalCursor
                   : h.what == What::knob || h.what == What::level || h.what == What::value ? C::UpDownResizeCursor
                   : h.what == What::fader ? C::LeftRightResizeCursor
                                           : C::PointingHandCursor);
}
void PodAudioProcessorEditor::mouseWheelMove(const juce::MouseEvent& e, const juce::MouseWheelDetails& w)
{
    // One notch of an ordinary wheel is one step; a touch pad's small moves add up to steps.
    const double d = double(w.deltaY) * (w.isReversed ? -1.0 : 1.0);
    static double left = 0.0;
    if (d * left < 0.0) left = 0.0;
    left += w.isSmooth ? d * 4.0 : (d > 0.0 ? 1.0 : d < 0.0 ? -1.0 : 0.0);
    const double steps = std::trunc(left);
    left -= steps;
    wheel(toUnits(e.position), steps, e.mods);
}

juce::String PodAudioProcessorEditor::tipFor(const Hit& h)
{
    if (h.what == What::item || h.what == What::value) return h.item.tip;
    if (h.what == What::rocker) return describe(h.param) + ". The knob's second function, as a switch.";
    if (h.what == What::air) return "DIRECT/AMP: DIRECT = with the cabinet, for recording. AMP = without, for a real amp.";
    if (h.what == What::level) return "Input level. Drag up or down until the last lamp only lights on your hardest notes. Double-click = 0.";
    if (h.what == What::fader) return "MASTER: the plugin's own volume, after the bean. Double-click = 0 dB.";
    if (h.what == What::key)
    {
        if (const auto* b = podscheme::beanButton(h.id)) return b->tip;
        static const std::map<juce::String, const char*> tips {
            { "prev", "The preset before." }, { "next", "The next preset." },
            { "hold", "HOLD: the bean's knobs turn their second functions (the ones in brackets)." },
            { "ab", "Compare two sounds: change one, switch, change the other." },
            { "undo", "Take back the last change." }, { "redo", "Put it back." },
            { "save", "Save this sound as a file of your own." }, { "panel", "Show or hide the panel below." },
            { "presets", "The 36 presets, and sound files." }, { "amp", "The list of amps." }, { "cab", "The list of cabinets." },
            { "fx", "The list of effects." }, { "setup", "Settings, firmware and help." } };
        const auto it = tips.find(h.id);
        return it != tips.end() ? it->second : juce::String();
    }
    if (h.what != What::knob) return {};
    const P p = h.param;
    juce::String t = describe(p);
    if (isSelector(p) && p == h.param) t = juce::String(p == pFx ? "Effect" : p == pCab ? "Cabinet" : "Amp") + ": " + t.fromFirstOccurrenceOf(p == pCab ? "Cab " : "", false, false);
    if (p == pOutput) t << ". The unit's OUTPUT LEVEL knob.";
    else if (h.param == mainOf(h.knob) && secondOf(h.knob) != pNone)
    {
        static const std::map<int, const char*> second {
            { pBoost, "drive boost" }, { pFdbk, "delay feedback" }, { pDlvl, "delay level" }, { pPres, "presence" },
            { pVBoost, "volume boost" }, { pDecay, "reverb decay" }, { pSpeed, "effect speed" }, { pHi, "amps 17-32" }, { pCab, "cabinet" } };
        t << ". With HOLD or Shift: " << second.at(secondOf(h.knob)) << ".";
    }
    return t;
}

void PodAudioProcessorEditor::say(const juce::String& text)
{
    m_note = text;
    m_noteUntil = nowMs() + 1300.0;
}

// ---------------------------------------------------------------- C45: plates and tips over the window
juce::String PodAudioProcessorEditor::cardName() const
{
    if (m_audioOpen && AppHost::current() != nullptr) return "audio";     // also without a firmware file
    if (m_status.firmwareProblem != PodAudioProcessor::kFwOk) return m_status.haveFirmware ? "msg2" : "msg1";
    return m_helpPage >= 0 ? "help" : "";
}

void PodAudioProcessorEditor::cardClicked(const juce::String& id)
{
    const int n = int(helpPages().size());
    if (cardName() == "audio")
    {
        if (id == "close") showAudio(false);
        else AppHost::current()->command(id);
        return;
    }
    if (id == "choose") chooseFirmware();
    else if (id == "next") m_helpPage = (m_helpPage + 1) % n;
    else if (id == "back") m_helpPage = (m_helpPage + n - 1) % n;
    else if (cardName() == "help") m_helpPage = -1;
    else
    {
        m_proc.dismissFirmwareProblem();
        m_status = m_proc.uiStatus();
    }
}

void PodAudioProcessorEditor::addCard(std::vector<Drawn>& v, const juce::String& name)
{
    const auto it = m_pics->cards.find(name);
    if (it == m_pics->cards.end()) return;
    const auto& card = it->second;
    auto px = [this](const UnitBox& b) { return b.translated(-m_pics->window.getX(), -m_pics->window.getY()) * m_px; };
    auto& shade = m_pieces["shade." + name];
    if (!shade.isValid())
        shade.img = WindowPictures::shade(juce::roundToInt(m_pics->window.getWidth() * m_px), juce::roundToInt(m_pics->window.getHeight() * m_px),
                                          px(card.box.translated(0.0, 14.0)), 17.0 * m_px, 0.8f, kPlateDim);
    auto add = [&v](int slot, const Piece& p) { if (p.isValid()) v.push_back({ slot, p.img, p.pos }); };
    add(2000, shade);
    add(2001, piece("card." + name));
    int k = 0;
    for (const auto& [id, box] : card.keys)
        if (++k; m_isDown && m_down.what == What::card && m_down.id == id) add(2010 + k, piece("card." + name + "." + id));

    if (name == "audio") { addAudio(v); return; }
    const juce::String shown = name == "help" ? name + juce::String(m_helpPage) : name + m_status.problemTitle + "|" + m_status.problemText;
    if (shown != m_cardShown)
    {
        m_cardShown = shown;
        m_cardText.clear();
        const auto& l = card.lcd;
        if (name == "help")
        {
            const auto& pages = helpPages();
            const auto& p = pages[size_t(juce::jlimit(0, int(pages.size()) - 1, m_helpPage))];
            const double pitch = 1.75, cell = 6.0 * pitch, left = l.getX() + 26.0, right = l.getRight() - 26.0;
            const juce::String count = juce::String(m_helpPage + 1) + "/" + juce::String(int(pages.size()));
            m_cardText.push_back({ p.title, left, l.getY() + 24.0, 2.5, 1.0f });
            m_cardText.push_back({ count, right - count.length() * cell + pitch, l.getY() + 28.0, pitch, 0.5f });
            double y = l.getY() + 74.0;
            const double body = left + 14.0 * cell;
            for (const auto& line : p.lines)
            {
                m_cardText.push_back({ line.key, left, y, pitch, 1.0f });
                for (const auto& s : wrapped(line.text, int((right - body) / cell)))
                {
                    m_cardText.push_back({ s, body, y, pitch, 0.66f });
                    y += 10.5 * pitch;
                }
                y += 7.0 * pitch;
            }
        }
        else
        {
            const double left = l.getX() + 24.0, right = l.getRight() - 20.0;
            // as large as the text allows
            double pitch = 1.75;
            juce::StringArray lines;
            for (;; pitch = 1.5)
            {
                lines = wrapped(m_status.problemText, int((right - left) / (6.0 * pitch)));
                double high = 0.0;
                for (const auto& s : lines) high += (s.isEmpty() ? 6.0 : 10.5) * pitch;
                if (high <= l.getHeight() - 74.0 || pitch < 1.6) break;
            }
            m_cardText.push_back({ m_status.problemTitle.toUpperCase(), left, l.getY() + 22.0, 2.25, 1.0f });
            double y = l.getY() + 60.0;
            for (const auto& s : lines)
            {
                if (s.isNotEmpty() && y < l.getBottom() - 18.0) m_cardText.push_back({ s, left, y, pitch, 0.72f });
                y += (s.isEmpty() ? 6.0 : 10.5) * pitch;
            }
        }
    }
    int i = 0;
    for (const auto& t : m_cardText) addText(v, 2100 + i++, t.text, t.x, t.y, t.pitch, t.alpha, false, 0, 0, 100000, true);
}

// ---------------------------------------------------------------- C53: the standalone app's sound settings
namespace
{
constexpr double kAudioPitch = 1.75, kAudioCell = 6.0 * kAudioPitch, kAudioStep = 27.0;
constexpr int kAudioLines = 9;
double rowStep(size_t rows) { return juce::jmin(kAudioStep, kAudioStep * kAudioLines / double(juce::jmax(size_t(1), rows))); }
juce::String cut(const juce::String& s, int cols) { return s.length() <= cols ? s : s.substring(0, cols - 2) + ".."; }
}

void PodAudioProcessorEditor::showAudio(bool open)
{
    m_audioOpen = open && AppHost::current() != nullptr;
    m_audioRow.clear();
    m_audioPage = 0;
    refresh();
}

std::vector<PodAudioProcessorEditor::Item> PodAudioProcessorEditor::audioItems()
{
    std::vector<Item> out;
    auto* app = AppHost::current();
    if (app == nullptr) return out;
    const auto l = m_pics->cards.at("audio").lcd;
    const double left = l.getX() + 26.0, right = l.getRight() - 26.0, top = l.getY() + 70.0, body = left + 13.0 * kAudioCell;
    auto add = [&](const juce::String& text, double x, double y, double w, std::function<void()> click) -> Item&
    {
        Item i;
        i.text = text;
        i.x = x;
        i.y = y;
        i.w = w;
        i.click = std::move(click);
        out.push_back(std::move(i));
        return out.back();
    };
    if (m_audioRow.isEmpty())
    {
        double y = top;
        const auto rows = app->rows();
        for (const auto& r : rows)
        {
            auto& i = add(cut(r.value, int((right - body) / kAudioCell)), body, y, right - body, {});
            if (r.works)
                i.click = [this, id = r.id]
                {
                    if (AppHost::current()->choices(id).empty()) AppHost::current()->pick(id, 0);
                    else m_audioRow = id;
                    m_audioPage = 0;
                };
            i.tip = r.hint;
            y += rowStep(rows.size());
        }
        return out;
    }
    const auto all = app->choices(m_audioRow);
    int longest = 0;
    for (const auto& c : all) longest = juce::jmax(longest, c.text.length());
    const int half = int((right - left) / 2.0 / kAudioCell) - 1, cols = longest <= half && int(all.size()) > kAudioLines ? 2 : 1;
    const int per = cols * kAudioLines, pages = juce::jmax(1, (int(all.size()) + per - 1) / per);
    m_audioPage = juce::jlimit(0, pages - 1, m_audioPage);
    const double wide = (right - left) / cols;
    for (int k = m_audioPage * per; k < juce::jmin(int(all.size()), (m_audioPage + 1) * per); ++k)
    {
        const int at = k - m_audioPage * per, width = int(wide / kAudioCell) - (cols > 1 ? 1 : 0);
        auto& i = add(cut(all[size_t(k)].text, width), left + (at / kAudioLines) * wide, top + (at % kAudioLines) * kAudioStep,
                      width * kAudioCell, [this, k] { if (AppHost::current()->pick(m_audioRow, k)) { m_audioRow.clear(); m_audioPage = 0; } });
        i.lit = all[size_t(k)].lit;
        i.cells = i.text.length();
    }
    add("Back", right - 4.0 * kAudioCell, l.getY() + 28.0, 5.0 * kAudioCell, [this] { m_audioRow.clear(); m_audioPage = 0; });
    if (pages > 1)
        add("More (" + juce::String(m_audioPage + 1) + "/" + juce::String(pages) + ")", right - 17.0 * kAudioCell, l.getY() + 28.0,
            11.0 * kAudioCell, [this, pages] { m_audioPage = (m_audioPage + 1) % pages; });
    return out;
}

void PodAudioProcessorEditor::addAudio(std::vector<Drawn>& v)
{
    auto* app = AppHost::current();
    const auto& card = m_pics->cards.at("audio");
    const auto& l = card.lcd;
    const double left = l.getX() + 26.0, right = l.getRight() - 26.0;
    m_cardShown = "audio";
    int slot = 2100;
    const auto rows = app->rows();
    juce::String title = "AUDIO SETTINGS", hint;
    if (m_audioRow.isEmpty())
    {
        double y = l.getY() + 70.0;
        for (const auto& r : rows)
        {
            addText(v, slot++, r.name, left, y, kAudioPitch, 0.55f, false, 0, 0, 100000, true);
            y += rowStep(rows.size());
        }
    }
    else
        for (const auto& r : rows)
            if (r.id == m_audioRow) { title = r.name.toUpperCase(); hint = r.hint; }
    addText(v, slot++, title, left, l.getY() + 24.0, 2.5);
    for (const auto& i : audioItems())
    {
        const bool over = !i.lit && UnitBox(i.x - 4.0, i.y - 6.0, i.w, 24.0).contains(m_hoverAt), hover = over && i.click;
        if (over && i.tip.isNotEmpty()) hint = i.tip;
        addText(v, slot++, i.text, i.x, i.y, kAudioPitch, hover || i.lit ? 1.0f : i.click ? 0.8f : 0.66f, i.lit, i.lit ? i.cells : 0, 0, 100000, true);
    }
    for (const auto& [id, box] : card.keys)
        if (box.contains(m_hoverAt)) hint = app->hintFor(id);
    const auto message = app->message();
    double y = l.getBottom() - 53.0;
    for (const auto& s : wrapped(message.isNotEmpty() ? message : hint, int((right - left) / kAudioCell)))
    {
        if (y < l.getBottom() - 18.0) addText(v, slot++, s, left, y, kAudioPitch, message.isNotEmpty() ? 1.0f : 0.5f, false, 0, 0, 100000, true);
        y += 10.5 * kAudioPitch;
    }
}

juce::String PodAudioProcessorEditor::identityOf(const Hit& h)
{
    if (h.what == What::nothing || h.what == What::card) return {};
    return juce::String(int(h.what)) + "|" + juce::String(h.knob) + "|" + h.id + "|" + juce::String(h.item.x, 1) + "|" + juce::String(h.item.y, 1);
}

// A tip comes when the mouse rests on a control, at once when it moves on to the next one, and stays
// away from a control that was just clicked.
void PodAudioProcessorEditor::updateTip(double now)
{
    juce::String id;
    if (m_isDown) m_tipMuted = identityOf(m_down);
    else if (m_hoverAt.x > -1.0e5 && cardName().isEmpty())
        if (const Hit h = hitAt(m_hoverAt); tipFor(h).isNotEmpty()) id = identityOf(h);
    if (id != m_tipId)
    {
        if (m_tipOn) m_tipGone = now;
        m_tipOn = false;
        m_tipId = id;
        m_tipSince = now - m_tipGone < 300.0 ? now - 600.0 : now;
    }
    if (!m_isDown && id != m_tipMuted) m_tipMuted.clear();
    if (!m_tipOn && id.isNotEmpty() && id != m_tipMuted && now - m_tipSince >= 700.0)
    {
        m_tipOn = true;
        m_tipAt = m_hoverAt;
    }
}

void PodAudioProcessorEditor::addTip(std::vector<Drawn>& v)
{
    const juce::String text = tipFor(hitAt(m_hoverAt));
    if (text.isEmpty()) return;
    // The first words, if they are short, stand above the rest: "DRIVE 5.0", "MASTER".
    juce::String head, body = text;
    for (const char* const mark : { ". ", ": " })
        if (const int i = text.indexOf(mark); i > 0 && i <= 24 && (head.isEmpty() || i < head.length()))
        {
            head = text.substring(0, i);
            body = text.substring(i + 2);
        }
    if (head.isNotEmpty()) body = body.substring(0, 1).toUpperCase() + body.substring(1);
    const double pitch = juce::jmax(1.5, 1.3 / m_px), row = 10.5 * pitch, padX = 14.0, padY = 13.0;
    const auto lines = wrapped(body, juce::jmin(40, int(560.0 / (6.0 * pitch))));
    int longest = head.length();
    for (const auto& s : lines) longest = juce::jmax(longest, s.length());
    const int n = lines.size() + (head.isNotEmpty() ? 1 : 0);
    const double w = (longest * 6 - 1) * pitch + 2.0 * padX, h = (n - 1) * row + 7.0 * pitch + 2.0 * padY + (head.isNotEmpty() ? 3.0 : 0.0);
    const auto& win = m_pics->window;
    const double x = juce::jlimit(win.getX() + 10.0, win.getRight() - 10.0 - w, m_tipAt.x + 12.0);
    double y = m_tipAt.y + 24.0;
    if (y + h > win.getY() + unitsHigh() - 10.0) y = m_tipAt.y - 14.0 - h;
    const int wp = juce::roundToInt(w * m_px), hp = juce::roundToInt(h * m_px), m = juce::roundToInt(16.0 * m_px);
    const juce::String name = "tip." + juce::String(wp) + "x" + juce::String(hp);
    auto& glass = m_pieces[name];
    if (!glass.isValid()) glass.img = m_pics->tag(wp, hp, m, m_px);
    v.push_back({ 3000, glass.img, { juce::roundToInt((x - win.getX()) * m_px) - m, juce::roundToInt((y - win.getY()) * m_px) - m } });
    double at = y + padY;
    int slot = 3010;
    if (head.isNotEmpty()) { addText(v, slot++, head.toUpperCase(), x + padX, at, pitch); at += row + 3.0; }
    for (const auto& s : lines) { addText(v, slot++, s, x + padX, at, pitch, head.isNotEmpty() ? 0.68f : 0.9f, false, 0, 0, 100000, true); at += row; }
}

// ---------------------------------------------------------------- the pictures at this size
void PodAudioProcessorEditor::setPixelScale(double s)
{
    m_px = s;
    m_pieces.clear();
    m_texts.clear();
    m_segs.clear();
    m_leds.clear();
    m_halos.clear();
    for (auto& k : m_knobPieces) k = KnobCache();
    m_capAt = -1.0e9;
    m_drawn.clear();
}

const Piece& PodAudioProcessorEditor::piece(const juce::String& name)
{
    auto it = m_pieces.find(name);
    if (it == m_pieces.end()) it = m_pieces.emplace(name, m_pics->piece(name, m_px)).first;
    return it->second;
}

const Piece& PodAudioProcessorEditor::knobPiece(int knob, int frame)
{
    auto& c = m_knobPieces[size_t(knob)];
    auto it = c.frames.find(frame);
    if (it != c.frames.end()) return it->second;
    if (c.order.size() >= 24)                         // a hand's way back and forth; the rest is unpacked again
    {
        c.frames.erase(c.order.front());
        c.order.erase(c.order.begin());
    }
    c.order.push_back(frame);
    return c.frames.emplace(frame, m_pics->knobPiece(m_pics->knobs[size_t(knob)], frame, m_px)).first->second;
}

// A segment of the red display: the lit picture cut along the segment's outline, plus its glow.
const Piece& PodAudioProcessorEditor::segmentPiece(const juce::String& name)
{
    auto it = m_segs.find(name);
    if (it != m_segs.end()) return it->second;
    Piece out;
    const auto poly = m_pics->segments.find(name);
    const auto* e = m_pics->entry("on.seg");
    if (poly != m_pics->segments.end() && e != nullptr)
    {
        const auto lit = m_pics->plane(*e, m_px);
        std::vector<juce::Point<double>> q;
        double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
        for (const auto& p : poly->second)
        {
            q.push_back({ (p.x - m_pics->window.getX()) * m_px, (p.y - m_pics->window.getY()) * m_px });
            x0 = juce::jmin(x0, q.back().x); x1 = juce::jmax(x1, q.back().x);
            y0 = juce::jmin(y0, q.back().y); y1 = juce::jmax(y1, q.back().y);
        }
        const int m = int(std::ceil(7.0 * m_px));
        const int l = int(std::floor(x0)) - m, t = int(std::floor(y0)) - m, w = int(std::ceil(x1)) + m - l, h = int(std::ceil(y1)) + m - t;
        std::vector<float> cover(size_t(w * h), 0.0f);
        auto inside = [&q](double x, double y)
        {
            bool in = false;
            for (size_t i = 0, j = q.size() - 1; i < q.size(); j = i++)
                if ((q[i].y > y) != (q[j].y > y) && x < (q[j].x - q[i].x) * (y - q[i].y) / (q[j].y - q[i].y) + q[i].x) in = !in;
            return in;
        };
        for (int y = m - 1; y <= h - m; ++y)
            for (int x = m - 1; x <= w - m; ++x)
            {
                int n = 0;
                for (int k = 0; k < 64; ++k) n += inside(l + x + (k % 8 + 0.5) / 8.0, t + y + (k / 8 + 0.5) / 8.0) ? 1 : 0;
                cover[size_t(y * w + x)] = float(n) / 64.0f;
            }
        auto glow = cover;
        WindowPictures::blur(glow, w, h, 2.25 * m_px);
        out.pos = { l, t };
        out.img = WindowPictures::makeImage(w, h);
        const juce::Image::BitmapData d(out.img, juce::Image::BitmapData::writeOnly);
        const float halo[3] = { 255.0f, 80.0f, 6.0f }, fill[3] = { 255.0f, 120.0f, 30.0f };
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x)
            {
                const size_t i = size_t(y * w + x);
                const int sx = l + x - lit.x, sy = t + y - lit.y;
                const bool in = sx >= 0 && sy >= 0 && sx < lit.w && sy < lit.h;
                const float c = in ? cover[i] : 0.0f;
                uint8_t v[3];
                for (int k = 0; k < 3; ++k)
                {
                    const float base = in ? lit.rgb[size_t((sy * lit.w + sx) * 3 + k)] * c : 0.0f;
                    v[k] = uint8_t(juce::jlimit(0, 255, juce::roundToInt(base + halo[k] * 0.34f * glow[i] + fill[k] * 0.10f * c)));
                }
                reinterpret_cast<juce::PixelARGB*>(d.getPixelPointer(x, y))->setARGB(uint8_t(juce::roundToInt(c * 255.0f)), v[0], v[1], v[2]);
            }
    }
    return m_segs.emplace(name, out).first->second;
}

// C45: the wide, faint light around the digits, measured in the final render (_tmp/c45/glowfit.py): it
// reaches about 30 units and adds up over the lit segments, so it is made for all of them at once.
const Piece& PodAudioProcessorEditor::haloPiece(uint32_t lit)
{
    auto it = m_halos.find(lit);
    if (it != m_halos.end()) return it->second;
    if (m_halos.size() > 60) m_halos.clear();         // the one on the screen is kept by m_drawn
    constexpr double cell = 2.0, reach = 11.0;
    constexpr float strength = 2.0f, colour[3] = { 100.0f, 34.0f, 2.0f };   // twice the render: with few segments lit it was hardly seen
    const UnitBox area(236.0, 262.0, 214.0, 142.0);
    const int cw = int(area.getWidth() / cell), ch = int(area.getHeight() / cell);
    if (m_haloOf.empty())
        for (int i = 0; i < 24; ++i)
        {
            std::vector<float> v(size_t(cw * ch), 0.0f);
            const juce::String name = juce::String(i / 8) + (i % 8 == 7 ? juce::String("dp") : juce::String::charToString(juce::juce_wchar('a' + i % 8)));
            if (const auto s = m_pics->segments.find(name); s != m_pics->segments.end())
            {
                juce::Path p;
                bool first = true;
                for (const auto& q : s->second)
                {
                    const auto at = ((q - area.getPosition()) / cell).toFloat();
                    if (std::exchange(first, false)) p.startNewSubPath(at); else p.lineTo(at);
                }
                p.closeSubPath();
                const auto b = p.getBounds().getSmallestIntegerContainer().getIntersection({ 0, 0, cw, ch });
                for (int y = b.getY(); y < b.getBottom(); ++y)
                    for (int x = b.getX(); x < b.getRight(); ++x)
                        for (int k = 0; k < 64; ++k)
                            if (p.contains(float(x) + (float(k % 8) + 0.5f) / 8.0f, float(y) + (float(k / 8) + 0.5f) / 8.0f)) v[size_t(y * cw + x)] += 1.0f / 64.0f;
                WindowPictures::blur(v, cw, ch, reach / cell);
            }
            m_haloOf.push_back(std::move(v));
        }
    std::vector<float> sum(size_t(cw * ch), 0.0f);
    for (int i = 0; i < 24; ++i)
        if ((lit >> i & 1u) != 0)
            for (size_t k = 0; k < sum.size(); ++k) sum[k] += m_haloOf[size_t(i)][k];
    Piece out;
    out.pos = { juce::roundToInt((area.getX() - m_pics->window.getX()) * m_px), juce::roundToInt((area.getY() - m_pics->window.getY()) * m_px) };
    out.img = WindowPictures::makeImage(juce::roundToInt(area.getWidth() * m_px), juce::roundToInt(area.getHeight() * m_px));
    const juce::Image::BitmapData d(out.img, juce::Image::BitmapData::writeOnly);
    juce::Random grain(1);                            // hides the steps of so faint a slope
    for (int y = 0; y < d.height; ++y)
        for (int x = 0; x < d.width; ++x)
        {
            const float gx = juce::jlimit(0.0f, float(cw) - 1.001f, float((x + 0.5) / m_px / cell - 0.5));
            const float gy = juce::jlimit(0.0f, float(ch) - 1.001f, float((y + 0.5) / m_px / cell - 0.5));
            const int ix = int(gx), iy = int(gy);
            const float fx = gx - float(ix), fy = gy - float(iy);
            const float* s = sum.data() + iy * cw + ix;
            const float v = strength * ((s[0] * (1.0f - fx) + s[1] * fx) * (1.0f - fy) + (s[cw] * (1.0f - fx) + s[cw + 1] * fx) * fy);
            const float n = grain.nextFloat();
            auto b = [&](int k) { return uint8_t(juce::jlimit(0, 255, int(colour[k] * v + n))); };
            const bool none = colour[0] * v < 0.25f;
            reinterpret_cast<juce::PixelARGB*>(d.getPixelPointer(x, y))->setARGB(0, none ? uint8_t(0) : b(0), none ? uint8_t(0) : b(1), none ? uint8_t(0) : b(2));
        }
    return m_halos.emplace(lit, out).first->second;
}

const Piece& PodAudioProcessorEditor::meterPiece(int led)
{
    auto it = m_leds.find(led);
    if (it != m_leds.end()) return it->second;
    Piece out;
    if (const auto* e = m_pics->entry("on.meter"))
    {
        auto p = m_pics->plane(*e, m_px);
        const double x0 = (m_pics->meterX0 + (led - 0.5) * m_pics->meterPitch - m_pics->window.getX()) * m_px;
        const double x1 = x0 + m_pics->meterPitch * m_px;
        WindowPictures::Plane c;
        c.size(int(std::floor(x0)), p.y, int(std::ceil(x1)) - int(std::floor(x0)), p.h);
        for (int y = 0; y < c.h; ++y)
            for (int x = 0; x < c.w; ++x)
            {
                const int sx = c.x + x - p.x;
                if (sx < 0 || sx >= p.w) continue;
                const double part = juce::jmin(x1, double(c.x + x + 1)) - juce::jmax(x0, double(c.x + x));
                for (int k = 0; k < 3; ++k) c.rgb[size_t((y * c.w + x) * 3 + k)] = p.rgb[size_t((y * p.w + sx) * 3 + k)];
                c.a[size_t(y * c.w + x)] = p.a[size_t(y * p.w + sx)] * float(juce::jlimit(0.0, 1.0, part));
            }
        out = WindowPictures::toPiece(c);
    }
    return m_leds.emplace(led, out).first->second;
}

// The fader's cap carries a bit of the slot with it: it is never drawn past the slot's ends, nor over
// the display beside it.
Piece PodAudioProcessorEditor::makeCap(double units) const
{
    const auto& g = *m_pics;
    const auto* e = g.entry("fcap");
    if (e == nullptr) return {};
    auto p = g.plane(*e, m_px, { units, 0.0 });
    const auto src = p;
    const double slotL = g.capCentre.x - g.capTravel / 2.0 - 2.5, slotR = g.capCentre.x + g.capTravel / 2.0 + 2.0;
    const double right = g.lcds.at("master").getX() - 5.0;
    const int below = juce::jlimit(0, juce::jmax(0, p.h - 1), int(std::floor((-19.5 - g.window.getY()) * m_px)) - p.y);
    for (int y = 0; y < p.h; ++y)
        for (int x = 0; x < p.w; ++x)
        {
            const double ux = (p.x + x + 0.5) / m_px + g.window.getX(), uy = (p.y + y + 0.5) / m_px + g.window.getY();
            const size_t i = size_t(y * p.w + x), j = size_t(below * p.w + x);
            const bool slotRow = uy >= -28.0 && uy < -21.0;
            if (ux >= right) p.a[i] = 0.0f;
            else if (slotRow && ux < slotL) p.a[i] = 0.0f;
            else if (slotRow && ux >= slotR)           // the shadow beside the slot: taken from the row under it
            {
                p.a[i] = src.a[j];
                for (size_t k = 0; k < 3; ++k) p.rgb[i * 3 + k] = src.rgb[j * 3 + k];
            }
        }
    return WindowPictures::toPiece(p);
}

// Text of the dot-matrix displays, made once per text and kept. Light on a dark display is added to
// it; a lit block with dark letters covers it.
const Piece& PodAudioProcessorEditor::textPiece(const juce::String& s, double pitch, float alpha, bool inverse,
                                                int cells, int off, int cols, bool small)
{
    const juce::String id = s + "|" + juce::String(pitch, 2) + "|" + juce::String(alpha, 2) + "|" + juce::String(int(inverse)) +
                            "|" + juce::String(cells) + "|" + juce::String(off) + "|" + juce::String(cols) + (small ? "|a" : "|A");
    auto it = m_texts.find(id);
    if (it != m_texts.end()) return it->second;
    if (m_texts.size() > 500) m_texts.clear();        // images still on the screen are kept by m_drawn

    const int n = cells > 0 ? cells : s.length();
    const double p = pitch * m_px, dot = inverse ? p : p * 0.8;
    const int m = int(std::ceil(6.0 * m_px));
    const int w = int(std::ceil((juce::jmin(juce::jmax(n, s.length()) * 6, cols) + 2) * p)) + 2 * m, h = int(std::ceil(9.0 * p)) + 2 * m;
    std::vector<float> ink(size_t(w * h), 0.0f), block;
    auto rect = [w, h](std::vector<float>& v, double x0, double y0, double x1, double y1)
    {
        for (int y = juce::jmax(0, int(std::floor(y0))); y < juce::jmin(h, int(std::ceil(y1))); ++y)
            for (int x = juce::jmax(0, int(std::floor(x0))); x < juce::jmin(w, int(std::ceil(x1))); ++x)
            {
                const double cx = juce::jmin(x1, double(x + 1)) - juce::jmax(x0, double(x));
                const double cy = juce::jmin(y1, double(y + 1)) - juce::jmax(y0, double(y));
                auto& c = v[size_t(y * w + x)];
                c = juce::jmin(1.0f, c + float(cx * cy));
            }
    };
    const juce::String up = small ? s : s.toUpperCase();
    for (int i = 0; i < up.length(); ++i)
        if (up[i] > 126)                              // a letter of a file name that the matrix does not have
        {
            const int cw = juce::jmax(1, juce::roundToInt(5.6 * p)), ch = juce::jmax(1, juce::roundToInt(9.0 * p));
            juce::Image one(juce::Image::ARGB, cw, ch, true, juce::SoftwareImageType());
            {
                juce::Graphics g(one);
                g.setColour(juce::Colours::white);
                g.setFont(juce::Font(juce::FontOptions(juce::Font::getDefaultMonospacedFontName(), float(9.6 * p), juce::Font::bold)));
                g.drawFittedText(juce::String::charToString(up[i]), 0, 0, cw, ch, juce::Justification::centred, 1, 0.3f);
            }
            const int left = juce::roundToInt(m + (i * 6 - off) * p), top = juce::roundToInt(m - 1.0 * p);
            for (int y = 0; y < ch; ++y)
                for (int x = 0; x < cw; ++x)
                    if (left + x >= 0 && left + x < w && top + y >= 0 && top + y < h && i * 6 - off < cols)
                        ink[size_t((top + y) * w + left + x)] = one.getPixelAt(x, y).getFloatAlpha();
        }
        else for (int k = 0; k < 5; ++k)
        {
            const int col = i * 6 + k - off;
            if (col < 0 || col >= cols) continue;
            const int bits = small ? smallColumn(up[i], k) : glyphColumn(up[i], k);
            for (int r = 0; r < 9; ++r)
                if ((bits >> r & 1) != 0) rect(ink, m + col * p, m + r * p, m + col * p + dot, m + r * p + dot);
        }
    Piece out;
    out.pos = { -m, -m };
    out.img = WindowPictures::makeImage(w, h);
    if (inverse)
    {
        block.assign(ink.size(), 0.0f);
        rect(block, m - p * 1.4, m - p * 1.2, m - p * 1.4 + (n * 6 + 1.6) * p, m - p * 1.2 + p * 9.2);
    }
    auto glow = inverse ? block : ink;
    WindowPictures::blur(glow, w, h, m_px);
    const juce::Image::BitmapData d(out.img, juce::Image::BitmapData::writeOnly);
    const float dark[3] = { 28.0f, 13.0f, 2.0f };
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
        {
            const size_t i = size_t(y * w + x);
            float a = 0.0f, v[3];
            if (inverse)
            {
                const float ga = 0.46f * glow[i], ba = 0.92f * block[i], la = ink[i];
                for (int k = 0; k < 3; ++k) v[k] = ((kGlow[k] * ga) * (1.0f - ba) + kAmber[k] * ba) * (1.0f - la) + dark[k] * la;
                a = 1.0f - (1.0f - ga) * (1.0f - ba) * (1.0f - la);
            }
            else
                for (int k = 0; k < 3; ++k)
                    v[k] = kAmber[k] * alpha * ink[i] + kGlow[k] * 0.55f * alpha * alpha * glow[i] * (1.0f - alpha * ink[i]);
            auto b = [](float f) { return uint8_t(juce::jlimit(0, 255, juce::roundToInt(f))); };
            const uint8_t aa = b(a * 255.0f);
            auto lim = [&](float f) { return inverse ? juce::jmin(aa, b(f)) : b(f); };
            reinterpret_cast<juce::PixelARGB*>(d.getPixelPointer(x, y))->setARGB(aa, lim(v[0]), lim(v[1]), lim(v[2]));
        }
    return m_texts.emplace(id, out).first->second;
}

void PodAudioProcessorEditor::addText(std::vector<Drawn>& v, int slot, const juce::String& s, double x, double y, double pitch,
                                      float alpha, bool inverse, int cells, int off, int cols, bool small)
{
    if (s.isEmpty()) return;
    const Piece& t = textPiece(s, pitch, alpha, inverse, cells, off, cols, small);
    v.push_back({ slot, t.img, t.pos + juce::Point<int>(juce::roundToInt((x - m_pics->window.getX()) * m_px),
                                                        juce::roundToInt((y - m_pics->window.getY()) * m_px)) });
}

void PodAudioProcessorEditor::addCentred(std::vector<Drawn>& v, int slot, const juce::String& s, const UnitBox& b,
                                         double pitch, float alpha)
{
    addText(v, slot, s, b.getX() + (b.getWidth() - (s.length() * 6 - 1) * pitch) / 2.0, b.getY() + (b.getHeight() - 7.0 * pitch) / 2.0,
            pitch, alpha);
}

// A name that is too long slides sideways, dot by dot: it waits, slides to its end, waits, slides back.
int PodAudioProcessorEditor::slideOffset(const juce::String& s, int cols, double now)
{
    if (m_slideText != s) { m_slideText = s; m_slideFrom = now; }
    const int over = s.length() * 6 - 1 - cols;
    if (over <= 0) return 0;
    const double wait = 1300.0, dot = 90.0, run = over * dot, t = std::fmod(now - m_slideFrom, 2.0 * (wait + run));
    if (t < wait) return 0;
    if (t < wait + run) return int((t - wait) / dot) + 1;
    if (t < 2.0 * wait + run) return over;
    return juce::jmax(0, over - 1 - int((t - 2.0 * wait - run) / dot));
}

// ---------------------------------------------------------------- the list of what is on the screen
std::vector<PodAudioProcessorEditor::Drawn> PodAudioProcessorEditor::build()
{
    std::vector<Drawn> v;
    const auto& g = *m_pics;
    if (!g.ok() || m_px <= 0.0) return v;
    const double now = nowMs();
    const int floorPx = m_panelOpen ? INT_MAX : juce::roundToInt((g.panelTop - g.window.getY()) * m_px);
    auto add = [&](int slot, const Piece& p) { if (p.isValid() && p.pos.y < floorPx) v.push_back({ slot, p.img, p.pos }); };

    add(100, piece("air" + juce::String(juce::jlimit(0, 4, juce::roundToInt(m_airNow)))));
    for (int i = 0; i < int(g.knobs.size()); ++i)
        if (m_panelOpen || g.knobs[size_t(i)].centre.y < g.panelTop)
        {
            const int n = int(g.knobs[size_t(i)].frames.size());
            int f = juce::roundToInt(m_knobNow[size_t(i)]);
            f = g.knobs[size_t(i)].selector ? ((f % n) + n) % n : juce::jlimit(0, n - 1, f);
            add(200 + i, knobPiece(i, f));
        }
    int k = 0;
    for (const auto& [id, box] : g.keys)
    {
        ++k;
        if (!m_panelOpen && box.getY() > g.panelTop) continue;
        const bool down = m_isDown && m_down.what == What::key && m_down.id == id && g.entry("press." + id) != nullptr;
        if (const auto* b = podscheme::beanButton(id))
        {
            const bool lit = (m_status.leds >> b->led & 1u) != 0 || (b->index == 0 && m_hold);
            const bool pressed = down || (m_buttonsLatched >> b->index & 1) != 0;
            if (pressed) add(300 + k, piece((lit ? "presslit." : "press.") + id));
            else if (lit) add(300 + k, piece("on." + id));
        }
        else if (down)
            add(300 + k, piece("press." + id));
    }
    const std::pair<const char*, bool> lamps[8] = {
        { "k_hold", m_hold }, { "k_ab", m_proc.compareSlot() == 1 }, { "k_panel", m_panelOpen },
        { "k_presets", m_page == Page::presets }, { "k_amp", m_page == Page::amp }, { "k_cab", m_page == Page::cab },
        { "k_fx", m_page == Page::fx }, { "k_setup", m_page == Page::setup } };
    for (int i = 0; i < 8; ++i)
        if (lamps[i].second) add(400 + i, piece(juce::String("on.") + lamps[i].first));
    const char* const rockers[3] = { "boost", "pres", "vboost" };
    if (m_panelOpen)
        for (int i = 0; i < 3; ++i)
            if (const int f = juce::roundToInt(m_rocker[i]); f > 0) add(500 + i, piece("t" + juce::String(f) + "." + rockers[i]));
    for (int i = 0; i < 12; ++i)
        if (i < 11 ? m_level >= kMeterDb[i] : now < m_clipUntil) add(600 + i, meterPiece(i));
    {
        const double travel = g.capTravel - 16.0, at = (juce::jlimit(-48.0, 12.0, get(pMaster)) + 48.0) / 60.0 * travel - travel / 2.0;
        if (at != m_capAt) { m_cap = makeCap(at); m_capAt = at; }
        add(700, m_cap);
    }
    const uint32_t lit = uint32_t(m_status.segments[0]) | uint32_t(m_status.segments[1]) << 8 | uint32_t(m_status.segments[2]) << 16;
    if (lit != 0) add(790, haloPiece(lit));
    for (int i = 0; i < 3; ++i)
        for (int b = 0; b < 8; ++b)
            if ((m_status.segments[i] >> b & 1) != 0)
                add(800 + i * 8 + b, segmentPiece(juce::String(i) + (b == 7 ? juce::String("dp") : juce::String::charToString(juce::juce_wchar('a' + b)))));

    // ---- the displays of the bar and of the panel ----
    const auto& lcd = g.lcds;
    {
        const auto& b = lcd.at("preset");
        const double y = b.getY() + (b.getHeight() - 14.0) / 2.0, x = b.getX() + 6.0;
        juce::String plain;
        if (now < m_noteUntil) plain = m_note;
        else if (!m_status.haveFirmware) plain = "No firmware";
        else if (m_status.fatal) plain = "Error";
        else if (!m_status.running) plain = "Waiting";
        else if (m_status.muted) plain = "Starting...";
        if (plain.isNotEmpty())
        {
            addText(v, 900, plain.substring(0, 14), x, y, 2.0);
            m_slideText.clear();
        }
        else
        {
            const juce::String name = ampName();
            addText(v, 900, programName(), x, y, 2.0);
            addText(v, 901, name, x + 36.0, y, 2.0, 1.0f, false, 0, slideOffset(name, 65, now), 65);
        }
    }
    addCentred(v, 910, signedText(get(pLevel)), lcd.at("level"), 1.5);
    addCentred(v, 911, get(pMaster) <= -47.95 ? juce::String("-inf") : signedText(get(pMaster)), lcd.at("master"), 1.5);
    if (m_panelOpen)
    {
        const std::pair<const char*, P> tens[4] = { { "v_fdbk", pFdbk }, { "v_dlvl", pDlvl }, { "v_speed", pSpeed }, { "v_decay", pDecay } };
        for (int i = 0; i < 4; ++i) addCentred(v, 920 + i, juce::String(get(tens[i].second), 1), lcd.at(tens[i].first), 1.5);
        const std::pair<const char*, P> sw[3] = { { "v_boost", pBoost }, { "v_pres", pPres }, { "v_vboost", pVBoost } };
        for (int i = 0; i < 3; ++i) addCentred(v, 930 + i, on(sw[i].second) ? "ON" : "OFF", lcd.at(sw[i].first), 1.5, on(sw[i].second) ? 1.0f : 0.45f);
        addCentred(v, 940, juce::String(juce::roundToInt(get(pRef))), lcd.at("v_ref"), 1.5, tunerOn() ? 1.0f : 0.45f);
        int i = 0;
        for (const auto& item : pageItems())
        {
            const bool hover = (item.click || item.value != pNone) && UnitBox(item.x - 2.0, item.y - 1.7, item.w, 13.9).contains(m_hoverAt);
            addText(v, 1000 + i++, item.text, item.x, item.y, 1.5, hover ? 1.0f : item.alpha, item.lit, item.lit ? item.cells : 0);
        }
    }
    if (const auto card = cardName(); card.isNotEmpty()) addCard(v, card);
    else if (m_tipOn) addTip(v);
    return v;
}

void PodAudioProcessorEditor::refresh()
{
    if (m_px <= 0.0) return;
    auto next = build();
    auto dirty = [this](const Drawn& d)
    {
        repaint((d.bounds().toFloat() / m_display).getSmallestIntegerContainer().expanded(1));
    };
    // both lists are in slot order
    size_t i = 0, j = 0;
    while (i < m_drawn.size() || j < next.size())
    {
        if (j >= next.size() || (i < m_drawn.size() && m_drawn[i].slot < next[j].slot)) dirty(m_drawn[i++]);
        else if (i >= m_drawn.size() || next[j].slot < m_drawn[i].slot) dirty(next[j++]);
        else
        {
            if (m_drawn[i].pos != next[j].pos || m_drawn[i].img.getPixelData() != next[j].img.getPixelData())
            {
                dirty(m_drawn[i]);
                dirty(next[j]);
            }
            ++i;
            ++j;
        }
    }
    m_drawn = std::move(next);
    if (const bool plate = plateShown(); plate != m_plateTold)
    {
        m_plateTold = plate;
        if (onPlate) onPlate();
    }
}

void PodAudioProcessorEditor::paint(juce::Graphics& g)
{
    auto body = [&] { paintWindow(g); };
    crash::guarded("drawing the window", body);
}

void PodAudioProcessorEditor::paintWindow(juce::Graphics& g)
{
    const double t0 = nowMs();                        // C33 Step 3
    if (!m_pics->ok())
    {
        g.fillAll(juce::Colour(0xff1b1d21));
        g.setColour(juce::Colours::white);
        g.drawText("The window's pictures are missing from this build.", getLocalBounds(), juce::Justification::centred);
        return;
    }
    const float display = juce::jmax(0.1f, g.getInternalContext().getPhysicalPixelScaleFactor());
    const double want = double(getWidth()) * double(display) / m_pics->window.getWidth();
    // While the window is being dragged to another size the pictures at hand are stretched; they are
    // made anew once it stands still (tick()).
    const bool still = t0 - m_resizedMs > 150.0;
    if (m_px <= 0.0 || (still && std::abs(want - m_px) > 1.0e-9))
    {
        setPixelScale(want);
        m_drawn = build();
    }
    m_display = display;
    const double f = want / m_px;
    g.addTransform(juce::AffineTransform::scale(float(f / double(display))));
    if (std::abs(f - 1.0) > 1.0e-6) g.setImageResamplingQuality(juce::Graphics::mediumResamplingQuality);
    const auto clip = g.getClipBounds();
    const juce::Image& base = piece("base").img;
    if (m_panelOpen)
        g.drawImageAt(base, 0, 0);
    else
    {
        const int cut = juce::roundToInt((m_pics->panelTop - m_pics->window.getY()) * m_px);
        const int rim = juce::roundToInt(m_pics->rim * m_px) + 1;
        g.drawImage(base, 0, 0, base.getWidth(), cut, 0, 0, base.getWidth(), cut);
        g.drawImage(base, 0, cut, base.getWidth(), rim, 0, base.getHeight() - rim, base.getWidth(), rim);
    }
    for (const auto& d : m_drawn)
        if (d.bounds().intersects(clip)) g.drawImageAt(d.img, d.pos.x, d.pos.y);
    const double ms = nowMs() - t0;
    ++m_paintCount;
    m_paintSumMs += ms;
    m_paintMaxMs = juce::jmax(m_paintMaxMs, ms);
}

void PodAudioProcessorEditor::resized()
{
    m_resizedMs = nowMs();
}

// ---------------------------------------------------------------- the timer
void PodAudioProcessorEditor::timerCallback()
{
    auto body = [this] { tick(); };
    crash::guarded("the window's timer", body);
}

void PodAudioProcessorEditor::animate(double dt)
{
    for (int i = 0; i < int(m_knobNow.size()); ++i)
    {
        auto& at = m_knobNow[size_t(i)];
        const double to = frameOf(i);
        const bool selector = m_pics->knobs[size_t(i)].selector;
        const bool inHand = m_isDown && m_down.what == What::knob && m_down.knob == i;
        if (m_firstLook || (inHand && !selector)) { at = to; continue; }
        if (selector)                                 // clicks through its positions, the shorter way
        {
            auto& t = m_knobClick[size_t(i)];
            t += dt;
            if (at == to) t = 0.0;
            else if (t >= 28.0)
            {
                t = 0.0;
                const double way = std::fmod(to - at + 24.0, 16.0) - 8.0;
                at = std::fmod(at + (way < 0.0 ? -1.0 : 1.0) + 16.0, 16.0);
            }
        }
        else                                          // swings to its place
            at = std::abs(to - at) < 0.3 ? to : at + (to - at) * (1.0 - std::exp(-dt / 55.0));
    }
    auto step = [&](double& at, double to)
    {
        if (m_firstLook) at = to;
        else at += juce::jlimit(-dt / 16.0, dt / 16.0, to - at);
    };
    step(m_rocker[0], on(pBoost) ? 4.0 : 0.0);
    step(m_rocker[1], on(pPres) ? 4.0 : 0.0);
    step(m_rocker[2], on(pVBoost) ? 4.0 : 0.0);
    step(m_airNow, on(pAir) ? 0.0 : 4.0);             // the first picture is DIRECT
    m_firstLook = false;
}

void PodAudioProcessorEditor::tick()
{
    const double now = nowMs(), dt = m_lastTickMs > 0.0 ? now - m_lastTickMs : 16.0;
    // C33 Step 3: every 10 s, the longest timer gap and the mean/longest paint time.
    if (m_lastTickMs > 0.0) m_timerGapMaxMs = juce::jmax(m_timerGapMaxMs, dt);
    m_lastTickMs = now;
    if (m_statsStartMs <= 0.0) m_statsStartMs = now;
    if (now - m_statsStartMs >= 10000.0)
    {
        m_proc.logWindowStats(m_timerGapMaxMs, m_paintSumMs / double(juce::jmax(1, m_paintCount)), m_paintMaxMs);
        m_statsStartMs = now;
        m_timerGapMaxMs = m_paintSumMs = m_paintMaxMs = 0.0;
        m_paintCount = 0;
    }
    if (++m_ticks % 2 == 1)                           // 30 times a second is enough for the POD's lamps
    {
        m_status = m_proc.uiStatus();
        // Option C12: the latency setting is applied here, on the message thread.
        m_proc.applyLatencySetting();
        uint32_t seq = 0;
        const juce::String note = m_proc.windowNote(seq);
        if (seq != m_noteSeq) { m_noteSeq = seq; say(note); }
    }
    const float peak = m_proc.takeInputPeak();
    const double db = 20.0 * std::log10(juce::jmax(1.0e-5, double(peak))) + get(pLevel);
    m_level = juce::jmax(db, m_level - 0.030 * juce::jmin(dt, 200.0));
    if (db >= -0.05 || (m_status.segments[0] & 0x80) != 0) m_clipUntil = now + 120.0;

    if (!m_pics->ok()) return;
    animate(juce::jmin(dt, 100.0));
    updateTip(now);
    if (m_px > 0.0 && now - m_resizedMs > 150.0 &&
        std::abs(double(getWidth()) * double(m_display) / m_pics->window.getWidth() - m_px) > 1.0e-9)
        repaint();                                    // the new size: the pictures are made in paint()
    else
        refresh();
    // Option C12: the off-screen check, once, a few ticks in (by then the host has laid us out).
    if (m_snapshotDir != juce::File() && !m_snapshotDone && ++m_snapshotTicks >= 6)
    {
        m_snapshotDone = true;
        writeSnapshotReport(m_snapshotDir);
    }
}

// ---------------------------------------------------------------- the tests' side
void PodAudioProcessorEditor::writePicture(const juce::File& png)
{
    m_resizedMs = -1.0e9;
    m_firstLook = true;
    animate(0.0);
    if (m_px > 0.0) m_drawn = build();
    const juce::Image img = createComponentSnapshot(getLocalBounds(), false, 1.0f);
    png.deleteFile();
    if (juce::FileOutputStream os(png); os.openedOk()) juce::PNGImageFormat().writeImageToStream(img, os);
}

// Every control inside the window, no two under the same point, every text plain ASCII; and pictures.
void PodAudioProcessorEditor::writeSnapshotReport(const juce::File& dir)
{
    dir.createDirectory();
    juce::StringArray rep;
    rep.add("# the window, checked off-screen");
    bool ok = m_pics->ok();
    rep.add(juce::String("pictures: ") + (ok ? "PASS" : "FAIL"));
    const int w = getWidth(), h = getHeight();
    if (ok)
    {
        const auto& g = *m_pics;
        for (const Page page : { Page::presets, Page::amp, Page::cab, Page::fx, Page::setup })
        {
            m_page = page;
            std::vector<std::pair<juce::String, UnitBox>> boxes;
            for (const auto& k : g.knobs)
                boxes.push_back({ "knob " + k.id, UnitBox(k.centre.x, k.centre.y, 0.0, 0.0).expanded(k.radius * 0.7071) });
            for (const auto& [id, b] : g.keys) boxes.push_back({ "key " + id, handOf(id, b) });
            for (const auto& [id, b] : g.rockers) boxes.push_back({ "switch " + id, b });
            boxes.push_back({ "level", g.lcds.at("level") });
            boxes.push_back({ "preset", g.lcds.at("preset") });
            boxes.push_back({ "fader", UnitBox(g.capCentre.x - g.capTravel / 2, g.capCentre.y - 15, g.capTravel, 30) });
            boxes.push_back({ "DIRECT/AMP", g.air });
            const UnitBox list = g.lcds.at("list");
            bool textOk = true;
            for (const auto& i : pageItems())
            {
                const UnitBox b(i.x, i.y, i.w - 3.0, 10.5);
                if (!list.contains(b)) { textOk = false; rep.add("  \"" + i.text + "\" leaves the display | FAIL"); }
                for (int c = 0; c < i.text.length(); ++c)
                    if (i.text[c] < 32 || i.text[c] > 126) { textOk = false; rep.add("  \"" + i.text + "\" is not ASCII | FAIL"); }
                if (i.click || i.value != pNone) boxes.push_back({ "\"" + i.text + "\"", b });
            }
            int overlaps = 0;
            bool inside = true;
            for (size_t a = 0; a < boxes.size(); ++a)
            {
                if (!g.window.contains(boxes[a].second)) { inside = false; rep.add("  " + boxes[a].first + " is outside | FAIL"); }
                for (size_t b = a + 1; b < boxes.size(); ++b)
                    if (boxes[a].second.intersects(boxes[b].second)) { ++overlaps; rep.add("  " + boxes[a].first + " overlaps " + boxes[b].first); }
            }
            const bool pass = overlaps == 0 && inside && textOk;
            ok = ok && pass;
            rep.add("page " + juce::String(int(page)) + ": " + juce::String(int(boxes.size())) + " controls, " + juce::String(overlaps) +
                    " overlapping pairs -> " + (pass ? "PASS" : "FAIL"));
        }
        m_page = Page::amp;
        // C45: every line of every plate stands on its display, clear of the edge
        auto cardFits = [&](const juce::String& name, const juce::String& what)
        {
            std::vector<Drawn> v;
            addCard(v, name);
            const UnitBox lcd = g.cards.at(name).lcd.reduced(12.0);
            bool fits = !m_cardText.empty();
            for (const auto& t : m_cardText)
                if (!lcd.contains(UnitBox(t.x, t.y, (t.text.length() * 6 - 1) * t.pitch, 9.0 * t.pitch)))
                    { fits = false; rep.add("  \"" + t.text + "\" leaves the display | FAIL"); }
            ok = ok && fits;
            rep.add(what + ": " + juce::String(int(m_cardText.size())) + " lines -> " + (fits ? "PASS" : "FAIL"));
        };
        const int helpWas = m_helpPage;
        for (m_helpPage = 0; m_helpPage < int(helpPages().size()); ++m_helpPage) cardFits("help", "help page " + juce::String(m_helpPage + 1));
        m_helpPage = helpWas;
        if (const auto card = cardName(); card.isNotEmpty()) cardFits(card, "message \"" + m_status.problemTitle + "\"");
    }
    const std::pair<const char*, double> sizes[2] = { { "default", 1.0 }, { "large", 1.25 } };
    for (const auto& [name, k] : sizes)
    {
        setSize(juce::roundToInt(w * k), juce::roundToInt(h * k));
        writePicture(dir.getChildFile(juce::String("editor_") + name + ".png"));
        rep.add(juce::String("size ") + name + ": " + juce::String(getWidth()) + "x" + juce::String(getHeight()));
    }
    setSize(w, h);
    rep.add(ok ? "GUI CHECK: ALL PASS" : "GUI CHECK: FAILURES PRESENT");
    dir.getChildFile("gui.txt").replaceWithText(rep.joinIntoString("\n") + "\n");
}

void PodAudioProcessorEditor::testMouse(int op, double x, double y, int mods)
{
    int flags = 0;
    if ((mods & 1) != 0) flags |= juce::ModifierKeys::shiftModifier;
    if ((mods & 2) != 0) flags |= juce::ModifierKeys::ctrlModifier;
    flags |= (mods & 4) != 0 ? juce::ModifierKeys::rightButtonModifier : juce::ModifierKeys::leftButtonModifier;
    const juce::ModifierKeys m(flags);
    const UnitPoint u(x, y);
    if (op == 0) press(u, m);
    else if (op == 1) { drag(u, m); refresh(); }
    else if (op == 2) release(u);
    else if (op == 3) doubleClick(u);
    else if (op == 4) wheel(u, mods >= 16 ? -1.0 : 1.0, juce::ModifierKeys(flags & ~juce::ModifierKeys::leftButtonModifier));
    else if (op == 9)
    {
        m_hoverAt = u;
        m_tipMuted.clear();
        updateTip(nowMs());
        updateTip(nowMs() + 800.0);
        refresh();
    }
    else if (op == 8)
        juce::File(juce::SystemStats::getEnvironmentVariable("LABEAN_PICTURES", {})).getChildFile("lamps.txt")
            .replaceWithText(juce::String::toHexString(int(m_status.leds)));
    else if (op == 5)
        writePicture(juce::File(juce::SystemStats::getEnvironmentVariable("LABEAN_PICTURES", {}))
                         .getChildFile("window_" + juce::String(juce::roundToInt(x)) + ".png"));
}

namespace
{
// the cells of the window before C44: the nine HOLD functions, then the Advanced row
enum { cBoost, cFdbk, cDlvl, cPres, cVBoost, cDecay, cSpeed, cBank, cCab, cRef, cGateThr, cGateDec, cRevType, cRoom };
}

void PodAudioProcessorEditor::testToggleCell(int cell)
{
    if (cell == cBank)
    {
        m_page = Page::amp;
        for (const auto& i : pageItems())
            if (i.text == (on(pHi) ? " 1-16 " : " 17-32 ")) { press({ i.x + 4.0, i.y + 4.0 }, juce::ModifierKeys::leftButtonModifier); release({}); return; }
    }
    const char* const id = cell == cBoost ? "boost" : cell == cPres ? "pres" : cell == cVBoost ? "vboost" : nullptr;
    if (id == nullptr || !m_pics->ok()) return;
    press(m_pics->rockers.at(id).getCentre(), juce::ModifierKeys::leftButtonModifier);
    release({});
}

void PodAudioProcessorEditor::testComboCell(int cell)
{
    if (cell != cRevType) return;
    m_page = Page::setup;
    for (const auto& i : pageItems())
        if (i.text.startsWith("Reverb")) { press({ i.x + 4.0, i.y + 4.0 }, juce::ModifierKeys::leftButtonModifier); release({}); return; }
}

void PodAudioProcessorEditor::testSliderCell(int cell, double value)
{
    static const std::map<int, const char*> knobs { { cFdbk, "fdbk" }, { cDlvl, "dlvl" }, { cSpeed, "speed" }, { cDecay, "decay" } };
    const auto it = knobs.find(cell);
    if (it == knobs.end()) return;
    for (size_t i = 0; i < m_pics->knobs.size(); ++i)
        if (m_pics->knobs[i].id == it->second)
        {
            const auto c = m_pics->knobs[i].centre;
            const double pointsPerUnit = double(getWidth()) / m_pics->window.getWidth();
            press(c, juce::ModifierKeys::leftButtonModifier);
            drag({ c.x, c.y - (value - get(mainOf(int(i)))) * kDragPerUnit / pointsPerUnit }, juce::ModifierKeys::leftButtonModifier);
            release(c);
        }
}

} // namespace podscheme
