// C44: the plugin's window: the user's rendered bean with the bar above it and the panel below it.
//
// The bean is the instrument (design/REDESIGN_PLAN.md section 0): every control of the POD stands at its
// real place and works the real, emulated POD. What the plugin adds is in the bar and in the panel.
// The look and the behaviour come from design/sketches/la_bean_window_v8.html; the pictures are in
// Assets/window.pak (PodWindowPictures.h).
//
// Everything is laid out in the renders' units (x -126..1126, y -80..864; the bean's own frame is
// 0..1000 x 0..673) and scaled as a whole. The window is drawn as a list of pieces; a tick of the
// timer builds the list again and repaints only the pieces that changed.
#pragma once

#include <juce_audio_processors/juce_audio_processors.h>
#include <array>
#include <atomic>
#include <map>
#include <memory>
#include <vector>

#include "PodAppHost.h"
#include "PodAudioProcessor.h"
#include "PodWindowPictures.h"

namespace podscheme
{

class PodAudioProcessorEditor : public juce::AudioProcessorEditor,
                                private juce::Timer
{
public:
    explicit PodAudioProcessorEditor(PodAudioProcessor&);
    ~PodAudioProcessorEditor() override;

    void paint(juce::Graphics&) override;
    void resized() override;

    void mouseDown(const juce::MouseEvent&) override;
    void mouseDrag(const juce::MouseEvent&) override;
    void mouseUp(const juce::MouseEvent&) override;
    void mouseMove(const juce::MouseEvent&) override;
    void mouseExit(const juce::MouseEvent&) override;
    void mouseDoubleClick(const juce::MouseEvent&) override;
    void mouseWheelMove(const juce::MouseEvent&, const juce::MouseWheelDetails&) override;

    // C53, for the standalone app's title bar: it stands on this window and is drawn with its pictures.
    void showAudio(bool open);
    bool audioShown() const { return m_audioOpen; }
    double pixelsPerUnit() const { return m_px; }
    static constexpr float kPlateDim = 0.42f;    // how much a plate darkens what lies under it
    bool plateShown() const { return cardName().isNotEmpty(); }
    std::function<void()> onPlate;               // a plate came or went: called before that is drawn
    Piece displayText(const juce::String& s, double pitch, float alpha) { return textPiece(s, pitch, alpha, false, 0, 0, 100000, false); }
    const WindowPictures& pictures() const { return *m_pics; }

    // The test hooks (hosttest). testControl works the controls the way the mouse does; the cell
    // numbers are those of the window before C44. testMouse: units, `op` 0 press, 1 drag, 2 release,
    // 3 double-click, 4 wheel, 5 a picture of the window, 9 the mouse rests there (its tip shows).
    static std::atomic<PodAudioProcessorEditor*> s_testEditor;
    void testToggleCell(int cellIndex);
    void testComboCell(int cellIndex);
    void testSliderCell(int cellIndex, double value);
    void testMouse(int op, double x, double y, int mods);

private:
    using UnitPoint = juce::Point<double>;
    // Every parameter the window works.
    enum P { pOutput, pDrive, pBass, pMiddle, pTreble, pChanVol, pReverb, pTweak, pAmp, pFx,
             pBoost, pPres, pVBoost, pFdbk, pDlvl, pSpeed, pDecay, pHi, pCab, pRef,
             pGateThr, pGateDec, pRevType, pRoom, pMaster, pLevel, pAir, pOuts, pLat, pCount, pNone = -1 };
    enum class Page { presets, amp, cab, fx, setup };
    enum class What { nothing, knob, key, rocker, air, level, fader, item, value, card };

    struct Item                                   // a line of the big display that can be worked
    {
        juce::String text;
        double x = 0.0, y = 0.0, w = 0.0;
        bool lit = false;
        int cells = 0;
        float alpha = 0.86f;
        std::function<void()> click;
        P value = pNone;                          // a 0..10 setting: drag, wheel, double-click
        juce::String tip;
    };
    struct Hit
    {
        What what = What::nothing;
        int knob = -1;
        juce::String id;                          // key, rocker, a card's button
        Item item;
        P param = pNone;
    };
    struct Drawn                                  // a piece on the screen; `slot` says which one it is
    {
        int slot;
        juce::Image img;
        juce::Point<int> pos;
        juce::Rectangle<int> bounds() const { return img.getBounds() + pos; }
    };

    // ---- values ----
    double get(P p) const;                        // the parameter's own scale; the seven pots as 0..10
    void set(P p, double v);                      // inside the gesture of beginEdit / endEdit
    void change(P p, double v);                   // one click: a whole gesture
    void beginEdit(P p);
    void endEdits();
    bool on(P p) const { return get(p) >= 0.5; }
    static bool isSwitch(P p) { return p == pBoost || p == pPres || p == pVBoost; }
    static bool isSelector(P p) { return p == pAmp || p == pHi || p == pFx || p == pCab; }
    bool tunerOn() const { return (m_status.leds & 8u) != 0; }
    P mainOf(int knob) const;
    P secondOf(int knob) const;
    P shownBy(int knob) const;                    // what this knob stands for right now
    double frameOf(int knob);                     // the picture position it should stand at
    double standOf(P p);                          // an on/off function's place on a knob, 0..10
    int detentOf(P p) const;                      // a selector's print position (0 = 12 o'clock)
    void setDetent(P p, int detent);
    double startValue(P p);
    void setAmpBank(bool second);
    void turn(int knob, P p, double start, double px, bool viaClick);

    // ---- hands (units) ----
    UnitPoint toUnits(juce::Point<float> p) const;
    bool panelOpen() const { return m_panelOpen; }
    Hit hitAt(UnitPoint u);
    void press(UnitPoint u, juce::ModifierKeys mods);
    void drag(UnitPoint u, juce::ModifierKeys mods);
    void release(UnitPoint u);
    void doubleClick(UnitPoint u);
    void wheel(UnitPoint u, double steps, juce::ModifierKeys mods);
    void rightClick(const Hit& h);
    void keyClicked(const juce::String& id);
    void beanButton(int index, bool down);
    void stepProgram(int by);
    void setPanelOpen(bool open);
    void setHold(bool hold);
    void say(const juce::String& text);
    juce::String describe(P p) const;
    juce::String tipFor(const Hit& h);
    P paramOf(const Hit& h) const;

    // ---- the big display ----
    std::vector<Item> pageItems();

    // ---- drawing ----
    void timerCallback() override;
    void tick();
    void animate(double dt);
    void paintWindow(juce::Graphics&);
    void setPixelScale(double s);                 // everything made for another size is dropped
    std::vector<Drawn> build();
    void refresh();                               // build, and repaint what changed
    const Piece& piece(const juce::String& name);
    const Piece& knobPiece(int knob, int frame);
    const Piece& segmentPiece(const juce::String& name);
    const Piece& haloPiece(uint32_t lit);          // the light all lit segments throw together
    const Piece& meterPiece(int led);
    Piece makeCap(double units) const;
    const Piece& textPiece(const juce::String& s, double pitch, float alpha, bool inverse, int cells, int off, int cols, bool small);
    void addText(std::vector<Drawn>& v, int slot, const juce::String& s, double x, double y, double pitch,
                 float alpha = 1.0f, bool inverse = false, int cells = 0, int off = 0, int cols = 100000,
                 bool small = false);             // small = small letters stay small
    void addCentred(std::vector<Drawn>& v, int slot, const juce::String& s, const UnitBox& b, double pitch, float alpha = 1.0f);
    int slideOffset(const juce::String& s, int cols, double now);
    juce::String ampName() const;
    juce::String programName() const;
    double unitsHigh() const;

    // ---- C45: what is laid over the window: the firmware message, the help, the hover texts ----
    struct TextLine { juce::String text; double x, y, pitch; float alpha; };
    bool m_plateTold = false;
    juce::String cardName() const;                // "msg1", "msg2", "help" or none
    void cardClicked(const juce::String& id);
    void addCard(std::vector<Drawn>& v, const juce::String& name);
    void addTip(std::vector<Drawn>& v);
    std::vector<Item> audioItems();               // C53: the lines of the app's sound settings that can be worked
    void addAudio(std::vector<Drawn>& v);
    void updateTip(double now);
    static juce::String identityOf(const Hit& h);
    void chooseFirmware() { m_proc.chooseFirmwareFile(); }
    void showHelp() { m_helpPage = 0; }
    void writeSnapshotReport(const juce::File& dir);
    void writePicture(const juce::File& png);

    struct Look : juce::LookAndFeel_V4
    {
        void drawCornerResizer(juce::Graphics&, int w, int h, bool over, bool dragging) override;
    };

    PodAudioProcessor& m_proc;
    Look m_look;
    juce::SharedResourcePointer<WindowPictures> m_pics;
    std::array<juce::RangedAudioParameter*, pCount> m_param {};
    PodAudioProcessor::UiStatus m_status;
    bool m_audioOpen = false;                              // C53: the plate "audio"
    juce::String m_audioRow;                               // the row whose list is open; empty = all rows
    int m_audioPage = 0;
    int m_helpPage = -1;                                   // -1 = closed
    juce::String m_cardShown;                              // what m_cardText was laid out for
    std::vector<TextLine> m_cardText;
    juce::String m_tipId, m_tipMuted;                      // the control under the mouse; the one just used
    bool m_tipOn = false;
    double m_tipSince = 0.0, m_tipGone = -1.0e9;
    juce::Point<double> m_tipAt;

    // the hand
    Hit m_down;
    bool m_isDown = false, m_moved = false, m_shiftHold = false;
    UnitPoint m_downAt, m_hoverAt { -1.0e6, 0.0 };
    double m_downValue = 0.0;
    std::vector<P> m_editing;
    uint8_t m_buttonsHeld = 0, m_buttonsLatched = 0;      // the bean's own buttons, by panel index

    // the window's own state
    Page m_page = Page::amp;
    bool m_hold = false, m_panelOpen = true;
    std::map<int, double> m_stand;                         // P -> where an on/off knob stands
    std::vector<double> m_knobNow;                         // the picture position each knob shows
    std::vector<double> m_knobClick;
    double m_rocker[3] = { 0.0, 0.0, 0.0 }, m_airNow = 0.0;
    bool m_firstLook = true;
    juce::String m_note;
    double m_noteUntil = 0.0;
    uint32_t m_noteSeq = 0;
    juce::String m_slideText;
    double m_slideFrom = 0.0;
    double m_level = -90.0;                                // the meter, dB
    double m_clipUntil = 0.0;

    // the pictures at this size
    double m_px = 0.0;                                     // pixels per unit
    float m_display = 1.0f;                                // pixels per point (the display's scaling)
    double m_resizedMs = -1.0e9;
    std::map<juce::String, Piece> m_pieces, m_texts, m_segs;
    std::map<int, Piece> m_leds;
    std::map<uint32_t, Piece> m_halos;
    std::vector<std::vector<float>> m_haloOf;              // each segment's light, on a coarse grid of units
    struct KnobCache { std::map<int, Piece> frames; std::vector<int> order; };
    std::vector<KnobCache> m_knobPieces;
    Piece m_cap;
    double m_capAt = -1.0e9;
    std::vector<Drawn> m_drawn;

    // timing
    double m_lastTickMs = 0.0;
    int m_ticks = 0;
    double m_statsStartMs = 0.0, m_timerGapMaxMs = 0.0, m_paintSumMs = 0.0, m_paintMaxMs = 0.0;
    int m_paintCount = 0;
    juce::File m_snapshotDir;                              // PODSCHEME_SNAPSHOT_DIR (empty = off)
    int m_snapshotTicks = 0;
    bool m_snapshotDone = false;

    JUCE_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(PodAudioProcessorEditor)
};

} // namespace podscheme
