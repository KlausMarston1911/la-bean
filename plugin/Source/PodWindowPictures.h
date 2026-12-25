// C44: the window's rendered pictures (Assets/window.pak, made by tools/pack_window.py).
//
// The pictures are stored at 2 px per layout unit and are turned into pieces of exactly the size
// they have on the screen, whatever the window's size and the display's scaling, so the window
// draws them pixel for pixel. A knob has one picture per position; only the one shown is unpacked.
#pragma once

#include <juce_gui_basics/juce_gui_basics.h>
#include <map>
#include <vector>

namespace podscheme
{

using UnitBox = juce::Rectangle<double>;          // layout units (window x -126..1126, y -80..864)

// A picture ready to be drawn 1:1 at `pos` (pixels from the window's left top corner).
struct Piece
{
    juce::Image img;
    juce::Point<int> pos;
    bool isValid() const { return img.isValid(); }
    juce::Rectangle<int> bounds() const { return img.getBounds() + pos; }
};

class WindowPictures
{
public:
    WindowPictures();
    bool ok() const { return m_ok; }

    struct Entry { UnitBox box; int w = 0, h = 0; juce::Range<int> jpg, mask; };
    struct Knob
    {
        juce::String id;
        UnitBox box;
        juce::Point<double> centre;
        double radius = 30.0;
        bool selector = false;
        int w = 0, h = 0;
        juce::Range<int> mask;
        std::vector<juce::Range<int>> frames;
    };
    using Boxes = std::map<juce::String, UnitBox>;
    // C45: a plate laid over the window: "help", "msg1", "msg2" (one or two buttons); "tag" = the hover text's glass;
    // C53, the standalone app: "audio" (its settings) and "bar" (its title bar)
    struct Card { UnitBox box, lcd; Boxes keys; };

    // geometry
    UnitBox window, air, meterArea, capBox;
    double panelTop = 682.0, rim = 14.0, meterX0 = 0.0, meterPitch = 0.0;
    juce::Point<double> capCentre;
    double capTravel = 0.0;
    Boxes keys, rockers, lamps, lcds;
    std::vector<Knob> knobs;
    std::map<juce::String, Card> cards;
    std::map<juce::String, std::vector<juce::Point<double>>> segments;   // "0a" .. "2dp"

    const Entry* entry(const juce::String& name) const;

    // A picture as floats at the screen's size (premultiplied 0..1): for the pieces made in code.
    struct Plane
    {
        int x = 0, y = 0, w = 0, h = 0;           // pixels from the window's corner
        std::vector<float> rgb, a;                // not premultiplied; a = mask * how much of the pixel is covered
        void size(int nx, int ny, int nw, int nh)
        {
            x = nx; y = ny; w = nw; h = nh;
            rgb.assign(size_t(w * h * 3), 0.0f);
            a.assign(size_t(w * h), 0.0f);
        }
    };
    Plane plane(const Entry& e, double scale, juce::Point<double> shift = {}) const;
    Piece piece(const juce::String& name, double scale) const;
    Piece knobPiece(const Knob& k, int frame, double scale) const;
    static Piece toPiece(const Plane& p);
    // Darkness over w x h pixels: `dim` everywhere, and the soft shadow of a plate standing at `plate`.
    static juce::Image shade(int w, int h, juce::Rectangle<double> plate, double sigma, float shadow, float dim);
    // The tooltip's glass, w x h pixels, inside a margin of m pixels that holds its shadow.
    juce::Image tag(int w, int h, int m, double scale) const;
    // Pixels given as light to add (premultiplied, no alpha): glows and the dot matrix.
    static juce::Image makeImage(int w, int h);
    static void blur(std::vector<float>& v, int w, int h, double sigma);

private:
    bool parse(const char* data, size_t size);
    juce::Image jpeg(juce::Range<int> r) const;
    std::vector<uint8_t> unpackMask(juce::Range<int> r, int n) const;
    Plane resample(const juce::Image& rgb, const std::vector<uint8_t>* mask, UnitBox box, double scale) const;

    bool m_ok = false;
    const char* m_blob = nullptr;                 // inside the module's resource: never freed
    size_t m_blobSize = 0;
    std::map<juce::String, Entry> m_entries;
    mutable juce::Image m_base;                   // the background, unpacked once
    mutable std::map<juce::String, std::vector<uint8_t>> m_knobMasks;
};

} // namespace podscheme
