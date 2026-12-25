#include "PodWindowPictures.h"
#include <cmath>
#include <cstring>

#if JUCE_WINDOWS
 #include <windows.h>
#endif

namespace podscheme
{

namespace
{
UnitBox boxOf(const juce::var& v)
{
    if (auto* a = v.getArray(); a != nullptr && a->size() == 4)
        return { double((*a)[0]), double((*a)[1]), double((*a)[2]), double((*a)[3]) };
    return {};
}
juce::Point<double> pointOf(const juce::var& v)
{
    if (auto* a = v.getArray(); a != nullptr && a->size() == 2) return { double((*a)[0]), double((*a)[1]) };
    return {};
}
juce::Range<int> rangeOf(const juce::var& v)
{
    if (auto* a = v.getArray(); a != nullptr && a->size() == 2)
        return juce::Range<int>::withStartAndLength(int((*a)[0]), int((*a)[1]));
    return {};
}
void boxesOf(const juce::var& v, WindowPictures::Boxes& out)
{
    if (auto* o = v.getDynamicObject())
        for (const auto& p : o->getProperties()) out[p.name.toString()] = boxOf(p.value);
}

// Which source pixels make one target pixel, along one axis (Lanczos, 3 lobes).
struct Taps { int first = 0; std::vector<float> w; };
std::vector<Taps> makeTaps(int from, int count, int srcN, double srcPerPx, double srcOrigin)
{
    std::vector<Taps> out(static_cast<size_t>(count));
    const double stretch = juce::jmax(1.0, srcPerPx), reach = 3.0 * stretch;
    auto sinc = [](double x) { x *= juce::MathConstants<double>::pi; return std::abs(x) < 1e-9 ? 1.0 : std::sin(x) / x; };
    for (int i = 0; i < count; ++i)
    {
        const double c = (double(from + i) + 0.5) * srcPerPx - srcOrigin - 0.5;      // the target pixel's centre
        const int lo = int(std::ceil(c - reach)), hi = int(std::floor(c + reach));
        auto& t = out[size_t(i)];
        const int first = juce::jlimit(0, srcN - 1, lo), last = juce::jlimit(0, srcN - 1, hi);
        t.first = first;
        t.w.assign(size_t(last - first + 1), 0.0f);
        double sum = 0.0;
        for (int k = lo; k <= hi; ++k)
        {
            const double x = (double(k) - c) / stretch;
            const double w = std::abs(x) < 3.0 ? sinc(x) * sinc(x / 3.0) : 0.0;
            t.w[size_t(juce::jlimit(first, last, k) - first)] += float(w);             // past the edge: the edge again
            sum += w;
        }
        for (auto& w : t.w) w = float(double(w) / sum);
    }
    return out;
}

// n channels, rows of `srcStep` bytes, one byte per value
void resampleBytes(const uint8_t* src, int srcStep, int srcPx, int n, const std::vector<Taps>& tx,
                   const std::vector<Taps>& ty, float* dst)
{
    const int w = int(tx.size()), h = int(ty.size());
    if (w == 0 || h == 0) return;
    const int row0 = ty.front().first, row1 = ty.back().first + int(ty.back().w.size());
    std::vector<float> mid(size_t((row1 - row0) * w * n), 0.0f);
    for (int y = row0; y < row1; ++y)
    {
        const uint8_t* s = src + y * srcStep;
        float* d = mid.data() + size_t((y - row0) * w * n);
        for (int x = 0; x < w; ++x, d += n)
        {
            const auto& t = tx[size_t(x)];
            const uint8_t* p = s + t.first * srcPx;
            float v[3] = { 0.0f, 0.0f, 0.0f };
            for (const float k : t.w)
            {
                for (int c = 0; c < n; ++c) v[c] += k * float(p[c]);
                p += srcPx;
            }
            for (int c = 0; c < n; ++c) d[c] = v[c];
        }
    }
    const int rowN = w * n;
    for (int y = 0; y < h; ++y)
    {
        float* d = dst + size_t(y) * size_t(rowN);
        std::fill(d, d + rowN, 0.0f);
        const auto& t = ty[size_t(y)];
        for (size_t k = 0; k < t.w.size(); ++k)
        {
            const float* s = mid.data() + size_t(t.first - row0 + int(k)) * size_t(rowN);
            const float f = t.w[k];
            for (int i = 0; i < rowN; ++i) d[i] += f * s[i];
        }
    }
}

uint8_t byteOf(float v) { return uint8_t(juce::jlimit(0, 255, int(v + 0.5f))); }
} // namespace

WindowPictures::WindowPictures()
{
#if JUCE_WINDOWS
    const auto module = static_cast<HMODULE>(juce::Process::getCurrentModuleInstanceHandle());
    if (HRSRC r = FindResourceW(module, L"LABEAN_WINDOW", MAKEINTRESOURCEW(10)))        // 10 = RCDATA
        if (HGLOBAL g = LoadResource(module, r))
            m_ok = parse(static_cast<const char*>(LockResource(g)), size_t(SizeofResource(module, r)));
#endif
}

bool WindowPictures::parse(const char* data, size_t size)
{
    if (data == nullptr || size < 12 || std::memcmp(data, "LBPACK01", 8) != 0) return false;
    const auto head = size_t(juce::ByteOrder::littleEndianInt(data + 8));
    if (12 + head > size) return false;
    m_blob = data + 12 + head;
    m_blobSize = size - 12 - head;
    const juce::var j = juce::JSON::parse(juce::String::fromUTF8(data + 12, int(head)));
    if (!j.isObject()) return false;
    window = boxOf(j["win"]);
    panelTop = j["pt"];
    rim = j["rim"];
    air = boxOf(j["air"]);
    boxesOf(j["keys"], keys);
    boxesOf(j["rock"], rockers);
    boxesOf(j["lamp"], lamps);
    boxesOf(j["lcd"], lcds);
    const juce::var m = j["meter"];
    meterArea = boxOf(m["box"]);
    meterX0 = m["x0"];
    meterPitch = m["pitch"];
    const juce::var c = j["cap"];
    capBox = boxOf(c["b"]);
    capCentre = pointOf(c["c"]);
    capTravel = c["L"];
    if (auto* o = j["cards"]["list"].getDynamicObject())
        for (const auto& p : o->getProperties())
        {
            Card k;
            k.box = boxOf(p.value["box"]);
            k.lcd = boxOf(p.value["lcd"]);
            boxesOf(p.value["keys"], k.keys);
            cards[p.name.toString()] = k;
        }
    if (auto* o = j["seg"].getDynamicObject())
        for (const auto& p : o->getProperties())
            if (auto* a = p.value.getArray())
                for (const auto& q : *a) segments[p.name.toString()].push_back(pointOf(q));
    if (auto* o = j["pics"].getDynamicObject())
        for (const auto& p : o->getProperties())
        {
            Entry e;
            e.box = boxOf(p.value["b"]);
            const auto px = pointOf(p.value["px"]);
            e.w = int(px.x);
            e.h = int(px.y);
            e.jpg = rangeOf(p.value["jpg"]);
            e.mask = rangeOf(p.value["mask"]);
            m_entries[p.name.toString()] = e;
        }
    if (auto* o = j["knobs"].getDynamicObject())
        for (const auto& p : o->getProperties())
        {
            Knob k;
            k.id = p.name.toString();
            k.box = boxOf(p.value["b"]);
            k.centre = pointOf(p.value["c"]);
            k.radius = p.value["r"];
            k.selector = p.value["sel"];
            const auto px = pointOf(p.value["px"]);
            k.w = int(px.x);
            k.h = int(px.y);
            k.mask = rangeOf(p.value["mask"]);
            if (auto* f = p.value["f"].getArray())
                for (const auto& r : *f) k.frames.push_back(rangeOf(r));
            knobs.push_back(std::move(k));
        }
    return entry("base") != nullptr && knobs.size() == 15 && segments.size() == 24 && cards.size() == 6;
}

const WindowPictures::Entry* WindowPictures::entry(const juce::String& name) const
{
    const auto it = m_entries.find(name);
    return it != m_entries.end() ? &it->second : nullptr;
}

juce::Image WindowPictures::jpeg(juce::Range<int> r) const
{
    if (r.isEmpty() || size_t(r.getEnd()) > m_blobSize) return {};
    juce::MemoryInputStream in(m_blob + r.getStart(), size_t(r.getLength()), false);
    return juce::JPEGImageFormat().decodeImage(in);
}

std::vector<uint8_t> WindowPictures::unpackMask(juce::Range<int> r, int n) const
{
    std::vector<uint8_t> out(static_cast<size_t>(n), 255);
    if (r.isEmpty() || size_t(r.getEnd()) > m_blobSize) return out;
    juce::MemoryInputStream in(m_blob + r.getStart(), size_t(r.getLength()), false);
    juce::GZIPDecompressorInputStream z(in);
    z.read(out.data(), n);
    return out;
}

WindowPictures::Plane WindowPictures::resample(const juce::Image& src, const std::vector<uint8_t>* mask,
                                               UnitBox box, double scale) const
{
    Plane p;
    if (!src.isValid()) return p;
    const double x0 = (box.getX() - window.getX()) * scale, y0 = (box.getY() - window.getY()) * scale;
    const double x1 = x0 + box.getWidth() * scale, y1 = y0 + box.getHeight() * scale;
    const int l = int(std::floor(x0 + 1e-6)), t = int(std::floor(y0 + 1e-6));
    const int r = int(std::ceil(x1 - 1e-6)), b = int(std::ceil(y1 - 1e-6));
    p.size(l, t, r - l, b - t);
    const double qx = double(src.getWidth()) / (x1 - x0), qy = double(src.getHeight()) / (y1 - y0);
    const auto tx = makeTaps(l, p.w, src.getWidth(), qx, x0 * qx), ty = makeTaps(t, p.h, src.getHeight(), qy, y0 * qy);
    {
        const juce::Image::BitmapData d(src, juce::Image::BitmapData::readOnly);
        resampleBytes(d.data, d.lineStride, d.pixelStride, 3, tx, ty, p.rgb.data());
        if (d.pixelFormat == juce::Image::RGB || d.pixelFormat == juce::Image::ARGB)     // stored blue first
            for (size_t i = 0; i + 2 < p.rgb.size(); i += 3) std::swap(p.rgb[i], p.rgb[i + 2]);
    }
    if (mask != nullptr) resampleBytes(mask->data(), src.getWidth(), 1, 1, tx, ty, p.a.data());
    // a piece that ends inside a pixel covers only its part of it
    for (int y = 0; y < p.h; ++y)
    {
        const double cy = juce::jmin(y1, double(t + y + 1)) - juce::jmax(y0, double(t + y));
        for (int x = 0; x < p.w; ++x)
        {
            const double cx = juce::jmin(x1, double(l + x + 1)) - juce::jmax(x0, double(l + x));
            auto& a = p.a[size_t(y * p.w + x)];
            const float cover = float(juce::jlimit(0.0, 1.0, cx) * juce::jlimit(0.0, 1.0, cy));
            a = (mask != nullptr ? juce::jlimit(0.0f, 1.0f, a / 255.0f) : 1.0f) * cover;
        }
    }
    return p;
}

WindowPictures::Plane WindowPictures::plane(const Entry& e, double scale, juce::Point<double> shift) const
{
    std::vector<uint8_t> mask;
    if (!e.mask.isEmpty()) mask = unpackMask(e.mask, e.w * e.h);
    return resample(jpeg(e.jpg), mask.empty() ? nullptr : &mask, e.box + shift, scale);
}

juce::Image WindowPictures::makeImage(int w, int h)
{
    return juce::Image(juce::Image::ARGB, juce::jmax(1, w), juce::jmax(1, h), true, juce::NativeImageType());
}

Piece WindowPictures::toPiece(const Plane& p)
{
    Piece out;
    if (p.w <= 0 || p.h <= 0) return out;
    out.pos = { p.x, p.y };
    out.img = makeImage(p.w, p.h);
    const juce::Image::BitmapData d(out.img, juce::Image::BitmapData::writeOnly);
    for (int y = 0; y < p.h; ++y)
    {
        auto* px = reinterpret_cast<juce::PixelARGB*>(d.getLinePointer(y));
        const float* c = p.rgb.data() + size_t(y * p.w * 3);
        const float* a = p.a.data() + size_t(y * p.w);
        for (int x = 0; x < p.w; ++x, c += 3)
        {
            const float k = a[x];
            const uint8_t alpha = byteOf(k * 255.0f);
            px[x] = juce::PixelARGB(alpha, juce::jmin(alpha, byteOf(c[0] * k)), juce::jmin(alpha, byteOf(c[1] * k)),
                                    juce::jmin(alpha, byteOf(c[2] * k)));
        }
    }
    return out;
}

juce::Image WindowPictures::shade(int w, int h, juce::Rectangle<double> plate, double sigma, float shadow, float dim)
{
    auto along = [sigma](int n, double a, double b)       // a blurred rectangle is one curve across times one down
    {
        std::vector<float> v(static_cast<size_t>(juce::jmax(1, n)));
        const double k = 1.0 / (juce::jmax(0.1, sigma) * std::sqrt(2.0));
        for (size_t i = 0; i < v.size(); ++i)
            v[i] = float(0.5 * (std::erf((double(i) + 0.5 - a) * k) - std::erf((double(i) + 0.5 - b) * k)));
        return v;
    };
    const auto sx = along(w, plate.getX(), plate.getRight()), sy = along(h, plate.getY(), plate.getBottom());
    auto img = makeImage(w, h);
    const juce::Image::BitmapData d(img, juce::Image::BitmapData::writeOnly);
    for (int y = 0; y < img.getHeight(); ++y)
    {
        auto* px = reinterpret_cast<juce::PixelARGB*>(d.getLinePointer(y));
        for (int x = 0; x < img.getWidth(); ++x)
        {
            const float a = 1.0f - (1.0f - dim) * (1.0f - shadow * sx[size_t(x)] * sy[size_t(y)]);
            px[x] = juce::PixelARGB(byteOf(a * 255.0f), 0, 0, 0);
        }
    }
    return img;
}

// Cut from the rendered tag: each corner from its own corner, blended into each other in the middle.
juce::Image WindowPictures::tag(int w, int h, int m, double scale) const
{
    auto img = shade(w + 2 * m, h + 2 * m, juce::Rectangle<double>(m, m + 0.35 * m, w, h), m * 0.36, 0.75f, 0.0f);
    const auto card = cards.find("tag");
    const auto* e = entry("card.tag");
    if (card == cards.end() || e == nullptr) return img;
    const auto p = plane(*e, scale);
    const auto& b = card->second.box;
    const int l = juce::roundToInt((b.getX() - window.getX()) * scale) - p.x, t = juce::roundToInt((b.getY() - window.getY()) * scale) - p.y;
    const int r = juce::roundToInt((b.getRight() - window.getX()) * scale) - p.x, u = juce::roundToInt((b.getBottom() - window.getY()) * scale) - p.y;
    auto pixel = [&p](int x, int y, float* out)
    {
        x = juce::jlimit(0, p.w - 1, x);
        y = juce::jlimit(0, p.h - 1, y);
        const size_t i = size_t(y * p.w + x);
        for (size_t k = 0; k < 3; ++k) out[k] = p.rgb[i * 3 + k] * p.a[i];
        out[3] = p.a[i] * 255.0f;
    };
    const float soft = float(juce::jmax(2.0, 14.0 * scale));
    auto part = [soft](int i, int n) { return juce::jlimit(0.0f, 1.0f, (float(i) + 0.5f - float(n) * 0.5f) / soft + 0.5f); };
    const juce::Image::BitmapData d(img, juce::Image::BitmapData::readWrite);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
        {
            const float fx = part(x, w), fy = part(y, h);
            float q[4][4], v[4];
            pixel(l + x, t + y, q[0]);
            pixel(r - w + x, t + y, q[1]);
            pixel(l + x, u - h + y, q[2]);
            pixel(r - w + x, u - h + y, q[3]);
            for (int k = 0; k < 4; ++k)
                v[k] = (q[0][k] * (1.0f - fx) + q[1][k] * fx) * (1.0f - fy) + (q[2][k] * (1.0f - fx) + q[3][k] * fx) * fy;
            auto* px = reinterpret_cast<juce::PixelARGB*>(d.getPixelPointer(m + x, m + y));
            const float under = float(px->getAlpha()) * (1.0f - v[3] / 255.0f);
            const uint8_t a = byteOf(v[3] + under);
            px->setARGB(a, juce::jmin(a, byteOf(v[0])), juce::jmin(a, byteOf(v[1])), juce::jmin(a, byteOf(v[2])));
        }
    return img;
}

Piece WindowPictures::piece(const juce::String& name, double scale) const
{
    const Entry* e = entry(name);
    if (e == nullptr) return {};
    if (name == "base")
    {
        if (!m_base.isValid()) m_base = jpeg(e->jpg);
        return toPiece(resample(m_base, nullptr, e->box, scale));
    }
    return toPiece(plane(*e, scale));
}

Piece WindowPictures::knobPiece(const Knob& k, int frame, double scale) const
{
    if (k.frames.empty()) return {};
    auto& mask = m_knobMasks[k.id];
    if (mask.empty()) mask = unpackMask(k.mask, k.w * k.h);
    return toPiece(resample(jpeg(k.frames[size_t(juce::jlimit(0, int(k.frames.size()) - 1, frame))]), &mask, k.box, scale));
}

void WindowPictures::blur(std::vector<float>& v, int w, int h, double sigma)
{
    const int r = juce::jmax(1, int(std::ceil(sigma * 3.0)));
    std::vector<float> k(size_t(2 * r + 1)), t(v.size());
    float sum = 0.0f;
    for (int i = -r; i <= r; ++i) sum += k[size_t(i + r)] = float(std::exp(-0.5 * double(i * i) / (sigma * sigma)));
    for (auto& f : k) f /= sum;
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
        {
            float s = 0.0f;
            for (int i = juce::jmax(-r, -x); i <= juce::jmin(r, w - 1 - x); ++i) s += k[size_t(i + r)] * v[size_t(y * w + x + i)];
            t[size_t(y * w + x)] = s;
        }
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x)
        {
            float s = 0.0f;
            for (int i = juce::jmax(-r, -y); i <= juce::jmin(r, h - 1 - y); ++i) s += k[size_t(i + r)] * t[size_t((y + i) * w + x)];
            v[size_t(y * w + x)] = s;
        }
}

} // namespace podscheme
