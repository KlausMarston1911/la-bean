// Option C11: the analog circuit around the codec (service manual sheets 4 and 5).
//
// The emulator used to hand the same sample to both codec input slots and take the codec
// level as its output. The hardware is different on both ends, and FINDINGS_ANALOG_IO.md
// measured why that matters:
//
//   guitar jack -> U5-A (treble shelf) -> +-- R11/C26 -> LIN+  = clean, 1x, "5 Vpp max"
//                                        \-- U5-B x16 -> C32/R18/R19 -> D19 clamp -> RIN+ = hot
//   codec out  -> U19 x4.43 -> MASTER VOLUME (10k audio taper) -> left/right direct outs,
//                 and the same signal to the headphone amp (U21/U22)
//
// The DSP crossfades between the two input ranges (its engine ISR: weight in X:E), so the
// hot channel only has to be the clean one times 16, clipped where the hardware clips.
//
// This header is shared by all three hosts (cosim's --cosim/--rt paths and the engine
// library), so the analog model has exactly one implementation.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <vector>

namespace pod
{

// One sample of the codec's input pair.
struct CodecIn
{
    float clean;    // LIN+ slot 0, the 1x path
    float hot;      // RIN+ slot 1, the x16 path, clipped
};

// U5-A: H(s) = 1 + R9 / (R10 + 1/(s*C20)), the non-inverting treble shelf of sheet 4: a
// first-order shelf, unity below its zero, R9/R10 + 1 above its pole.
//
// AS-SHIPPED (C11..C20) it used the schematic's R9 3.32k / R10 2.21k / C20 27 nF: zero 1065.9 Hz,
// pole 2668.3 Hz, HF gain 2.5023 (+7.96 dB); +2.2 dB at 1 kHz. It is in front of BOTH input paths
// (part of the sound).
//
// OPTION C21, the corners are the MEASURED ones, because the manual contradicts itself:
//   * the schematic (sheet 4) says R9 3.32k, R10 2.21k, C20 27 nF;
//   * the service manual's PARTS LIST (PDF p.16-17) says R9 6.19K, R10 100R, C20 10 nF, and
//     3.32K / 2.21K / 27nF appear nowhere in it. Every other input/output part checked (R13,
//     R17, R30/C30, R11, C26/C32, R14, R18, R19, C33/C35, D16/D19, R80, R83) matches the
//     schematic, so the disagreement is specifically at this network.
//   * the parts-list values in the schematic's topology would give +36 dB, so the production
//     topology differs too and cannot be read from the manual at all.
// So the shelf is fitted to the user's own unit instead: the clean 1A re-amp
// (reamp/reamptest48k_1a-bypass-reverb0..wav against the emulator's own render, HW - EMU, the
// -40 dBFS swept-sine segment, 500 Hz-10 kHz, `reamp/fit_shelf.py`) gives
//   zero 2165.1 Hz, pole 5928.4 Hz, HF gain 5928.4/2165.1 = 2.738 (+8.75 dB),
// rms 0.22 dB. The fit model is the prewarped bilinear filter the engine runs (an analog fit
// leaves the 10 kHz point 0.6 dB too low). The corners are not independently sharp: moving
// either 10 % raises the rms by only 0.08-0.13 dB, and a free DC gain does not improve the fit
// at all (2226/6548 Hz at -0.5 dB DC, same 0.216 dB) - the shape, not the individual corners, is
// what the measurement pins down. In the schematic's topology with the parts list's C20 = 10 nF
// that is R10 2.69k, R9 4.67k; neither that pair nor the schematic's (3.32k/2.21k) nor the parts
// list's (6.19k/100R) explains the board, and the fit does not need to know the topology.
//
// Two independent checks with the same data (`reamp/same_take.py`, `reamp/fit_shelf.py`):
//   * the clean 1A sweep is within +-0.7 dB from 300 Hz to 9 kHz and -0.8 dB at 10 kHz, against
//     -2.0 dB at 2 kHz with the schematic's corners;
//   * the 5B same-take waveform correlation rises from 0.942 (schematic shelf) to 0.972 (these
//     corners), and 1-5 kHz from -1.3 dB to -0.2 dB.
//
// ASSUMPTION (C21): the production board's U5-A network differs from the schematic (consistent
// with the parts list), and its corners are the ones measured on the user's unit
// (SAME_TAKE_5B.md sections 6-7). The input-level calibration is untouched: the shelf's DC gain
// is exactly 1, so "0 dB = 5 Vpp at low frequency" still holds.
//
// Bilinear with each corner pre-warped at the rate it runs at (so DC gain is exactly 1).
class TrebleShelf
{
public:
    // The measured production corners (Option C21, reamp/fit_shelf.py).
    static constexpr double kZeroDefaultHz = 2165.1;
    static constexpr double kPoleDefaultHz = 5928.4;

    // The corners in force. `init()` reads the test hooks POD_SHELF_ZERO_HZ / POD_SHELF_POLE_HZ
    // once (no environment access from the audio path); the default is the measured pair. The
    // hooks exist so the fitted corners can be A/B'd on one binary (the C21 evidence runs).
    double zeroHz() const { return m_zero; }
    double poleHz() const { return m_pole; }
    double highGain() const { return m_pole / m_zero; }
    static double envZeroHz() { return readEnvHz("POD_SHELF_ZERO_HZ", kZeroDefaultHz); }
    static double envPoleHz() { return readEnvHz("POD_SHELF_POLE_HZ", kPoleDefaultHz); }

    void init(double rateHz)
    {
        m_zero = envZeroHz();
        m_pole = envPoleHz();
        const double kz = 1.0 / std::tan(3.141592653589793 * m_zero / rateHz);
        const double kp = 1.0 / std::tan(3.141592653589793 * m_pole / rateHz);
        const double d = 1.0 + kp;
        m_b0 = (1.0 + kz) / d;
        m_b1 = (1.0 - kz) / d;
        m_a1 = (1.0 - kp) / d;
        reset();
    }
    void reset() { m_x1 = m_y1 = 0.0; }
    float process(float _x)
    {
        const double x = _x;
        const double y = m_b0 * x + m_b1 * m_x1 - m_a1 * m_y1;
        m_x1 = x;
        m_y1 = y;
        return static_cast<float>(y);
    }

private:
    static double readEnvHz(const char* _name, double _def)
    {
        const char* s = std::getenv(_name);
        if (!s || !*s) return _def;
        const double v = std::atof(s);
        return v > 0.0 ? v : _def;
    }

    double m_zero = kZeroDefaultHz, m_pole = kPoleDefaultHz;
    double m_b0 = 1.0, m_b1 = 0.0, m_a1 = 0.0, m_x1 = 0.0, m_y1 = 0.0;
};

// The 1 uF input coupling into the codec (C26 on the clean path, C32 on the hot one). Its
// corner is set by the capacitor against EVERYTHING in series with it: the source resistor
// PLUS the codec's own input resistance. AK4528 datasheet: ADC input resistance 16k min,
// 27k typ (the AKD4528 eval-board manual says the same); the bias network R27/R29 (2x10k to
// 2.5 V) is inside that figure.
//   C12: f = 1/(2 pi * 1uF * (R11 2.00k + 27k)) = 5.49 Hz on the clean path and
//   5.49 Hz on the hot one (2.011k + 27k); 8.8 Hz at the 16k worst case. Inaudible, as it
//   must be. C11 used the source resistor alone (79 Hz), which cut -2.8 dB at a guitar's
//   low E; REVIEW_OPTION_C11 corrected it.
class AcCouple
{
public:
    static constexpr double kRSrcClean = 2000.0;    // R11
    static constexpr double kRSrcHot = 2011.0;      // R18 + R19
    static constexpr double kRCodec = 27000.0;      // AK4528 Zin, datasheet typical
    static constexpr double kRCodecMin = 16000.0;   // datasheet minimum (worst case)
    static constexpr double kC = 1.0e-6;
    static double cornerHz() { return 1.0 / (6.283185307179586 * (kRSrcClean + kRCodec) * kC); }
    static double cornerHzHot() { return 1.0 / (6.283185307179586 * (kRSrcHot + kRCodec) * kC); }
    static double cornerHzWorstCase() { return 1.0 / (6.283185307179586 * (kRSrcClean + kRCodecMin) * kC); }
    // A test hook: 0 = the hardware's corner, anything else overrides it (the C12 evidence runs
    // use 79.1 Hz to reproduce what C11 modelled and show what it cost).
    void setCornerHz(double _hz) { m_corner = _hz; }
    double cornerNow() const { return m_corner > 0.0 ? m_corner : cornerHz(); }

    void init(double rateHz)
    {
        const double t = std::tan(3.141592653589793 * cornerNow() / rateHz);
        m_b0 = 1.0 / (1.0 + t);
        m_a1 = -(1.0 - t) / (1.0 + t);
        reset();
    }
    void reset() { m_x1 = m_y1 = 0.0; }
    // high-pass: y[n] = b0 (x[n] - x[n-1]) - a1 y[n-1]
    float process(float _x)
    {
        const double x = _x;
        const double y = m_b0 * (x - m_x1) - m_a1 * m_y1;
        m_x1 = x;
        m_y1 = y;
        return static_cast<float>(y);
    }

private:
    double m_b0 = 0.0, m_a1 = 0.0, m_x1 = 0.0, m_y1 = 0.0;
    double m_corner = 0.0;
};

// Option C21 Step 2: the codec input clamp, band-limited.
//
// The hardware clamps the hot path in ANALOG - D19 (BAT54S) to the 0-5 V rails behind R18 1.5k,
// then R19 511 / C35 1 nF - and only then does the AK4528 digitise it. The codec's oversampled
// ADC has a decimation filter that removes everything above about 14 kHz, so the clipped waveform
// reaches the DSP band-limited, with no aliases in the audio band.
//
// The C11..C20 model instead clamped the HOST-rate sample: a hard clip at 48 kHz folds its upper
// harmonics straight back into the band (a 2 kHz note's 38 kHz harmonic lands at 10 kHz, its
// 42 kHz one at 6 kHz). This class clamps at 8x the model rate and decimates with a proper
// anti-alias filter, so the clamp's harmonics above Nyquist die out instead of folding.
//
// The filter is numerical, NOT a model of the AK4528's own decimation (that is the
// 48 -> 31.25 kHz converter in podresample.*, which the clipped signal still goes through): a
// Kaiser (beta 8) windowed sinc, cutoff 0.4167 x the model rate (20 kHz at 48 kHz, 13.0 kHz at
// 31.25 kHz) and -95 dB from Nyquist up, so the LINEAR path through it is unchanged. ASSUMPTION
// (C21): the analog clamp itself is memoryless and symmetric about the rails, as the C11 model
// had it; only the bandwidth of its output changes here.
//
// POD_CLIP_OS=1 gives the pre-C21 behaviour bit-exactly (the A/B evidence runs), 8 the
// band-limited clamp, 16 the reference used to show that 8x has converged. The DEFAULT is 1:
// Option C21 measured what the fix buys (in-band alias products up to -30 dBc at +6 dB input
// trim, removed) and what it costs (0.75 ms of input latency and ~0.042 ms per 128-sample
// block), and at the user's input trim (about -10 dB) the clamp only touches the loudest 0.01 %
// of samples: the 5B re-amp's band levels move by at most 0.05 dB. The brief's gate ("ship only
// if the difference at -10 is 0.5 dB or more") is therefore not met, so the faithful clamp stays
// available but off; one constant here turns it on.
// The table is built at init() (the control thread); process() allocates nothing.
//
// TIMING: the prototype is an ODD number of high-rate taps (8*36+1 = 289 at 8x), so the two
// linear-phase filters together delay the input by exactly 36 model-rate samples (0.75 ms at
// 48 kHz). PodEngine::latencySamples() adds that delay, so the host compensates it; the A/B
// differs by an exact integer number of samples, which is what makes the alias measurement
// below the noise (a fractional remainder would show up as an HF phase difference instead).
class BandLimitedClip
{
public:
    static constexpr int kDefaultFactor = 1;         // see the note above: measured, not on
    static constexpr int kTapsPerPhaseAt8 = 36;      // 36 taps per phase, 8*36+1 = 289 at 8x

    static int envFactor()
    {
        const char* s = std::getenv("POD_CLIP_OS");
        if (!s || !*s) return kDefaultFactor;
        const int f = std::atoi(s);
        return (f == 1 || f == 8 || f == 16) ? f : kDefaultFactor;
    }

    void init(double rateHz, int factor)
    {
        m_factor = factor;
        m_taps = 0;
        m_len = 0;
        m_clipClean = m_clipHot = 0;
        m_ihPos = m_dcPos = m_dhPos = 0;
        m_cutoffHz = (5.0 / 12.0) * rateHz;
        if (m_factor <= 1)
        {
            m_factor = 1;
            reset();
            return;
        }
        // per-phase tap count and prototype length: N = L*(taps-1)+1 (odd -> an integer delay)
        m_taps = kTapsPerPhaseAt8 * m_factor / 8 + 1;         // 37 at 8x, 73 at 16x
        m_len = m_factor * (m_taps - 1) + 1;                   // 289 at 8x, 1153 at 16x
        const double fsH = m_factor * rateHz;
        const int n = m_len;
        std::vector<double> h(static_cast<size_t>(n), 0.0);
        const double mid = (n - 1) * 0.5;
        double sum = 0.0;
        for (int i = 0; i < n; ++i)
        {
            const double x = (i - mid) / fsH;
            const double a = 2.0 * 3.141592653589793 * m_cutoffHz * x;
            const double s = (std::fabs(a) < 1e-9) ? 1.0 : std::sin(a) / a;
            const double t = (n > 1) ? (2.0 * i / (n - 1) - 1.0) : 0.0;
            const double w = besselI0(8.0 * std::sqrt(std::max(0.0, 1.0 - t * t))) / besselI0(8.0);
            h[static_cast<size_t>(i)] = 2.0 * m_cutoffHz / fsH * s * w;
            sum += h[static_cast<size_t>(i)];
        }
        // DC gain = the factor (an interpolator must not change the level)
        const double k = m_factor / sum;
        for (auto& v : h) v *= k;
        // the interpolation table: phase p, tap dq -> h[p + L*dq], zero outside the prototype
        m_h.assign(static_cast<size_t>(m_factor * m_taps), 0.0f);
        for (int p = 0; p < m_factor; ++p)
            for (int dq = 0; dq < m_taps; ++dq)
            {
                const int idx = p + m_factor * dq;
                if (idx < n) m_h[static_cast<size_t>(p + m_factor * dq)] = static_cast<float>(h[static_cast<size_t>(idx)]);
            }
        // the decimator: y[k] = sum(h[N-1-i] * v[kL-N+1+i]) / L
        m_hDec.assign(static_cast<size_t>(n), 0.0f);
        for (int i = 0; i < n; ++i)
            m_hDec[static_cast<size_t>(i)] = static_cast<float>(h[static_cast<size_t>(n - 1 - i)] / m_factor);
        m_ih.assign(static_cast<size_t>(2 * m_taps), 0.0f);
        m_dc.assign(static_cast<size_t>(2 * m_len), 0.0f);
        m_dh.assign(static_cast<size_t>(2 * m_len), 0.0f);
        reset();
    }
    void reset()
    {
        std::fill(m_ih.begin(), m_ih.end(), 0.0f);
        std::fill(m_dc.begin(), m_dc.end(), 0.0f);
        std::fill(m_dh.begin(), m_dh.end(), 0.0f);
        m_ihPos = m_dcPos = m_dhPos = 0;
    }

    int factor() const { return m_factor; }
    double cutoffHz() const { return m_factor <= 1 ? 0.0 : m_cutoffHz; }
    // The band-limited path's delay, in model-rate samples (the two linear-phase filters
    // together: exactly (N-1)/L samples, an integer by construction).
    double delaySamples() const { return m_factor <= 1 ? 0.0 : double(m_len - 1) / double(m_factor); }
    // high-rate samples at the clamp (divide by factor for the host-rate equivalent)
    uint64_t clippedClean() const { return m_clipClean; }
    uint64_t clippedHot() const { return m_clipHot; }

    // The two codec slots for one model-rate input sample.
    void process(float _s, float _hotGain, float& _clean, float& _hot)
    {
        if (m_factor <= 1)
        {
            _clean = clip(_s);
            _hot = clip(_s * _hotGain);
            if (std::fabs(_s) > 1.0f) ++m_clipClean;
            if (std::fabs(_s * _hotGain) > 1.0f) ++m_clipHot;
            return;
        }
        // interpolation history: the last m_taps samples, contiguous (mirrored ring)
        m_ih[static_cast<size_t>(m_ihPos)] = _s;
        m_ih[static_cast<size_t>(m_ihPos + m_taps)] = _s;
        const float* win = &m_ih[static_cast<size_t>(m_ihPos + 1)];   // oldest .. newest
        float accC = 0.0f, accH = 0.0f;
        for (int p = 0; p < m_factor; ++p)
        {
            const float* hp = &m_h[static_cast<size_t>(p)];
            float u = 0.0f;
            for (int dq = 0; dq < m_taps; ++dq)
                u += hp[static_cast<size_t>(m_factor * dq)] * win[m_taps - 1 - dq];
            if (std::fabs(u) > 1.0f) ++m_clipClean;
            const float uHot = u * _hotGain;
            if (std::fabs(uHot) > 1.0f) ++m_clipHot;
            const float c = clip(u);
            const float hh = clip(uHot);
            m_dc[static_cast<size_t>(m_dcPos)] = c;
            m_dc[static_cast<size_t>(m_dcPos + m_len)] = c;
            m_dh[static_cast<size_t>(m_dhPos)] = hh;
            m_dh[static_cast<size_t>(m_dhPos + m_len)] = hh;
            m_dcPos = (m_dcPos + 1) % m_len;
            m_dhPos = (m_dhPos + 1) % m_len;
            // The output of this model-rate period is the decimation at the FIRST high-rate
            // sample of it (index L*k), which is available exactly now: the mirrored window
            // &buf[pos] then ends at that sample (the C21 timing note above).
            if (p == 0)
            {
                const float* wc = &m_dc[static_cast<size_t>(m_dcPos)];
                const float* wh = &m_dh[static_cast<size_t>(m_dhPos)];
                for (int i = 0; i < m_len; ++i)
                {
                    accC += m_hDec[static_cast<size_t>(i)] * wc[i];
                    accH += m_hDec[static_cast<size_t>(i)] * wh[i];
                }
            }
        }
        _clean = accC;
        _hot = accH;
        m_ihPos = (m_ihPos + 1) % m_taps;
    }

    static float clip(float _v)
    {
        // the codec's full scale (5 Vpp) and D19 outside it: both paths saturate at +/-1
        return _v > 1.0f ? 1.0f : (_v < -1.0f ? -1.0f : _v);
    }

private:
    static double besselI0(double _x)
    {
        // the Kaiser window's Bessel function, series form (|x| <= 9 here: converges in ~30 terms)
        double sum = 1.0, term = 1.0;
        const double q = 0.25 * _x * _x;
        for (int k = 1; k < 40; ++k)
        {
            term *= q / (static_cast<double>(k) * static_cast<double>(k));
            sum += term;
            if (term < sum * 1e-17) break;
        }
        return sum;
    }

    int m_factor = 1, m_taps = 0, m_len = 0;
    double m_cutoffHz = 0.0;
    int m_ihPos = 0, m_dcPos = 0, m_dhPos = 0;
    std::vector<float> m_h, m_hDec, m_ih, m_dc, m_dh;
    uint64_t m_clipClean = 0, m_clipHot = 0;
};

// The guitar-jack input model: shelf -> coupling -> clean, and x16 -> clip for the hot slot.
// The trim is the "Input level" parameter: 0 dB means a DAW sample of 1.0 is the clean
// channel's full scale at low frequency, i.e. the 5 Vpp the codec takes at LIN+ (the clean
// path is x1 below the shelf's zero).
//
// Its SIGN (C12, REVIEW_OPTION_C11): the trim is a gain in front of the ADC, so a louder
// interface needs a SMALLER trim. To make the plugin clip where an interface whose
// instrument input tops out at M dBu clips, set
//     Input level = M - 7.16 dB        (e.g. +12 dBu -> +4.8 dB, +10 dBu -> +2.8 dB)
// The C11 docs had it the other way round (7.16 - M), which inverts the calibration.
class AnalogInput
{
public:
    static constexpr double kHotGain = 16.0;     // U5-B: R14/R15 = 15.0k/1.00k = 16.0 (exact)

    void init(double rateHz)
    {
        m_shelf.init(rateHz);
        m_ac.init(rateHz);
        m_clip.init(rateHz, BandLimitedClip::envFactor());
        m_rate = rateHz;
    }
    void reset() { m_shelf.reset(); m_ac.reset(); m_clip.reset(); }
    void setTrimDb(double _db) { m_trim = std::pow(10.0, _db / 20.0); }
    // the shelf's corners in force (Option C21: the measured pair, or the test hooks)
    double shelfZeroHz() const { return m_shelf.zeroHz(); }
    double shelfPoleHz() const { return m_shelf.poleHz(); }
    double shelfHighGain() const { return m_shelf.highGain(); }
    // the band-limited clamp in force (Option C21)
    int clipFactor() const { return m_clip.factor(); }
    double clipCutoffHz() const { return m_clip.cutoffHz(); }
    // the band-limited clamp's own delay, in the model's samples (Option C21, for the latency)
    double clipDelaySamples() const { return m_clip.delaySamples(); }
    uint64_t clippedClean() const { return m_clip.clippedClean(); }
    uint64_t clippedHot() const { return m_clip.clippedHot(); }
    // test hook only (see AcCouple::setCornerHz): 0 = the hardware's 5.49 Hz corner
    void setCouplingCornerHz(double _hz) { m_ac.setCornerHz(_hz); }
    double couplingCornerHz() const { return m_ac.cornerNow(); }
    double trimDb() const { return 20.0 * std::log10(m_trim); }
    double rate() const { return m_rate; }

    CodecIn process(float _x)
    {
        CodecIn o;
        const float s = m_ac.process(m_shelf.process(static_cast<float>(_x * m_trim)));
        m_clip.process(s, static_cast<float>(kHotGain), o.clean, o.hot);
        return o;
    }

    static float clip(float _v) { return BandLimitedClip::clip(_v); }

private:
    TrebleShelf m_shelf;
    AcCouple m_ac;
    BandLimitedClip m_clip;
    double m_trim = 1.0;
    double m_rate = 0.0;
};

// The output side: U19's differential/MFB stage and the MASTER VOLUME pot.
class AnalogOutput
{
public:
    // U19, sheet 5: gain R80/R83 = 8.87k / 2.00k = 4.435 (+12.93 dB), fc ~37 kHz.
    static constexpr double kStageGain = 8870.0 / 2000.0;

    // The 10k audio-taper master volume, position 0..10 (= rotation fraction x = pos/10).
    // A log-taper divider with 10 % of the resistance at half rotation is
    // g(x) = 10^(2(x-1)): 10 -> 0 dB, 5 -> -20 dB, 1 -> -36 dB; at the end stop (0) the wiper
    // is at ground, i.e. silence. ASSUMPTION: the exact taper curve of R101 is not in the
    // service manual; this is the standard audio taper ("10 % at 50 % rotation").
    static double masterGain(double _pos)
    {
        if (_pos <= 0.0) return 0.0;
        if (_pos >= 10.0) return 1.0;
        return std::pow(10.0, 2.0 * (_pos / 10.0 - 1.0));
    }

    static double gain(double _pos) { return kStageGain * masterGain(_pos); }
};

// The output's DC block (Option C13 Step 4.2).
//
// Sheet 5: the direct-out path is DC-COUPLED on the main PCB (U19-A -> R101-A master volume ->
// U20-B/C unity buffers -> R98 681 -> L17 ferrite -> J8; only C93 0.1 uF to chassis ground as
// an RF bypass, no series capacitor), so the emulated POD's own output does carry the DSP's
// small DC offset. Measured at the plugin's output with the boot preset: 4.6e-4 = -66.7 dBFS,
// and it never decays - which is why a DAW export option that waits for silence ("leave
// remainder") never ends: C13's export finding.
//
// Every real chain the plugin feeds is AC-coupled (the interface's instrument/line input, a
// console channel, the POD's own output into anything), so the plugin blocks DC at the corner
// a typical input coupling has: 10 uF into 10 kOhm = 1.59 Hz. At 40 Hz that is 0.02 dB and
// 2.3 degrees, i.e. nothing in the audio band. ASSUMPTION: the exact corner of the user's
// interface is not published; any value in 1-5 Hz gives the same result (no DC, no audible
// difference). It is applied to the non-legacy analog model only, so the pre-C11 reference
// (--analog legacy) is bit-identical.
class DcBlocker
{
public:
    static constexpr double kCornerHz = 1.59;        // 10 uF / 10 kOhm
    void init(double _rateHz)
    {
        const double t = std::tan(3.141592653589793 * kCornerHz / _rateHz);
        m_b0 = 1.0 / (1.0 + t);
        m_a1 = -(1.0 - t) / (1.0 + t);
        reset();
    }
    void reset() { m_x1 = m_y1 = 0.0f; }
    float process(float _x)
    {
        const float y = static_cast<float>(m_b0) * (_x - m_x1) - static_cast<float>(m_a1) * m_y1;
        m_x1 = _x;
        m_y1 = y;
        return y;
    }

private:
    double m_b0 = 0.0, m_a1 = 0.0;
    float m_x1 = 0.0f, m_y1 = 0.0f;
};

// ---- Option C25: the 7.5 kHz low-pass, moved across the waveshaper ------------------------------
//
// A small-signal measurement fixes only the PRODUCT of the filters before and after the
// waveshaper (pre x post): a low-pass after it hides behind a matching lift before it, and the
// linear model stays right. At saturation it cannot hide: a saturated tone leaves the shaper at a
// fixed level whatever went in, so only the filter AFTER it is visible - by PRODUCT frequency, not
// by harmonic order. That is exactly the measured remainder (reamp/out/SAME_TAKE_5B.md section 13
// and Update 4): products within 1 dB to 5 kHz, then +2 (7k), +4.4 (9k), +7 (11k), +11 (13k).
//
// Claude tested it offline with no code change (Update 4 section 16): input x 1/L, output x L,
// L a 2nd-order Butterworth low-pass at 7.5 kHz. DI same-take: 11-14 kHz -9.5 -> -0.1 dB,
// HF/body -54.8 -> -61.4 dB against the hardware's -60.0, r 0.970 -> 0.974; the staircase products
// land within +-1.3 dB; the loud sweeps' level-dependent deficit mostly goes. The M-Track loopback
// is flat (-0.5 dB at 13 kHz, reamp/loopback_mtrack.wav), so L is in the POD, not the interface:
// it is modelled here, on the output side.
//
// The two biquads are exact inverses: InputLift = OutputLP^-1, so a cascade is unity within
// rounding. Both run at the DSP rate (31.25 kHz) and both are minimum-phase; the coefficients were
// fitted to |L| and |1/L| over 20 Hz-15 kHz (max error 0.2 dB to 14 kHz, 0.7 dB at 15 kHz).
//
// POD_SPLIT_LEGACY=1 (read once in init()) bypasses both, which is the C21 model and the old 5 s
// lockstep reference (7249aa18...). The input side re-limits each slot to the codec's full scale
// after the lift: in hardware U5-A's lift is ANALOG and the codec clips the result (ASSUMPTION A1
// of BRIEF_OPTION_C25.md - the order only matters while the hot slot clips).
class SplitBiquad
{
public:
    // y = b0 x + b1 x[-1] + b2 x[-2] - a1 y[-1] - a2 y[-2]   (a0 = 1), double precision
    void setCoeffs(double _b0, double _b1, double _b2, double _a1, double _a2)
    {
        m_b0 = _b0; m_b1 = _b1; m_b2 = _b2; m_a1 = _a1; m_a2 = _a2;
        reset();
    }
    void reset() { m_x1 = m_x2 = m_y1 = m_y2 = 0.0; }
    double process(double _x)
    {
        const double y = m_b0 * _x + m_b1 * m_x1 + m_b2 * m_x2 - m_a1 * m_y1 - m_a2 * m_y2;
        m_x2 = m_x1; m_x1 = _x;
        m_y2 = m_y1; m_y1 = y;
        return y;
    }

private:
    double m_b0 = 1.0, m_b1 = 0.0, m_b2 = 0.0, m_a1 = 0.0, m_a2 = 0.0;
    double m_x1 = 0.0, m_x2 = 0.0, m_y1 = 0.0, m_y2 = 0.0;
};

class SplitModel
{
public:
    // 1/L: the input lift that the hardware's U5-A pre-emphasis provides (fitted to |1/L|).
    static constexpr double kLiftB[3] = {1.5413525118, -0.5178162804, 0.1194947805};
    static constexpr double kLiftA[3] = {1.0, 0.2426760572, -0.0996450455};
    // L: the 2nd-order Butterworth low-pass after the shaper (fitted to |L|). C49: 8.25 kHz; it was
    // 7.5 kHz (C25 to beta 14), 1 dB dark at 8-10 kHz against two clean live takes and the same-take
    // re-amp of the user's POD (NOTE_C48_TONE_CHECK.md).
    static constexpr double kLpB[3] = {0.6487808547, 0.1574435798, -0.0646477978};
    static constexpr double kLpA[3] = {1.0, -0.3359492890, 0.0775259258};

    // Control thread, once (init() is where the environment is read: never on the audio path).
    void init()
    {
        const char* legacy = std::getenv("POD_SPLIT_LEGACY");
        m_on = !(legacy && *legacy && std::atoi(legacy) != 0);
        // diagnostic halves (report/troubleshooting only; POD_SPLIT_LEGACY bypasses both)
        m_noLift = flag("POD_SPLIT_NO_LIFT");
        m_noLp = flag("POD_SPLIT_NO_LP");
        for (int i = 0; i < 2; ++i)
        {
            m_lift[i].setCoeffs(kLiftB[0], kLiftB[1], kLiftB[2], kLiftA[1], kLiftA[2]);
            m_lp[i].setCoeffs(kLpB[0], kLpB[1], kLpB[2], kLpA[1], kLpA[2]);
        }
        reset();
    }
    void reset()
    {
        m_lift[0].reset(); m_lift[1].reset();
        m_lp[0].reset(); m_lp[1].reset();
        m_clipClean = m_clipHot = 0;
    }
    bool active() const { return m_on; }
    // the model's own coefficients, for the report and the checks (per design, not per build)
    static double liftResponseDb(double _hz)
    {
        return 20.0 * std::log10(std::fabs(static_cast<double>(biquadAbs(kLiftB, kLiftA, _hz))));
    }
    static double lpResponseDb(double _hz)
    {
        return 20.0 * std::log10(std::fabs(static_cast<double>(biquadAbs(kLpB, kLpA, _hz))));
    }

    // The two codec slots, after the down-converters and before the DSP sees them.
    void filterSlots(float& _clean, float& _hot)
    {
        if (!m_on || m_noLift) return;
        _clean = limit(m_lift[0].process(_clean), m_clipClean);
        _hot = limit(m_lift[1].process(_hot), m_clipHot);
    }
    // The DSP's output word, before the up-converter (both channels).
    void filterOut(float& _l, float& _r)
    {
        if (!m_on || m_noLp) return;
        _l = static_cast<float>(m_lp[0].process(_l));
        _r = static_cast<float>(m_lp[1].process(_r));
    }
    uint64_t clippedClean() const { return m_clipClean; }
    uint64_t clippedHot() const { return m_clipHot; }
    bool liftOn() const { return m_on && !m_noLift; }
    bool lpOn() const { return m_on && !m_noLp; }

private:
    static bool flag(const char* _name)
    {
        const char* s = std::getenv(_name);
        return s && *s && std::atoi(s) != 0;
    }
    static float limit(double _v, uint64_t& _count)
    {
        if (_v > 1.0) { ++_count; return 1.0f; }
        if (_v < -1.0) { ++_count; return -1.0f; }
        return static_cast<float>(_v);
    }
    // |H(e^jw)| of a biquad at 31.25 kHz, for the documented response (no state)
    static double biquadAbs(const double* _b, const double* _a, double _hz)
    {
        const double w = 2.0 * 3.141592653589793 * _hz / 31250.0;
        const double c1 = std::cos(w), s1 = std::sin(w), c2 = std::cos(2 * w), s2 = std::sin(2 * w);
        const double nr = _b[0] + _b[1] * c1 + _b[2] * c2, ni = -(_b[1] * s1 + _b[2] * s2);
        const double dr = _a[0] + _a[1] * c1 + _a[2] * c2, di = -(_a[1] * s1 + _a[2] * s2);
        const double d = dr * dr + di * di;
        return d > 0.0 ? std::sqrt((nr * nr + ni * ni) / d) : 0.0;
    }

    bool m_on = true;
    bool m_noLift = false, m_noLp = false;   // diagnostic halves only
    SplitBiquad m_lift[2], m_lp[2];        // [0] = clean/left, [1] = hot/right
    uint64_t m_clipClean = 0, m_clipHot = 0;
};

// Levels the report and the plugin's help text quote.
struct AnalogLevels
{
    // 0 dBFS in the DAW (= 1.0 clean) at the guitar jack: the codec's 5 Vpp through the clean
    // path (x1 at low frequency) = 1.7678 Vrms = +7.16 dBu.
    static double jackFullScaleDbu() { return 20.0 * std::log10((5.0 / (2.0 * 1.4142135623730951)) / 0.7745966692414834); }
    // Digital full scale at the direct outs with the master at 10: 4.435 x 5 Vpp = 24 Vpp
    // differential = 8.486 Vrms = +20.79 dBu.
    static double outFullScaleDbu() { return 20.0 * std::log10((24.0 / (2.0 * 1.4142135623730951)) / 0.7745966692414834); }
};

} // namespace pod
