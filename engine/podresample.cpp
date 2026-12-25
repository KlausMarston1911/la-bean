// Option C9 Step 2: the rational polyphase resampler (see podresample.h).
//
// Output sample n sits at input time n*M/L (in input samples). Its value is the dot product of the
// kernel window with the `taps` input samples that end at floor(n*M/L) + taps/2 - 1:
//
//     out[n] = sum(i = 0..taps-1) in[whole - taps/2 + i] * h[frac][i]
//     h[p][i] = sinc(i - taps/2 - p/L) * kaiser(i - taps/2 - p/L), normalised to unity DC gain
//
// so the kernel's centre, and therefore the converter's latency, is taps/2 input samples.
#include "podresample.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace pod
{

namespace
{

int gcdInt(int a, int b)
{
    while (b) { const int t = a % b; a = b; b = t; }
    return a;
}

// modified Bessel function of the first kind, order 0 (for the Kaiser window)
double besselI0(double x)
{
    double sum = 1.0, term = 1.0;
    for (int k = 1; k < 64; ++k)
    {
        term *= (x / (2.0 * k)) * (x / (2.0 * k));
        sum += term;
        if (term < sum * 1e-12) break;
    }
    return sum;
}

constexpr int kHistSize = 256;      // power of two, >= 2 * taps for any sensible kernel

} // namespace

bool Resampler::init(int inRate, int outRate, int taps)
{
    if (inRate <= 0 || outRate <= 0 || taps < 8 || taps > 128 || (taps & 1)) return false;
    const int g = gcdInt(inRate, outRate);
    m_inRate = inRate;
    m_outRate = outRate;
    m_taps = taps;
    m_L = outRate / g;
    m_M = inRate / g;
    m_outIndex = 0;
    m_inCount = 0;

    // cut-off at 90 % of the lower Nyquist frequency (in cycles per input sample)
    const double fLowerNyq = 0.5 * std::min(inRate, outRate);
    const double fc = 0.90 * fLowerNyq / inRate;
    const double beta = 8.0;
    const double norm = besselI0(beta);
    const double center = taps / 2;                 // input samples; integer by construction
    const double support = center + 1.0;

    m_phases.assign(static_cast<size_t>(m_L) * taps, 0.0f);
    std::vector<double> gain(static_cast<size_t>(m_L), 0.0);
    for (int p = 0; p < m_L; ++p)
    {
        const double frac = double(p) / m_L;
        for (int i = 0; i < taps; ++i)
        {
            const double x = double(i) - center - frac;      // distance to the wanted time
            const double sinc = (std::fabs(x) < 1e-9)
                                    ? 1.0
                                    : std::sin(2.0 * M_PI * fc * x) / (2.0 * M_PI * fc * x);
            const double r = x / support;
            const double w = (std::fabs(r) >= 1.0) ? 0.0
                                                   : besselI0(beta * std::sqrt(1.0 - r * r)) / norm;
            const double v = sinc * w;
            m_phases[static_cast<size_t>(p) * taps + i] = static_cast<float>(v);
            gain[static_cast<size_t>(p)] += v;
        }
    }

    // unity DC gain per phase, so the passband does not ripple with the phase
    for (int p = 0; p < m_L; ++p)
    {
        const double g = gain[static_cast<size_t>(p)];
        if (std::fabs(g) > 1e-12)
            for (int i = 0; i < taps; ++i)
                m_phases[static_cast<size_t>(p) * taps + i] /= static_cast<float>(g);
    }

    m_hist.assign(kHistSize, 0.0f);
    return true;
}

void Resampler::reset()
{
    std::fill(m_hist.begin(), m_hist.end(), 0.0f);
    m_outIndex = 0;
    m_inCount = 0;
}

int Resampler::inputNeeded(int nOut) const
{
    if (nOut <= 0 || m_taps == 0) return 0;
    const int64_t lastOut = m_outIndex + nOut - 1;
    const int64_t whole = (lastOut * m_M) / m_L;      // input index of the last output's centre
    const int64_t needAbs = whole + m_taps / 2;       // input samples that must have arrived
    const int64_t need = needAbs - m_inCount;
    return need > 0 ? static_cast<int>(need) : 0;
}

int Resampler::process(const float* in, int nIn, float* out)
{
    if (nIn <= 0 || !in || !out || m_taps == 0) return 0;
    const int taps = m_taps;
    const int half = taps / 2;
    const int64_t L = m_L, M = m_M;
    int written = 0;

    for (int n = 0; n < nIn; ++n)
    {
        const int64_t absIn = m_inCount++;
        m_hist[static_cast<size_t>(absIn & (kHistSize - 1))] = in[n];

        for (;;)
        {
            const int64_t t = m_outIndex * M;
            const int64_t whole = t / L;
            const int64_t frac = t % L;
            // the window's newest sample is whole + half - 1; wait until it has arrived
            if (whole + half - 1 > absIn) break;

            const int64_t first = whole - half;     // absolute index of the first tap
            const float* h = &m_phases[static_cast<size_t>(frac) * taps];
            double acc = 0.0;
            for (int i = 0; i < taps; ++i)
                acc += double(h[i]) * m_hist[static_cast<size_t>((first + i) & (kHistSize - 1))];
            out[written++] = static_cast<float>(acc);
            ++m_outIndex;
        }
    }
    return written;
}

} // namespace pod

