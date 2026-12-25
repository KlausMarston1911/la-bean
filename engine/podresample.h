// Option C9 Step 2: the sample-rate converter for the engine.
//
// The engine runs at the DSP's 31.25 kHz frame rate (1600 DSP cycles per stereo slot, one frame
// per 32 slots), while a plugin host runs at 44.1/48 kHz. This is a rational polyphase converter:
// L/M = outRate/gcd : inRate/gcd, a windowed-sinc kernel (Kaiser, beta 8) with its cutoff at 90 %
// of the lower Nyquist frequency, and a phase table so the inner loop is a dot product.
//
// The converter is integer-only in its indexing, has no allocation in process(), and its latency is
// exactly the kernel's half-length in input samples (reported by latencyInput()).
#pragma once

#include <cstdint>
#include <vector>

namespace pod
{

class Resampler
{
public:
    // taps: kernel length in input samples (32 = about 0.5 ms at 31.25 kHz). Both rates in Hz.
    bool init(int inRate, int outRate, int taps = 32);

    int inRate() const { return m_inRate; }
    int outRate() const { return m_outRate; }
    int taps() const { return m_taps; }
    int L() const { return m_L; }
    int M() const { return m_M; }

    // Group delay of the kernel, in input samples (and the same in seconds).
    double latencyInput() const { return m_taps * 0.5; }
    double latencySeconds() const { return latencyInput() / m_inRate; }
    // The same delay in output samples (what a host has to compensate).
    double latencyOutput() const { return latencyInput() * m_outRate / m_inRate; }

    // Input samples needed to produce the next nOut output samples (exact: the converter's
    // own phase decides it, so a caller never over- or under-feeds it).
    int inputNeeded(int nOut) const;

    // Largest output count process() can produce for nIn input samples.
    int maxOut(int nIn) const { return static_cast<int>((int64_t(nIn) * m_L) / m_M) + 1; }

    // Push nIn input samples, write the produced output samples. Returns the count written.
    // Streaming: the internal history keeps the kernel's tail across calls.
    int process(const float* in, int nIn, float* out);

    // Drop the history (the kernel's delay line) and restart the phase.
    void reset();

private:
    int m_inRate = 0, m_outRate = 0, m_taps = 0, m_L = 0, m_M = 0;
    std::vector<float> m_phases;        // [L][taps]
    std::vector<float> m_hist;          // circular input history (power-of-two size)
    int64_t m_outIndex = 0;             // absolute output sample counter (carries the phase)
    int64_t m_inCount = 0;              // absolute input sample counter
};

} // namespace pod

