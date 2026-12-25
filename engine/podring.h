// Option C9 Step 2: the engine's lock-free sample ring.
//
// One producer and one consumer thread, no locks: the engine thread fills the output ring, the
// host's process() drains it; the host's process() fills the input ring, the engine thread drains
// that one. Indices are monotonic byte counters compared modulo the buffer size, which makes "how
// much is queued" a single load and keeps the wrap-around free of a shared counter update.
//
// The ring is deliberately fixed-capacity: the engine's latency budget is the ring's target fill
// (one block plus the resampler's delay), and an underrun is counted, never blocked on.
#pragma once

#include <atomic>
#include <cstdint>
#include <vector>

namespace pod
{

template <typename T>
class SpscRing
{
public:
    // _capacity is rounded up to a power of two.
    void init(size_t _capacity)
    {
        size_t cap = 1;
        while (cap < _capacity) cap <<= 1;
        m_buf.assign(cap, T{});
        m_mask = cap - 1;
        m_read.store(0, std::memory_order_relaxed);
        m_write.store(0, std::memory_order_relaxed);
    }

    size_t capacity() const { return m_buf.size(); }

    // producer side; returns how many were written (fewer than n when full)
    size_t write(const T* src, size_t n)
    {
        const size_t w = m_write.load(std::memory_order_relaxed);
        const size_t r = m_read.load(std::memory_order_acquire);
        const size_t room = m_buf.size() - (w - r);
        if (n > room) n = room;
        for (size_t i = 0; i < n; ++i) m_buf[(w + i) & m_mask] = src[i];
        m_write.store(w + n, std::memory_order_release);
        return n;
    }

    // consumer side; returns how many were read (fewer than n when empty)
    size_t read(T* dst, size_t n)
    {
        const size_t r = m_read.load(std::memory_order_relaxed);
        const size_t w = m_write.load(std::memory_order_acquire);
        const size_t have = w - r;
        if (n > have) n = have;
        for (size_t i = 0; i < n; ++i) dst[i] = m_buf[(r + i) & m_mask];
        m_read.store(r + n, std::memory_order_release);
        return n;
    }

    size_t size() const
    {
        return m_write.load(std::memory_order_acquire) - m_read.load(std::memory_order_acquire);
    }
    bool empty() const { return size() == 0; }
    size_t room() const { return capacity() - size(); }

    // Drop everything (single-threaded use only, e.g. at engine start).
    void clear()
    {
        m_read.store(m_write.load(std::memory_order_relaxed), std::memory_order_relaxed);
    }

private:
    std::vector<T> m_buf;
    size_t m_mask = 0;
    std::atomic<size_t> m_read{0};
    std::atomic<size_t> m_write{0};
};

} // namespace pod
