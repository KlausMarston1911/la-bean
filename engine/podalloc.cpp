// Option C13 Step 1: the allocation counter (see podalloc.h).
//
// The replacement is ::operator new / ::operator delete and all their standards-required
// forms, i.e. everything the C++ containers, strings and vectors an audio callback can append
// to actually use. The CRT's own `malloc` is NOT replaced (see the report): a shared library
// may not safely replace it on Windows/MSVC, and every container in the engine allocates
// through ::operator new.
#include "podalloc.h"

#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <new>

#if defined(_MSC_VER)
#include <malloc.h>
#endif
#if defined(_WIN32)
#include <windows.h>
#endif

namespace podalloc
{
namespace
{

struct ThreadState
{
    uint64_t allocs = 0;
    uint64_t frees = 0;
    uint64_t bytes = 0;
    int kind = kOff;
};

// One per thread: the counters of the thread that is running, and what it is.
thread_local ThreadState t_state;
thread_local int t_blockDepth = 0;      // the host callback's scope depth (see enterBlock)

std::atomic<uint64_t> g_allocs[kHost + 1] = {};
std::atomic<uint64_t> g_frees[kHost + 1] = {};
std::atomic<uint64_t> g_bytes[kHost + 1] = {};

std::atomic<int> g_env{-1};     // -1 = not read yet, 0 = off, 1 = on

inline bool envOn()
{
    int e = g_env.load(std::memory_order_relaxed);
    if (e < 0)
    {
        const char* v = std::getenv("POD_ALLOC_TRACE");
        e = (v != nullptr && v[0] == '1') ? 1 : 0;
        g_env.store(e, std::memory_order_relaxed);
    }
    return e != 0;
}

inline bool on() { return t_state.kind != kOff && envOn(); }

// POD_ALLOC_STACKS=1: the first kMaxSites counted allocations keep their call site.
constexpr int kMaxSites = 256;
AllocSite g_sites[kMaxSites];
std::atomic<int> g_siteCount{0};
std::atomic<int> g_stacksEnv{-1};
inline bool stacksOn()
{
    int e = g_stacksEnv.load(std::memory_order_relaxed);
    if (e < 0)
    {
        const char* v = std::getenv("POD_ALLOC_STACKS");
        e = (v != nullptr && v[0] == '1') ? 1 : 0;
        g_stacksEnv.store(e, std::memory_order_relaxed);
    }
    return e != 0;
}

inline void noteAlloc(std::size_t _n)
{
    ++t_state.allocs;
    t_state.bytes += _n;
    if (stacksOn() && (t_state.kind != kHost || t_blockDepth > 0))
    {
        // a ring: the records kept are the most recent ones, which is what a run that counts
        // from settle needs (the first ones are the boot's)
        const int n = g_siteCount.fetch_add(1, std::memory_order_relaxed);
        {
            AllocSite& s = g_sites[n % kMaxSites];
            s.kind = t_state.kind;
            s.size = _n;
            void* frames[9] = {};
#if defined(_WIN32)
            const USHORT n = CaptureStackBackTrace(1, 9, frames, nullptr);
            s.nFrames = n > 8 ? 8 : static_cast<int>(n);
#else
            s.nFrames = 0;
#endif
            for (int i = 0; i < s.nFrames; ++i) s.frames[i] = frames[i];
        }
    }
}
inline void noteFree() { ++t_state.frees; }

void* rawAlloc(std::size_t _n)
{
    void* p = std::malloc(_n != 0 ? _n : 1);
    if (p == nullptr) throw std::bad_alloc();
    return p;
}

void* rawAlignedAlloc(std::size_t _n, std::size_t _a)
{
#if defined(_MSC_VER)
    return _aligned_malloc(_n != 0 ? _n : 1, _a);
#else
    void* p = nullptr;
    if (posix_memalign(&p, _a, _n != 0 ? _n : 1) != 0) return nullptr;
    return p;
#endif
}

void rawAlignedFree(void* _p)
{
#if defined(_MSC_VER)
    _aligned_free(_p);
#else
    std::free(_p);
#endif
}

} // namespace

bool enabled() { return envOn(); }

void enterBlock()
{
    if (t_state.kind == kOff) t_state.kind = kHost;     // first block: this thread counts now
    ++t_blockDepth;
}

void leaveBlock()
{
    if (t_blockDepth > 0 && --t_blockDepth == 0 && t_state.kind == kHost) t_state.kind = kOff;
}
bool counting() { return on(); }

void threadBegin(Kind _kind)
{
    t_state = ThreadState();
    t_state.kind = static_cast<int>(_kind);
}

void reset()
{
    t_state.allocs = t_state.frees = t_state.bytes = 0;
    publish();
}

void publish()
{
    const int k = t_state.kind;
    if (k <= kOff || k > kHost) return;
    g_allocs[k].store(t_state.allocs, std::memory_order_relaxed);
    g_frees[k].store(t_state.frees, std::memory_order_relaxed);
    g_bytes[k].store(t_state.bytes, std::memory_order_relaxed);
}

Counts kindCounts(Kind _kind)
{
    Counts c;
    const int k = static_cast<int>(_kind);
    if (k <= kOff || k > kHost) return c;
    c.allocs = g_allocs[k].load(std::memory_order_relaxed);
    c.frees = g_frees[k].load(std::memory_order_relaxed);
    c.bytes = g_bytes[k].load(std::memory_order_relaxed);
    return c;
}

Counts threadCounts()
{
    Counts c;
    c.allocs = t_state.allocs;
    c.frees = t_state.frees;
    c.bytes = t_state.bytes;
    return c;
}

int debugSites(AllocSite* _out, int _max)
{
    const int n = std::min(g_siteCount.load(std::memory_order_relaxed), kMaxSites);
    const int m = n < _max ? n : _max;
    // oldest first of the ones kept
    const int base = g_siteCount.load(std::memory_order_relaxed) - n;
    for (int i = 0; i < m; ++i) _out[i] = g_sites[(base + i) % kMaxSites];
    return m;
}

} // namespace podalloc

// ---------------------------------------------------------------- the replacements
// The counting versions. With POD_ALLOC_TRACE unset they are plain malloc/free with one branch.
void* operator new(std::size_t _n)
{
    if (podalloc::counting()) podalloc::noteAlloc(_n);
    return podalloc::rawAlloc(_n);
}
void* operator new[](std::size_t _n) { return ::operator new(_n); }

void* operator new(std::size_t _n, const std::nothrow_t&) noexcept
{
    if (podalloc::counting()) podalloc::noteAlloc(_n);
    return std::malloc(_n != 0 ? _n : 1);
}
void* operator new[](std::size_t _n, const std::nothrow_t& t) noexcept { return ::operator new(_n, t); }

void* operator new(std::size_t _n, std::align_val_t _a)
{
    if (podalloc::counting()) podalloc::noteAlloc(_n);
    void* p = podalloc::rawAlignedAlloc(_n, static_cast<std::size_t>(_a));
    if (p == nullptr) throw std::bad_alloc();
    return p;
}
void* operator new[](std::size_t _n, std::align_val_t _a) { return ::operator new(_n, _a); }

void* operator new(std::size_t _n, std::align_val_t _a, const std::nothrow_t&) noexcept
{
    if (podalloc::counting()) podalloc::noteAlloc(_n);
    return podalloc::rawAlignedAlloc(_n, static_cast<std::size_t>(_a));
}
void* operator new[](std::size_t _n, std::align_val_t _a, const std::nothrow_t& t) noexcept
{
    return ::operator new(_n, _a, t);
}

void operator delete(void* _p) noexcept
{
    if (podalloc::counting()) podalloc::noteFree();
    std::free(_p);
}
void operator delete[](void* _p) noexcept { ::operator delete(_p); }
void operator delete(void* _p, std::size_t) noexcept { ::operator delete(_p); }
void operator delete[](void* _p, std::size_t) noexcept { ::operator delete(_p); }
void operator delete(void* _p, const std::nothrow_t&) noexcept { ::operator delete(_p); }
void operator delete[](void* _p, const std::nothrow_t&) noexcept { ::operator delete(_p); }
void operator delete(void* _p, std::align_val_t _a) noexcept
{
    if (podalloc::counting()) podalloc::noteFree();
    podalloc::rawAlignedFree(_p);
}
void operator delete[](void* _p, std::align_val_t _a) noexcept { ::operator delete(_p, _a); }
void operator delete(void* _p, std::size_t, std::align_val_t _a) noexcept { ::operator delete(_p, _a); }
void operator delete[](void* _p, std::size_t, std::align_val_t _a) noexcept { ::operator delete(_p, _a); }
