// Option C13 Step 1: proof that the audio threads do not allocate.
//
// REVIEW_OPTION_C12 found the DSP thread stalling 9.7 ms at engine frame 2^18 because a
// diagnostic vector in the audio path reallocated. This header is the instrument the pass
// criterion is measured with: the process's global operator new/delete (and the malloc the
// C++ runtime's allocator uses) are counted per thread, and the DSP and ARM threads publish
// their counts after the firmware has settled.
//
// POD_ALLOC_TRACE=1 enables it. With it off, the counters cost one predictable branch per
// allocation and nothing else.
#pragma once

#include <cstddef>
#include <cstdint>

namespace podalloc
{

// Which thread an allocation belongs to. Only kArm/kDsp are required to be zero after settle;
// kHost is counted too (a host's audio callback should not allocate either).
enum Kind { kOff = 0, kArm = 1, kDsp = 2, kHost = 3 };

// POD_ALLOC_TRACE (read once, from the environment).
bool enabled();

// True when this thread's allocations are being counted right now (POD_ALLOC_TRACE=1 and
// threadBegin() has run on this thread).
bool counting();

// Called once by a thread that wants its allocations counted (from now on).
void threadBegin(Kind _kind);
// Zero this thread's counters (called when the engine starts counting: at settle).
void reset();
// Publish this thread's counters for the host to read (relaxed atomics; cheap).
void publish();

struct Counts
{
    uint64_t allocs = 0;
    uint64_t frees = 0;
    uint64_t bytes = 0;
};

// The counters the given kind's thread last published (0 if that thread never ran).
Counts kindCounts(Kind _kind);
// This thread's own counters (no publication).
Counts threadCounts();

// The host's audio callback: count only what happens between these two calls (the host thread
// does other work - the UI, the test harness - that must not be charged to the callback).
void enterBlock();
void leaveBlock();
struct BlockScope
{
    BlockScope() { enterBlock(); }
    ~BlockScope() { leaveBlock(); }
    BlockScope(const BlockScope&) = delete;
    BlockScope& operator=(const BlockScope&) = delete;
};

// POD_ALLOC_STACKS=1 records the call site of the first `max` allocations that are counted,
// so a non-zero count can be traced to the line that allocated (Step 1.2's evidence).
struct AllocSite
{
    int kind = 0;
    uint64_t size = 0;
    void* frames[8] = {};
    int nFrames = 0;
};
int debugSites(AllocSite* _out, int _max);

} // namespace podalloc
