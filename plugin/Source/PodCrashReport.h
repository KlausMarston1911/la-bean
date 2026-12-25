// C38: a crash report (minidump + a plain text file) in "La BEAN debug". NOTE_C38_CRASH_REPORT.md.
//
// Nothing here swallows a crash: every filter answers "continue the search", so the host's own
// handler sees exactly what it would have seen without us.
#pragma once

#include <juce_core/juce_core.h>

#if defined(_WIN32)
#include <excpt.h>
#endif

namespace podscheme::crash
{

// One reference per plugin instance (message thread). The first one starts the helper thread and
// chains the process-wide filter; the last one takes both out again.
// `folder`: where the files go; `fallback`: used when `folder` cannot be written.
void addRef(const juce::File& folder, const juce::File& fallback, const char* build,
            void (*logLine)(const char*));
void release();

// The SEH filter: writes the report (once per crash) and returns EXCEPTION_CONTINUE_SEARCH.
int seen(void* exceptionPointers, const char* where) noexcept;

// Runs f(); a crash inside it is reported as "while: <where>" and then goes on to the host.
template <class F>
void guarded(const char* where, F& f)
{
#if defined(_WIN32)
    __try
    {
        f();
    }
    __except (seen(_exception_info(), where))
    {
    }
#else
    juce::ignoreUnused(where);
    f();
#endif
}

// Test hook (control command "crash <where>", only with PODSCHEME_CRASH_TEST set).
void crashNow(bool overflowStack);

struct Ref
{
    ~Ref() { release(); }
};

} // namespace podscheme::crash
