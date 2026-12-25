// C38: see PodCrashReport.h and NOTE_C38_CRASH_REPORT.md.
#include "PodCrashReport.h"

#if defined(_WIN32)

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <dbghelp.h>
#include <process.h>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cwchar>
#include <mutex>
#include <string>
#include <vector>

namespace podscheme::crash
{
namespace
{
constexpr int kMaxReports = 3;         // per run: a host that swallows a crash may repeat it
constexpr size_t kKeepFiles = 10;      // the newest reports kept in the folder
constexpr DWORD kWaitMs = 15000;       // the longest the crashed thread waits for the files
constexpr DWORD kCppException = 0xE06D7363;

using WriteDumpFn = BOOL(WINAPI*)(HANDLE, DWORD, HANDLE, MINIDUMP_TYPE, PMINIDUMP_EXCEPTION_INFORMATION,
                                  PMINIDUMP_USER_STREAM_INFORMATION, PMINIDUMP_CALLBACK_INFORMATION);

std::mutex g_mutex;                    // addRef / release only, never taken by a crash
int g_refs = 0;
std::atomic<bool> g_active{false};
bool g_leftInChain = false;            // someone chained on top of us: our filter must stay valid
std::atomic<LPTOP_LEVEL_EXCEPTION_FILTER> g_previous{nullptr};
std::atomic<DWORD> g_inTop{0};         // the thread inside topFilter (breaks a filter loop)

HANDLE g_request = nullptr, g_done = nullptr, g_quit = nullptr, g_thread = nullptr;
wchar_t g_folder[2][MAX_PATH] = {};
char g_build[64] = {};
void (*g_logLine)(const char*) = nullptr;

// the crash being reported: 0 = none, 1 = being written, 2 = the helper is stuck (never again)
std::atomic<int> g_busy{0};
std::atomic<int> g_reports{0};
DWORD g_lastCode = 0;
void* g_lastAddress = nullptr;
struct
{
    EXCEPTION_POINTERS* pointers;
    DWORD threadId;
    const char* where;
} g_crash{};

const char* codeName(DWORD code)
{
    switch (code)
    {
        case EXCEPTION_ACCESS_VIOLATION:      return "access violation";
        case EXCEPTION_STACK_OVERFLOW:        return "stack overflow";
        case EXCEPTION_ILLEGAL_INSTRUCTION:   return "illegal instruction";
        case EXCEPTION_PRIV_INSTRUCTION:      return "privileged instruction";
        case EXCEPTION_INT_DIVIDE_BY_ZERO:    return "integer division by zero";
        case EXCEPTION_IN_PAGE_ERROR:         return "a file or disk could not be read";
        case EXCEPTION_DATATYPE_MISALIGNMENT: return "misaligned data";
        case 0xC06D007E:                      return "a needed DLL was not found (unicorn.dll?)";
        case 0xC06D007F:                      return "a function is missing in a DLL (unicorn.dll?)";
        case kCppException:                   return "unhandled C++ exception";
        default:                              return "other";
    }
}

HMODULE moduleOf(const void* address)
{
    HMODULE m = nullptr;
    if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                            static_cast<LPCWSTR>(address), &m))
        return nullptr;
    return m;
}

// The file name only: the folders would put the user's name into the text file.
std::wstring moduleName(HMODULE m)
{
    wchar_t path[MAX_PATH] = {};
    const DWORD n = GetModuleFileNameW(m, path, MAX_PATH);
    const std::wstring full(path, n < MAX_PATH ? n : 0);
    const size_t slash = full.find_last_of(L"\\/");
    return slash == std::wstring::npos ? full : full.substr(slash + 1);
}

void writeText(const std::wstring& path, bool dumpOk)
{
    const EXCEPTION_RECORD& r = *g_crash.pointers->ExceptionRecord;
    const HMODULE at = moduleOf(r.ExceptionAddress);
    const HMODULE self = moduleOf(reinterpret_cast<const void*>(&writeText));
    const std::wstring name = at != nullptr ? moduleName(at) : std::wstring();
    const bool ours = at == self || _wcsicmp(name.c_str(), L"unicorn.dll") == 0;
    char place[400];
    if (at != nullptr)
        std::snprintf(place, sizeof(place), "%ls + 0x%llX (%s)", name.c_str(),
                      static_cast<unsigned long long>(reinterpret_cast<uintptr_t>(r.ExceptionAddress) -
                                                      reinterpret_cast<uintptr_t>(at)),
                      ours ? "La BEAN's own code" : "not La BEAN's own code");
    else
        std::snprintf(place, sizeof(place), "%p (no module: perhaps the emulator's generated code)", r.ExceptionAddress);
    char access[96] = "";
    if (r.ExceptionCode == EXCEPTION_ACCESS_VIOLATION && r.NumberParameters >= 2)
        std::snprintf(access, sizeof(access), ", %s address 0x%llX",
                      r.ExceptionInformation[0] == 0 ? "reading" : r.ExceptionInformation[0] == 1 ? "writing" : "running",
                      static_cast<unsigned long long>(r.ExceptionInformation[1]));
    const char* where = g_crash.where != nullptr ? g_crash.where : "a background thread, or outside La BEAN's own calls";
    SYSTEMTIME t;
    GetLocalTime(&t);
    char text[2048];
    const int n = std::snprintf(text, sizeof(text),
        "La BEAN crash report\r\n"
        "====================\r\n"
        "Time:    %04u-%02u-%02u %02u:%02u:%02u\r\n"
        "Program: %ls\r\n"
        "Plugin:  La BEAN, built %s\r\n"
        "What:    0x%08lX, %s%s\r\n"
        "Where:   %s\r\n"
        "During:  %s\r\n"
        "Thread:  %lu\r\n"
        "Dump:    %s\r\n"
        "\r\n"
        "Please send this file, the .dmp file with the same name and plugin_log.txt.\r\n"
        "The .dmp file can contain file paths, so also your Windows user name.\r\n",
        t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute, t.wSecond, moduleName(nullptr).c_str(), g_build,
        static_cast<unsigned long>(r.ExceptionCode), codeName(r.ExceptionCode), access, place, where,
        static_cast<unsigned long>(g_crash.threadId), dumpOk ? "written" : "could NOT be written");
    const HANDLE f = CreateFileW(path.c_str(), GENERIC_WRITE, FILE_SHARE_READ, nullptr, CREATE_ALWAYS,
                                 FILE_ATTRIBUTE_NORMAL, nullptr);
    if (f != INVALID_HANDLE_VALUE)
    {
        DWORD done = 0;
        WriteFile(f, text, static_cast<DWORD>(std::clamp(n, 0, int(sizeof(text)) - 1)), &done, nullptr);
        CloseHandle(f);
    }
    if (g_logLine != nullptr)
    {
        char line[480];
        std::snprintf(line, sizeof(line), "CRASH: 0x%08lX, %s%s | %s | during: %s",
                      static_cast<unsigned long>(r.ExceptionCode), codeName(r.ExceptionCode), access, place, where);
        g_logLine(line);
    }
}

void writeReport(WriteDumpFn writeDump)
{
    SYSTEMTIME t;
    GetLocalTime(&t);
    wchar_t name[80];
    std::swprintf(name, 80, L"\\crash_%04u-%02u-%02u_%02u-%02u-%02u_%lu_%d", t.wYear, t.wMonth, t.wDay, t.wHour,
                  t.wMinute, t.wSecond, GetCurrentProcessId(), g_reports.load());
    HANDLE f = INVALID_HANDLE_VALUE;
    std::wstring base;
    for (const auto& folder : g_folder)
    {
        if (folder[0] == 0) continue;
        CreateDirectoryW(folder, nullptr);
        base = std::wstring(folder) + name;
        f = CreateFileW((base + L".dmp").c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (f != INVALID_HANDLE_VALUE) break;
    }
    if (f == INVALID_HANDLE_VALUE) return;
    bool ok = false;
    if (writeDump != nullptr)
    {
        MINIDUMP_EXCEPTION_INFORMATION info{};
        info.ThreadId = g_crash.threadId;
        info.ExceptionPointers = g_crash.pointers;
        info.ClientPointers = FALSE;
        // Stacks, threads and modules only: no heap, so the firmware image stays out of the file.
        const auto type = static_cast<MINIDUMP_TYPE>(MiniDumpNormal | MiniDumpWithThreadInfo | MiniDumpWithUnloadedModules);
        ok = writeDump(GetCurrentProcess(), GetCurrentProcessId(), f, type, &info, nullptr, nullptr) != FALSE;
    }
    CloseHandle(f);
    writeText(base + L".txt", ok);
}

// Only our own crash_* files; the names sort by date.
void removeOldReports(const wchar_t* folder)
{
    if (folder[0] == 0) return;
    const std::wstring dir = std::wstring(folder) + L"\\";
    std::vector<std::wstring> dumps;
    WIN32_FIND_DATAW d;
    const HANDLE h = FindFirstFileW((dir + L"crash_????-??-??_*.dmp").c_str(), &d);
    if (h == INVALID_HANDLE_VALUE) return;
    do dumps.emplace_back(d.cFileName); while (FindNextFileW(h, &d));
    FindClose(h);
    std::sort(dumps.begin(), dumps.end());
    for (size_t i = 0; i + kKeepFiles < dumps.size(); ++i)
    {
        DeleteFileW((dir + dumps[i]).c_str());
        DeleteFileW((dir + dumps[i].substr(0, dumps[i].size() - 4) + L".txt").c_str());
    }
}

unsigned __stdcall helperThread(void*)
{
    // Loaded now, not in the crash: the loader may be what is broken then.
    const HMODULE lib = LoadLibraryExW(L"dbghelp.dll", nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
    const auto writeDump = lib != nullptr
        ? reinterpret_cast<WriteDumpFn>(reinterpret_cast<void*>(GetProcAddress(lib, "MiniDumpWriteDump"))) : nullptr;
    for (const auto& folder : g_folder) removeOldReports(folder);
    const HANDLE events[2] = {g_request, g_quit};
    while (WaitForMultipleObjects(2, events, FALSE, INFINITE) == WAIT_OBJECT_0)
    {
        writeReport(writeDump);
        SetEvent(g_done);
    }
    if (lib != nullptr) FreeLibrary(lib);
    return 0;
}

void report(EXCEPTION_POINTERS* ep, const char* where)
{
    int idle = 0;
    if (!g_busy.compare_exchange_strong(idle, 1))
    {
        // another thread's report is being written: let it finish before the process ends
        for (DWORD waited = 0; g_busy.load() == 1 && waited < kWaitMs; waited += 50) Sleep(50);
        return;
    }
    const EXCEPTION_RECORD& r = *ep->ExceptionRecord;
    const bool again = r.ExceptionCode == g_lastCode && r.ExceptionAddress == g_lastAddress;
    if (again || g_reports.load() >= kMaxReports)
    {
        g_busy.store(0);
        return;
    }
    g_lastCode = r.ExceptionCode;
    g_lastAddress = r.ExceptionAddress;
    g_reports.fetch_add(1);
    g_crash.pointers = ep;
    g_crash.threadId = GetCurrentThreadId();
    g_crash.where = where;
    ResetEvent(g_done);
    SetEvent(g_request);
    g_busy.store(WaitForSingleObject(g_done, kWaitMs) == WAIT_OBJECT_0 ? 0 : 2);
}

LONG WINAPI topFilter(EXCEPTION_POINTERS* ep)
{
    const DWORD me = GetCurrentThreadId();
    if (g_inTop.load() == me) return EXCEPTION_CONTINUE_SEARCH;      // a filter that calls us back
    g_inTop.store(me);
    if (g_active.load() && ep != nullptr && ep->ExceptionRecord != nullptr) report(ep, nullptr);
    const auto previous = g_previous.load();
    const LONG answer = previous != nullptr ? previous(ep) : EXCEPTION_CONTINUE_SEARCH;
    g_inTop.store(0);
    return answer;
}

void pinModule()
{
    HMODULE m = nullptr;
    GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_PIN,
                       reinterpret_cast<LPCWSTR>(&topFilter), &m);
}

#pragma warning(push)
#pragma warning(disable : 4717)         // recursive on purpose
__declspec(noinline) int eatStack(volatile int* p)
{
    volatile int block[1024];
    block[0] = *p;
    return eatStack(block) + block[0];
}
#pragma warning(pop)
} // namespace

void addRef(const juce::File& folder, const juce::File& fallback, const char* build, void (*logLine)(const char*))
{
    const std::lock_guard<std::mutex> lock(g_mutex);
    if (g_refs++ > 0) return;
    const juce::File folders[2] = {folder, fallback};
    for (int i = 0; i < 2; ++i)
    {
        const juce::String path = folders[i].getFullPathName();
        if (path.length() < MAX_PATH - 60) wcscpy_s(g_folder[i], path.toWideCharPointer());
    }
    strncpy_s(g_build, build, _TRUNCATE);
    g_logLine = logLine;
    g_request = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    g_done = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    g_quit = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    if (g_request == nullptr || g_done == nullptr || g_quit == nullptr) return;
    g_thread = reinterpret_cast<HANDLE>(_beginthreadex(nullptr, 0, helperThread, nullptr, 0, nullptr));
    if (g_thread == nullptr) return;
    g_active.store(true);
    // Still in someone's chain from before: installing again would make the chain a loop.
    if (!g_leftInChain)
    {
        const auto previous = SetUnhandledExceptionFilter(topFilter);
        g_previous.store(previous != topFilter ? previous : nullptr);
    }
}

void release()
{
    const std::lock_guard<std::mutex> lock(g_mutex);
    if (--g_refs > 0) return;
    const bool wasActive = g_active.exchange(false);
    if (wasActive && !g_leftInChain)
    {
        const auto top = SetUnhandledExceptionFilter(g_previous.load());
        if (top != topFilter)
        {
            // Someone installed a filter after us and may call ours: put theirs back and stay loaded.
            SetUnhandledExceptionFilter(top);
            g_leftInChain = true;
            pinModule();
        }
    }
    if (g_thread != nullptr)
    {
        SetEvent(g_quit);
        if (WaitForSingleObject(g_thread, 5000) != WAIT_OBJECT_0)
        {
            pinModule();               // a stuck helper must not lose its code; its handles stay open
            g_thread = g_request = g_done = g_quit = nullptr;
            return;
        }
        CloseHandle(g_thread);
    }
    for (HANDLE* h : {&g_request, &g_done, &g_quit})
        if (*h != nullptr) CloseHandle(*h);
    g_thread = g_request = g_done = g_quit = nullptr;
}

int seen(void* exceptionPointers, const char* where) noexcept
{
    auto* ep = static_cast<EXCEPTION_POINTERS*>(exceptionPointers);
    if (g_active.load() && ep != nullptr && ep->ExceptionRecord != nullptr)
    {
        // errors only: debuggers and hosts use other codes for messages (thread names, for example)
        const DWORD code = ep->ExceptionRecord->ExceptionCode;
        if (code == kCppException || (code & 0xF0000000u) == 0xC0000000u) report(ep, where);
    }
    return EXCEPTION_CONTINUE_SEARCH;
}

void crashNow(bool overflowStack)
{
    volatile int one = 1;
    if (overflowStack) one = eatStack(&one);
    volatile int* volatile nowhere = nullptr;
    *nowhere = one;
}

} // namespace podscheme::crash

#else

namespace podscheme::crash
{
void addRef(const juce::File&, const juce::File&, const char*, void (*)(const char*)) {}
void release() {}
int seen(void*, const char*) noexcept { return 0; }
void crashNow(bool) {}
} // namespace podscheme::crash

#endif
