// C55: a laptop in a battery-saving mode can run too slowly for the emulator; the sound then has gaps at any
// buffer size (NOTE_C55_POWER.md). The app says so. It only reads the power mode and never changes it: Windows
// can get stuck on a plan that a program has set (the user, 2026-12-24).
#pragma once

#include <juce_core/juce_core.h>
#include <atomic>
#include <windows.h>

namespace podscheme
{

// Not to be slowed down as a program in the background, and a true 1 ms clock: about this program alone, gone when
// it ends. Two calls: Windows 10 does not know the second flag and would refuse both.
inline juce::String askForSpeed()
{
    juce::String did;
    auto off = [](ULONG what)
    {
        PROCESS_POWER_THROTTLING_STATE s{};
        s.Version = PROCESS_POWER_THROTTLING_CURRENT_VERSION;
        s.ControlMask = what;
        s.StateMask = 0;
        return SetProcessInformation(GetCurrentProcess(), ProcessPowerThrottling, &s, sizeof s) != 0;
    };
    did << "slowing down in the background: " << (off(PROCESS_POWER_THROTTLING_EXECUTION_SPEED) ? "off" : "not settable");
    did << ", coarse clock: " << (off(PROCESS_POWER_THROTTLING_EXECUTION_SPEED | PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION) ? "off" : "not settable");
    return did;
}

class PowerWatch
{
public:
    enum State { fine, battery, saving };                  // saving = a battery-saving mode, plugged in or not

    PowerWatch()
    {
        // Windows 10 1809 and later tell the mode, and every change of it. An older one: only battery or not.
        if (auto* dll = GetModuleHandleW(L"powrprof.dll") != nullptr ? GetModuleHandleW(L"powrprof.dll") : LoadLibraryW(L"powrprof.dll"))
        {
            auto* begin = reinterpret_cast<Register>(GetProcAddress(dll, "PowerRegisterForEffectivePowerModeNotifications"));
            m_end = reinterpret_cast<Unregister>(GetProcAddress(dll, "PowerUnregisterFromEffectivePowerModeNotifications"));
            if (begin != nullptr && m_end != nullptr && FAILED(begin(1, &PowerWatch::changed, this, &m_handle))) m_handle = nullptr;
        }
    }
    ~PowerWatch() { if (m_handle != nullptr) m_end(m_handle); }       // waits for a call that is running

    State state() const
    {
        if (m_pretend >= 0) return State(m_pretend);
        const int mode = m_mode;
        SYSTEM_POWER_STATUS s{};
        const bool onBattery = GetSystemPowerStatus(&s) && s.ACLineStatus == 0;
        if (mode == 0 || mode == 1 || (onBattery && s.SystemStatusFlag == 1)) return saving;
        return onBattery ? battery : fine;
    }
    // For the title bar: for a while after the start or a change, and again whenever the sound had a gap.
    juce::String warning(double nowMs, uint64_t gaps)
    {
        const auto s = state();
        if (s != m_seen) m_until = s != fine ? nowMs + kShowMs : 0.0;
        else if (s != fine && gaps > m_gaps) m_until = nowMs + kShowMs;
        m_seen = s;
        m_gaps = gaps;
        if (s == fine || nowMs >= m_until) return {};
        return s == saving ? "Battery saving is on - may crackle" : "On battery - better to plug it in";
    }
    juce::String row() const
    {
        const auto s = state();
        return s == saving ? "Battery-saving mode: may crackle" : s == battery ? "On battery: better to plug it in" : juce::String();
    }
    juce::String forLog() const
    {
        SYSTEM_POWER_STATUS s{};
        GetSystemPowerStatus(&s);
        static const char* const names[] = { "battery saver", "better battery", "balanced", "high performance", "best performance", "game", "mixed reality" };
        const int m = m_mode;
        return juce::String("power mode ") + (m >= 0 && m < 7 ? names[m] : "unknown") + ", " + (s.ACLineStatus == 0 ? "on battery" : s.ACLineStatus == 1 ? "plugged in" : "battery unknown");
    }
    void pretend(int state) { m_pretend = state; }         // the self-test

    static constexpr double kShowMs = 12000.0;

private:
    using Callback = void(WINAPI*)(int, void*);
    using Register = HRESULT(WINAPI*)(ULONG, Callback, void*, void**);
    using Unregister = HRESULT(WINAPI*)(void*);
    static void WINAPI changed(int mode, void* self) { static_cast<PowerWatch*>(self)->m_mode = mode; }     // on a thread of Windows

    std::atomic<int> m_mode{-1};
    void* m_handle = nullptr;
    Unregister m_end = nullptr;
    int m_pretend = -1;
    State m_seen = fine;
    uint64_t m_gaps = 0;
    double m_until = 0.0;
};

} // namespace podscheme
