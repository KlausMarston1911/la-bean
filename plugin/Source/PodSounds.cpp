// C44: undo, redo, A/B compare and sound files, for the window.
//
// The POD's own edit buffer is the truth about a sound, so a step back is not a list of parameters
// set one by one (an amp change alone makes the POD load that amp's knobs) but the POD's buffer
// itself, sent back as one message, the way a project is restored (C31). Around it go the five
// settings that are the plugin's or the hardware's and in no preset: the output level knob, MASTER,
// the input level, the DIRECT/AMP switch and the outputs in use (C45: a sound file without them came
// back 15 dB quieter and in mono), and where each knob stood exactly.
//
// Everything here runs on the message thread (the processor's 30 Hz timer and the window).
#include "PodAudioProcessor.h"
#include "PodSettings.h"
#include "podengine.h"

namespace podscheme
{

namespace
{
constexpr size_t kMostSteps = 200;
constexpr double kAroundStillMs = 400.0;      // the five settings have stood still this long
}

const char* PodAudioProcessor::soundAroundId(int i)
{
    const char* const ids[kSoundAround] = { masterVolumeId(), masterGainId(), inputLevelId(), airSwitchId(), outputsUsedId() };
    return ids[i];
}

// Loading a buffer makes the POD round the gate threshold (b16) one step up, every time, but for 0,
// 32, 64 and 96 (measured: hosttest --window, WINDOW_PART=gateload). It is sent one step lower, so it
// comes back as it was. 1, 33 and 65 can't be reached that way: they come back one step up, and stay.
void PodAudioProcessor::sendEditDump(std::vector<uint8_t> dump)
{
    if (dump.size() == 151)
    {
        const int b = (int(dump[40]) << 4) | int(dump[41]);
        if (b > 0 && b < 96 && b % 32 > 1)
        {
            dump[40] = uint8_t((b - 1) >> 4);
            dump[41] = uint8_t((b - 1) & 15);
        }
    }
    m_engine->midiIn(dump.data(), int(dump.size()));
}

void PodAudioProcessor::sayToWindow(const juce::String& text)
{
    m_windowNote = text;
    ++m_windowNoteSeq;
}

// The sound as it stands now; false while anything is still on its way to or from the POD.
bool PodAudioProcessor::captureSound(Sound& s, double now)
{
    bool moved = false;
    for (int i = 0; i < kSoundAround; ++i)
    {
        auto* p = apvts.getParameter(soundAroundId(i));
        const float v = p != nullptr ? p->getValue() : 0.0f;
        if (v != m_aroundSeen[size_t(i)]) { m_aroundSeen[size_t(i)] = v; moved = true; }
    }
    if (moved) m_aroundMs = now;
    s.around = m_aroundSeen;
    if (now - m_aroundMs < kAroundStillMs) return false;
    if (!m_engine || !isFirmwareLoaded() || !m_engine->running() || !m_engine->settled()) return false;
    if (isRestoring() || m_followAfterRestore || m_dumpEditCab >= 0 || m_editDirty || m_editRequestOut ||
        m_gestureBusy.load(std::memory_order_acquire))
        return false;
    {
        const juce::ScopedLock lk(m_editLock);
        if (m_editBuf.empty() || m_editSeqFollowed != m_editSeq) return false;
        s.dump = m_editBuf;
    }
    s.program = m_program.load(std::memory_order_acquire);
    s.edited = (m_engine->panel().segments[2] & 0x80) != 0;
    fineValues(s);
    return true;
}

// The amp, its bank, the effect and the cab are whole numbers the buffer holds exactly; the tuner's
// reference belongs to no sound.
void PodAudioProcessor::fineValues(Sound& s) const
{
    for (int i = 0; i < kNumPots; ++i) s.fine[size_t(i)] = m_potParam[i] != nullptr ? m_potParam[i]->load() : NAN;
    for (int i = 0; i < 14; ++i)
    {
        auto* p = i == 2 || i == 5 || i == 9 ? nullptr : paramForSlot(i);
        s.fine[size_t(kNumPots + i)] = p != nullptr ? p->load() : NAN;
    }
    s.sync = m_ccSync.load(std::memory_order_relaxed);
}

// Puts the controls where they stood; the follow that runs right after this corrects any that the
// POD's buffer contradicts. Every value is announced first, so none is sent to the POD as a move.
void PodAudioProcessor::applyFineValues()
{
    if (!std::exchange(m_fineWaiting, false) || m_soundsReset.load(std::memory_order_acquire)) return;
    m_fineActive = true;
    for (int i = 0; i < kNumPots; ++i)
    {
        const float v = m_fineWant[size_t(i)];
        auto* obj = m_potObj[i];
        if (std::isnan(v) || obj == nullptr || m_potParam[i] == nullptr || m_potParam[i]->load() == v) continue;
        m_potFollowed[i].store(v, std::memory_order_release);
        m_potFollowSet[i] = v;
        obj->setValueNotifyingHost(obj->convertTo0to1(v));
    }
    for (int i = 0; i < 14; ++i)
        if (const float v = m_fineWant[size_t(kNumPots + i)]; !std::isnan(v)) followSlotValue(i, v);
}

void PodAudioProcessor::loadSound(const Sound& s, double now)
{
    for (int i = 0; i < kSoundAround; ++i)
        if (auto* p = apvts.getParameter(soundAroundId(i)); p != nullptr && p->getValue() != s.around[size_t(i)])
        {
            p->beginChangeGesture();
            p->setValueNotifyingHost(s.around[size_t(i)]);
            p->endChangeGesture();
        }
    m_soundNow = s;
    m_soundLoading = true;
    bool same;
    {
        const juce::ScopedLock lk(m_editLock);
        same = m_editBuf == s.dump;
    }
    const int program = m_program.load(std::memory_order_acquire);
    if ((same && s.program == program) || !isEditDump(s.dump.data(), s.dump.size())) return;

    // From here on the sound is the truth about every control, as after a project load (readState).
    invalidateFwValue();
    m_ccSync.store(0, std::memory_order_release);
    m_appliedCab = m_appliedAmpPos = m_appliedAmpBank = -1;
    m_dumpEditCab = -1;
    m_liveValid = false;
    m_followAfterRestore = true;
    m_fineWant = s.fine;
    m_fineSync = s.edited ? s.sync : 0;           // an unedited preset is not touched: EDITED stays dark
    m_fineWaiting = true;
    if (s.program >= 1 && (s.program != program || !s.edited))
    {
        // another preset, or an unedited one: the restore's own steps select the program first, and
        // load the buffer only if the preset doesn't already sound like it (so EDITED stays dark)
        {
            const juce::ScopedLock lk(m_editLock);
            m_pendingEditBuf = s.dump;
        }
        m_restoreProgram.store(s.program, std::memory_order_release);
        m_resendAfterDump = false;
        m_resendAtMs.store(static_cast<juce::int64>(now), std::memory_order_relaxed);
        m_dumpStage.store(1, std::memory_order_release);
        return;
    }
    sendEditDump(s.dump);
    {
        const juce::ScopedLock lk(m_editLock);
        m_editBuf = s.dump;                       // followed on the next tick...
        ++m_editSeq;
    }
    m_editDumpReqMs = now;
    m_editDirty = true;                           // ...and a fresh dump confirms it
    m_editChangedMs = now;
    m_editWaitMs = 400.0;
}

// ---------------------------------------------------------------- C46: silence while loading
void PodAudioProcessor::muteForLoad()
{
    m_loadReadyMs.store(0.0, std::memory_order_relaxed);
    m_loadMuteMs.store(juce::Time::getMillisecondCounterHiRes(), std::memory_order_relaxed);
    m_loadSilent.store(false, std::memory_order_relaxed);
    m_loadMute.store(true, std::memory_order_release);
}

bool PodAudioProcessor::fadedForLoad(double now) const
{
    return m_loadMute.load(std::memory_order_acquire) &&
           (m_loadSilent.load(std::memory_order_acquire) || now - m_loadMuteMs.load(std::memory_order_relaxed) > 150.0);
}

void PodAudioProcessor::serviceLoadMute(double now)
{
    if (!m_loadMute.load(std::memory_order_acquire)) return;
    if (m_soundWant != SoundWant::none) return;    // still fading out; serviceSounds() sets the time then
    if (!m_engine || !isFirmwareLoaded() || !m_engine->running() || !m_engine->settled())
    {
        m_loadReadyMs.store(0.0, std::memory_order_relaxed);       // nothing plays yet anyway
        m_loadMuteMs.store(now, std::memory_order_relaxed);
        return;
    }
    if (m_loadReadyMs.load(std::memory_order_relaxed) <= 0.0) m_loadReadyMs.store(now, std::memory_order_relaxed);
    // whatever goes wrong, the plugin never stays silent
    const bool enough = now - m_loadReadyMs.load(std::memory_order_relaxed) > 5000.0;
    if (!enough)
    {
        // Stage 4 only waits after the POD was sent its sound. What comes later (the controls follow, the
        // knobs are told once more, exactly) changes nothing that can be heard as a jump.
        const int stage = m_dumpStage.load(std::memory_order_acquire);
        if (m_restorePending.load(std::memory_order_acquire) || (stage >= 1 && stage <= 3) ||
            (stage == 0 && m_followAfterRestore && m_resendPending.load(std::memory_order_acquire)))
            m_loadMuteMs.store(now, std::memory_order_relaxed);
        if (now - m_loadMuteMs.load(std::memory_order_relaxed) < 300.0) return;
    }
    m_loadMute.store(false, std::memory_order_release);
}

void PodAudioProcessor::serviceSounds()
{
    const double now = juce::Time::getMillisecondCounterHiRes();
    if (m_soundsReset.exchange(false, std::memory_order_acq_rel))
    {
        m_soundKnown = m_soundLoading = m_fineWaiting = false;
        m_undo.clear();
        m_redo.clear();
        m_compare[0] = m_compare[1] = Sound();
        m_compareSlot = 0;
    }
    Sound s;
    const bool settled = captureSound(s, now);
    if (m_windowHolding) return;                  // a control is in the hand: not a step yet
    if (settled)
    {
        if (!m_soundKnown || m_soundLoading)
        {
            m_soundNow = s;
            m_soundKnown = true;
            m_soundLoading = false;
        }
        else if (s.dump != m_soundNow.dump || s.around != m_soundNow.around || s.program != m_soundNow.program)
        {
            m_undo.push_back(m_soundNow);
            if (m_undo.size() > kMostSteps) m_undo.erase(m_undo.begin());
            m_redo.clear();
            m_soundNow = s;
        }
        else
            m_soundNow.edited = s.edited;         // SAVE: the same sound, no longer edited
    }
    if (m_soundWant == SoundWant::none) return;
    if (!settled)
    {
        if (now - m_soundWantMs > 3000.0)
        {
            m_soundWant = SoundWant::none;
            sayToWindow("Not ready");              // no audio running, the tuner is on, still starting
        }
        return;
    }
    // C46: a file, or a step to a sound with other volumes: the old one fades out before anything changes
    {
        const Sound* to = nullptr;
        if (m_soundWant == SoundWant::load) to = &m_soundFile;
        else if (m_soundWant == SoundWant::undo && !m_undo.empty()) to = &m_undo.back();
        else if (m_soundWant == SoundWant::redo && !m_redo.empty()) to = &m_redo.back();
        else if (m_soundWant == SoundWant::compare && !m_compare[m_compareSlot ^ 1].dump.empty()) to = &m_compare[m_compareSlot ^ 1];
        bool volumes = false;
        if (to != nullptr)
            for (int i = 0; i < kSoundAround; ++i)
                volumes = volumes || (!std::isnan(to->around[size_t(i)]) && to->around[size_t(i)] != m_soundNow.around[size_t(i)]);
        const bool other = to != nullptr && (to->dump != m_soundNow.dump || (to->program >= 1 && to->program != m_soundNow.program));
        if (other && (volumes || m_soundWant == SoundWant::load) && !fadedForLoad(now))
        {
            if (!m_loadMute.load(std::memory_order_acquire)) muteForLoad();
            return;                                // on one of the next ticks
        }
    }
    if (m_loadMute.load(std::memory_order_acquire)) m_loadMuteMs.store(now, std::memory_order_relaxed);
    switch (std::exchange(m_soundWant, SoundWant::none))
    {
        case SoundWant::undo:
        case SoundWant::redo:
        {
            const bool back = m_soundWantWas == SoundWant::undo;
            auto& from = back ? m_undo : m_redo;
            auto& to = back ? m_redo : m_undo;
            if (from.empty()) { sayToWindow(back ? "No more undo" : "No more redo"); break; }
            to.push_back(m_soundNow);
            const Sound target = from.back();
            from.pop_back();
            loadSound(target, now);
            sayToWindow(back ? "Undone" : "Redone");
            break;
        }
        case SoundWant::compare:
        {
            m_compare[m_compareSlot] = m_soundNow;
            m_compareSlot ^= 1;
            if (m_compare[m_compareSlot].dump.empty()) m_compare[m_compareSlot] = m_soundNow;
            else loadSound(Sound(m_compare[m_compareSlot]), now);
            sayToWindow(m_compareSlot == 0 ? "Compare A" : "Compare B");
            break;
        }
        case SoundWant::load:
        {
            m_undo.push_back(m_soundNow);
            m_redo.clear();
            Sound t = m_soundFile;
            // The POD takes a few bytes no control has (b21, b32, b33, b37) only from a preset, never
            // from a loaded buffer, so the sound goes on top of the preset it came from. A plain .syx
            // doesn't say which: the one that is open.
            if (t.program < 1) t.program = m_soundNow.program;
            for (int i = 0; i < kSoundAround; ++i)
                if (std::isnan(t.around[size_t(i)])) t.around[size_t(i)] = m_soundNow.around[size_t(i)];
            loadSound(t, now);
            sayToWindow("Sound loaded");
            break;
        }
        case SoundWant::save:
        {
            const juce::File f = m_soundFileTo;
            const bool ok = f.replaceWithText(soundToText(m_soundNow), false, false, "\n");
            sayToWindow(ok ? "Sound saved" : "Can't save");
            break;
        }
        case SoundWant::none: break;
    }
}

void PodAudioProcessor::wantSound(SoundWant w)
{
    m_soundWant = m_soundWantWas = w;
    m_soundWantMs = juce::Time::getMillisecondCounterHiRes();
}

void PodAudioProcessor::undoSound() { wantSound(SoundWant::undo); }
void PodAudioProcessor::redoSound() { wantSound(SoundWant::redo); }
void PodAudioProcessor::compareSound() { wantSound(SoundWant::compare); }

// ---------------------------------------------------------------- the sound file (.labean)
//
// A small XML text: the POD's edit buffer in hex, the settings around it and the knobs in the
// plugin's own parameter names and units, so it can be read by later versions. Anything missing or
// unknown in it is left as it is. A plain .syx with one edit buffer (the POD's own format, and what
// C44 wrote) is still read: it holds no settings around it.
juce::String PodAudioProcessor::soundToText(const Sound& s)
{
    juce::XmlElement x("LABEAN_SOUND");
    x.setAttribute("version", 1);
    x.setAttribute("program", s.program);         // 1 = 1A ... 36 = 9D
    x.setAttribute("edited", s.edited ? 1 : 0);
    x.setAttribute("sync", int(s.sync));
    auto* a = x.createNewChildElement("SETTINGS");
    for (int i = 0; i < kSoundAround; ++i) a->setAttribute(soundAroundId(i), double(s.around[size_t(i)]));
    auto* k = x.createNewChildElement("CONTROLS");
    for (int i = 0; i < kSoundFine; ++i)
        if (!std::isnan(s.fine[size_t(i)])) k->setAttribute("c" + juce::String(i), double(s.fine[size_t(i)]));
    x.createNewChildElement("PRESET")->addTextElement(juce::String::toHexString(s.dump.data(), int(s.dump.size()), 0));
    return x.toString();
}

bool PodAudioProcessor::soundFromText(const juce::String& text, Sound& s)
{
    const auto x = juce::parseXML(text);
    if (x == nullptr || !x->hasTagName("LABEAN_SOUND")) return false;
    juce::MemoryBlock mb;
    mb.loadFromHexString(x->getChildElementAllSubText("PRESET", {}));
    const auto* d = static_cast<const uint8_t*>(mb.getData());
    if (!isEditDump(d, mb.getSize())) return false;
    s.dump.assign(d, d + mb.getSize());
    const int program = x->getIntAttribute("program", -1);
    s.program = program >= 1 && program <= 36 ? program : -1;
    s.sync = juce::uint32(x->getIntAttribute("sync", 0)) & ((1u << 14) - 1u);
    auto read = [](const juce::XmlElement* e, const juce::String& name, float lo, float hi)
    {
        if (e == nullptr || !e->hasAttribute(name)) return NAN;
        const double v = e->getDoubleAttribute(name, 0.0);
        return std::isfinite(v) ? juce::jlimit(lo, hi, float(v)) : NAN;
    };
    for (int i = 0; i < kSoundAround; ++i) s.around[size_t(i)] = read(x->getChildByName("SETTINGS"), soundAroundId(i), 0.0f, 1.0f);
    for (int i = 0; i < kSoundFine; ++i)
        s.fine[size_t(i)] = read(x->getChildByName("CONTROLS"), "c" + juce::String(i), 0.0f, i < kNumPots ? 1.0f : 10.0f);
    return true;
}

bool PodAudioProcessor::loadSoundFile(const juce::File& f)
{
    juce::MemoryBlock mb;
    const bool read = f.getSize() < 65536 && f.loadFileAsData(mb);
    const auto* p = static_cast<const uint8_t*>(mb.getData());
    Sound s;
    s.edited = true;
    s.around.fill(NAN);
    s.fine.fill(NAN);
    if (read && isEditDump(p, mb.getSize())) s.dump.assign(p, p + mb.getSize());
    else if (!read || !soundFromText(mb.toString(), s)) { sayToWindow("Not a sound"); return false; }
    m_soundFile = std::move(s);
    wantSound(SoundWant::load);
    return true;
}

void PodAudioProcessor::saveSoundFile(const juce::File& f)
{
    m_soundFileTo = f;
    wantSound(SoundWant::save);
}

void PodAudioProcessor::chooseSoundFile(bool save)
{
    const juce::File last(appSettings().getValue("soundFolder"));
    const juce::File start = last.isDirectory() ? last : juce::File::getSpecialLocation(juce::File::userDocumentsDirectory);
    m_chooser = std::make_unique<juce::FileChooser>(save ? "Save this sound as a file" : "Load a sound file",
                                                    save ? start.getChildFile("My sound.labean") : start,
                                                    save ? "*.labean" : "*.labean;*.syx");
    const int flags = save ? juce::FileBrowserComponent::saveMode | juce::FileBrowserComponent::canSelectFiles |
                                 juce::FileBrowserComponent::warnAboutOverwriting
                           : juce::FileBrowserComponent::openMode | juce::FileBrowserComponent::canSelectFiles;
    m_chooser->launchAsync(flags, [this, save](const juce::FileChooser& fc)
    {
        auto chosen = [&]
        {
            const juce::File f = fc.getResult();
            if (f == juce::File()) return;
            appSettings().setValue("soundFolder", f.getParentDirectory().getFullPathName());
            if (save) saveSoundFile(f.withFileExtension("labean"));
            else loadSoundFile(f);
        };
        crash::guarded("a sound file", chosen);
    });
}

} // namespace podscheme
