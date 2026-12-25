// C53: the standalone app. JUCE's own wrapper window, its Options menu, the yellow "input is muted" strip and
// its settings dialog are replaced by the window's own style: a title bar of the same hardware (the picture
// "card.bar") and a plate with the sound settings (PodAppHost.h, drawn by PodAudioProcessorEditor).
// JUCE's StandalonePluginHolder still runs the sound and keeps the settings, in the same file as before.
//
// PODSCHEME_SETTINGS_DIR moves the settings (tests).
#include <juce_audio_plugin_client/detail/juce_CheckSettingMacros.h>
#include <juce_audio_devices/juce_audio_devices.h>
#include <juce_audio_utils/juce_audio_utils.h>
#include <juce_gui_extra/juce_gui_extra.h>
#include <juce_audio_plugin_client/Standalone/juce_StandaloneFilterWindow.h>

#include "PodSettings.h"
#include "PodAppHost.h"
#include "PodAudioProcessorEditor.h"
#include "PodPower.h"

namespace podscheme
{

namespace
{
constexpr double kBarUnits = 44.0, kRim = 14.0;            // the title bar's height; and how far its picture lies over the window below: the leather is one render
juce::String env(const char* name) { return juce::SystemStats::getEnvironmentVariable(name, {}); }

// A multiple of four points: at 125, 150 and 175 % the window below then starts on a whole pixel and stays sharp.
int rimHeight(int width) { return juce::roundToInt(std::ceil(kRim * width / 1252.0)); }
int barHeight(int width) { return juce::jmax(16, juce::roundToInt(kBarUnits * width / 1252.0 / 4.0) * 4); }
}

// ---------------------------------------------------------------- the sound settings
class SoundSettings : public AppHost, private juce::ChangeListener
{
public:
    explicit SoundSettings(juce::StandalonePluginHolder& h)
        : m_holder(h), m_dm(h.deviceManager), m_level(m_dm.getInputLevelGetter())
    {
        m_dm.addChangeListener(this);
        AppHost::current() = this;
        follow(true);
    }
    ~SoundSettings() override
    {
        AppHost::current() = nullptr;
        m_dm.removeChangeListener(this);
    }

    std::function<void()> onReset;

    bool inputOff() const { return bool(m_holder.getMuteInputValue().getValue()); }
    void setInputOff(bool off) { m_holder.getMuteInputValue().setValue(off); keep(); }

    PowerWatch& power() { return m_power; }

    juce::String status()
    {
        auto* d = m_dm.getCurrentAudioDevice();
        if (d == nullptr) return "No sound device - click to choose one";
        if (m_dm.getAudioDeviceSetup().inputDeviceName.isEmpty()) return "No input device - click to choose one";
        if (inputOff()) return "Input is off - click to turn it on";
        auto* unit = dynamic_cast<PodAudioProcessor*>(m_holder.processor.get());
        if (const auto w = m_power.warning(juce::Time::getMillisecondCounterHiRes(), unit != nullptr ? unit->uiStatus().underAfter : 0); w.isNotEmpty()) return w;
        return juce::String(d->getCurrentSampleRate() / 1000.0, 1).replace(".0", "") + " kHz   " +
               juce::String(d->getCurrentBufferSizeSamples()) + " samples   about " + juce::String(juce::roundToInt(delayMs())) + " ms";
    }
    // From the socket to the speakers, as far as the device's driver tells the truth: its own two ways and the unit's.
    double delayMs() const
    {
        auto* d = m_dm.getCurrentAudioDevice();
        if (d == nullptr || d->getCurrentSampleRate() <= 0.0) return 0.0;
        const int unit = m_holder.processor != nullptr ? m_holder.processor->getLatencySamples() : 0;
        return (d->getInputLatencyInSamples() + d->getOutputLatencyInSamples() + unit) * 1000.0 / d->getCurrentSampleRate();
    }
    bool wantsHand() const { return m_dm.getCurrentAudioDevice() == nullptr || inputOff() || m_dm.getAudioDeviceSetup().inputDeviceName.isEmpty(); }

    std::vector<Row> rows() override
    {
        if (const auto power = m_power.state(); power != m_powerSeen) { m_powerSeen = power; m_dirty = true; }
        if (m_dirty) { m_rows = makeRows(); m_dirty = false; }
        for (auto& r : m_rows)
            if (r.id == "signal") r.value = signal();
            else if (r.id == "mute") r.value = inputOff() ? "Off (click to turn it on)" : "On";
        return m_rows;
    }

    std::vector<Choice> choices(const juce::String& row) override
    {
        std::vector<Choice> out;
        const auto setup = m_dm.getAudioDeviceSetup();
        auto* d = m_dm.getCurrentAudioDevice();
        if (row == "system")
            for (auto* t : m_dm.getAvailableDeviceTypes()) out.push_back({ t->getTypeName(), t->getTypeName() == m_dm.getCurrentAudioDeviceType() });
        else if (row == "output" || row == "input")
        {
            const auto now = row == "input" ? setup.inputDeviceName : setup.outputDeviceName;
            for (const auto& n : names(row == "input")) out.push_back({ n, n == now });
            out.push_back({ "None", now.isEmpty() });
        }
        else if (row == "jack" && d != nullptr)
        {
            const auto n = d->getInputChannelNames();
            for (int i = 0; i < n.size(); ++i) out.push_back({ jackName(i, n), i == jack() });
        }
        else if (row == "pair" && d != nullptr)
            for (int i = 0; i + 1 < d->getOutputChannelNames().size(); i += 2) out.push_back({ pairName(i), i == firstOut() });
        else if (row == "rate" && d != nullptr)
            for (const double r : d->getAvailableSampleRates()) out.push_back({ rateText(r), std::abs(r - d->getCurrentSampleRate()) < 1.0 });
        else if (row == "buffer" && d != nullptr)
            for (const int b : buffers(*d)) out.push_back({ bufferText(b, d->getCurrentSampleRate()), b == d->getCurrentBufferSizeSamples() });
        else if (row == "midi")
            for (const auto& m : juce::MidiInput::getAvailableDevices()) out.push_back({ m.name, m_dm.isMidiInputDeviceEnabled(m.identifier) });
        return out;
    }

    bool pick(const juce::String& row, int index) override
    {
        const auto list = choices(row);
        if (row == "mute") { setInputOff(!inputOff()); return true; }
        if (row == "driver")
        {
            juce::MessageManager::callAsync([this, alive = std::weak_ptr<int>(m_alive)] { if (!alive.expired()) driverPanel(); });
            return true;
        }
        if (index < 0 || index >= int(list.size())) return true;
        tell({});                                          // what an earlier choice had to say
        auto setup = m_dm.getAudioDeviceSetup();
        const auto name = list[size_t(index)].text;
        if (row == "midi")                                 // several may be on: the list stays
        {
            const auto all = juce::MidiInput::getAvailableDevices();
            if (index < all.size()) m_dm.setMidiInputDeviceEnabled(all[index].identifier, !list[size_t(index)].lit);
            keep();
            return false;
        }
        if (row == "system")
        {
            if (name == kAsio && name != m_dm.getCurrentAudioDeviceType()) openAsio();
            else m_dm.setCurrentAudioDeviceType(name, true);
            if (m_dm.getCurrentAudioDevice() == nullptr) tell(name == kAsio ? juce::String("The ASIO driver didn't open. Close other programs that use it, or choose another one under Device.")
                                                                             : "No sound device could be opened with \"" + name + "\". Choose an output and an input.");
            keep();
            return true;
        }
        const auto before = setup;
        const auto device = name == "None" && index == int(list.size()) - 1 ? juce::String() : name;
        if (row == "output" || row == "input")
        {
            const bool both = !separate();                 // one device for both ways
            if (row == "output" || both) { setup.outputDeviceName = device; setup.useDefaultOutputChannels = true; }
            if (row == "input" || both) { setup.inputDeviceName = device; setup.useDefaultInputChannels = true; }
            if (both && device != before.outputDeviceName) { setup.sampleRate = kAsioRate; setup.bufferSize = 0; }     // not the last driver's; 0 = the size set in its own window
        }
        else if (row == "jack")
        {
            setup.useDefaultInputChannels = false;
            setup.inputChannels.clear();
            setup.inputChannels.setBit(index);
        }
        else if (row == "pair")
        {
            setup.useDefaultOutputChannels = false;
            setup.outputChannels.clear();
            setup.outputChannels.setRange(index * 2, 2, true);
        }
        else if (auto* d = m_dm.getCurrentAudioDevice())
        {
            if (row == "rate") setup.sampleRate = d->getAvailableSampleRates()[index];
            else if (row == "buffer") setup.bufferSize = buffers(*d)[index];
        }
        const auto error = m_dm.setAudioDeviceSetup(setup, true);
        if (error.isNotEmpty())
        {
            const auto what = error.replace("\n", " ").trim();
            tell(what + (what.endsWithChar('.') ? "" : ".") + (m_dm.setAudioDeviceSetup(before, true).isEmpty() ? " The old setting is back." : ""));
        }
        keep();
        return true;
    }

    void command(const juce::String& key) override
    {
        if (key == "test")
        {
            if (m_dm.getCurrentAudioDevice() == nullptr || m_dm.getAudioDeviceSetup().outputDeviceName.isEmpty()) tell("There is no output to play a tone on.");
            else { m_dm.playTestSound(); tell("You should hear a short tone now."); }
        }
        else if (key == "save" || key == "load") file(key == "save");
        else if (key == "reset")
        {
            // it cannot be undone, so it takes two presses
            if (m_message != kSure || message().isEmpty()) { tell(kSure); return; }
            tell({});
            juce::MessageManager::callAsync([f = onReset] { if (f) f(); });    // the window that is calling goes away
        }
    }

    juce::String hintFor(const juce::String& key) override
    {
        if (key == "test") return "Plays a short tone on the output.";
        if (key == "save") return "Writes everything into one file: the sound, all 36 presets and the settings.";
        if (key == "load") return "Brings such a file back. It replaces the sound, all 36 presets and the settings.";
        if (key == "reset") return "Puts the sound and all 36 presets back to how they came. The sound devices stay.";
        return {};
    }

    double level() const { return m_level->getCurrentLevel(); }
    juce::String message() override { return juce::Time::getMillisecondCounterHiRes() < m_until ? m_message : juce::String(); }

    // the two halves of SAVE ALL and LOAD ALL without the file dialog
    void saveTo(const juce::File& f)
    {
        juce::MemoryBlock data;
        m_holder.processor->getStateInformation(data);
        tell(f.replaceWithData(data.getData(), data.getSize()) ? "Saved: " + f.getFileName() : "Couldn't write the file " + f.getFullPathName());
    }
    void loadFrom(const juce::File& f)
    {
        juce::MemoryBlock data;
        if (!f.loadFileAsData(data) || data.getSize() == 0) { tell("Couldn't read the file " + f.getFullPathName()); return; }
        // JUCE's binary-XML header and a <PodScheme...> state: anything else would only reset things
        if (juce::AudioProcessor::getXmlFromBinary(data.getData(), int(data.getSize())) == nullptr) { tell(f.getFileName() + " is not a file made with SAVE ALL."); return; }
        m_holder.processor->setStateInformation(data.getData(), int(data.getSize()));
        tell("Loaded: " + f.getFileName());
    }

private:
    static constexpr const char* kAsio = "ASIO";           // JUCE's name for it
    static constexpr double kAsioRate = 48000.0;

    // JUCE opens "ASIO4ALL" first wherever it is installed. The interface in use now most likely has a driver of its own.
    juce::String asioDriver()
    {
        juce::AudioIODeviceType* type = nullptr;
        for (auto* t : m_dm.getAvailableDeviceTypes()) if (t->getTypeName() == kAsio) type = t;
        if (type == nullptr) return {};
        type->scanForDevices();
        const auto all = type->getDeviceNames();
        if (auto* p = m_holder.settings.get(); p != nullptr && all.contains(p->getValue("asioDriver"))) return p->getValue("asioDriver");
        auto words = [](const juce::String& s)
        {
            juce::StringArray w;
            w.addTokens(s.toLowerCase().retainCharacters("abcdefghijklmnopqrstuvwxyz0123456789 "), " ", {});
            for (const auto* common : { "asio", "driver", "audio", "usb", "device", "input", "output", "speakers", "microphone", "line", "and", "in", "out", "high", "definition" })
                w.removeString(common);
            for (int i = w.size(); --i >= 0;) if (w[i].length() < 3) w.remove(i);
            w.removeDuplicates(false);
            return w;
        };
        const auto setup = m_dm.getAudioDeviceSetup();
        int best = -1, most = 0;
        for (const auto& device : { setup.inputDeviceName, setup.outputDeviceName })      // the guitar's side first
        {
            const auto have = words(device);
            for (int i = 0; i < all.size(); ++i)
            {
                int n = 0;
                for (const auto& w : words(all[i])) n += have.contains(w) ? 1 : 0;
                if (n > most) { most = n; best = i; }
            }
        }
        if (best < 0) for (int i = 0; i < all.size(); ++i) if (all[i].containsIgnoreCase("asio4all")) best = i;       // works with any device
        return all[juce::jmax(0, best)];
    }

    void openAsio()
    {
        const auto driver = asioDriver();
        if (driver.isEmpty()) { m_dm.setCurrentAudioDeviceType(kAsio, true); return; }
        auto xml = m_dm.createStateXml();                  // keeps the MIDI devices
        if (xml == nullptr)
        {
            xml = std::make_unique<juce::XmlElement>("DEVICESETUP");
            for (const auto& m : juce::MidiInput::getAvailableDevices())
                if (m_dm.isMidiInputDeviceEnabled(m.identifier))
                {
                    auto* e = xml->createNewChildElement("MIDIINPUT");
                    e->setAttribute("name", m.name);
                    e->setAttribute("identifier", m.identifier);
                }
        }
        xml->removeAttribute("audioDeviceName");
        xml->removeAttribute("audioDeviceInChans");
        xml->removeAttribute("audioDeviceOutChans");
        xml->setAttribute("deviceType", kAsio);
        xml->setAttribute("audioInputDeviceName", driver);
        xml->setAttribute("audioOutputDeviceName", driver);
        xml->setAttribute("audioDeviceRate", kAsioRate);
        xml->setAttribute("audioDeviceBufferSize", 0);      // the size set in the driver's own window
        m_dm.closeAudioDevice();
        juce::Thread::sleep(1000);                         // as JUCE does between two systems: the old one lets go of the device late
        m_dm.initialise(m_holder.getNumInputChannels(), m_holder.getNumOutputChannels(), xml.get(), false);
    }

    void driverPanel()
    {
        auto* d = m_dm.getCurrentAudioDevice();
        if (d == nullptr || !d->hasControlPanel()) return;
        tell("If no window opens, this driver has none. Set the buffer here instead.");
        if (d->showControlPanel())                         // it was changed: the device has to be opened anew
        {
            m_dm.closeAudioDevice();
            m_dm.restartLastAudioDevice();
        }
        keep();
    }

    // A driver may offer every multiple of 16 up to thousands: then only the usual ones are listed.
    static juce::Array<int> buffers(juce::AudioIODevice& d)
    {
        const auto all = d.getAvailableBufferSizes();
        if (all.size() <= 18) return all;
        juce::Array<int> some;
        for (const int b : all)
            if (juce::isPowerOfTwo(b) || (b % 3 == 0 && juce::isPowerOfTwo(b / 3)) || b == d.getCurrentBufferSizeSamples() || b == d.getDefaultBufferSize())
                if (b <= 2048 || b == d.getCurrentBufferSizeSamples()) some.add(b);
        return some;
    }

    static constexpr const char* kSure = "RESET puts the sound and all 36 presets back to how they came. Press RESET once more to do it.";

    void changeListenerCallback(juce::ChangeBroadcaster*) override { m_dirty = true; follow(false); }

    // C56: an ASIO driver has a buffer size in its own window, and the app has one. The one changed last counts: a
    // size picked here stays until the driver's changes, also while the app is closed. (ASIO has no way to move the
    // driver's own slider.) The settings keep the driver's size as last seen, and the size in use.
    void follow(bool atStart)
    {
        auto* d = m_dm.getCurrentAudioDevice();
        auto* p = m_holder.settings.get();
        if (d == nullptr || p == nullptr || d->getTypeName() != kAsio) return;
        const int theirs = d->getDefaultBufferSize(), now = d->getCurrentBufferSizeSamples(), before = p->getIntValue("asioDriverSize");
        const double rate = d->getCurrentSampleRate();
        // another driver, or another sample rate (some have a size for each): only remember
        const bool known = before > 0 && p->getValue("asioSizeOf") == d->getName() && std::abs(p->getDoubleValue("asioSizeRate") - rate) < 1.0;
        int want = now;
        if (known && theirs > 0 && theirs != before) want = theirs;
        else if (known && atStart) want = p->getIntValue("asioSize", now);
        p->setValue("asioSizeOf", d->getName());
        p->setValue("asioSizeRate", rate);
        p->setValue("asioDriverSize", theirs);
        if (want != now && d->getAvailableBufferSizes().contains(want))
        {
            auto setup = m_dm.getAudioDeviceSetup();
            setup.bufferSize = want;
            m_dm.setAudioDeviceSetup(setup, true);
            m_dirty = true;
            d = m_dm.getCurrentAudioDevice();
        }
        if (d != nullptr) p->setValue("asioSize", d->getCurrentBufferSizeSamples());
    }

    void keep()                                            // at once, so a crash later loses nothing
    {
        m_dirty = true;
        follow(false);
        m_holder.saveAudioDeviceState();
        if (m_dm.getCurrentAudioDeviceType() == kAsio && m_dm.getCurrentAudioDevice() != nullptr && m_holder.settings != nullptr)
            m_holder.settings->setValue("asioDriver", m_dm.getCurrentAudioDevice()->getName());
        if (auto* file = dynamic_cast<juce::PropertiesFile*>(m_holder.settings.get()); file != nullptr && !file->saveIfNeeded() && message().isEmpty())
            tell("Windows doesn't let the app save its settings. Try it from another folder, such as the Desktop.");
    }

    void tell(const juce::String& s)
    {
        m_message = s;
        m_until = juce::Time::getMillisecondCounterHiRes() + (s == kSure ? 6000.0 : 8000.0);
    }

    bool separate() const
    {
        auto* t = m_dm.getCurrentDeviceTypeObject();
        return t == nullptr || t->hasSeparateInputsAndOutputs();
    }
    juce::StringArray names(bool input) const
    {
        auto* t = m_dm.getCurrentDeviceTypeObject();
        return t != nullptr ? t->getDeviceNames(input) : juce::StringArray();
    }
    int jack() const                                       // the unit has one input: it hears the first active channel
    {
        auto* d = m_dm.getCurrentAudioDevice();
        return d != nullptr ? d->getActiveInputChannels().findNextSetBit(0) : -1;
    }
    int firstOut() const
    {
        auto* d = m_dm.getCurrentAudioDevice();
        return d != nullptr ? d->getActiveOutputChannels().findNextSetBit(0) : -1;
    }
    static juce::String pairName(int i) { return "Outputs " + juce::String(i + 1) + " + " + juce::String(i + 2); }
    static juce::String jackName(int i, const juce::StringArray& n)
    {
        const auto plain = "Input " + juce::String(i + 1);
        const auto name = n[i].trim();
        return name.isEmpty() || name.startsWithIgnoreCase("input channel") || name.equalsIgnoreCase("In " + juce::String(i + 1)) || name.equalsIgnoreCase(plain) ? plain : plain + ": " + name;
    }
    static juce::String rateText(double r) { return juce::String(juce::roundToInt(r)) + " Hz"; }
    static juce::String bufferText(int b, double rate)
    {
        return juce::String(b) + " samples" + (rate > 0.0 ? " (" + juce::String(b * 1000.0 / rate, 1) + " ms)" : juce::String());
    }
    juce::String signal() const
    {
        const double db = 20.0 * std::log10(juce::jmax(1.0e-5, m_level->getCurrentLevel()));
        const int n = juce::jlimit(0, 30, juce::roundToInt((db + 60.0) / 2.0));
        return n > 0 ? juce::String::repeatedString("|", n) : juce::String("-");
    }

    std::vector<Row> makeRows()
    {
        const auto setup = m_dm.getAudioDeviceSetup();
        auto* d = m_dm.getCurrentAudioDevice();
        auto orNone = [](const juce::String& s) { return s.isNotEmpty() ? s : juce::String("None"); };
        std::vector<Row> r;
        r.push_back({ "system", "System", orNone(m_dm.getCurrentAudioDeviceType()), "How the app reaches the sound device. ASIO has the shortest delay, if your interface has a driver for it." });
        r.push_back({ "output", separate() ? "Output" : "Device", orNone(setup.outputDeviceName),
                      separate() ? "Where the sound goes: your speakers or your audio interface." : "The driver of your audio interface. Guitar and sound both go through it." });
        if (d != nullptr && d->getOutputChannelNames().size() > 2)
            r.push_back({ "pair", "Sound on", pairName(juce::jmax(0, firstOut())), "Which two outputs of your interface the speakers are on." });
        if (separate()) r.push_back({ "input", "Input", orNone(setup.inputDeviceName), "Where the guitar comes in: your audio interface." });
        if (d != nullptr && !d->getInputChannelNames().isEmpty())
        {
            const int j = jack();
            r.push_back({ "jack", "Guitar in", j >= 0 ? jackName(j, d->getInputChannelNames()) : juce::String("None"), "The socket of your interface the guitar is plugged into." });
        }
        r.push_back({ "mute", "Input is", {}, "Off at the first start, so that a microphone and speakers can't howl." });
        r.push_back({ "signal", "Signal", {}, "Play: the bar shows what arrives, also while the input is off.", false });
        if (d != nullptr)
        {
            r.push_back({ "rate", "Sample rate", rateText(d->getCurrentSampleRate()), "48000 Hz is a good choice." });
            r.push_back({ "buffer", "Buffer", bufferText(d->getCurrentBufferSizeSamples(), d->getCurrentSampleRate()),
                          d->getTypeName() == kAsio && d->getDefaultBufferSize() != d->getCurrentBufferSizeSamples()
                              ? "This one counts. The driver's own window says " + juce::String(d->getDefaultBufferSize()) + "; change it there and it changes here too."
                              : juce::String("Smaller is quicker under your fingers, larger is safer against clicks.") });
            if (d->hasControlPanel()) r.push_back({ "driver", "Driver", "Open its own settings", "Some drivers only let you change the buffer in their own window." });
        }
        juce::StringArray on;
        const auto midi = juce::MidiInput::getAvailableDevices();
        for (const auto& m : midi)
            if (m_dm.isMidiInputDeviceEnabled(m.identifier)) on.add(m.name);
        r.push_back({ "midi", "MIDI in", midi.isEmpty() ? juce::String("Nothing connected") : on.isEmpty() ? juce::String("Off") : on.joinIntoString(", "),
                      "Foot switches and controllers the app listens to.", !midi.isEmpty() });
        if (const auto power = m_power.row(); power.isNotEmpty())
            r.push_back({ "power", "Power", power, "The emulator needs a steady processor. Plug in, or choose a faster mode: click the battery in the taskbar.", false });
        return r;
    }

    void file(bool save)
    {
        auto at = m_holder.getLastFile();
        if (save && !at.hasFileExtension(".labeanall")) at = (at.isDirectory() ? at : at.getParentDirectory()).getChildFile("La BEAN.labeanall");
        m_chooser = std::make_unique<juce::FileChooser>(save ? "Save everything" : "Load everything", at, save ? "*.labeanall" : "*.labeanall;*");
        using B = juce::FileBrowserComponent;
        m_chooser->launchAsync(B::canSelectFiles | (save ? B::saveMode | B::warnAboutOverwriting : B::openMode), [this, save](const juce::FileChooser& fc)
        {
            const auto f = fc.getResult();
            if (f == juce::File()) return;
            m_holder.setLastFile(fc);
            if (save) saveTo(f);
            else loadFrom(f);
        });
    }

    juce::StandalonePluginHolder& m_holder;
    juce::AudioDeviceManager& m_dm;
    juce::AudioDeviceManager::LevelMeter::Ptr m_level;
    PowerWatch m_power;
    PowerWatch::State m_powerSeen = PowerWatch::fine;
    std::unique_ptr<juce::FileChooser> m_chooser;
    std::shared_ptr<int> m_alive = std::make_shared<int>(0);
    std::vector<Row> m_rows;
    bool m_dirty = true;
    juce::String m_message;
    double m_until = 0.0;
};

// ---------------------------------------------------------------- the title bar
class TitleBar : public juce::Component, private juce::Timer
{
public:
    TitleBar(SoundSettings& s, PodAudioProcessorEditor& e) : m_sound(s), m_editor(e)
    {
        startTimerHz(25);
        m_editor.onPlate = [this] { look(); };             // so that both darken in the same picture
    }
    ~TitleBar() override { m_editor.onPlate = nullptr; }
    std::function<void()> onMinimise, onClose;

    // "options", "min", "quit", "lcd" or nothing: everything else moves the window
    juce::String partAt(juce::Point<float> p) const
    {
        const auto& cards = m_editor.pictures().cards;
        const auto bar = cards.find("bar");
        if (bar == cards.end() || getWidth() <= 0) return {};
        const double f = 1252.0 / getWidth();
        const auto top = m_editor.pictures().window.getY();
        const juce::Point<double> u(p.x * f - 126.0, (p.y - barHeight(getWidth())) * f + top);
        if (bar->second.lcd.contains(u)) return "lcd";
        for (const auto& [id, box] : bar->second.keys)
        {
            const auto b = id == "options" ? box : box.withLeft(box.getX() - 14.0).withWidth(42.0);     // with the sign beside it
            if (b.withY(top - kBarUnits - 4.0).withHeight(kBarUnits + 4.0).contains(u)) return id;
        }
        return {};
    }

    void paint(juce::Graphics& g) override
    {
        const auto& pics = m_editor.pictures();
        if (!pics.ok() || getWidth() <= 0) return;
        const float display = juce::jmax(0.1f, g.getInternalContext().getPhysicalPixelScaleFactor());
        const double px = getWidth() * double(display) / 1252.0;
        const bool dim = m_editor.plateShown();            // darker together with the window below, or the leather would show a step
        if (std::abs(px - m_px) > 1.0e-9 || dim != m_dim) { m_px = px; m_dim = dim; m_pieces.clear(); }
        g.addTransform(juce::AffineTransform::scale(1.0f / display));
        const int down = juce::roundToInt(barHeight(getWidth()) * display);        // where the window below begins: the pictures count from there
        auto draw = [&](const juce::String& name)
        {
            auto it = m_pieces.find(name);
            if (it == m_pieces.end())
            {
                auto p = pics.piece(name, px);
                if (m_dim && p.isValid()) p.img = darker(p.img);
                it = m_pieces.emplace(name, p).first;
            }
            if (it->second.isValid()) g.drawImageAt(it->second.img, it->second.pos.x, it->second.pos.y + down);
        };
        draw("card.bar");
        if (m_down.isNotEmpty() && m_down != "lcd" && m_over) draw("card.bar." + m_down);
        const auto lcd = pics.cards.at("bar").lcd;
        const auto t = m_editor.displayText(m_text, 1.5, m_dim ? 1.0f - PodAudioProcessorEditor::kPlateDim : 1.0f);
        if (t.isValid())
        {
            const double f = px / m_editor.pixelsPerUnit(), wide = (m_text.length() * 6 - 1) * 1.5;
            const double x = (lcd.getCentreX() - wide / 2.0 + 126.0) * px + t.pos.x * f, y = (lcd.getCentreY() - 5.25 - pics.window.getY()) * px + down + t.pos.y * f;
            if (std::abs(f - 1.0) < 1.0e-6) g.drawImageAt(t.img, juce::roundToInt(x), juce::roundToInt(y));
            else g.drawImageTransformed(t.img, juce::AffineTransform::scale(float(f)).translated(float(x), float(y)));
        }
    }

    void mouseMove(const juce::MouseEvent& e) override
    {
        setMouseCursor(partAt(e.position).isEmpty() ? juce::MouseCursor::NormalCursor : juce::MouseCursor::PointingHandCursor);
    }
    void mouseDown(const juce::MouseEvent& e) override { m_down = partAt(e.position); m_over = true; repaint(); }
    void mouseDrag(const juce::MouseEvent& e) override
    {
        const bool over = partAt(e.position) == m_down;
        if (over != m_over) { m_over = over; repaint(); }
    }
    void mouseUp(const juce::MouseEvent& e) override
    {
        const auto part = m_down;
        m_down.clear();
        repaint();
        if (part.isNotEmpty() && partAt(e.position) == part) click(part);
    }
    void click(const juce::String& part)
    {
        if (part == "min") { if (onMinimise) onMinimise(); }
        else if (part == "quit") { if (onClose) onClose(); }
        else if (part == "lcd" && m_sound.inputOff() && m_sound.wantsHand() && m_text.startsWith("Input")) m_sound.setInputOff(false);
        else if (part.isNotEmpty()) m_editor.showAudio(!m_editor.audioShown());
        look();
    }
    juce::String text() const { return m_text; }

private:
    static juce::Image darker(const juce::Image& src)      // the edge that fades into the window below keeps its fade
    {
        auto img = src.convertedToFormat(juce::Image::ARGB).createCopy();
        const juce::Image::BitmapData d(img, juce::Image::BitmapData::readWrite);
        auto less = [](juce::uint8 v) { return juce::uint8(v * (1.0f - PodAudioProcessorEditor::kPlateDim) + 0.5f); };
        for (int y = 0; y < d.height; ++y)
            for (int x = 0; x < d.width; ++x)
            {
                auto* p = reinterpret_cast<juce::PixelARGB*>(d.getPixelPointer(x, y));
                *p = juce::PixelARGB(p->getAlpha(), less(p->getRed()), less(p->getGreen()), less(p->getBlue()));
            }
        return img;
    }
    void timerCallback() override { look(); }
    void look()
    {
        const auto text = m_sound.status();
        const double px = m_editor.pixelsPerUnit();        // the window below makes its pictures at its first paint
        const bool dim = m_editor.plateShown();            // not m_dim: a redraw of the lower edge alone, together with the window, sets that too
        if (text == m_text && px == m_seenPx && dim == m_seenDim) return;
        m_seenDim = dim;
        m_text = text;
        m_seenPx = px;
        repaint();
    }

    SoundSettings& m_sound;
    PodAudioProcessorEditor& m_editor;
    std::map<juce::String, Piece> m_pieces;
    double m_px = 0.0, m_seenPx = 0.0;
    juce::String m_text, m_down;
    bool m_over = false, m_dim = false, m_seenDim = false;
};

// ---------------------------------------------------------------- the window
class AppWindow : public juce::ResizableWindow
{
public:
    explicit AppWindow(std::unique_ptr<juce::StandalonePluginHolder> h)
        : ResizableWindow("La BEAN", juce::Colour(0xff0d0d0d), true), m_holder(std::move(h)), m_shape(*this)
    {
        m_sound = std::make_unique<SoundSettings>(*m_holder);
        m_sound->onReset = [this] { reset(); };
        setConstrainer(&m_shape);
        makeContent();
        setResizable(true, false);

        const auto& displays = juce::Desktop::getInstance().getDisplays();
        juce::Rectangle<int> at(getWidth(), getHeight());
        if (!displays.displays.isEmpty())
        {
            auto* p = m_holder->settings.get();
            const int none = -100000, x = p != nullptr ? p->getIntValue("windowX", none) : none, y = p != nullptr ? p->getIntValue("windowY", none) : none;
            if (x != none && y != none) at.setPosition(x, y);
            else at = at.withCentre(displays.getPrimaryDisplay()->userBounds.toNearestInt().getCentre());
            const auto screen = displays.getDisplayForRect(at)->userBounds.toNearestInt();
            at.setPosition(juce::jlimit(screen.getX(), juce::jmax(screen.getX(), screen.getRight() - at.getWidth()), at.getX()),
                           juce::jlimit(screen.getY(), juce::jmax(screen.getY(), screen.getBottom() - at.getHeight()), at.getY()));
        }
        setBounds(at);
    }

    ~AppWindow() override
    {
        if (auto* p = m_holder->settings.get())
        {
            p->setValue("windowX", getX());
            p->setValue("windowY", getY());
        }
        m_holder->stopPlaying();
        clearContentComponent();
        m_sound = nullptr;
        m_holder = nullptr;
    }

    juce::StandalonePluginHolder& holder() { return *m_holder; }
    SoundSettings& sound() { return *m_sound; }
    TitleBar* bar() { return content() != nullptr ? content()->bar.get() : nullptr; }
    PodAudioProcessorEditor* editor() { return content() != nullptr ? content()->editor.get() : nullptr; }

    void reset()
    {
        m_holder->stopPlaying();
        clearContentComponent();
        m_holder->deletePlugin();
        if (auto* p = m_holder->settings.get()) p->removeValue("filterState");
        m_holder->createPlugin();
        makeContent();
        m_holder->startPlaying();
    }

    juce::BorderSize<int> getBorderThickness() const override { return {}; }
    int getDesktopWindowStyleFlags() const override
    {
        return ResizableWindow::getDesktopWindowStyleFlags() | juce::ComponentPeer::windowHasMinimiseButton | juce::ComponentPeer::windowHasCloseButton;
    }
    WindowControlKind findControlAtPoint(juce::Point<float> p) const override
    {
        auto* c = dynamic_cast<Content*>(getContentComponent());
        return c != nullptr && c->bar->getBounds().toFloat().contains(p) && c->bar->partAt(p - c->bar->getPosition().toFloat()).isEmpty()
                   ? WindowControlKind::caption : WindowControlKind::client;
    }
    void userTriedToCloseWindow() override { juce::JUCEApplicationBase::getInstance()->systemRequestedQuit(); }

private:
    struct Content : juce::Component, private juce::ComponentListener
    {
        Content(AppWindow& w, PodAudioProcessorEditor* e) : editor(e), owner(w)
        {
            bar = std::make_unique<TitleBar>(*w.m_sound, *e);
            bar->onMinimise = [this] { owner.setMinimised(true); };
            bar->onClose = [this] { owner.userTriedToCloseWindow(); };
            addAndMakeVisible(*editor);
            addAndMakeVisible(*bar);                      // over the window's upper edge
            editor->addComponentListener(this);
            setSize(editor->getWidth(), barHeight(editor->getWidth()) + editor->getHeight());
        }
        ~Content() override
        {
            editor->removeComponentListener(this);
            bar = nullptr;
            owner.m_holder->processor->editorBeingDeleted(editor.get());
            editor = nullptr;
        }
        void resized() override
        {
            const juce::ScopedValueSetter<bool> scope(m_busy, true);
            const int h = barHeight(getWidth());
            bar->setBounds(0, 0, getWidth(), h + rimHeight(getWidth()));
            editor->setBounds(0, h, getWidth(), getHeight() - h);
        }
        // the window below took another size itself: its corner, or PANEL
        void componentMovedOrResized(juce::Component&, bool, bool) override
        {
            if (!m_busy) setSize(editor->getWidth(), barHeight(editor->getWidth()) + editor->getHeight());
        }
        std::unique_ptr<PodAudioProcessorEditor> editor;
        std::unique_ptr<TitleBar> bar;
        AppWindow& owner;
        bool m_busy = false;
    };

    // Any size keeps the proportions of the title bar and the window below it.
    struct Shape : juce::ComponentBoundsConstrainer
    {
        explicit Shape(AppWindow& w) : owner(w) {}
        void checkBounds(juce::Rectangle<int>& b, const juce::Rectangle<int>& old, const juce::Rectangle<int>&,
                         bool top, bool left, bool bottom, bool right) override
        {
            auto* e = owner.editor();
            if (e == nullptr || !(top || left || bottom || right)) return;       // only moved
            const double units = 1252.0 / e->getConstrainer()->getFixedAspectRatio();
            int w = left || right ? b.getWidth() : juce::roundToInt(b.getHeight() * 1252.0 / (kBarUnits + units));
            w = juce::jlimit(626, 2504, w);
            const int h = barHeight(w) + juce::roundToInt(w * units / 1252.0);
            b = { left ? old.getRight() - w : b.getX(), top ? old.getBottom() - h : b.getY(), w, h };
        }
        AppWindow& owner;
    };

    Content* content() { return dynamic_cast<Content*>(getContentComponent()); }
    void makeContent() { setContentOwned(new Content(*this, dynamic_cast<PodAudioProcessorEditor*>(m_holder->processor->createEditorAndMakeActive())), true); }

    std::unique_ptr<juce::StandalonePluginHolder> m_holder;
    std::unique_ptr<SoundSettings> m_sound;
    Shape m_shape;
};


// ---------------------------------------------------------------- the app
class App : public juce::JUCEApplication
{
public:
    // The name also makes the name of the settings file: it stays what it was.
    const juce::String getApplicationName() override { return juce::CharPointer_UTF8(JucePlugin_Name); }
    const juce::String getApplicationVersion() override { return JucePlugin_VersionString; }
    bool moreThanOneInstanceAllowed() override { return true; }
    void anotherInstanceStarted(const juce::String&) override {}

    void initialise(const juce::String&) override
    {
        const auto asked = askForSpeed();
        juce::PropertiesFile::Options o;
        o.applicationName = getApplicationName();
        o.filenameSuffix = ".settings";
        o.osxLibrarySubFolder = "Application Support";
        o.folderName = "";
        const auto dir = env("PODSCHEME_SETTINGS_DIR");
        m_settings = dir.isNotEmpty() ? std::make_unique<juce::PropertiesFile>(juce::File(dir).getChildFile("app.settings"), o)
                                      : std::make_unique<juce::PropertiesFile>(settingsFile("App.settings", "POD 2.0 Emulator/POD 2.settings"), o);   // JUCE cut the old name at its dot
        juce::String was;
        if (const auto xml = m_settings->getXmlValue("audioSetup")) was = xml->getStringAttribute("audioInputDeviceName", xml->getStringAttribute("audioDeviceName"));
        m_window = std::make_unique<AppWindow>(std::make_unique<juce::StandalonePluginHolder>(m_settings.get(), false));
        // the interface is not there today and another input was opened, perhaps the computer's microphone: it stays off until asked for
        if (was.isNotEmpty() && m_window->holder().deviceManager.getAudioDeviceSetup().inputDeviceName != was) m_window->sound().setInputOff(true);
        m_window->setVisible(true);
        PodAudioProcessor::dbgLog(nullptr, "%s | %s", asked.toRawUTF8(), m_window->sound().power().forLog().toRawUTF8());
    }

    void shutdown() override
    {
        m_window = nullptr;
        if (m_settings != nullptr) m_settings->saveIfNeeded();
        m_settings = nullptr;
    }

    void systemRequestedQuit() override
    {
        if (m_window != nullptr) m_window->holder().savePluginState();
        if (juce::ModalComponentManager::getInstance()->cancelAllModalComponents())       // an open file dialog first
            juce::Timer::callAfterDelay(100, [] { if (auto* app = juce::JUCEApplicationBase::getInstance()) app->systemRequestedQuit(); });
        else
            quit();
    }

private:
    std::unique_ptr<juce::PropertiesFile> m_settings;
    std::unique_ptr<AppWindow> m_window;
};

} // namespace podscheme

JUCE_CREATE_APPLICATION_DEFINE(podscheme::App)
