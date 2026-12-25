// Option C10 Step 2: the user settings file (firmware path only -- never in the DAW project).
//
// Line 6's firmware is copyrighted and is never embedded or redistributed: the user picks the
// .mpf once, and its *path* is remembered here. Both the VST3 and the Standalone use the same
// file, so choosing it once is enough for both.
//
// PODSCHEME_SETTINGS_DIR overrides the directory (tests and portable installs keep the file
// next to the artefacts instead of in the user profile).
#pragma once

#include <juce_data_structures/juce_data_structures.h>

namespace podscheme
{

inline constexpr const char* kFirmwarePathKey = "firmwarePath";

// C59: both settings files live in ~/AppData/Roaming/La BEAN. Up to beta 21 they were elsewhere (`before`,
// below ~/AppData/Roaming): the first start copies them, and the old ones stay for an older version. Where the
// new file can't be written (a program that Windows runs with low rights), the old one is used as it is.
// LABEAN_SETTINGS_ROOT = another folder than ~/AppData/Roaming (tests).
inline juce::File settingsFile(const juce::String& name, const juce::String& before)
{
    const juce::String other = juce::SystemStats::getEnvironmentVariable("LABEAN_SETTINGS_ROOT", {});
    const juce::File root = other.isNotEmpty() ? juce::File(other)
                                               : juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory);
    const juce::File now = root.getChildFile("La BEAN").getChildFile(name), old = root.getChildFile(before);
    if (now.existsAsFile() || !old.existsAsFile()) return now;
    const juce::File part = now.getSiblingFile(name + "." + juce::Uuid().toString() + ".tmp");     // never a half-copied file under the real name
    if (now.getParentDirectory().createDirectory().wasOk() && old.copyFileTo(part) && part.moveFileTo(now)) return now;
    part.deleteFile();
    return now.existsAsFile() ? now : old;
}

// ~/AppData/Roaming/La BEAN/Plugin.settings; the standalone app's own file next to it is App.settings.
inline juce::PropertiesFile& appSettings()
{
    static juce::PropertiesFile* file = []
    {
        juce::PropertiesFile::Options o;
        o.applicationName = "La BEAN";
        o.filenameSuffix = ".settings";
        o.folderName = "La BEAN";
        o.osxLibrarySubFolder = "Application Support";
        o.commonToAllUsers = false;
        const juce::String dir =
            juce::SystemStats::getEnvironmentVariable("PODSCHEME_SETTINGS_DIR", {});
        if (dir.isNotEmpty())
            return new juce::PropertiesFile(juce::File(dir).getChildFile("Podscheme.settings"), o);
        return new juce::PropertiesFile(settingsFile("Plugin.settings", "Podscheme/Podscheme.settings"), o);
    }();
    return *file;
}

} // namespace podscheme
