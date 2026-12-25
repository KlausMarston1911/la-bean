// C53: what the standalone app adds to the window: its sound settings, shown on a plate like the help.
//
// The window (PodAudioProcessorEditor) draws the plate "audio" and works it; the app (PodStandalone.cpp)
// knows the sound devices. In a DAW there is no app: current() is null and nothing of this shows.
#pragma once

#include <juce_core/juce_core.h>
#include <vector>

namespace podscheme
{

struct AppHost
{
    struct Row { juce::String id, name, value, hint; bool works = true; };      // works = a click opens its list
    struct Choice { juce::String text; bool lit = false; };

    virtual ~AppHost() = default;
    virtual std::vector<Row> rows() = 0;
    virtual std::vector<Choice> choices(const juce::String& row) = 0;           // empty = the click alone does it
    virtual bool pick(const juce::String& row, int index) = 0;                  // false = the list stays open
    virtual void command(const juce::String& key) = 0;                          // the plate's buttons
    virtual juce::String hintFor(const juce::String& key) = 0;
    virtual juce::String message() = 0;                                         // what just happened, for a while

    static AppHost*& current() { static AppHost* host = nullptr; return host; }
};

} // namespace podscheme
