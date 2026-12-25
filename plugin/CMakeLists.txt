# The plugin and the standalone app around the engine.
#
# The two codes make the VST3's class ID, by which DAWs find the plugin in saved projects: NEVER change them.
# (A changed version under another name needs other codes, or DAWs will mix the two up.)
juce_add_plugin(LaBEAN
    COMPANY_NAME "La BEAN"
    BUNDLE_ID "labean.labean"
    PLUGIN_MANUFACTURER_CODE Pdsm
    PLUGIN_CODE Pod2
    FORMATS VST3 Standalone
    PRODUCT_NAME "La BEAN"
    DESCRIPTION "Bean-shaped guitar amp and effects emulator, runs your own firmware file"
    IS_SYNTH FALSE
    NEEDS_MIDI_INPUT TRUE
    NEEDS_MIDI_OUTPUT FALSE
    IS_MIDI_EFFECT FALSE
    EDITOR_WANTS_KEYBOARD_FOCUS FALSE
    COPY_PLUGIN_AFTER_BUILD FALSE
    VST3_CATEGORIES "Fx"
    ICON_BIG "${CMAKE_CURRENT_SOURCE_DIR}/Assets/icon.png"
)

target_sources(LaBEAN PRIVATE
    Source/PodAudioProcessor.cpp
    Source/PodAudioProcessorEditor.cpp
    Source/PodWindowPictures.cpp
    Source/PodSounds.cpp
    Source/PodCrashReport.cpp
)

target_compile_definitions(LaBEAN PUBLIC
    LABEAN_DEBUG_LOG=$<BOOL:${LABEAN_DEBUG_LOG}>
    JUCE_USE_CUSTOM_PLUGIN_STANDALONE_APP=1      # Source/PodStandalone.cpp
    JUCE_ASIO=1                                  # only the standalone app uses it
    JUCE_WEB_BROWSER=0
    JUCE_USE_CURL=0
    JUCE_VST3_CAN_REPLACE_VST2=0
    JUCE_DISPLAY_SPLASH_SCREEN=0
    JUCE_REPORT_APP_USAGE=0
    JUCE_STRICT_REFCOUNTEDPOINTER=1
)

target_link_libraries(LaBEAN PRIVATE
    podengine
    juce::juce_audio_utils
    juce::juce_audio_processors
    juce::juce_audio_devices
    juce::juce_audio_formats
    juce::juce_data_structures
    juce::juce_gui_basics
    juce::juce_gui_extra
    juce::juce_core
)

# The window's pictures, as a Windows resource of the two linked targets.
configure_file("${CMAKE_CURRENT_SOURCE_DIR}/Assets/window_pictures.rc.in"
               "${CMAKE_CURRENT_BINARY_DIR}/window_pictures.rc" @ONLY)
set_source_files_properties("${CMAKE_CURRENT_BINARY_DIR}/window_pictures.rc" PROPERTIES
    OBJECT_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/Assets/window.pak")
foreach(format LaBEAN_VST3 LaBEAN_Standalone)
    target_sources(${format} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/window_pictures.rc")
endforeach()

target_sources(LaBEAN_Standalone PRIVATE Source/PodStandalone.cpp)
