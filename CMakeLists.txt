# La BEAN: the plugin (VST3) and the standalone app, for Windows x64.
#
#   cmake -S . -B build -G "Visual Studio 17 2022" -A x64
#   cmake --build build --config Release
#
# Results:
#   build/plugin/LaBEAN_artefacts/Release/VST3/La BEAN.vst3
#   build/plugin/LaBEAN_artefacts/Release/Standalone/La BEAN.exe
cmake_minimum_required(VERSION 3.22)
project(LaBEAN VERSION 1.0.0 LANGUAGES C CXX)

if(NOT MSVC OR NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
    message(FATAL_ERROR "La BEAN builds with Visual Studio 2022 for x64 only.")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(LABEAN_DEBUG_LOG "The plugin always writes La BEAN debug/plugin_log.txt" OFF)
option(LABEAN_TOOLS "Also build the command line tools (cosim, poddecode)" OFF)

add_subdirectory(third_party)
add_subdirectory(third_party/JUCE)

# Release builds keep their debug symbols in a .pdb next to each binary; the binary names it without a folder.
add_compile_options("$<$<CONFIG:Release>:/Zi>")
add_link_options("$<$<CONFIG:Release>:/DEBUG>" "$<$<CONFIG:Release>:/OPT:REF>" "$<$<CONFIG:Release>:/OPT:ICF>"
                 "$<$<CONFIG:Release>:/PDBALTPATH:%_PDB%>")

add_subdirectory(engine)
add_subdirectory(plugin)
