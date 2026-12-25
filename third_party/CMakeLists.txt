# The DSP56300 emulator, without its debugger, test runner and disassembler. base.cmake sets its compiler flags;
# they stay inside this folder.
set(ASMJIT_STATIC TRUE)
include(dsp56300/source/base.cmake)
add_subdirectory(dsp56300/source/asmjit EXCLUDE_FROM_ALL)
add_subdirectory(dsp56300/source/vtuneSdk EXCLUDE_FROM_ALL)
add_subdirectory(dsp56300/source/dsp56kBase EXCLUDE_FROM_ALL)
add_subdirectory(dsp56300/source/dsp56kEmu EXCLUDE_FROM_ALL)
