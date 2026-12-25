# Building La BEAN

## What you need
- Windows 10 or 11, 64-bit
- Visual Studio 2022 with "Desktop development with C++"
- CMake 3.22 or newer (the one in Visual Studio is fine)

Nothing is downloaded while building.

```
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

The results:
- `build/plugin/LaBEAN_artefacts/Release/VST3/La BEAN.vst3`
- `build/plugin/LaBEAN_artefacts/Release/Standalone/La BEAN.exe`

Keep the path to the folder short: JUCE makes long file names.

## Options
| Option | Default | |
|---|---|---|
| `LABEAN_DEBUG_LOG` | OFF | the plugin always writes its log. When OFF, an empty file `debug-log` in the `La BEAN debug` folder turns it on |
| `LABEAN_TOOLS` | OFF | also builds two command line tools: `poddecode` reads a firmware file, `cosim` runs the two processors in lockstep |

## Map of the source
| Folder | |
|---|---|
| `armcore/` | the emulator of the control processor (ARM7TDMI) |
| `cosim/main.cpp` | the machine: both processors, their memory, the serial links between them, the panel |
| `engine/` | the machine as a library with real-time threads; the analog circuit, the sample rate converter, the firmware file reader |
| `plugin/Source/` | the plugin, its window, the standalone app, the crash report |
| `plugin/Assets/window.pak` | the window's pictures, rendered from a 3D model |
| `third_party/` | see [THIRD_PARTY.md](../THIRD_PARTY.md) |

`armcore/unicorn/unicorn.h` has the function names of the Unicorn emulator, which the machine was first written for.
Nothing of Unicorn itself is used.

## Reading the comments
Labels such as "C38" or "Option C15" are the numbers of our working steps. Some comments name reports (`NOTE_...`,
`REVIEW_...`, `FINDINGS_...`) and tests (`hosttest`) that aren't in this repository.

## Changed versions
If you share a changed version, give it another name, and change `PLUGIN_MANUFACTURER_CODE` and `PLUGIN_CODE` in
`plugin/CMakeLists.txt`. Otherwise DAWs mix it up with La BEAN. If you keep the name, never change the two codes: saved
projects find the plugin by them.
