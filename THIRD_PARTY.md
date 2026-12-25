# Parts made by others

| Part | Where | Licence | Changed? |
|---|---|---|---|
| [dsp56300](https://github.com/dsp56300/dsp56300), the DSP emulator by The Usual Suspects | `third_party/dsp56300` | GPLv3 (`third_party/dsp56300/LICENSE.md`) | **Yes**, see below |
| [AsmJit](https://github.com/dsp56300/asmjit) | `third_party/dsp56300/source/asmjit` | zlib (`LICENSE.md` there) | no |
| Intel ITT/JIT profiling API | `third_party/dsp56300/source/vtuneSdk` | GPLv2 or BSD-3-Clause; used under BSD-3-Clause (`licenses/BSD-3-Clause_Intel.txt`) | no |
| Superluminal Performance API headers | `third_party/dsp56300/source/superluminalSdk` | BSD-2-Clause (in the files) | no |
| [zlib](https://zlib.net) | `third_party/zlib` | zlib (in `zlib.h`) | no, only the files needed |
| [JUCE](https://juce.com) 9.0.6 | `third_party/JUCE` | AGPLv3 or JUCE's own; used under the AGPLv3 (`LICENSE.md` there) | **Yes**, see below |
| Steinberg VST3 SDK (in JUCE) | `third_party/JUCE/modules/juce_audio_processors_headless/format_types/VST3_SDK` | MIT (`LICENSE.txt` there) | no |
| Steinberg ASIO SDK headers (in JUCE) | `third_party/JUCE/modules/juce_audio_devices/native/asio` | Steinberg's own or GPLv3; used under the GPLv3 (`LICENSE.txt` there) | no |
| Leather scan "Leather031" by [ambientCG](https://ambientcg.com) | in the window's pictures | CC0 | yes, marks added |
| Fonts Archivo Black and Liberation Sans Narrow | in the window's pictures, as shapes only | OFL; GPLv2 with font exception | no |

JUCE contains more parts by others, each with its licence in its own folder.

## Our changes

**dsp56300**, from commit `8b731966f9792789adc39fe180a8cf68508f816a`, changed in November and December 2026:
interrupt priorities, the pacing of long interrupts, the serial audio clock, and fixes in the interpreter and the
just-in-time compiler. The places are marked `PODSCHEME` in the source, and `patches/dsp56300.diff` has all of them.
Left out: the debugger (wxWidgets), the disassembler, the test runner and the HxD plugin.

**JUCE**, from commit `654bdbc7a9db0dae90849b44abe91f339e9f0768`, changed on 2026-12-24 in one file,
`modules/juce_audio_devices/native/juce_ASIO_windows.cpp`: the buffer size follows the one set in the driver's own
window. Left out: the examples and the extra programs.
