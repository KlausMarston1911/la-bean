# La BEAN

A guitar amp and effects plugin in the shape of a bean, for Windows (VST3 and standalone app).

![La BEAN's window, stepping through eight presets](docs/presets.gif)

La BEAN doesn't imitate a sound with new code. It emulates the two chips inside a 2006 bean-shaped guitar
modeller, and that unit's own software runs on them: every knob, button, lamp and preset works because the real
program is working it.

- 32 amps, 15 effects and 1 bean
- The whole unit in the window, and its hidden functions on switches of their own
- Undo and redo, A/B, sounds saved as files, MIDI
- ASIO in the standalone app

La BEAN is free.

## What you need

- Windows 10 or 11, 64-bit, and a DAW that loads VST3 plugins (or use the standalone app)
- **Your own copy of the unit's firmware file, version 2.54 (`.mpf`).** It belongs to its maker, so it isn't
  included, and we can't help you find it. Please don't ask for it or post it here.
- The [Microsoft Visual C++ runtime](https://aka.ms/vs/17/release/vc_redist.x64.exe); most music PCs have it

## Install

1. Download the zip from [Releases](../../releases) and close your DAW.
2. Copy the whole folder `La BEAN.vst3` to `C:\Program Files\Common Files\VST3`.
3. Rescan your plugins, open La BEAN and choose your firmware file. It remembers where the file is.

For the standalone app, run `La BEAN.exe`. The guitar input is off at the first start so that nothing howls: click
the display in the title bar to turn it on. With an audio interface, choose ASIO under OPTIONS.

HELP in the window explains the rest. On a laptop, plug it in: battery-saving modes can make the sound crackle.

## Something wrong?

Open an issue and say what you did, what you expected and what happened, with your DAW, sample rate and buffer size.
If it crashed, look for `crash_....txt` in the `La BEAN debug` folder next to your firmware file. **Never attach the
firmware file.** Don't post the `.dmp` file in public either: it can contain your Windows user name.

For a log, make an empty file called `debug-log` in the `La BEAN debug` folder and start the plugin again.

## Build it yourself

You need Visual Studio 2022 with C++ and CMake 3.22 or newer. Everything else is in this repository.

```
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

[docs/BUILDING.md](docs/BUILDING.md) has the details and a map of the source.

## Licence

La BEAN is free software under the [GNU Affero General Public License, version 3](LICENSE). You may use, change and
share it, as long as you pass on the source under the same licence.
Copyright (C) 2026 Klaus Marston.

The name "La BEAN" and its logo aren't covered by that licence: give a changed version another name. The parts made by
others are listed in [THIRD_PARTY.md](THIRD_PARTY.md).

## Not affiliated

La BEAN is an independent project. It is not affiliated with, endorsed by or connected to Line 6 or Yamaha, and it
contains no firmware or DSP code of theirs. It isn't connected to any other similar project either.
ASIO is a trademark and software of Steinberg Media Technologies GmbH. VST is a trademark of Steinberg Media
Technologies GmbH. All other trademarks belong to their owners.
