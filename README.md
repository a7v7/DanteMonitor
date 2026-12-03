# Dante Monitor

A small Windows utility for listening to two Dante Virtual Soundcard (DVS) receive channels on any playback device, such as headphones, a USB interface or laptop speakers. It shows peak meters for both channels.

Version 1 only listens. Set up subscriptions (which Dante transmitter channel feeds which DVS receive channel) in Dante Controller as usual.

## Using it

1. Start DVS. In **WDM** mode it shows up as a normal Windows input. In **ASIO** mode you need a build with [ASIO support](#asio).
2. [Build](#building) and run `DanteMonitor.exe`. It picks the first input with "Dante" in its name, plus your default output.
3. Pick the DVS receive channels for **L** and **R**. **Mono** sends L to both ears.
4. Latency preset:
   - **Low**: 3 ms periods, minimal margin. Try this first on a good machine.
   - **Normal**: 10 ms periods, the default.
   - **Safe**: 20 ms periods, for busy or bursty systems.

Other controls:

- Click a meter to reset peak hold and clip lamps.
- The system menu has **Always on top**.
- Settings are saved to `%APPDATA%\DanteMonitor\settings.ini`.
- If DVS stops or restarts, the app waits for the same device to return. It won't fall back to another input such as the laptop mic.

Status line: `buffer` is the approximate end-to-end buffering inside this app (capture period + FIFO + playback period), not counting Dante network latency. `drift` is the current clock correction, and `dropouts` counts underruns and resyncs after start-up.

### ASIO
With ASIO support built in, the input and output lists also show every registered ASIO driver, as `ASIO: <driver name>`. Each side is independent, so DVS can come in over ASIO and go out to either an ASIO interface or a normal Windows device.

- The list shows installed drivers, whether or not the hardware is connected. If a device isn't available, the status line says so and the app keeps retrying.
- The driver sets the buffer size, so change it in the driver's own control panel. The latency preset then only sets the safety margin on top.
- The output follows the input's sample rate, so an ASIO output device is switched to the DVS rate if it differs.
- ASIO output uses the driver's first two output channels.
- Input and output can't use the same ASIO driver.
- Many ASIO drivers serve one application at a time. Close other applications using DVS over ASIO first.

### Channel count
In WDM mode, Windows shared mode sees as many channels as DVS presents to Windows. If you see only 2, check the DVS channel count and the device's format in Sound Control Panel → Recording → Dante Virtual Soundcard → Advanced.

## How it works

![Signal flow: DVS, capture (WASAPI or ASIO), L/R selection, FIFO, Hermite resampler, playback (WASAPI or ASIO), headphones. A PI loop reads the FIFO fill level and trims the resampler step.](docs/signal-flow.svg)

- Each device goes through WASAPI shared mode via [miniaudio](https://miniaud.io) (single header, included) or through its ASIO driver. The two ASIO drivers run on separate threads.
- The two clocks are unrelated. The playback side pulls through a 4-point Hermite interpolator whose step is trimmed by a critically damped PI loop, with a bandwidth of about 0.01 Hz and a limit of ±2000 ppm. The loop holds the FIFO at a target fill level. It works like a UAC2 async feedback endpoint, but on the host side.
- The loop regulates a *de-quantised* fill estimate. Each capture burst is timestamped and the FIFO is treated as a continuous stream delayed by one burst. Without this, a 10 ms burst size hides drifts of tens of ppm from the controller for minutes.
- If the device starves, the FIFO target grows a little, up to 3×. Large start-up backlogs are skipped rather than drained slowly.

## Building

CMake project. It opens directly in CLion or Visual Studio.

MSVC:
```
cmake -S . -B build
cmake --build build --config Release
```

MinGW cross-compile from Linux:
```
cmake -S . -B build-win -DCMAKE_TOOLCHAIN_FILE=toolchain-mingw64.cmake
cmake --build build-win --target DanteMonitor
```

ASIO support is optional and needs the [Steinberg ASIO SDK](https://www.steinberg.net/developers/), which is not included here. Point CMake at it:
```
cmake -S . -B build -DASIOSDK_DIR=C:/dev/ASIOSDK
```
The SDK is dual-licensed; this project uses it under GPLv3.

Unit test for the drift/FIFO core. It runs on any host and simulates ±25…1000 ppm drift with mismatched periods and scheduling jitter:
```
cmake --build build --target drift_test && ./build/drift_test
```

Compile with `-DDM_DEBUG` to write a per-frame `dm_debug.log` (FIFO fill, target, ppm, underruns) to the working directory.

## Files

| File | What |
|---|---|
| `src/main.cpp` | Win32 UI, device handling, WASAPI via miniaudio |
| `src/monitor_core.h` | SPSC ring, drift-correcting resampler, peak accumulator (platform-independent) |
| `src/asio_device.h` | ASIO driver host (only compiled with `ASIOSDK_DIR`) |
| `src/sample_convert.h` | ASIO sample formats to and from float (platform-independent) |
| `test/drift_test.cpp` | Off-target simulation test for the core |
| `test/convert_test.cpp` | Test for the sample format conversion |
| `res/` | Icon, manifest (common controls v6, DPI aware), version info |
| `docs/` | Signal flow drawing used in this README |
| `miniaudio.h` | miniaudio 0.11.25 (public domain / MIT-0) |

## License

Copyright (C) 2026 Anthony Verbeck

Dante Monitor is licensed under the GNU General Public License, version 3. See [LICENSE](LICENSE). If you distribute a built exe, you must also make its source available under the same license.

`miniaudio.h` is by David Reid and keeps its own license (public domain or MIT-0), given at the end of that file.
