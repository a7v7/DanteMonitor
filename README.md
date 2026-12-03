# Dante Monitor

A small Windows utility for listening to two Dante Virtual Soundcard (DVS) receive channels on any playback device, such as headphones, a USB interface or laptop speakers. It shows peak meters for both channels.

Version 1 only listens. Set up subscriptions (which Dante transmitter channel feeds which DVS receive channel) in Dante Controller as usual.

## Using it

1. Put DVS in **WDM** mode. In ASIO mode DVS doesn't show up in Windows' device list.
2. Run `DanteMonitor.exe`. It picks the first input with "Dante" in its name, plus your default output.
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

### Channel count
In WDM mode, Windows shared mode sees as many channels as DVS presents to Windows. If you see only 2, check the DVS channel count and the device's format in Sound Control Panel → Recording → Dante Virtual Soundcard → Advanced.

## How it works

```
DVS (WDM, Dante/PTP clock) ── WASAPI capture ──► pick L/R ─► SPSC FIFO ─► Hermite resampler ─► WASAPI playback ── headphones (own clock)
                                                                ▲                │
                                                                └── PI loop on ◄─┘ fill level
```

- Both devices go through WASAPI shared mode via [miniaudio](https://miniaud.io) (single header, included).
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

MinGW cross-compile from Linux (how the included exe was built):
```
cmake -S . -B build-win -DCMAKE_TOOLCHAIN_FILE=toolchain-mingw64.cmake
cmake --build build-win --target DanteMonitor
```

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
| `test/drift_test.cpp` | Off-target simulation test for the core |
| `res/` | Icon, manifest (common controls v6, DPI aware), version info |
| `miniaudio.h` | miniaudio 0.11.25 (public domain / MIT-0) |
