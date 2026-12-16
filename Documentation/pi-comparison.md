# Raspberry Pi 4 vs Pi 5: CPU and vision timing

The same code on robot1 (Raspberry Pi 4B) and robot2 (Raspberry Pi 5), both with the OV9281 camera and the Coral
USB Accelerator on USB 3. Vision stage times are the per-frame means from the `[TELEMETRY][sensors] vision` line
(`face(dur=…)`, `person(dur=…)`, …); CPU is per process, as a share of one core.

## Idle watch mode

The robot idle, the vision process running person detection and face finding + recognition on the Coral
(`VISION_IDLE_WATCH`), 640x400 frames, 13 Coral face calls per frame (4x3 tiles + the whole frame).

| | robot1 (Pi 4) | robot2 (Pi 5) | Pi 5 vs Pi 4 |
|---|---|---|---|
| Vision frame rate | 3.7 fps | 5.6 fps | 1.5x the frames |
| Vision process CPU | ~117% | 56% | under half |
| Face finding + recognition | 208 ms | 144 ms | 0.69x |
| Capture | 12 ms | 9.7 ms | 0.81x |
| JPEG encode | 11 ms | 2.3 ms | 0.21x |

## Other stages

| | robot1 (Pi 4) | robot2 (Pi 5) | Conditions |
|---|---|---|---|
| AprilTag detection | 53-114 ms | 22 ms | Pi 4 at 640x480; Pi 5 at 640x400, idle and explore alike |
| Person detection (Coral) | 19-23 ms | 14 ms | halloween parked (Pi 4) vs explore (Pi 5): person model alone |
| Person detection (Coral) | 52-61 ms | 32 ms | sharing the Coral with face finding: security at 640x480 (Pi 4) vs idle watch (Pi 5) |
| Vision frame rate, explore | — | 8.3 fps | person + AprilTag, no face finding |

## robot2 at rest

From a 30 s sample at idle in watch mode:

| Process | CPU (one core = 100%) |
|---|---|
| vision | 56% |
| i2c | 18% |
| openai-voice (with the `rowbow` wake-word model) | 11% |
| robotmain | 10% |
| mapping | 0.2% |
| Whole Pi | 23% of 4 cores, 54 °C, never throttled |

The I2C child holds its rates driving or not: IMU 225.7 Hz (1.3 ms reads), encoder 50 Hz, proximity 20 Hz,
8x8 5.2 Hz; the main loop runs at 48.7 Hz.

## What it means

- The Pi 5 roughly halves the CPU-bound work: JPEG encode ~5x faster, AprilTag ~2.5-5x, the CPU side of the
  Coral calls (crop/resize, box decode, USB) ~1.4x. Work that runs on the Coral itself does not change.
- The vision process uses about half the CPU on the Pi 5 while delivering 1.5x the frames, so idle watch mode
  leaves ~3 cores free.
- Bus-bound timings (I2C reads, sensor rates) are set by the bus and the sensors, not the CPU, and match the Pi 4
  tuning.

## Sources

- robot1: idle watch mode at 640x400 (engineering notes 2026-10-27); AprilTag latency
  (`Documentation/plan-archive/TIMEBASE_PLAN.md`); person timings (`Documentation/plan-archive/CORAL_PLAN.md`).
- robot2: the day's telemetry on 2026-10-31 (4187 idle windows, 41 explore windows including sweeps and corner
  escape) and a 30 s per-process `/proc` sample.
