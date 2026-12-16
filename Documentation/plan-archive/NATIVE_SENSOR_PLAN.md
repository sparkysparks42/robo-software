# Native Sensor Daemon (`robosense`, C++): moving sensor acquisition off Python

## State
Code is in `robosense/` (build, run, install and API: `robosense/README.md`). It is the sole sensor backend (`robot.service` pulls in `robosense.service`; setup in `Documentation/SETUP.md`), and both Pi 4/Pi 5 reference installations now run on it. The Python acquisition fallback and backend switches were removed (former TODO §16). The phase descriptions below retain migration history.

- **Phase 0:** done. CMake skeleton, libcamera capture of the OV9281 (`spikes/camera_spike.cpp`), the VL53L5CX ULD on robosense's platform layer (`spikes/tof_spike.cpp`) and the nanobind module.
- **Phase 1:** done. TOML config, shared memory with ring, command socket, `robosense --stats`, user unit (installed on both reference robots), INA226 and encoder end to end into Python.
- **Phase 2:** done. ICM20948 read on its data-ready interrupt through the kernel GPIO v2 interface, timestamped with the edge; heading, bias, stationary gate and tilt tracker ported. `tests/test_imu_parity.cpp` replays a scripted raw stream through the C++ code and matches the Python reader's output on every sample (`tests/parity/gen_imu_parity.py` regenerates it). `heading_deg_total` plus `heading_epoch` replace a `pop_heading_delta_deg` command: readers take deltas themselves, as `SensorHubProxy` already does. Tip events are a `tip` stream rather than socket pushes.
  - 2026-11-05: the tilt tracker also publishes a fast tilt (`fast_tilt_deg`, `fast_tilt_ok`, `fast_fx/fy/fz`; `imu.tilt.fast_tau_sec`, default 0.1 s, no dwell) for the tilt safety stop (`TILT_STOP_*`). ImuSample grew to 200 bytes and `kSchemaVersion` is 4. The 0.5 s classifier is unchanged, so IMU parity holds.
- **Phase 3:** done. ST's VL53L5CX and VL53L4CD ULDs are vendored unmodified under `third_party/` with robosense's platform layer (`drivers/st_platform/`, `drivers/tof_io.cpp`). Bring-up is `sensor_hub.py`'s: all XSHUT lines claimed at their off level first, the 8x8 (XSHUT pulse, found at 0x32 or the 0x29 boot address), then each floor sensor released and moved in turn; three failed reads reset a sensor through XSHUT. The streams `proximity` and `distance_array` carry `SensorHub`'s sample shapes. Floor-sensor reads skip the ULD's six-read `GetResult()` for one block read; 8x8 frames are decoded with bounds checks instead of by the ULD.
- **Phase 4:** done. `servo_set {channel, position}` is `pi_servo_hat.move_servo_position()` (swing 90, 50 Hz, 1-2 ms) on the bus thread, clamped to `servo.py`'s raw limits; `robosense_py.ServoHat` is a drop-in for the hat object `drivers/servo.py` drives, so its offsets, clamps and ramps stay in Python. The daemon leaves an already-configured board alone (no general-call reset), so its restart does not drop the head.
- **Phase 5:** done, including the live switch on both reference robots. The daemon captures through a `CameraBackend` (libcamera) into a frame ring of 8 copied-out slots (see "Differences"). `robosense_py.RingCamera` gives `vision/pipeline.py` the `capture_request()` it already uses, and `CAMERA_SOURCE = "robosense"` makes `robotcamera.roboCamInit()` use it. Native camera capture is the default and starts with `robosense.service`.
- **Phase 6:** integrated. `drivers/native_hub_proxy.NativeSensorHubProxy` has `SensorHubProxy`'s API on the daemon: IMU, encoder, battery, both ToF streams, tip events, servo and stats in the telemetry's shape, ages recomputed locally, heading deltas against `heading_deg_total` + `heading_epoch`. Its ToF readers return None when the daemon is not publishing, so the forward gate fails closed. `robotmain.py` builds it instead of the i2c child when `SENSOR_BACKEND` is `native` (the tilt, stationary and servo-board setup then happen in the daemon), and the vision child reads the camera ring and the daemon's 8x8 stream for its overlay. Its snapshot `seq` is the newest encoder/floor/8x8/battery stamp, so the map and motion estimator ingest on the same samples as with `SensorHub`. Shadow mode needs both backends on one bus at once, which the shared IMU interrupt line and sensor configuration rule out; parity is checked by replaying recorded data (as the IMU parity test does) and by comparing each backend's numbers in turn.
- **Measured on robot2** (daemon alone, `robot.service` stopped):
  - IMU 225.8 Hz of 225 (the chip's clock runs slightly fast), 0 lost, 0 coalesced, interval p50/p99/max 4.43/4.63/4.74 ms, edge to read done p50/p99 0.83/1.16 ms, of which the read itself (INT_STATUS + 23-byte block at 400 kHz) is 0.82 ms. The Python child measures p95 4.9 ms, max 8.6 ms.
  - Encoder 50.03 Hz; its lateness p99 is now 0.79 ms, which is the IMU read ahead of it. Battery 0.50 Hz.
  - Python: `latest()` 2.4 µs, `since()` lost 0 samples.
  - Servo: the daemon writes the same counts the Python service left for home (tilt 410, pan 329); `servo_set` round trip 293 µs from Python.
  - Camera in the daemon, with the sensors running: 124.96 of 125 fps, 0 dropped, frame interval p99 8.009 ms, exposure start to frame in the ring p50/p99 5.4/5.9 ms, ring copy 0.36 ms. IMU timing unchanged with the camera on. Python `FrameReader.latest()` 45 µs; `pipeline.capture_bundle(RingCamera())` sustains 125 frames/s including undistort.
  - ToF: both floor sensors 20.0 Hz with a new measurement on every poll, 0.82 ms per sensor read; the 8x8 every frame (5.13 Hz, interval p99 200.8 ms, 252-byte frames read in 8.5 ms as 32-byte chunks), 0 read errors over 3 minutes. Readings match the Python service's at the same moment (floor 12.1 / 7.7 cm, 8x8 56/64 valid zones, nearest 191 mm against 197). The 8x8's firmware loads in 3.5-3.9 s, from 0x32 or from 0x29.
  - IMU with every sensor and the camera running: 0 lost, interval p99/max 4.85/5.27 ms, edge to read done p99 1.78 ms. With 128-byte 8x8 chunks it lost 34 samples in 20 s; 64-byte chunks lose none but p99 rises to 5.65 ms.
  - Daemon CPU: the bus thread (IMU, encoder, battery, both floor sensors, the 8x8) 1.1% of one core; with the camera 14.2% in all. The Python i2c child uses 17% of a core for the same sensors.
- **Differences from the sections below:** logging is a small stderr logger (journald) instead of spdlog; GoogleTest comes from the system package (`find_package`) and nanobind from pip (a build dependency of the wheel), so only toml++ and the ST drivers are vendored. TSan runs in CI only, because GCC's TSan does not support the Pi 5 kernel's 47-bit address space. Frames are copied out of the ring rather than viewed in place: a slot is reused 64 ms later at 125 fps, and the copy costs 45 µs. Undistort and rotation stay in Python. Without the interrupt line the IMU is polled at twice its data rate, and the data rate is always configured on the chip (the Python polling path leaves it free-running). The 8x8 is checked for a new frame at 20 Hz (Python: 12 Hz). The floor sensors are read on the daemon's 20 Hz schedule, so `refresh_proximity_now()` and `refresh_distance_array_now()` return the newest sample rather than forcing a read. The Python 10 ms gap between the two floor sensors is gone. A ToF reset or an 8x8 firmware reload (about 3.5 s) no longer holds up the other sensors: through its waits and between its chunks the bus thread runs every other due task, and floor-sensor resets run in their own task. After three failed 8x8 resets in a row the 8x8 stays in reset and is retried every 60 s (a locked-up VL53L5CX holds SDA low until its power is cut).
- **Under `robot.service` on robot2** (daemon with camera, every sensor): spins, straight drives, the forward gate (stopped a drive with the left floor sensor at 10.7 cm), head pans, tag sightings from the camera ring and a relocalize fix from tag 2. After 135° of spins and three drives the IMU heading agreed with the tag fix to 0.6°. Over 73 ten-second windows, motion included, the IMU ran 225.8-225.9 Hz with max interval 5.3 ms and no late samples after startup; the encoder ran 50 Hz. Spin results match the Python backend's (90° CW: 4.97 in, gyro 81.4° at stop, against 4.84-5.18 in and 82.2-84.9°).
- **Regression on robot2 under `robot.service`:** explore 30 min, security, find-april-tag, goto, relocalize 10 min each, follow-face, follow-me, come-here and halloween briefly (motion tests, manual-map and scan not run). With the sensors healthy, over 44 min: IMU 225.81 Hz, 21 of 597,095 samples missed, interval p50/p99/max 4.43/4.88/17.9 ms, jitter (std) 0.126 ms, edge to read done p50/p99 0.84/1.78 ms; encoder 49.97 Hz; floor pair 19.97 Hz; 8x8 5.12 Hz; camera 125.0 fps, 0 dropped, exposure to ring p50 5.5 ms. CPU (one core): daemon 15.4% (camera thread 11.2, bus thread 1.5), 25 MB RSS; whole system 70% of 400%, about 1.0 of 16 GB. The misses came from floor-sensor resets, which then paused the other bus tasks for 0.4-0.9 s (fixed since). One 8x8 lock-up during a motor stall held SDA low through the kernel's 9-clock recovery and I2C_RST; only a power cut cleared it.
- **Floor-sensor faults** (`navigation/floor_watchdog.py`, config `FLOOR_SENSOR_*`): a dropout under 0.15 s rides on the last good reading, a longer one pauses movement until the sensor reads again, and one not back within 5 s ends the behavior with "floor sensor error". The same holds on both backends.
- **Pi 4 migration:** native daemon and adapter built against libcamera 0.2.0; verified coupled service
  startup, frame ring, command socket, IMU/encoder streams, and valid readings from both floor sensors.
  Both floor sensors reported cliffs in the bench position; no motion was requested. The battery monitor
  and 8x8 were unavailable before and after migration. Private calibration and rollback files were retained.
- **Next:** remove the Python sensor path (Documentation/TODO.md "Remove the Python sensor acquisition code").

## Context
All sensor acquisition currently runs in Python. The i2c child process uses `drivers/sensor_hub.py` and `drivers/i2c_proc.py`; the vision child uses `vision/vision_proc.py` and `vision/pipeline.py`. Python costs too much CPU and jitter for 225 Hz IMU reads, chunked 8x8 ToF reads and camera capture.

The goal is one native C++ daemon that:
- runs on 1–2 dedicated cores;
- has a configurable rate for each sensor;
- captures camera frames;
- runs on Raspberry Pi OS now and can later move to JetPack or Peridio Avocado OS;
- serves data to the Python robot stack, which stays in Python (navigation, mapping, vision CV, web UI, telemetry).

Audio is out of scope.

**What it replaces**
- The i2c child, which handles:
  - VL53L5CX 8x8 ToF at 0x32
  - 2× VL53L4CD floor ToF at 0x30 and 0x31
  - ICM20948 IMU at 0x69, with data-ready interrupt on GPIO7
  - Qwiic dual encoder at 0x73
  - INA226 battery monitor at 0x41
  - PCA9685 servo board at 0x40
- The camera capture part of the vision child: OV9281 through picamera2/libcamera.

**What stays the same**
- Clock: `CLOCK_MONOTONIC`.
- The single-writer seqlock pattern from `procs/shm_slot.py`.
- The `SensorHubProxy` API (`drivers/sensor_hub_proxy.py`), so consumers don't change.

**Decisions**
- **Decided:** C++, chosen for native libcamera and Argus, ST's C drivers with no binding layer, and the Jetson/Isaac/ROS 2 ecosystem.
- **Defaults, not confirmed:**
  - shared memory plus a native Python client;
  - the daemon owns the servo board;
  - all of the sensor_hub processing moves into the daemon.

## Toolchain and libraries
- **Language and build:** C++20, CMake ≥ 3.22, Ninja. Built natively on pi5-example. See "Portability rules" below.
- **Camera:** `libcamera` (system package).
- **I2C:** the kernel interface directly (`linux/i2c-dev.h`, `I2C_RDWR` ioctl).
- **GPIO:** a thin wrapper over the kernel's GPIO v2 character-device interface (`linux/gpio.h`, line request plus edge events with kernel timestamps).
  - Bookworm ships libgpiod 1.6, and v2 isn't packaged. Calling the kernel directly avoids that version split across Pi, Jetson and Yocto.
  - GPIO chips are looked up by label, so `gpiochip0` on the Pi 4 vs `gpiochip4` on the Pi 5 stops mattering.
- **ToF drivers:** ST's VL53L5CX and VL53L4CD ULD sources (C), vendored under `third_party/`. Each needs a small platform layer for I2C reads and writes plus a delay.
- **Other sensors:** ICM20948, INA226, the Qwiic encoder reader and the PCA9685 get small hand-written register drivers, ported from the Python versions.
- **Supporting libraries:**
  - toml++ for config (header-only);
  - spdlog for logging;
  - GoogleTest for tests;
  - nanobind for the Python module, which works well with numpy ndarray views; pybind11 if needed;
  - scikit-build-core to build the Python wheel.
- **Making up for C++'s weaker memory safety:**
  - CI builds with `-Wall -Wextra -Werror`;
  - clang-tidy;
  - ASan, UBSan and TSan test runs;
  - RAII for every file descriptor and mmap;
  - no raw `new`.

## Architecture
```
robosense (C++, one process, systemd unit)
  core 3 (SCHED_FIFO 10, isolcpus): bus-owner thread for /dev/i2c-1
       deadline scheduler: IMU on interrupt or at its rate; encoder, floor ToF, 8x8 and battery each at their own rate
       servo writes come from a command queue and only run in idle time between reads
  core 2 (SCHED_FIFO 5): camera thread (libcamera request loop → frame ring)
  core 0-2 (normal): publisher, command socket, health/stats
        |  /dev/shm/robosense.*  (fixed standard-layout structs, schema version, static_asserts on size/offset)
        v
Python: robosense_py (nanobind module) → NativeSensorHubProxy (same API as SensorHubProxy)
        vision child reads frames zero-copy from the frame ring
```

- **One bus-owner thread.** The bus is shared, so reads can't overlap. A single thread with an earliest-deadline schedule does better than one thread per sensor.
  - The IMU data-ready interrupt gets top priority.
  - The 8x8 ToF's chunked reads are split so they never delay the IMU.
  - This takes the place of the `SENSOR_DETERMINISTIC_LOOP` slot table.
- **Portability layer.** Abstract interfaces `I2cBus`, `GpioLine`, `CameraBackend` and `CpuPlacement`.
  - Two camera backends: `LibcameraBackend` for the Pi and Avocado, and later `V4l2Backend` or `ArgusBackend` for Jetson.
  - Thread pinning uses `pthread_setaffinity_np` and `sched_setscheduler`.
- **Configuration.** One TOML file per robot (`pi4-example.toml`, `pi5-example.toml`).
  - For each sensor: `enable`, `rate_hz`, address, XSHUT pin and calibration values.
  - Rates can be changed at runtime with `set_rate`.
  - The sensor constants and their `config_local.py` overrides move into these files.

## Python access
- **Shared-memory layout.** One region per stream. Each region has a header (magic, schema version, seq, write index) followed by:
  - a `latest` seqlock slot (`std::atomic<uint64_t>` seq, acquire/release fences);
  - a **ring of N samples**, so `MotionEstimator` gets every 225 Hz IMU sample instead of only the newest.

  Camera frames use a ring of 4–8 buffers, each 640×480 Y8, stamped with `SensorTimestamp` converted to MONOTONIC.
- **Shared header.** `include/robosense/shm_layout.hpp` is used by both the daemon and the Python module, so the layout is defined in one place.
- **The `robosense_py` nanobind module** provides:
  - `latest(stream)` → dict with the same keys as today's snapshot;
  - `since(stream, cursor)` → batch of ring samples;
  - `latest_frame()` → zero-copy numpy view;
  - optional `wait(stream, timeout)`, a futex on the seq word.
- **Commands** go over a Unix domain socket as length-prefixed msgpack request and reply: `reset_encoder_zero`, `pop_heading_delta_deg`, `set_rate`, servo set, `zero_imu_bias`. Tip-over events are pushed to subscribers on the same socket.
- **Adapter.** A new `drivers/native_hub_proxy.py` copies `SensorHubProxy`'s methods and age-recomputation behaviour. `robotmain.py` picks the backend with `SENSOR_BACKEND = "python" | "native"`.
- **Supervision.** The daemon runs as `robosense.service`, which `robot.service` `Wants=`; it is `PartOf=robot.service`, so one restart or stop covers both. A stale seq makes the proxy report the data as stale. `procs/supervisor.py` stops spawning the i2c child when the backend is native.

## Phases
Development happens on **robot2** (Pi 5).

0. **Spikes:**
   - CMake skeleton building on pi5-example.
   - libcamera capture of the OV9281 with timestamps.
   - ST VL53L5CX ULD with the I2C platform layer.
   - nanobind module reading a shared-memory slot from Python.
1. **Skeleton:**
   - `robosense/` with `core/` (shm layout, scheduler, config), `drivers/`, `daemon/`, `python/` and `third_party/`.
   - TOML config, shared memory, command socket and systemd unit.
   - INA226 and encoder end to end into Python.
2. **IMU:**
   - Interrupt-driven ICM20948 read.
   - Port the heading, bias, tilt, stationary and tip-over logic from `drivers/ICM20948.py`.
   - Parity tests on recorded raw data.
3. **ToF:**
   - XSHUT bring-up and address reassignment (port of `sensor_hub.py:466-597`).
   - Both VL53L4CD and the VL53L5CX.
4. **Servo** commands through the daemon.
5. **Camera:**
   - Frame ring and `CameraBackend`.
   - `vision_proc.py` switched to the frame ring instead of picamera2.
6. **Integration:**
   - `NativeSensorHubProxy`.
   - Compare recorded values and rates with backends run sequentially; never share live hardware.
   - Then the Python i2c child is retired.
## Portability rules (apply from phase 1)
Peridio Avocado OS is Yocto-based. These rules keep a later move to it, or to JetPack, cheap:
- **Clean CMake.** Dependencies are found only through `find_package` or pkg-config, with no hard-coded paths, so Yocto's `inherit cmake` class works without changes.
- **Only one system dependency: libcamera.** toml++, spdlog, GoogleTest, nanobind and the ST drivers are bundled.
- **GPIO through the kernel interface,** not libgpiod.
- **Nothing Pi-only** (no picamera2, raspi-config or Pi GPIO libraries). Board differences live only in the TOML config.
- **Read-only root filesystem friendly.** Config is read from `/etc/robosense/`, and the daemon writes only to `/dev/shm` and `/run`.
- **Platform code behind interfaces.** The camera backend and CPU placement sit behind interfaces, so a Jetson Argus or V4L2 backend can be added later.

**Future work, not in this plan:** a cross-compile toolchain file, a JetPack build, a Yocto/Avocado recipe, and packaging the Python stack for Yocto.

## Critical files
- **New:** `robosense/**` and `drivers/native_hub_proxy.py`.
- **Modified:**
  - `robotmain.py`: backend selection, around lines 719-808.
  - `config.py`: `SENSOR_BACKEND` and the TOML path.
  - `procs/supervisor.py`
  - `vision/vision_proc.py`, `vision/pipeline.py`: frame source.
- **Reference to port:**
  - `drivers/sensor_hub.py`
  - `drivers/ICM20948.py`
  - `drivers/encoders.py`
  - `drivers/ina226.py`
  - `drivers/sensor_battery.py`
  - `drivers/vl53l5cx.py`
  - `drivers/vl53l4cd.py`
  - `drivers/gpio_int.py`
  - `procs/sched.py`
  - `vision/pipeline.py` (timestamp conversion, `FrameDurationLimits`)

## Verification
- **Unit tests:** GoogleTest for the seqlock and ring (multi-threaded torn-read stress under TSan), the scheduler and the config parser.
- **Parity:** record raw I2C samples, replay them through both the Python and the C++ processing, and diff the outputs. Includes heading drift and battery percent.
- **On robot2:**
  - `robosense --stats` shows achieved vs configured rate for each sensor, with jitter p50/p99.
  - Target IMU p99 jitter under 1 ms.
  - Python read-latency test through `robosense_py`.
- **Backend comparison:** run acquisition backends sequentially, stopping both services before switching
  ownership. Never run both backends against the same bus or camera. Compare recorded telemetry and keep
  mocked Python unit tests in CI.
