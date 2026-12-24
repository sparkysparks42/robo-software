# robosense

Native C++ sensor daemon. Design history and phases: `Documentation/plan-archive/NATIVE_SENSOR_PLAN.md`. The robot-side
adapter is `drivers/native_hub_proxy.py` (see "The robot on the daemon").

It owns the I2C bus from one thread, publishes each sensor stream to shared memory, and takes
commands on a Unix socket. Python reads the streams through `robosense_py`. It also owns camera capture.

A register read is two bus transfers: the register write, ending in a stop, then the read. The Pi's
controller has no true repeated start, and the kernel driver's emulation of one sometimes loses the
read. A device keeps its register pointer across the stop, so robosense must be the only process using
the bus: another process addressing the same device between the two transfers would move the pointer.

## What runs today

| Stream  | Device             | Default rate | Notes |
|---------|--------------------|--------------|-------|
| battery | INA226 at 0x41     | 0.5 Hz       | Capped at 1 Hz. 10 s moving average + per-cell SoC curve, in the daemon. |
| encoder | Qwiic encoder 0x73 | 50 Hz        | Wrap-safe 16-bit unwrap, software zero, clears a set EEPROM rotation limit. |
| imu     | ICM20948 at 0x69   | 225 Hz       | Read on every data-ready interrupt (GPIO7), stamped with the kernel's edge time. Gyro bias, heading, stationary gate and tilt tracker as `drivers/ICM20948.py`, plus `fast_tilt_deg` / `fast_tilt_ok` / `fast_fx/fy/fz` (`imu.tilt.fast_tau_sec` 0.1 s EMA, schema 4) for the Python tilt safety stop. |
| tip     | (from the IMU)     | on change    | Committed tip-state transitions, as `pop_tip_events()`. Report only. |
| proximity | 2x VL53L4CD at 0x30, 0x31 | 20 Hz | The downward floor pair, ranging continuously at a 20 ms budget. Each poll reads both; a sensor with no new measurement keeps its last reading. |
| distance_array | VL53L5CX at 0x32 | 5 Hz | The 8x8 on the head: distance and target status per zone. Checked for a new frame at `check_hz` (20 Hz, one 4-byte read). |
| optical_flow | PMW3901 on `/dev/spidev0.0` | 100 Hz | Off unless `[optical_flow] enable`. One motion burst per poll (~0.2 ms, SPI, not the I2C bus): dx/dy counts in the sensor's axes, squal, shutter, `surface_ok`, plus the robot-frame IMU yaw (`gyro_yaw_rad`, imu.tilt's up axis) integrated over the same interval. |

The camera (OV9281 through libcamera, 640x400 or the native 1280x800 at an 8 ms frame duration, `vision/pipeline.py`'s
configuration) runs on libcamera's completion thread, placed on `camera.cpus` (core 2) at
`SCHED_FIFO` 5. Each frame's luma plane goes into the frame ring `/dev/shm/robosense.frames`
(8 slots), stamped with `SensorTimestamp` converted to `CLOCK_MONOTONIC`. Readers copy a frame out
(about 45 µs for 640x400, four times that at 1280x800); a slot is reused one ring later, so a zero-copy view could change
under its reader. The camera is independent of the bus: if it fails to start, the sensors still run.
A camera that delivers no frame for `camera.stall_sec` (2 s) is stopped and restarted in place. A restart
still running after `camera.restart_timeout_sec` (10 s) is blocked in libcamera or the kernel driver, which
only a new process undoes: the daemon logs `camera restart failed` and exits, and systemd starts it again.
A build without libcamera has no camera.

The servo board (PCA9685 at 0x40) takes `servo_set` commands, run on the bus thread between sensor
reads. The daemon sets the board up as `servosInit()` leaves it (50 Hz, auto-increment) unless it
already is, so restarting the daemon does not drop a held position.

A sensor that fails bring-up (3 attempts) runs disabled; the daemon keeps going.

The PMW3901 is on its own bus, so it is retried rather than given up on. SPI has no acknowledge: a sensor
that is unplugged, unpowered or not selected reads back as all zeros or all ones without an error, so bring-up
checks the product ID (0x49) and a run of 5 such bursts counts as the sensor lost (`optical_flow lost`). While
it is missing or lost its stream publishes nothing (`rate_hz` 0) and the daemon re-initialises it every
`retry_sec` (30 s; `optical_flow back` when it answers). Its reset and register load (~300 ms) wait the way the
ToF waits do, serving the IMU and the other tasks. With `enable = false` the daemon never opens SPI and removes
any `optical_flow` region an earlier run left.

The ToF sensors use ST's ULDs (`third_party/st_vl53l5cx`, `third_party/st_vl53l4cd`, unmodified)
on robosense's platform layer (`drivers/st_platform/`, `drivers/tof_io.cpp`). All three boot at
0x29, so bring-up sequences the shared addresses: every XSHUT line is claimed first at the level that
keeps its sensor off the bus (floor pair low, the 8x8 high), the 8x8 comes up (an XSHUT pulse, then
found at 0x32 or at 0x29 after a power cycle, about 3.5 s for its firmware), then each floor sensor
in turn is released, configured at 0x29 and moved. While any ToF sensor is enabled, a disabled one's
line is still held; with none enabled the lines are not touched. Three failed reads in a row reset a
sensor through its XSHUT line, at most once a second per sensor. A floor sensor that still answers but
reports no new measurement for `proximity.stall_sec` (1 s) is reset the same way; a static discharge
at the dock can stop its ranging with no bus error. A floor sensor's reset runs in its
own task (`proximity_recovery`); until it is back, that side is published as a fresh invalid reading
(status -1), which the robot treats as a floor sensor error. A floor reset and an 8x8 reset never
overlap, since both put a sensor on 0x29. After three failed 8x8 resets in a row the 8x8 stays in
reset (off the bus) and is retried every 60 s: a VL53L5CX that has locked up holds SDA low whenever
it is released, and only a power cut clears it (on robot2 its XSHUT line is the board's I2C_RST). A
failed 8x8 read is published as an empty, invalid frame, as `SensorHub` does.

Long transfers (the 84 kB firmware upload, the 252-byte frame) go out in `chunk_bytes` pieces (32,
about 0.9 ms at 400 kHz). Between the pieces and through the ULDs' delays the bus thread serves the
IMU interrupt and then every other due task (the scheduler skips the one that is waiting), so the
8x8 does not delay an IMU read by more than one chunk, and a ToF reset or firmware upload does not
pause the encoder or the floor pair. The 8x8's frames are decoded here
rather than by the ULD, which copies each result block by the length the frame states: this
decoder takes only the distance and status blocks, only at the configured zone count, and rejects
a frame whose header and footer stamps differ.

The IMU's output data rate is set on the chip (1125 / (1 + div) Hz), so `rate_hz` is the rate it
produces samples at. The bus thread waits on the interrupt line alongside its scheduler and reads
the IMU as soon as an edge arrives, and again between scheduled reads, so a scheduled read delays
it by at most that one read. If the line cannot be opened (`int_gpio_chip` is the gpiochip label,
`pinctrl-rp1` on a Pi 5) it polls at twice the data rate instead. Edges that arrive while one is
unread are counted as `coalesced`: the registers hold only the newest sample.

## Layout

```
include/robosense/shm_layout.hpp   shared-memory structs and the seqlock (daemon + Python module)
include/robosense/frame_ring.hpp   camera frame ring layout
core/        config (TOML), EDF scheduler, msgpack, CPU placement, shm regions, RAII fd/mmap
camera/      CameraBackend interface, libcamera backend, CameraCapture -> frame ring
drivers/     I2cBus interface + Linux i2c-dev, INA226/battery, Qwiic encoder, ICM20948 + IMU
             filters (imu_filters: bias/heading, stationary gate, tilt), GPIO v2 edge and output
             lines, PCA9685, VL53L5CX and VL53L4CD (tof_io + st_platform/: the ULDs' platform layer)
daemon/      bus-owner thread (daemon.cpp), command socket, main
python/      robosense_py: nanobind module (_native) + command client
config/      one TOML per robot
spikes/      phase-0 hardware spikes (camera_spike, tof_spike)
tests/       GoogleTest suite; tests/data/imu_parity*.csv retain frozen Python-reference fixtures
systemd/     user unit
third_party/ toml++ (header only); ST's VL53L5CX and VL53L4CD ULDs (BSD-3, from
             STMicroelectronics/stm32-vl53l5cx and x-cube-tof1 on GitHub)
```

## Build (on the robot)

```bash
sudo apt-get install libcamera-dev ninja-build libgtest-dev clang-tidy   # once; libcamera-dev is optional
~/robot/robotenv/bin/python -m pip install nanobind scikit-build-core msgpack

cmake -S robosense -B robosense/build -G Ninja -DPython_EXECUTABLE=$HOME/robot/robotenv/bin/python
cmake --build robosense/build
robosense/build/robosense_tests
```

Options: `-DROBOSENSE_SANITIZE=address,undefined` or `thread`, `-DROBOSENSE_BUILD_SPIKES=ON`,
`-DROBOSENSE_WERROR=OFF`. TSan does not run on the Pi 5 kernel (47-bit address space); CI runs it
on x86. CI (`.github/workflows/robosense.yml`) builds with `-Werror`, runs the tests plain, under
ASan+UBSan and under TSan, and runs clang-tidy 14.

The Python module can also be built as a wheel: `pip wheel --no-build-isolation robosense/`.
An in-tree build puts an importable copy in `robosense/build/python` (use `PYTHONPATH`).

## Run

By hand, with `robot.service` and `robosense.service` stopped:

```bash
robosense/build/robosense --config robosense/config/pi5-example.toml
robosense/build/robosense --stats [--reset]      # achieved vs configured rate, lateness, bus time
robosense/build/robosense --check-config FILE
```

`--stats` only talks to the socket, so it is safe beside a running daemon; `robot.service`'s
telemetry resets the window every 10 s, so its `i2c` lines show the longer view.

## The robot on the daemon

The daemon is the robot's sole sensor and camera acquisition backend.
`robotmain.py` builds `drivers/native_hub_proxy.NativeSensorHubProxy`, and the vision child
reads the camera ring and the 8x8 stream for its overlay. The repo's `robot.service` pulls in
`robosense.service` and puts `robosense_py` (`build/python`) on `PYTHONPATH`.
Install steps are in `Documentation/SETUP.md` ("Sensor daemon").

`robosense.service` is `PartOf=robot.service`, so
`systemctl --user restart robot.service` (or `stop`) restarts (or stops) both, the daemon first up
and last down; the IMU heading, bias and the 8x8 firmware load start over. Anything else that touches
the bus or the camera needs `robot.service` stopped. After a C++ change, rebuild and restart
`robot.service`; `systemctl --user restart robosense.service` restarts the daemon alone.

Threads: the bus thread runs on `daemon.bus.cpus` (core 3) at `SCHED_FIFO` `fifo_priority` (10);
the command thread runs on `daemon.other_cpus`. Placement fails soft with a warning.

Failed sensor reads log a WARN: the first one, then one in 20 of that sensor's total.
`daemon.log_every_failure = true` logs every failure that follows a good read instead (the first 5 in
a row, then one in 20), so each isolated bus glitch shows in the journal.

## Python

```python
import robosense_py as rs

rs.latest("battery")            # dict with the SensorHub keys, or None
rs.latest("encoder")
rs.latest("imu")                # ICM20948Reader.latest() keys, plus heading_epoch and read_done_ts
rs.since("tip", cursor)         # tip transitions: from, to, tilt_deg, held_sec, fx/fy/fz
rs.latest("proximity")          # SensorHub.latest_proximity(): nearest valid sensor + "sensors"
rs.latest("distance_array")     # SensorHub.latest_distance_array(): distance_mm, target_status, ...
rs.since("optical_flow", cursor)  # every flow burst: dx, dy, squal, shutter, surface_ok, gyro_*_rad, dt
image, meta = rs.FrameReader().latest()   # uint8 height x width copy; meta: index, ts, exposure_us, ...
cam = rs.RingCamera()           # Picamera2-shaped: vision/pipeline.capture_bundle(cam) works unchanged
samples, cursor, lost = rs.since("encoder", cursor)   # every sample after cursor
rs.reader("encoder").heartbeat_age_sec()             # writer liveness

c = rs.Client()                 # $ROBOSENSE_SOCKET, $XDG_RUNTIME_DIR/robosense.sock, /run/robosense/cmd.sock
c.ping(); c.stats(reset=True)
c.set_rate("encoder", 100.0)
c.reset_encoder_zero()
c.reset_imu_heading()           # returns the new heading_epoch
c.recalibrate_imu()             # re-average the gyro bias; hold still
c.servo_set(1, 54.7)            # pi_servo_hat.move_servo_position(1, 54.7)
rs.ServoHat(c)                  # drop-in for the PiServoHat object drivers/servo.py drives
```

Heading: `heading_deg_total` integrates from the last reset and is never consumed by a reader.
A consumer takes deltas against its own cursor and restarts the cursor when `heading_epoch`
changes, as `SensorHubProxy.pop_heading_delta_deg()` does with `imu_epoch`. `heading_deg` equals
`heading_deg_total`.

Timestamps (`ts`) are `CLOCK_MONOTONIC` seconds, the same clock as `time.monotonic()`.

## Shared memory

`/dev/shm/robosense.<stream>`: a 64-byte header (magic, schema version, sample size, ring
capacity, published count, heartbeat, writer pid, configured rate), a `latest` slot, and a ring
(battery 16, encoder 256, imu 1024, tip 32, proximity 64, distance_array 16, optical_flow 256). Each slot is a seqlock. A restarted daemon adopts a region whose header
matches and recreates one that does not; Python readers reopen a region whose heartbeat is older
than 2 s. Any change to `shm_layout.hpp` structs bumps `kSchemaVersion`.

`vision/robotcamera.roboCamInit()` returns a `RingCamera` reading the daemon's published frames. `RingCamera` yields nothing
once the daemon's heartbeat is more than 1 s old.

## Commands

4-byte big-endian length + msgpack map; the reply echoes `id`.

| cmd | args | reply |
|-----|------|-------|
| `ping` | | `pid`, `schema_version`, `uptime_sec` |
| `stats` | `reset` | per-task `configured_hz`, `achieved_hz`, `runs`, `overruns`, `late_*_us`, `dur_*_us`; `servo_writes`; `camera` (fps, `dropped` sensor frames, `interval_*_us`, `latency_*_us` exposure start to in the ring, `copy_*_us`); `imu` (mode, rates, `edges`, `coalesced`, `not_ready`, `gaps_ge_2x`, `interval_*_us`, `latency_*_us` edge to read done, `read_*_us`); `proximity` per sensor (`readings`, `not_ready`, `errors`, `recoveries`, `stalls`, `read_*_us`); `distance_array` (`frames`, `checks`, `frame_bytes`, `interval_*_us`, `read_*_us`, `check_*_us`, `recoveries`); `optical_flow` (nil when not enabled; else `enabled`, `up`, `down_reason`, `reads`, `errors`, `recoveries`, `failed_starts`, `product_id`, `squal`, `shutter`, `read_*_us`); read `errors` |
| `set_rate` | `stream`, `rate_hz` | applied `rate_hz` for battery, encoder, imu, proximity or optical_flow (battery clamped to 0.05-1 Hz, imu to 4.4-1125 Hz, 0 disables) |
| `reset_encoder_zero` | | the zeroed `sample` |
| `reset_imu_heading` | | `heading_epoch` |
| `recalibrate_imu` | | `heading_epoch` |
| `servo_off` | `channel` | disable PWM on a configured channel (full-off); `servo_set` restores it |
| `servo_set` | `channel`, `position` | applied `position` (clamped to `servo.position_min/max`), `clamped`, `off_count`, `pulse_us` |

## PMW3901 optical flow

`drivers/pmw3901.*` over `drivers/spi_bus.hpp` (spidev) drives the sensor; `drivers/optical_flow.hpp` builds the
stream's samples and recognises a sensor that does not answer. `spikes/pmw3901_spike` reads it directly for bring-up
(with `robot.service` stopped or `[optical_flow] enable = false`, so only one process uses the device). Wiring,
calibration and how the robot uses the stream: `Documentation/OPTICAL_FLOW_PLAN.md`.
