# Robo Hardware

Full hardware inventory, I²C addresses, GPIO pin map, and boot configuration for the `robo`
project. Software architecture, wiring's *behavioral* consequences, and open investigations live in
`README.md`/`AGENTS.md` — this file is the physical/component reference those docs
point to. Differences between the two machines are called out inline.

- **`robot2`** — the robot: a **Raspberry Pi 5** (16 GB, kernel `6.12.x-rpt-rpi-2712`) in the
  tracked/tank-tread chassis, with the **custom motor PCB** (§2, `hardware/custom-hat-pcb.md`),
  OV9281, IMU, encoders, proximity pair, 8×8 ToF, servo HAT, USB mic/speaker and the Coral.
- **`robot1`** — a **Raspberry Pi 4** (Raspberry Pi OS / Debian 12 "Bookworm", kernel
  `6.1.0-rpi8-rpi-v8`) with the same custom motor PCB. The pin map in §6 and the boot entries in §7
  are this machine's.

Optional accessory: a **Coral USB Accelerator** (Edge TPU) for the person and face detectors, on pi5-example.
See §9.

---

## Power architecture (one 5 V buck, no USB-PD)

Read this before debugging a shutdown, a brownout or a USB current limit.

```text
battery pack ─► 5 V buck regulator (fixed 5 V, no USB-PD, no negotiation)
                 ├─► USB-C splitter ─┬─► Raspberry Pi 5 USB-C
                 │                   └─► SparkFun Auto pHAT USB-C (servo/IMU/encoder hat)
                 └─► custom motor PCB +5V_EXT (fans/IR/laser, see hardware/custom-hat-pcb.md)
```

- **One non-PD 5 V source feeds the whole robot.** The Pi 5 sees a plain 5 V supply
  (`usbpd_power_data_objects` reads all zeros). That is why the Pi is told how much current to assume:
  - **Bootloader EEPROM:** `PSU_MAX_CURRENT=5000` (not tracked in git; set with
    `sudo rpi-eeprom-config --edit`). The firmware then skips PD negotiation and assumes a 5 A supply.
  - **`/boot/firmware/config.txt`:** `usb_max_current_enable=1` (tracked in
    `robot-configs/boot_config.pi5-example.txt`), which raises the USB port budget from 600 mA.
  - Both were removed on robot2 on 2026-11-20 to rule them out during a shutdown investigation
    (restoring the defaults did not stop the shutdowns). The tracked boot config still shows the intended setting.
    The stock EEPROM config is `BOOT_UART=1`, `BOOT_ORDER=0xf461`, `NET_INSTALL_AT_POWER_ON=1`.
- **SparkFun Auto pHAT: jumper JP4 must be cut.** Its USB-C 5 V is OR'd through ideal-diode FETs onto
  a `PI-5V` net that connects to header pins 2 and 4 (5 V) through JP4 ("Cut this jumper (JP4) to isolate
  Pi 5V Header from HAT power", Auto pHAT v12 schematic, page 1). With JP4 closed, the Pi's 5 V rail has two
  feeds from the same buck: its own USB-C and the hat's path through the header. The header path bypasses
  the Pi's USB-C input stage (Raspberry Pi warns that power fed in other than through USB-C bypasses the
  Pi's input protection), the two feeds see different cable drops so current circulates unevenly, and servo
  surges pull on the same copper. Cut JP4 so the Pi is powered only by its own USB-C and the hat only by
  its own USB-C. Grounds and the Pi's 3V3 (which the hat's logic uses) stay connected.
- **The PMIC cannot measure anything fed straight from 5 V.** `vcgencmd pmic_read_adc` shows `EXT5V_V` but
  `EXT5V_A` always reads 0; the current drawn through the 5 V pins or the USB-C input stage is not visible.
- **Marginal regulator under sustained load:** see §5 (the speaker volume cap) and the 2026-09-16 `dlib`
  brownouts. Treat any change that raises the sustained current draw as a power-budget change.

---

## 1. Sensors (I²C)

All I²C sensors share one bus (BCM GPIO2/GPIO3 = physical pins 3/5) owned by the native robosense daemon
and scheduled by its bus thread. Motors are **not** on this bus — see §2.

| Component | Model | I²C address | Robot | Notes |
|---|---|---|---|---|
| IMU | ICM20948 | `0x69` default (fallback `0x68`) | both | Daemon bus task, target 225 Hz (robosense TOML); data-ready interrupt on BCM GPIO7/physical pin 26 (CE1). Onboard AK09916 magnetometer at `0x0C` exists on the chip but is unused for heading — measured mag interference is 1.45× the Earth field, gyro wins for everything this robot does. Onboard DMP (sensor fusion) is built but disabled (`imu.use_dmp = false` in the daemon TOML) — measured worse heading accuracy than the raw gyro path. |
| Encoder | Dual encoder reader (ATtiny84) on the SparkFun Auto pHAT; same register map as the SparkFun Qwiic Dual Encoder Reader | `0x73` (default) | both | Daemon bus task, quadrature counts for odometry. Address briefly self-corrupted to `0x38` under bus instability (2026-08-28/29), restored by hand . |
| Proximity (×2, forward-facing/downward-pitched) | VL53L4CD on the Adafruit VL53L4CD Time of Flight Distance Sensor, Adafruit product ID 5396 ([guide](https://learn.adafruit.com/adafruit-vl53l4cd-time-of-flight-distance-sensor)) | Left `0x30`, Right `0x31` | both | Daemon bus task. Primary forward obstacle/cliff gate; fails **closed** on stale/missing data. XSHUT: Left GPIO21 (pin 40), Right GPIO20 (pin 38). |
| 8×8 ToF | VL53L5CX on the SparkFun Qwiic Mini ToF Imager - VL53L5CX, SparkFun SEN-19013 ([product page](https://www.sparkfun.com/sparkfun-qwiic-mini-tof-imager-vl53l5cx.html)) | `0x32` post-boot (boots at `0x29`, shared with the proximity pair's own boot address — XSHUT sequencing at startup avoids the collision) | both | Daemon bus task with non-blocking reads. **Overhead guard only** (catches overhangs, not general obstacles) — co-mounted with the camera on the pan/tilt head. XSHUT: GPIO16 (pin 36). **XSHUT only gates I2C (like the chip's LPn); it does not reset the address**, so after a service restart with no power cut the sensor is still at `0x32` (checked on robot2 2026-10-16). The native driver probes `0x32` before the boot address `0x29`. |
| Battery monitor | INA226 | `0x41` | both | Polled at 0.5 Hz. Percent comes from a NiMH discharge curve, see **Battery pack & state of charge** below (the daemon TOML is the source of truth). The reported voltage is a 10 s moving average of the readings (`battery.filter_window_sec` in the daemon TOML); `voltage_raw_v` is the latest reading. Originally at `0x40`, moved to `0x41` because `0x40` collides with the servo HAT's fixed PCA9685 address. |
| Servo controller | SparkFun Auto pHAT (PCA9685-based; JP4 must be cut, see Power architecture) | `0x40` (fixed) | both | 2 channels used: channel 0 = tilt, channel 1 = pan. |

### Battery pack & state of charge

- **Pack:** 4× 2000 mAh "12V" NiMH packs wired in **parallel** (8000 mAh total). Each pack is
  **10 cells in series** (operator-confirmed 2026-10-14). Pack voltage max is **14.0 V**; logged
  resting voltage fresh off the charger was 13.1 V (1.31 V/cell), idle 12.5–13.0 V.
- **Percent (since 2026-10-14):** the native battery driver, computed from the 10 s moving-average voltage. Per-cell voltage = pack V / `battery.cells_series`
  (10), then linear interpolation through `battery.soc_curve_per_cell`, clamped at both ends:

  | V/cell | SoC | Pack V |
  |---|---|---|
  | ≤1.00 | 0% | ≤10.0 |
  | 1.15 | 10% | 11.5 |
  | 1.23 | 90% | 12.3 |
  | ≥1.40 | 100% | ≥14.0 |

  This follows typical NiMH chemistry: a short drop off full charge, a long flat plateau (80% of
  capacity in 0.8 V of pack voltage, about 10 mV per 1%), then a cliff below about 1.15 V/cell. The
  2026-08-12 overnight discharge fell 10.3 V → 7.2 V in about 4 minutes once the cliff started.
  An empty `battery.soc_curve_per_cell` uses the linear map between the TOML
  `battery.voltage_empty_v` and `battery.voltage_full_v` settings.
- **Behavior thresholds** kept their percent values; the voltages they fire at moved:

  | Behavior | Setting | % | Linear (old) | NiMH curve (now) |
  |---|---|---|---|---|
  | Return home | `BATTERY_RETURN_HOME_PCT` | 20 | 11.12 V | 11.60 V |
  | Stall says "Battery too low to move" | `BATTERY_TOO_LOW_TO_MOVE_PCT` | 20 | — | 11.60 V |
  | Refuse motion | `BATTERY_REFUSE_COMMANDS_PERCENT` | 10 | 10.81 V | 11.50 V |
  | Poweroff | `BATTERY_SHUTDOWN_PERCENT` | 5 | 10.66 V | 10.75 V |

  Return home and refuse motion are now only 0.1 V apart. Return home deliberately skips the
  refuse gate (`robotmain.py`), so the trip home itself can't be refused.
  A drive that stalls for good (explore and scan's route driver, corner escape, dock, follow-me) checks
  the battery before announcing it: at or below `BATTERY_TOO_LOW_TO_MOVE_PCT` it says "Battery too low
  to move" instead of "I am stuck" and sends a hardware alert (`tools/hw_alerts.py`). Explore and scan
  use the lowest reading over the run of stalls, because a weak pack sags under load and climbs back
  within seconds of the motors stopping.
- **Caveats:** the curve points are resting cell voltages, but the INA226 reads under load; motor
  current sags the reading, and the 10 s average smooths only brief sags. On the plateau a small
  voltage swing is a large percent swing (45 mV is about ±4%). The points are a
  typical NiMH curve, not fitted to these cells; one logged full idle discharge would allow a refit.

## 2. Motors & motor driver (GPIO, not I²C)

Chassis is tracked/tank-tread: two DC gear motors, one per side, each driven by its own **Pololu
MAX14870** single-channel carrier board (`drivers/max14870_motor.py`), both on the **custom motor
PCB** (`hardware/custom-hat-pcb.md`) on every robot, Pi 4 and Pi 5. Motors are GPIO-driven — never
attribute I²C bus contention to motor traffic.

### Custom motor PCB pin map

The PCB carries both MAX14870 carriers, the INA226 (battery voltage only, no shunt) and four
FET-switched outputs. `config.py`'s defaults are this pin map:

| Signal | GPIO (BCM) | Physical pin | Config | Notes |
|---|---|---|---|---|
| Left PWM | GPIO19 | 35 | `MOTOR_LEFT_PWM_CHANNEL` | Hardware PWM0, 20 kHz |
| Right PWM | GPIO18 | 12 | `MOTOR_RIGHT_PWM_CHANNEL` | Hardware PWM0, 20 kHz |
| Left DIR | GPIO6 | 31 | `MOTOR_LEFT_DIR_GPIO` | Plain digital output |
| Right DIR | GPIO5 | 29 | `MOTOR_RIGHT_DIR_GPIO` | Plain digital output |
| Left EN | GPIO4 | 7 | `MOTOR_LEFT_EN_GPIO` | Active-low; 10k pull-up holds the driver OFF |
| Right EN | GPIO8 | 24 | `MOTOR_RIGHT_EN_GPIO` | Same. Also SPI0 CE0: keep `dtoverlay=spi0-1cs` out of config.txt |
| Left ~FAULT | GPIO25 | 22 | `MOTOR_LEFT_FAULT_GPIO` | Active-low, 10k pull-up to Pi 3V3 |
| Right ~FAULT | GPIO26 | 37 | `MOTOR_RIGHT_FAULT_GPIO` | Same |
| FAN1 (J4) | GPIO24 | 18 | `POWER_OUTPUT_GPIOS["ir1"]` | Low-side FET, active-high, 100k gate pull-down: camera-head IR LEDs |
| FAN2 (J5) | GPIO17 | 11 | `POWER_OUTPUT_GPIOS["ir2"]` | Same: camera-head IR LEDs |
| AUX5V (J9) | GPIO12 | 32 | `POWER_OUTPUT_GPIOS["laser"]` | Same: laser diode |
| AUX3V3 (J10) | GPIO13 | 33 | `POWER_OUTPUT_GPIOS["aux3v3"]` | Same: spare |

The left carrier's PWM is on GPIO19 and the right's on GPIO18, so the left motor is PWM0 channel 1 and
the right channel 0 on the Pi 4. On the Pi 5, GPIO18/19 are RP1 PWM0 channels 2/3, so robot2's
`config_local.py` sets `MOTOR_LEFT_PWM_CHANNEL=3`, `MOTOR_RIGHT_PWM_CHANNEL=2`. A gpiozero
software-PWM fallback on the same pins (100 Hz) runs only with `MOTOR_MAX14870_HARDWARE_PWM=False`.

A robot whose motor leads are reversed at its connector sets `MOTOR_LEFT_DIR_INVERT` or
`MOTOR_RIGHT_DIR_INVERT=True` in `config_local.py` (robot2's right motor, at J7).

robot1's Pi 4 has a hardware fault on GPIO12 and GPIO13 (GPIO12 reads high and GPIO13 stays low
whatever is driven), so its AUX5V and AUX3V3 outputs can't be switched from those pins.

- **EN:** `Max14870MotorDriver` creates EN HIGH (off), pulls a side LOW only when it drives that side,
  and `stop()` sets it HIGH again (true coast); `stop(brake=True)` holds it LOW at PWM 0 (brake). When
  the service isn't holding the pins, the pull-ups keep both drivers off. Ordinary stops and the battery
  shutdown / return-home stops coast, so the drivers are off between moves. Operator STOP coasts unless
  a safety brake is already held. Hazard, floor-hold, tilt and calibrated primitive-completion stops brake.
  With `POWER_SAVE_ENABLE` (on by default), safety brakes hold until the next move or power saving;
  power saving disables the bridges after the idle timeout. See
  [POWER_STATES.md](../Documentation/POWER_STATES.md).
  A high output command and sensed pin level can disagree. The MAX14870 EN input guarantees high at
  1.6 V and above and low at 0.4 V and below; between those it is unspecified, so free tracks alone
  do not prove a valid EN high. See the [MAX14870 datasheet](https://www.pololu.com/file/0J885/MAX14870.pdf).
- **~FAULT:** read-only. The chip disables its own outputs on over-current/over-temperature; the
  driver logs `MAX14870 FAULT asserted` / `cleared` on each edge and `faults()` reports the state.
- **FET outputs** (`drivers/power_outputs.py`): named in `POWER_OUTPUT_GPIOS`, software PWM at
  `POWER_OUTPUT_PWM_HZ` (1 kHz). All OFF at service start and whenever robotmain lets go of the pins.
  `robo output <name> <on|off>` switches any of them in any state; `robo laser <on|off>` and the web page's
  Laser button switch `laser`.
- **IR LEDs** (`drivers/ir_lights.py`, `IR_LED_*` in config.py): the outputs in `IR_LED_OUTPUTS` come on
  at 50% about 2 s after the camera's mean gray level drops below 25. While on, every 30 s they go off
  for one frame; at 45 or brighter they stay off. Turn-on takes ~2 s, turn-off up to 30 s.

**Cold-boot backstop:** `gpio=18,19=op,dl` in `robot-configs/boot_config.pi4-example.txt`/`robot-configs/boot_config.pi5-example.txt` holds
both PWM pins low from the earliest firmware stage, before Linux/`robotmain.py` starts.

**Spin calibration** (config.py): `SPIN_ENCODER_INCHES_PER_DEG_CW=0.0615`,
`SPIN_ENCODER_INCHES_PER_DEG_CCW=0.0618`, `SPIN_COAST_COMP_DEG=6.0`. Spins are ramp-shaped
(`motion_ramp.SpinRampAssist`), never flat 100% PWM.

**Battery-voltage duty compensation** (added 2026-09-30): PWM duty is a fraction of the *pack* voltage,
so a sagging battery delivers less torque at the same duty (on carpet this is the difference between
a spin breaking free and a real stall). `NavigationController._write_drive_state` multiplies every
commanded duty, both sides, by `MOTOR_VOLTAGE_COMP_REF_V / filtered_battery_V`, clamped to
`[1.0, MOTOR_VOLTAGE_COMP_MAX_GAIN]` (`motion_dynamics.voltage_compensation_gain`). Current values:
`REF_V=12.5`, `MAX_GAIN=1.15` — so no change at or above 12.5V, ~1.07x at 11.7V, and 1.15x from
~10.9V down. It reads the 10 s moving-average battery voltage (`battery.filter_window_sec` in the daemon TOML), so a
short load sag barely feeds back into the gain; a missing/invalid battery reading means gain 1.0.
`MOTOR_VOLTAGE_COMP_ENABLE=False` restores raw duty. Only the duty handed to the driver is scaled:
the logged `motor: set ... signed_speed=` / `duty_pct=` values are POST-compensation, while the
controller's own demand (`_applied_drive`, which the demand-relative stall model integrates) stays
pre-compensation. The spin calibration was tuned before this existed. `MOTOR_LEFT_SCALE`/`_RIGHT_SCALE` were re-trimmed
2026-10-17 on hardwood (left 1.00, right 0.97; history in `config.py`) — recheck the left/right drift if the
pack voltage is well below 12.5V.

**Motor over-voltage limit** (added 2026-10-14): the motors are rated **12V max**, but the pack can
reach **14.0V**, and the motor averages duty × pack voltage. So the final duty magnitude is capped
at `MOTOR_MAX_V / pack_V` (`motion_dynamics.motor_voltage_duty_cap`): 100% at or below 12.0V,
96% at 12.5V, 88% at 13.6V, 86% at 14.0V. It runs all the time, in the same
`NavigationController._write_drive_state` funnel, **after** the low-battery compensation above,
and also on the single-motor `test_motor` command. The two never fight: compensation only raises
duty below 12.5V, the limit only lowers it above 12.0V, and the limit wins in the 12.0–12.5V
overlap. At or below 12.0V the limit is a strict no-op, so low-battery behavior is unchanged. When a
side exceeds the cap, both sides scale together (`apply_duty_cap`), so arcs and the
`MOTOR_LEFT_SCALE`/`_RIGHT_SCALE` trim keep their left:right ratio. Voltage used is the higher of
the raw and 10 s-averaged readings, so connecting the charger takes effect within one 2 s battery poll
instead of lagging behind the average. No valid battery reading means the limit assumes
`MOTOR_VOLTAGE_LIMIT_UNKNOWN_V=14.0` (86% cap, failing safe). Changes are logged as
`motor voltage limit: max duty N% (pack X.XXV ...)`. `MOTOR_VOLTAGE_LIMIT_ENABLE=False` turns it
off. `tools/*.py` scripts that drive the raw motor driver bypass it (they run with the service
stopped).

## 3. Camera

**robot1 and robot2 run an OV9281** — a global-shutter monochrome sensor, single CSI
connector (one Pi 4 has one CSI port, so it's one camera at a time, not two). Board: **INNO-MAKER
CAM-MIPI9281RAW-V2** (manual: "CAM-MIPIOV9281 V2"), with its stock 2.8 mm lens (see "Field of view vs the
vendor spec" below). **robot1 was originally an OV5647 and was physically swapped to OV9281 outright on 2026-09-08** — robot1 is
no longer OV5647-only. `config.py`'s `CAMERA_MODEL` constant selects which calibrated intrinsics
apply; `config.py`'s own hardcoded default is still `"ov5647"` (the pre-swap value) — robot1 and
robot2 override it to `"ov9281"` in their `config_local.py` (`robot-configs/`), so a robot without
that link would assume the wrong sensor.

No vendor driver is installed for the OV9281 — mainline `dtoverlay=ov9281` + stock
libcamera/rpicam-apps is what INNO-MAKER's own current documentation recommends over its legacy
vendor driver.

Both camera models run monochrome (YUV420 Y-plane) via robosense/libcamera (Python consumes the frame ring in `vision/pipeline.py`) at a per-model
size (`"capture_size"` in `config.CAMERA_INTRINSICS_BY_MODEL`): the OV5647 at 640×480, the OV9281 at
**640×400** since 2026-10-27. libcamera runs the OV9281 in its 640×400 sensor mode (the whole 1280×800
array, 2×2 binned) either way; a 640×480 output made the ISP crop a 4:3 slice (ScalerCrop 108,0,1066,800)
and upscale it 1.2×, discarding 17% of the width. 640×400 is that mode 1:1, same frame timing. A Pi 5 can
capture the native **1280×800** instead (`CAMERA_CAPTURE_SIZE_OVERRIDE` plus the robosense `[camera]` size; robot2
does): the 640×400 calibration scales exactly to it (f ×2, c → 2c + 0.5, distortion unchanged), every CPU consumer
(AprilTag, line follow, appearance, overlays, the web stream) works at 1280×800, and the person and face detectors
are given the frame downsampled to `CAMERA_DETECTOR_SIZE` (640×400), returning boxes in 1280×800 pixels. On robot2's
Pi 5 at 1280×800: AprilTag 55 ms a frame with `APRILTAG_NTHREADS = 2` (76 ms with 1), undistort + capture 16 ms, a
stream JPEG ~130 KB in 7.7 ms, and the robosense daemon ~30% of a core copying 125 fps of 1 MB frames.

| | OV5647 (legacy/original) | OV9281 (current; numbers are robot2's lens) |
|---|---|---|
| Resolution (native) | 5MP (1080p sensor) | 1280×800 (8:5) |
| Capture size | 640×480 | 640×400 (full field; was the 640×480 4:3 crop), or native 1280×800 on a Pi 5 |
| Shutter | Rolling | Global |
| fx/fy | 706.0 / 706.0 | 575.8 / 575.8 (undistorted image; 1151.6 at 1280×800) |
| cx/cy | 320.0 / 240.0 | 346.53 / 196.30 (undistorted image; NOT the frame centre; 693.56 / 393.10 at 1280×800) |
| HFOV / VFOV | 48.8° / 37.6° | 58.0° / 38.3° (undistorted image) |
| Vendor-spec FOV (native res, uncropped) | 75.5° diagonal | 118° H / 148° D claimed, **wrong**: measured ~70° H / ~82° D raw (below) |

**OV9281 lens undistortion.** The OV9281 lens has strong barrel distortion (k1 ≈ −0.45), so
every captured frame is remapped to an ideal pinhole image once, at capture
(`vision/undistort.py`, applied in `vision/pipeline.py::capture_bundle`, the web stream, the sweep
and the tools) — AprilTag detection/pose, the 8×8 overlay and every behavior see straight lines
and one set of intrinsics. The table's OV9281 numbers describe the UNDISTORTED image. Raw lens
calibration of robot2's lens at 640×400 (36 chessboard frames from a head sweep, corners at every frame
edge, RMS 0.107 px): fx 574.69, fy 574.00, cx 346.53, cy 196.30, dist (k1,k2,p1,p2,k3) = (−0.4451, 0.1882,
−0.0012, −0.0005, 0). It lives in the OV9281 entry's `"lens"` block in `config.py`; `tools/lens_calibrate.py`
(`live` sweeps the head across a fixed board, `calibrate` prints a paste-ready entry) recalibrates it. The
output pinhole is the smallest f with ≥ 10 px of raw margin (the remap samples raw x 48–608, y 10–388), so
there is no black border. The principal point is off-centre, so anything that assumes the image centre is the axis is wrong — use
`CAMERA_CX/CY`. A `CAMERA_CAPTURE_SIZE` with no calibration disables undistortion (with a warning). Tag size: every printed tag is 100 mm (`TAG_DEFAULT_SIZE_CM`).

**Field of view vs the vendor spec (measured 2026-10-28).** INNO-MAKER's manual (V1.2 and V1.4, §3.1) and the
feature list on the product page say "wide angle fisheye Lens, Fov(D)=148 degrees, Fov(H)=118 degrees" with a
**2.8 mm** focal length and TV distortion < −17%. That combination is impossible on this sensor (image area
3.896 × 2.453 mm per the same manual): 2.8 mm gives 69.6° H / 78.8° D rectilinear, ~72° / ~90° with −17%
barrel, and even an ideal equidistant fisheye only ~80° H; 118° H would need a ~1.9 mm lens, and a 148° lens has
far more than −17% distortion. The product page's own spec table says **90° D / 72° H**, which is what the
2.8 mm lens actually does. Others hit the same gap: a Chief Delphi team measured ~80° on an INNO-MAKER OV9281
(U20CAM-9281M) sold as "up to 148°". Treat 148°/118° as a vendor copy error, not a fault in our unit or setup.

Measured on robot1 (36" from a wall, 36" ruler, distance from the 8×8: lens 92.1 cm from the wall, wall turned
2.6°):

| | Horizontal | Vertical | Diagonal |
|---|---|---|---|
| Raw sensor frame (640×400 binned = full 1280×800 array; lens model at the ruler's scale) | ~70° | ~42° | ~82° |
| Undistorted image, ruler-measured (f 553.5 px) | 59.9° | 39.7° | 68.4° |
| Undistorted image, config (f 568 px) | 58.7° | 38.8° | 67.1° |
| Vendor spec table (product page) | 72° | — | 90° |
| Vendor manual / feature list | 118° | — | 148° |

Nothing crops the sensor: raw frames from the 640×400 and 1280×800 modes show the identical scene (640×400 is
2×2 binned) and every mode's `crop_limits` is the full 1280×800 (720p is the only cropped mode). The ~10° lost
between raw and undistorted is the borderless pinhole remap trimming the bowed edges (a ~63° canvas is possible
with black corners; detecting on the raw frame would keep ~70°). The ruler puts f about 2.6% below the config's
568 px (553–560 px given ±1 cm of distance); not changed — a 640×400 chessboard pass with side-edge coverage is
the way to settle it. A real ~118° view needs a different lens (~1.7–1.9 mm, M12 assumed but unconfirmed) and a
fisheye calibration model; ask support@inno-maker.com which lens the 148° figure belongs to.

The calibrated (undistorted) 58.7°/38.8° is the number anything doing pixel geometry (AprilTag pose math)
should use.

Mount: co-located with the VL53L5CX 8×8 ToF on the pan/tilt servo head, so both move together —
but they do **not** share a boresight. Re-measured 2026-10-01 on undistorted frames: the 8×8 aims **~0.1° left
of and 2.4° below** the camera's optical axis (the 2026-09-24 figure of 3.3° right / 1.7° below was
measured against an assumed axis at pixel (320, 240); the real principal point was (360, 229) at 640×480, and
atan(40/653) ≈ 3.5° was that whole yaw), and the lens sits 1.27 cm ahead of (and 1.97 cm above) the 8×8's
face. Those are `config.py`'s defaults. robot1's 8×8 has since been reseated: measured against its own
lens calibration ([`head_calibration_procedure.md`](head_calibration_procedure.md) Step 6), its zones look
2.5° left of and 2.4° below the camera's axis, 6.14° wide, and its `config_local.py` holds those values.
The live video overlay (`mapping/camera_overlay.py`) projects the 8×8 zones through exactly
those offsets (`VL53L5CX_CAM_YAW_DEG` / `VL53L5CX_CAM_PITCH_DEG`). Full head geometry: §4.

## 4. Pan/tilt servos

Two hobby servos on the SparkFun Auto pHAT (PCA9685): **channel 0 = tilt, channel 1 = pan**
(`drivers/servo.py`). A requested angle minus the robot's trim is the servo-hat position, clamped
to the servo's safe range; 90/90 is the head's centre (pan straight ahead, tilt level) on every robot.

| | Pan | Tilt |
|---|---|---|
| Clamp (servo-hat position) | `[-40, 130]` | `[0, 185]` |
| robot1 trim (`SERVO_*_OFFSET_DEG`, config.py) | 42 | 8 |
| robot2 trim (config_local.py) | 35.3 | 0 |
| Jog limits | robot1 2–172, robot2 15–165 | 8–188 |

Position p sends a pulse of 1000 + p × 1000 / 90 µs; the jog log prints both.

**Positioning limits.** The PCA9685 generates the pulses in hardware at 50 Hz, in 4096 steps of 4.88 µs per
20 ms period. One degree of command is 11.1 µs, or 2.28 steps, so each 1° command moves the pulse by 2 or 3 steps.
The servos then add their own deadband, pot nonlinearity and gear play. Measured on robot1's pan servo with the
camera against wall checkerboards (`head_calibration_procedure.md` Step 4):

- **Uneven steps:** a 1° command moves the head between 0.4° and 1.9° (0.09–2.07° in one direction), about
  10.4 µs of pulse per degree overall. The pattern repeats to about 0.1°, so pan uses a measured table
  (`CAMERA_PAN_YAW_TABLE`), not a gain.
- **Backlash:** stepping 1° at a time, as `drivers/servo.py` moves, the head lands on average 1.1° apart (up to
  2.2°) depending on the direction it arrived from: the servo stops about one deadband short of the command.
  A single re-home from 10–20° away lands about 0.4° apart.
- **Accuracy:** the pan table is the mean of both directions, so a pan position is known to about ±0.6°
  (±1.1° worst). Moves don't approach from a fixed side, which would cut this to about ±0.2°.
- **Lean:** the head tips down as it pans left, by about 1° at 17° left and 4° at 43° left; it stays within
  about 0.1° on the right side. Camera roll varies by about 0.6° between placements of the robot.

### Head geometry (measured 2026-09-24)

Calibrated on the robot with `tools/tof_cam_edge_cal.py` (data under `maps/tofcal_*` on robot1).
The model lives in `mapping/head_geometry.py` (pan, camera pose), `mapping/sweep.py`
(`sensor_pose_robot`, `zone_to_robot_xyz`, `sensor_elevation_deg`) and `mapping/tag_map.py`
(`camera_to_robot_observation`); every number is a `config.py` constant. **Servo angles are not
physical angles** — nothing should do `pan - 90` or `tilt - 90` arithmetic on them directly. The
values below are robot1's; robot2 sets `VL53L5CX_PAN_ZERO_DEG` and `CAM_STRAIGHT_PAN_DEG` to 90 and
uses the rest as they are. The `maps/tofcal_*` captures on robot1 are in the old numbering (pan 3 and
tilt 10 higher, config.py "HEAD ANGLE NUMBERING").

Reference point: the robot frame's origin is the **spin centre**, the midpoint of the tread ground
contact — 5.5 in (14.0 cm) behind the tread fronts. +X forward, +Y left, +Z up.

| | Value | Constant | How it was measured |
|---|---|---|---|
| Camera yaw vs pan servo | table, every 1° of pan | `CAMERA_PAN_YAW_TABLE` (config_local.py) | camera sweeps across wall checkerboards, robot squared to the wall ([`head_calibration_procedure.md`](head_calibration_procedure.md) Step 4). When set, it replaces the two rows below for pan, the 8×8's yaw is the camera's minus `VL53L5CX_CAM_YAW_DEG`, and `CAM_STRAIGHT_PAN_DEG` is derived from it. |
| 8×8 straight ahead | pan **91.0** (not 90) | `VL53L5CX_PAN_ZERO_DEG` | wall plane fits vs pan, robot squared to the wall (±~1°) |
| Pan gain | **1.124** physical °/servo ° | `VL53L5CX_PAN_GAIN` | same; ±0.7° repeatability per commanded position |
| Camera straight ahead | pan **~91.09** | `CAM_STRAIGHT_PAN_DEG` (derived) | 8×8 zero + the camera's −0.1° yaw (§3); start pose of AprilTag/face follow |
| `CAM_HOME_PAN_DEG` (90) | camera looks **~1.2° right** | — | consequence of the two rows above |
| Camera elevation vs tilt servo | table, every 1° of tilt | `CAMERA_TILT_ELEVATION_TABLE` (config_local.py) | camera sweeps across wall checkerboards, robot on a level floor ([`head_calibration_procedure.md`](head_calibration_procedure.md) Step 5). When set, camera pixel projections use it, past its ends it follows the 8×8 table's shape, and the 8×8's elevation is the camera's plus `VL53L5CX_CAM_PITCH_DEG`. Without it, both use the 8×8 table below. |
| Tilt → 8×8 elevation | table: 54→+31.7°, 98→−8.0°, 114→−27.1°, 130→−45.8° | `VL53L5CX_TILT_ELEVATION_TABLE` | wall fits (54–98, 0.90 °/servo °), steep floor fits (≥114) |
| Elevation at tilt 90 (home/scan) | **−0.8°** (≈ level) | `VL53L5CX_TILT_SENSOR_DEG` (derived) | from the table |
| 8×8 position, head at home | **11.43 cm** ahead of centre, **33.0 cm** up, 0 lateral | `VL53L5CX_FORWARD_OFFSET_CM`, `VL53L5CX_HEIGHT_CM` | tape (13 in to the floor; lens 5.0 in ahead of centre) |
| Camera lens position, head at home | **12.70 cm** ahead of centre, 35.0 cm up | `CAMERA_FORWARD_OFFSET_CM`, `CAMERA_HEIGHT_CM` | tape |
| 8×8 lever about the tilt axis | ~10.8 cm ahead, 0.5 cm below | `VL53L5CX_TILT_LEVER_CM` / `_UP_CM` | wall distance vs tilt; loosely determined (±3 cm — trades off against the elevation scale) — tilting down to 140 drops the sensor ~7 cm |
| 8×8 lever about the pan axis | ~1.25 cm ahead | `VL53L5CX_PAN_LEVER_CM` | wall distance vs pan (weak, ±2 cm) |

Every value above was analysed with the 8×8's zones **evenly spaced in angle** — the model the
projection code uses. The post data favours that layout over a flat-grid one (0.44 vs 0.48° rms),
and the tilt results depend on the choice, so a re-calibration must keep using it.

Autonomous tilts are clamped to ≤ 95 (`AUTONOMOUS_TILT_MAX_DEG`), inside the wall-calibrated part
of the table. Past tilt ~130 the 8×8 starts to see the robot's own chassis.

### 8×8 ToF (VL53L5CX) measurement model

- **Zones:** 8×8, evenly spaced in angle, **5.85° wide × 6.07° tall** (`VL53L5CX_ZONE_FOV_H_DEG` /
  `_V_DEG`; the datasheet's nominal 5.625° is ~4% small). Column 0 = physical right, row 0 =
  physical bottom.
- **Range = forward depth, not distance along the zone's ray** (`VL53L5CX_RANGE_IS_DEPTH`): facing a
  flat wall squarely, every zone reads the same number. Treating it as along-ray placed outer-zone
  hits up to ~6% short.
- **A zone reports "near" when only ~10% of it is covered** by the nearer surface (measured on a
  two-edged post: 0.11 at 24 in, 0.09 at 48 in). Consequences: object edges bleed outward by up to
  ~0.4 of a zone (a few cm at 1 m), and a surface seen at a grazing angle (the floor) reads as tilted
  toward the robot by several degrees — use a wall, never the floor, as an angle reference.
- End-to-end check (2026-09-24): a box at a tape-measured spot 33 in ahead / 10–21 in left came
  back with its front face within 0.3 cm and near edge within 0.1 cm; a flat wall re-projects to
  1.3 cm rms across a ±48° pan sweep, within 0.2 cm of the tape and 0.2° of square (`check-wall`;
  the previous model: 4.5 cm rms and rotated 4°).

**Re-measuring:** follow **[`HEAD_CALIBRATION.md`](HEAD_CALIBRATION.md)** — the step-by-step
runbook (setups, `tools/tof_cam_edge_cal.py` commands, which output feeds which constant, the
2026-09-24 reference results to compare against, validation checks and the pitfalls that cost time
the first run). Re-measure after any camera or head rework; the 8×8↔camera alignment was measured
with the OV9281.

## 5. Audio

- **Microphone:** USB class-compliant mic, matched at runtime by the string `"USB PnP Sound Device"`
  (`audio_pipeline.py::initMicrophone()`).
- **Speaker (robot1, since 2026-09-13):** USB speaker, Jieli Technology `UACDemoV1.0`
  (USB ID `4c4a:4155`, ALSA card 4), class-compliant — no driver needed. It replaces the Pi's
  built-in analog 3.5mm jack (`dtparam=audio=on`, `snd_bcm2835`, ALSA card 2), which is still
  present and still works but is no longer the output.
  - **Routing is the PipeWire/PulseAudio default sink, and nothing else** — no `.asoundrc`, no
    `/etc/asound.conf`, no per-path device name in `config.py`. Change it with
    `wpctl set-default <sink-id>` (`wpctl status` lists them); wireplumber persists the choice
    **by node name** in `~/.local/state/wireplumber/default-nodes`, so it survives reboot and
    USB re-enumeration. Both output paths follow it: `espeak` via ALSA `default` → pulse, and
    the Realtime interface's PyAudio stream via `output_device_index=None`.
  - **Every gain stage on this robot, in signal order.** There are four, and only the first two
    are shared by every output path:
    1. **Per-application stream volume** (PipeWire stream-restore, remembered per app name in
       `~/.local/state/wireplumber/restore-stream`). All entries verified `1.0` on 2026-09-13.
       This one is invisible in `wpctl status` and worth checking first when *one* app is quiet
       but others are fine.
    2. **Sink / card hardware mixer** — `wpctl set-volume <sink-id> 0.9`, which drives the card's
       own `PCM` control; verify with `amixer -c <card> sget PCM` (max 147 ≈ −0.94 dB; card number
       shifts across reboots with USB re-enumeration, check `aplay -l` first). Shipped at 40%
       (59/147 = −17.37 dB), raised to max (1.0), then set to **90%** on both robot1 and robot2
       (2026-09-15) — not a loudness preference, a power-safety cap: robot2's non-PD regulator
       browned out (`vcgencmd get_throttled` showed real under-voltage) at full volume during
       actual TTS playback, confirmed clean up through 90% but not tested at 100% again after
       that finding. robot1 was dropped to the same 90% for consistency, not because it showed the
       same symptom. WirePlumber persists this by the speaker's stable USB identifier (survives
       reboots and card-number changes) — see `Documentation/SETUP.md` if bringing up a new robot's audio output.
       **Second data point, 2026-09-16:** robot2 also brownout-rebooted twice (`get_throttled`
       under-voltage-occurred bit, no clean shutdown logged) from sustained full-4-core CPU load
       (building `dlib` from source, not audio) — treat this regulator as marginal under *any*
       sustained high-current draw, not just speaker volume. See `Documentation/SETUP.md` §2's `dlib`/
       `face_recognition` install note.
    3. **Local TTS only:** espeak uses `config.SPEECH_AMPLITUDE` → `espeak -a` (scale 0–200, was a
       hardcoded 120, briefly 200, now **100** = espeak's own stock default). Raised to 200 on
       2026-09-13 against a too-quiet speaker, which was the wrong stage — stage 2 was the actual
       problem, and once it was fixed the operator judged 200 too loud by ear. Piper (robot1's local
       engine via `config_local.py`) uses `config.PIPER_PLAYBACK_VOLUME` → `paplay --volume`,
       **0.95** (2026-10-14, ear-matched to the OpenAI voice).
    4. **OpenAI voice only:** `config.OPENAI_REALTIME_OUTPUT_GAIN` = **1.4** (+3 dB) through
       `audio_openai_realtime.apply_gain_soft_limit`, a tanh soft limiter above
       `OPENAI_REALTIME_LIMIT_KNEE` (0.75 of full scale). Applies to the live session and to
       OpenAI-mode status speech (`robot_speech`'s speech-endpoint path) alike. Logged peaks were
       already −0.2..−2.3 dBFS at gain 1.0, so plain gain would hard-clip: the voice was quieter
       on average, not at its peaks. Each session logs `realtime playback level: peak=...
       (-N.N dBFS) gain=... limited_samples=N`.
- All spoken output still funnels through `robot_speech.py` — `speak()` for TTS, `play_clip()` for a
  pre-rendered spoken WAV (halloween's rotating announce clips, `HALLOWEEN_ANNOUNCE_CLIPS`) — so the wake-word mute applies to both.
- **Sound effects: level by loudness, not peak.** The first halloween ghost loop was peak-normalized
  (−1.4 dBFS peak, −11 dBFS RMS of steady low tones, ~9 dB more sustained power than speech) and the USB
  speaker dropped off the bus (kernel `USB disconnect`, then re-enumeration) 1–5 s into every playback,
  3/3 runs, with the Pi itself not throttled. Re-leveled to about −18 dBFS RMS: no disconnects. Speech
  runs around −20 dBFS RMS; keep new steady sounds near that and set loudness at stage 2. The halloween
  announce clips (2026-10-21) were turned down to about −20 dB mean to match.
- **Wake-word:** OpenWakeWord + TFLite, software only, runs on the mic stream — no dedicated
  hardware. This is the default audio interface on every robot.
- An alternate audio pipeline (`AUDIO_INTERFACE = "OPENAI_REALTIME"`) uses the same mic/speaker
  hardware through a different software path (`audio_openai_realtime.py` / `procs/openai_voice.py`).

## 6. Raspberry Pi 4 GPIO pinout (40-pin header, robot1)

Standard Raspberry Pi 40-pin header, pin 1 top-left. Physical pin → BCM signal → current use.
Columns are one physical row each (odd pins left, even pins right).

```text
 1  3V3                      |  2  5V
 3  GPIO2  / SDA1            |  4  5V
    shared I2C SDA           |
 5  GPIO3  / SCL1            |  6  GND
    shared I2C SCL           |
 7  GPIO4                    |  8  GPIO14 / TXD0
    motor LEFT EN (PCB)      |     unused
 9  GND                      | 10  GPIO15 / RXD0
                             |     unused
11  GPIO17                   | 12  GPIO18 / PWM0
    PCB FAN2 (J5): IR LEDs   |     motor RIGHT PWM (hardware PWM ch0)
    (cold-boot glitch, see   |
    §7)                      |
13  GPIO27                   | 14  GND
    PMW3901 SPI CS           |
    (cold-boot glitch, as    |
    GPIO17)                  |
15  GPIO22                   | 16  GPIO23
    unused                   |     unused
17  3V3                      | 18  GPIO24
                             |     PCB FAN1 (J4): IR LEDs
19  GPIO10 / MOSI            | 20  GND
    PMW3901 SPI MOSI         |
21  GPIO9  / MISO            | 22  GPIO25
    PMW3901 SPI MISO         |     motor LEFT ~FAULT (PCB)
23  GPIO11 / SCLK            | 24  GPIO8  / CE0
    PMW3901 SPI SCLK         |     motor RIGHT EN (PCB)
25  GND                      | 26  GPIO7  / CE1
    PMW3901 GND              |     ICM20948 IMU interrupt (data-ready);
                             |     dtparam=spi=off keeps SPI0 off this
                             |     pin (see §7)
27  GPIO0  / ID_SD           | 28  GPIO1  / ID_SC
    reserved/unused          |     reserved/unused
29  GPIO5                    | 30  GND
    motor RIGHT DIR          |
31  GPIO6                    | 32  GPIO12 / PWM0
    motor LEFT DIR           |     PCB AUX5V (J9): laser
                             |     (faulty on robot1's Pi 4, §2)
33  GPIO13 / PWM1            | 34  GND
    PCB AUX3V3 (J10): spare  |
    (faulty on robot1's Pi 4)|
35  GPIO19                   | 36  GPIO16
    motor LEFT PWM           |     VL53L5CX (8x8 ToF) XSHUT
    (hardware PWM ch1)       |
37  GPIO26                   | 38  GPIO20
    motor RIGHT ~FAULT (PCB) |     proximity RIGHT XSHUT
39  GND                      | 40  GPIO21
                             |     proximity LEFT XSHUT
```

Notes:
- Pins 3/5 (GPIO2/3, I2C1) carry every I²C device in §1 (IMU, encoder, both proximity sensors, 8×8
  ToF, servo HAT, battery monitor).
- The camera uses the CSI connector, not this header.
- The mic/USB-audio path uses a USB port, not this header.
- This table reflects what `config.py`/the boot configs actually assign. Where a pin's exact use
  cannot be confirmed from those files, it is marked "unused" rather than guessed.
- **robot2** (Pi 5, same header layout and PCB) uses every pin above the same way. GPIO12/13's fault
  is robot1's Pi 4 only; robot2's pins work. GPIO18/19 are RP1 PWM0 channels 2/3 on the Pi 5, not 0/1.

- **PMW3901 optical flow board** (SPI0, driver `robosense/drivers/pmw3901.cpp`), wired the same on both robots:
  MOSI GPIO10 (pin 19), MISO GPIO9 (pin 21), SCLK GPIO11 (pin 23), **CS GPIO27 (pin 13)**, 3V3 from pin 1 or 17,
  GND from pin 25; the board's INT pin is not connected (the driver polls). SPI0's own chip selects are both taken:
  CE0 = GPIO8 is the motor PCB's right EN and CE1 = GPIO7 is the IMU interrupt, so the stock `dtparam=spi=on`
  and a bare `dtoverlay=spi0-1cs` must never be used. CS is a plain GPIO the kernel drives through
  `dtoverlay=spi0-1cs,cs0_pin=27` (`/dev/spidev0.0`). Pins 13/19/21/23 are no-connect on the motor PCB, so they
  pass up J40. The robosense daemon reads it when the robot's TOML has `[optical_flow] enable = true`; see
  `Documentation/OPTICAL_FLOW_PLAN.md`.
  - **Lens.** The breakout boards ship with the lens loose (a small black barrel) and amber Kapton tape over the
    chip's opening. Peel the tape first (PixArt's half-round "Kapton peeling" groove at one edge of the chip).
    The lens goes in **wide end up**: the end showing the clear lens element faces the floor, and the end with
    the small pinhole aperture goes down into the chip. Press it in fully and flat; no focusing is needed
    (in focus from 80 mm to infinity once seated). It is only a friction fit and a knock will shake it out, so
    glue it: a small dot in each of the chip's two gluing slots, the shallow half-moon notches at diagonal
    corners of the lens opening (one next to the pad-1 mark), touching the lens rim. Hot glue or epoxy; ordinary
    cyanoacrylate gives off vapour that can haze the lens, so if it is all there is, use gel CA, pinhead dots
    only, lens facing up, with a fan across it while it cures. Check the result with
    `pmw3901_spike --frame` (a sharp floor image, SQUAL around 100 on a lit floor) and recheck the flow scale.

## 7. Boot configuration (`/boot/firmware/config.txt`, per-machine)

Not part of this git repo — lives on the SD card's boot partition, so a fresh SD card, replacement
Pi, or disk-image restore will **not** carry it. Tracked here as one complete mirror file per
physical robot, updated by hand whenever the live file changes: `robot-configs/boot_config.pi4-example.txt`,
`robot-configs/boot_config.pi5-example.txt` (not shared — the files diverge).

Key entries (robot1; robot2's file is its own Pi 5 version, see its header):

- `dtparam=i2c_arm=on,i2c_arm_baudrate=400000` — enables I2C1 at 400kHz.
- `dtparam=spi=off` — keeps the stock SPI0 setup (which claims **GPIO7/physical pin 26** as CE1 and GPIO8 as
  CE0) off: GPIO7 is the ICM20948 data-ready interrupt input and GPIO8 the motor PCB's right EN.
- `dtoverlay=spi0-1cs,cs0_pin=27` — SPI0 for the PMW3901 with its one chip select moved to GPIO27 (pin 13),
  leaving GPIO7 and GPIO8 alone. Creates `/dev/spidev0.0`.
- `dtparam=audio=on` — enables the analog audio jack (`snd_bcm2835`). No longer robot1's output
  path (the USB speaker is, see §5), but deliberately left ON: it is the fallback sink, it costs
  nothing, and it was confirmed 2026-08-30 to coexist fine with hardware PWM on GPIO18/19 — so
  turning it off is not a motor-PWM fix (see §2).
- `camera_auto_detect=1`, `start_x=1` — standard camera enablement.
- `dtoverlay=ov9281` — explicit camera overlay; `camera_auto_detect` alone only recognizes official
  Pi camera modules by ID EEPROM, so a third-party sensor like the OV9281 needs its own overlay line.
- `gpio=18,19=op,dl` — holds both motor PWM pins low from the earliest firmware stage, before
  Linux/`robotmain.py` starts, so they can't drift high and spin the motors during boot.
- `dtoverlay=pwm-2chan,pin=18,func=2,pin2=19,func2=2` — hardware PWM (PWM0, channels 0/1) on
  GPIO18/19 for motor speed control.
- `gpio=20,21=op,dl` — holds the proximity pair's XSHUT lines low from the earliest firmware stage
  (their boards pull XSHUT up on their own, i.e. enabled-when-floating, fighting the SoC's own
  internal pull-down before Linux claims the pins — this line matches the deterministic "off until
  sequenced" state the native ToF driver requires at startup).
- `gpio=16=op,dh` — holds the 8×8 ToF's XSHUT line high (held in reset) from the earliest firmware
  stage — opposite polarity from the proximity pair, since that board's XSHUT pulls down (enabled
  when floating), and floating it early risks a boot-time address collision with the proximity
  pair's shared `0x29` default address.
- `gpio=12,13,17,24=op,dl` — holds the PCB's four switched outputs (IR LEDs, laser, aux 3.3 V) off
  from the earliest firmware stage, until `robot.service` takes them over. GPIO17 can still blip FAN2
  at power-up (a Pi 4 cold-boot glitch on that pin).

`/boot/firmware/cmdline.txt` also carries `isolcpus=3` (added 2026-08-25,
`Documentation/plan-archive/TIMEBASE_PLAN.md` Step 0) — keeps the scheduler off the same CPU core (3) that
the daemon TOML's `daemon.bus.cpus` pins the bus thread to. Set only `isolcpus=3`. `nohz_full=3` and
`rcu_nocbs=3` were originally added alongside it, but the stock kernels ignore both (not built with
`CONFIG_NO_HZ_FULL`; on the Pi 5 kernel `dmesg` reports `rcu_nocbs` as an unknown parameter), so they were
removed from robot1 and robot2 on 2026-11-20. Revisit them only with a kernel that supports them
(`Documentation/RT_KERNEL_PLAN.md`). This file also lives outside the git
repo, on the SD card's boot partition.

---

## 8. Printed parts (CAD sources)

The chassis and mounts are 3D-printed. Editable FreeCAD sources are maintained in the separate
**`robo-hardware` repository, under `CAD/`**. Clone it beside `robo-software` to work on the designs.

They were authored in **FreeCAD 1.0** (`1.0R39319`). Opening them in an older FreeCAD may fail
or silently drop features; check the version before assuming a file is broken.

| File | Part |
|---|---|
| `tank_body.FCStd` | Main tracked chassis body |
| `tank_electronics_shelf.FCStd` | Internal shelf carrying the Pi and electronics |
| `tank_bottom_battery_holder.FCStd` | Battery holder, lower deck |
| `tank_top_cover_front.FCStd` | Top cover, front section |
| `tank_top_cover_back.FCStd` | Top cover, rear section |
| `tank_top_beer_holder.FCStd` | Rear-cover variant with a cup/can recess |
| `tank_wheel_adapter.FCStd` | Adapter joining the drive wheels to the motor shafts |
| `cameramount.FCStd` | Pan/tilt head mount for the camera (§3) and 8×8 ToF |
| `8x8adapter.FCStd` | VL53L5CX 8×8 ToF carrier, co-mounted on the pan/tilt head (§1, §4) |
| `laser-mount.FCStd` | Holder for a red laser pointer on the camera pan/tilt head |

> ⚠️ **Several internal document labels do not match their filenames** — an artifact of parts being
> copied from one another. Opening `tank_body.FCStd` shows a body labelled `tank_top`;
> `tank_bottom_battery_holder.FCStd` shows `tank_inner4`; `tank_top_cover_back.FCStd` shows
> `tank_top_cover_back_beer`; `tank_top_beer_holder.FCStd` shows
> `tank_top_cover_back_beer-circle`. **Trust the filename, not the internal label**, and don't
> "fix" a label assuming the file is the wrong part.

**Mesh exports are deliberately NOT tracked** — `.stl`, `.step`, `.stp`, `.3mf` and `.gcode` are
gitignored, as are FreeCAD's `.FCStd1`/`.FCBak` backups. Regenerate a mesh from its `.FCStd` when
you need one; tracking both invites the export and the source drifting apart with no way to tell
which is current.

`.gitattributes` marks `.FCStd` as `binary`. This is load-bearing, not cosmetic: a `.FCStd` is a ZIP
archive, and the Windows dev-box clone runs `core.autocrlf = true`, which would otherwise apply
line-ending conversion and silently corrupt every one of these files. Don't remove those rules.

*Not recorded here yet: filament/material, layer height, infill, and print orientation per part —
add them if you want a reproducible print.*

---

## 9. Coral USB Accelerator (Edge TPU, optional)

A **Google Coral USB Accelerator** runs the person/object detector and face finding and recognition
(`vision/persondetect.py`, `vision/facedetect.py`; shared plumbing `vision/edgetpu.py`). It is
optional: with `PERSON_DETECT_ACCEL` / `FACE_DETECT_ACCEL` / `FACE_RECOG_ACCEL = "AUTO"` (the defaults) the
software uses it when it is enumerated and falls back to the CPU / dlib HOG / dlib recognition when it isn't.
Design, measurements and the deploy log: `Documentation/plan-archive/CORAL_PLAN.md` and, for recognition and the
co-compile test, `Documentation/plan-archive/CORAL_FACE_RECOG.md`. Driver install: `Documentation/SETUP.md` §2 "Coral USB Edge TPU".

- **Where it is:** plugged into **robot2**. There is one Coral, so it moves between machines.
- **Product status:** Google has discontinued the Coral. The driver is the community build of the
  open-source `libedgetpu` (feranick/libedgetpu `16.0TF2.19.1-1`, `-std` clock), paired with
  `ai-edge-litert` 2.0.2.
  - robot1 had Google's original `libedgetpu1-std` 16.0 from 2024-02-15; the install upgraded it and
    removed `libedgetpu-dev`.
  - The old `.deb`s are kept in `~/robot/libedgetpu-16.0-backup/` on robot1.
- **USB IDs:** `1a6e:089a` (Global Unichip) until the driver uploads its firmware on first use, then
  it re-enumerates as `18d1:9302` (Google). Both IDs mean "Coral present" to the software.
  - The udev rule `60-libedgetpu1-std.rules` gives group `plugdev` access to both IDs; the
    `robot.service` user must be in that group.
  - Each process that opens it logs a `usb 2-1: reset SuperSpeed USB device` kernel line. That is
    normal.
- **Port: a blue USB 3 port.** `lsusb -t` must show it at `5000M` after first use. On USB 2 it is
  about 3× slower (31.5 vs 11.1 ms per frame on robot2).
  - The pre-firmware ID always enumerates on a 480M bus, so check the speed only after first use.
  - robot1's USB 3 bus is bus 2. The speaker and mic are on the USB 2 side (bus 1, behind the Pi
    4's internal VIA hub).
- **One process at a time.** Only one process can open the Coral. In `robot.service` that is the
  vision process. robotmain skips its own detector init when the vision process is running.
  - Several models can share it in one process; they take turns, re-sending weights on each switch
    (~20 ms).
  - Its on-chip memory is 8 MB. The SSD person model is 6.9 MB, the SSD face model 6.7 MB and the face
    recognizer 4.1 MB; YOLOX-Tiny caches 5.5 MB of parameters and YuNet 0.1 MB. Compiling models together to
    share it was tried and doesn't pay (`Documentation/plan-archive/CORAL_FACE_RECOG.md` §2).
  - The models it runs are chosen by `PERSON_DETECT_MODEL` (`"ssd"` or `"yolox"`) and `FACE_DETECT_MODEL`
    (`"ssd"` or `"yunet"`). YOLOX-Tiny and YuNet run entirely on the Edge TPU; their decoding runs on the
    host (`vision/grid_decode.py`).
- **Unplugging it mid-run aborts the process using it.** libedgetpu calls `abort()` on a USB transfer
  error rather than raising. `robot.service`'s supervisor restarts the vision process (signal 6
  logged), and the replacement comes up on the CPU / HOG, so there are about 20 s without vision.
  Re-plug and restart to get the Coral back.
- **Hot-plugging into a running robot1 is fine.** A live plug-in on 2026-10-16 (13:39) caused no reset
  and no under-voltage. An earlier hard reset at 12:21 that same day, and two under-voltage events
  after the boot that followed, were not reproduced and are not attributed to the Coral.
- **Power:** it draws from the Pi 4's shared ~1.2 A USB budget, alongside the USB speaker.
  - Measured on robot1: Coral flat out (1500 frames back to back) plus the halloween ghost loop at
    full volume kept `vcgencmd get_throttled` at `0x0`, at 41–45 °C.
  - The USB speaker's own occasional bus drop-outs (§5) predate the Coral.
- **Heat:** the `-std` driver is used, not `-max`. `-max` clocks the TPU higher and makes the metal
  case very hot to the touch for a modest gain.
- **Pi 5 note:** the Pi 5's default 16K-page kernel (`kernel_2712.img`) works with the USB Coral; the
  driver's ELF is 64K-aligned. The 4K-page `kernel=kernel8.img` advice in Pi 5 guides applies to the
  PCIe/M.2 Coral's kernel driver.
- **Measured per 640×480 frame on robot1** (detector call including resize and decode):

  | | Coral | CPU |
  |---|---|---|
  | Person (SSD MobileNet v2) | 16–20 ms | 146 ms (1 thread) |
  | Face finding (full frame + 3×3 tiles) | 111 ms | 557 ms (dlib HOG) |
  | Face finding + dlib recognition, one face | 627 ms | 1010 ms |
  | Face recognition alone, per face (MobileFaceNet vs dlib) | 7.6 ms | 535 ms |

  - Whole `detectFaces()` call, finding + recognizing (training photos, service stopped): 176 ms median with
    Coral recognition vs 568 ms with dlib recognition. The recognizer re-sends its weights after the face
    finder (~21 ms of that).
- **Measured per 640×400 frame on robot2 (Pi 5)**, Coral, service stopped, including pre-processing and
  decode:

  | | Wall | Host CPU |
  |---|---|---|
  | Person, SSD MobileNet v2 (`"ssd"`) | 12.9 ms | 5.7 ms |
  | Person, YOLOX-Tiny 256×416 (`"yolox"`) | 23.4 ms | 9.9 ms |
  | Face finding, SSD on full frame + 4×3 tiles (`"ssd"`) | 118 ms | 45 ms |
  | Face finding, YuNet in one call (`"yunet"`) | 10.1 ms | 4.4 ms |
  | Person + face per frame: SSD + SSD tiles | 167 ms | 56 ms |
  | Person + face per frame: YOLOX + YuNet | 50.1 ms | 18.3 ms |
