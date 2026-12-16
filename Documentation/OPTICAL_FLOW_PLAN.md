# PMW3901 optical flow

The robosense daemon reads the sensor and publishes an `optical_flow` stream; the motion estimator turns it into
travel and reports it beside the encoders' travel. Whether the pose's travel comes from it is a separate switch,
off by default until the sensor is calibrated on the robot (see Calibration). robot1 has the sensor mounted at the
back, 3.5 in above the floor, and enabled: it tracks forward and sideways travel on carpet and hardwood.
Its private config has `OPTICAL_FLOW_ODOMETRY` on, with the scale calibrated on hardwood.
robot2's example configs have it off.

## Turning it on and off

- **The sensor:** `[optical_flow] enable` in the robot's robosense TOML (`local/robosense.toml`). `false`: the daemon never opens SPI, publishes no stream, and the robot runs on
  its encoders exactly as without the sensor. Takes effect on `systemctl --user restart robot.service`. Needs
  `dtoverlay=spi0-1cs,cs0_pin=27` in the boot config (see Wiring).
- **Using it for travel:** `OPTICAL_FLOW_ODOMETRY` in `config.py` / `config_local.py` (default `False`).
- **Sensor missing or failing:** a missing spidev node or wrong product ID at startup logs `ERROR optical_flow: no
  PMW3901 ...; stream disabled, retrying every 30 s`; a sensor that stops answering mid-run logs `optical_flow
  lost` and `optical_flow back` when it returns (both are hw-alerts rules). Nothing else waits on it: the other
  sensors, the camera and the robot service run as usual, and odometry uses the encoders while there is no good
  flow data.
- **Status:** `robo get-status` lists `FLOW` (`OK` while the daemon has the sensor up and its samples are fresh,
  `FAIL` otherwise) only when the TOML enables it. The web page's Sensors row shows it as `FLOW, SQUAL n`: `FLOW` is
  green while the sensor works and red when it does not (its tooltip says whether flow or the encoders carry
  travel), and `SQUAL n` is the newest sample's surface quality, green at `OPTICAL_FLOW_MIN_SQUAL` or more and red
  below it (`--` with no fresh sample). `/imu` carries the same as `flow: {used, for_travel, squal, min_squal, resume_squal}`. `robosense --stats` and the
  daemon's `stats` reply carry an `optical_flow` block (`up`, `down_reason`, `squal`, `shutter`, read times).

## What exists

- Daemon (`robosense/daemon/daemon.cpp`, `drivers/optical_flow.hpp`): an `optical_flow` task on the bus thread at
  `rate_hz` (100 Hz). Each poll is one motion burst (about 0.2 ms on SPI, so the I2C sensors do not wait on it).
  Each published sample carries dx/dy counts in the sensor's axes, squal, shutter, raw sum/min/max, `motion`,
  `surface_ok` (not the chip's no-surface signature), `dt`, and the robot-frame yaw the IMU measured over
  the same interval (`gyro_yaw_rad`; imu.tilt's up axis, right-handed). A
  burst of all zeros or all ones is a sensor that is not answering (SPI has no acknowledge), never published; 5
  in a row and the sensor counts as lost and is re-initialised every `retry_sec`.
- Python: `robosense_py.since("optical_flow", cursor)`; `NativeSensorHubProxy.latest_optical_flow()`,
  `optical_flow_since()`, `optical_flow_state()`, and `FLOW` in `sensor_status()`.
- `mapping/flow_odometry.py` (`FlowOdometry`): one sample to robot-centre (forward, left) displacement in cm. It
  maps the sensor axes (`OPTICAL_FLOW_AXIS_*`), scales counts by `RAD_PER_COUNT * HEIGHT_CM * SCALE`, and removes
  the sweep of an off-centre sensor during a turn (`OPTICAL_FLOW_OFFSET_*`). A sample with no
  surface is not trusted, and squal gates trust with a band: it ends on a sample below `OPTICAL_FLOW_MIN_SQUAL` (50)
  and returns only at `OPTICAL_FLOW_RESUME_SQUAL` (60) or more, so squal hovering near one value does not switch the
  travel source back and forth. Trust starts off. Pitch and roll are not taken out: the robot rocks
  on its track ends, so tilting moves the lens back as far as it turns the view forward and the floor under the
  sensor barely moves in its image (a hand rock read 38 cm of forward path raw and 171 cm with the gyro's pitch
  subtracted).
- `mapping/motion_estimator.py`: every poll (50 Hz) it reads the new flow samples. Flow data is good when every
  sample was trusted, none were lost and the newest is under `OPTICAL_FLOW_MAX_AGE_SEC` old. While it is good,
  flow travel accumulates beside encoder travel; with `OPTICAL_FLOW_ODOMETRY` it is the pose's travel, forward and
  sideways, and the encoders carry travel whenever it is not good (the switch, a one-poll fallback included, is
  logged as `motion estimator travel source` with its reason). The encoders measure no sideways travel, so the pose
  moves sideways only while flow carries travel. `OPTICAL_FLOW_MOUNT_YAW_DEG` rotates a sensor turned on its mount
  back onto the robot's axes.
  Heading is unchanged (IMU). With a flow stream present, `consume_motion_delta()` adds `encoder_travel_inches`,
  `flow_travel_inches`, `flow_lateral_inches`, `flow_ok` and `travel_source`, and the `odom fused` log line shows
  `travel_src`, `enc_in`, `flow_in` and `flow_lat_in`. Encoder minus flow travel over an interval where `flow_ok`
  held is track slip.
- Driver and bring-up: `robosense/drivers/pmw3901.{hpp,cpp}` (reset, PixArt's register sequence, ID check, motion
  burst, axis orientation, raw 35x35 frame grab), ported from pimoroni/pmw3901-python (MIT,
  `LICENSES/MIT-Pimoroni.txt`, `THIRD_PARTY_NOTICES.md`); `robosense/drivers/spi_bus.hpp`, `linux_spi_bus.cpp`.
- Tests: `robosense/tests/test_pmw3901.cpp`, `test_optical_flow.cpp` (C++, run in CI; GoogleTest is not installed on
  robot1), `test/test_flow_odometry.py`.
- `tools/flow_snapshot.py`: a raw frame while the robot service runs (daemon commands `flow_frame_start` and
  `flow_frame_get`, `Client.flow_frame()` in `robosense_py`). The daemon grabs it on its own thread; flow samples
  pause for the 7-9 s grab and travel falls back to the encoders, so keep the robot still. The chip hands out one
  pixel per internal frame, row by row, so movement or a light change during the grab shows as horizontal bands.
  Writes FILE.pgm and FILE.png (raw, contrast stretched, fine texture only).
- `robosense/spikes/pmw3901_spike.cpp` (build with `-DROBOSENSE_BUILD_SPIKES=ON`; run it only with
  `[optical_flow] enable = false` or `robot.service` stopped, so one process uses the device):
  - `pmw3901_spike DEVICE SECONDS RATE_HZ`: polls the motion burst and prints a line per second. Note the
    argument order: seconds first, then poll rate. `--speed HZ` is the SPI clock (default 2 MHz), `--mode N` the
    SPI mode (default 3).
  - `pmw3901_spike DEVICE --frame [FILE.pgm]`: raw 35x35 image as ASCII, optionally written as a PGM.

## Wiring

| Signal | BCM | Pin |
|---|---|---|
| 3V3 | - | 1 or 17 |
| GND | - | 25 |
| SCLK | GPIO11 | 23 |
| MOSI | GPIO10 | 19 |
| MISO | GPIO9 | 21 |
| CS | GPIO27 | 13 |
| INT | - | not connected (the driver polls) |

- Both robots carry the motor PCB, so both native chip selects are taken: CE0 (GPIO8) is the right motor EN and
  CE1 (GPIO7) the IMU interrupt. Use `dtoverlay=spi0-1cs,cs0_pin=27` with `dtparam=spi=off`. Never use
  `dtparam=spi=on` or a bare `dtoverlay=spi0-1cs` (both drive GPIO8 as a chip select).
- This gives `/dev/spidev0.0`.

## Measured on robot1

- ID 0x49, revision 0x00, inverse ID 0xB6.
- 60 s polled at 100 Hz: 6000 reads, 0 errors. At rest squal 96-105, shutter steady at 956; moving counts stay
  at 0 to +-2 per second (noise).
- Frame grab takes 7.5-9 s (the default timeout is 15 s), set by the chip: it hands out one pixel per internal
  frame. A pixel's two tagged bytes come on consecutive reads, then the next pixel follows 6.1 ms (shutter 956)
  to 7.2-7.4 ms (shutter 6215-8097) after it was read. Pixels are not queued, so polling slower than that slows
  the grab; the driver waits 1 ms after each not-ready read (about 9,400 reads a frame). Bitcraze's setup
  (0x41 = 0x1D, 0x70 = 0x00, no 0x58 = 0x00 after ready) and leaving out any one setup write give the same pace;
  without 0x55 = 0x04 the grab never starts. Setup takes 11 ms and the `start()` after it 0.28 s.
  `pmw3901_spike --frame` prints these times (`Pmw3901::frame_stats()`). Pixel values spanned 56-208 across
  several captures. The grab drops the chip out of tracking, so the driver re-runs `start()` after.
- The board has no illumination LED. The chip's LED_N output (pin 20, active low) is enabled by the init
  sequence but nothing is attached; an external light is the option if a surface is too dark. In room lighting
  on carpet with the lens glued in, squal runs about 50-150 at shutter 8097 (the top of its range).

## Reading the numbers

- **dx, dy** are unitless counts of image shift since the previous read. Metres need height above the surface
  and a lens constant; calibrate by sliding a known distance at a known height.
- **squal** is a surface-feature count (0-255). Below about 25 the data is not trustworthy; around 100 is good.
  **shutter** is the automatic exposure: a steady value is healthy; high shutter with falling squal means too
  dark or too far.
- The driver's `valid` flag is the reference driver's rule: motion bit set and not (squal < 0x19 with shutter
  high byte 0x1F).

## Mounting

Straight down, as low as the lens focus allows (about 8 cm), rigid, close to the rotation centre, shielded from
stray light. **Nothing of the robot may be in its view:** the field is about 42 degrees wide, so at height h it
sees the floor out to 0.38 h in every direction, and anything of the chassis or treads inside that cone stays
still in the image while the floor moves. A straight chassis edge across the view holds the counts back along the
axis that crosses it, by an amount that changes with the floor's texture: mounted 28 cm up and 1.9 cm off the back,
robot1's forward counts read 93% and then 45% of the expected travel on two drives over the same carpet. At 8-10 cm
up the sensor needs to sit about 3 cm behind the lowest part of the robot below it. A specular reflection (a shiny
plate under a room light) is also a fixed bright spot in the image; calibrate on the floor the robot uses. A few degrees off vertical is tolerable (scale by 1/cos);
beyond roughly 10-15 degrees the perspective makes the scale differ across the image and per axis. Use `tools/flow_snapshot.py` to
check focus and texture at the chosen height.

## Calibration

The `OPTICAL_FLOW_*` defaults are placeholders. Set them in the robot's `config_local.py`, with
`OPTICAL_FLOW_ODOMETRY = False` until the last step. Each step reads the `odom fused` lines (`enc_in`, `flow_in`,
`flow_lat_in`) or `robosense_py.since("optical_flow", ...)`.

1. **Height:** measure lens to floor and set `OPTICAL_FLOW_HEIGHT_CM`.
2. **Axes:** drive straight forward a short distance. The sensor axis with the large count is forward; set
   `OPTICAL_FLOW_AXIS_FORWARD` to it with the sign that makes `flow_in` positive, and `OPTICAL_FLOW_AXIS_LEFT` to
   the other axis. A sideways push of the robot by hand gives the left sign (positive = toward the robot's left).
3. **Position:** measure the sensor's offset from the spin centre (`OPTICAL_FLOW_OFFSET_FORWARD_CM`, `_LEFT_CM`).
   Check with a spin in place: `flow_in` and `flow_lat_in` should stay near zero.
4. **Scale:** drive a measured straight distance on the floor the robot uses (several times, both directions).
   `OPTICAL_FLOW_SCALE` = measured / reported `flow_in`. Repeat on each floor type: carpet pile changes the height.
   On robot1 (3.5 in up) a dark rug reads about 12% longer than hardwood at the same scale, so one value cannot
   serve both floors; its encoders stay within 1% on that rug. The robot also pitches while driving (nose up one
   way, down the other), which moves a sensor away from the centre up or down and makes forward and reverse read
   a few percent apart: average the two directions.
5. **Use it:** with the numbers above verified, set `OPTICAL_FLOW_ODOMETRY = True` and compare a known route
   against the map pose and the pen camera.

## Next

1. Slip: compare `enc_in` and `flow_in` over moves where `flow_ok` held to set a slip threshold, then decide what
   a behavior does with it (stall detection, distance correction).
2. Fusion: the travel source is a switch (flow while its data is good, else encoders). A per-axis Kalman or
   complementary filter with innovation gating and a variance that grows as squal falls is the next step if the
   switch is not enough.
3. Floor-dependent scale: pick the scale per surface (shutter and squal separate rug from hardwood), and correct
   the height for pitch from the IMU.
4. Integrated flow drifts without bound. AprilTags and the map localization stay the absolute reference
   (`LOCALIZATION_PLAN.md`); flow improves dead reckoning between corrections.
