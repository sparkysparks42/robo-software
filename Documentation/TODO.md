# TODO

Open work only, highest priority first. Plan-specific work lives in that plan's `*_PLAN.md`; safety-critical
deferred decisions in `README.md` §8.

## 21. 8x8 dropouts

robot2's VL53L5CX keeps dropping out, and only a cold (power-off) reboot brings it back; this started when sensor
acquisition moved into the native robosense daemon. One case: every device on the bus failed together (`Remote I/O
error` from the IMU, encoders, battery and 8x8); after that the daemon's re-init found no 8x8 (`distance_array init
attempt 3/3 failed: No such device`, `stream disabled`) while the rest came back. Find the trigger (bus timing or
clock stretching during the 8x8's long frame reads, power, the daemon's bus recovery) and why re-init fails (the
sensor wedged at its moved address, XSHUT handling in `robosense/drivers/vl53l5cx.hpp` and
`robosense/daemon/daemon.cpp`), then make the daemon recover it without a power cycle. While it is out, the approach
governor holds every forward move to its stale-data cap.

Possible trigger, not confirmed: connecting the charger cable.

## 5. 8x8 overlay alignment

- Re-measure `VL53L5CX_CAM_YAW_DEG`, `VL53L5CX_CAM_PITCH_DEG` and the zone pitch at 640x400 with
  `tools/tof_cam_edge_cal.py` (post sweeps at 24 / 48 in, tilt sweep over a horizontal edge).
- Measure the camera-to-8x8 offset (`CAMERA_LATERAL_OFFSET_CM`, `VL53L5CX_LATERAL_OFFSET_CM` are 0), and draw each
  zone from the 8x8's position at its measured range (parallax) instead of fixed angles from the camera.


## 8. Calibration

- **Tag range:** check against a tape at two distances to separate scale from offset. Measure at the current
  640x400 camera frame size; the earlier ~2.5%-high reading was taken before the frame size and lens calibration
  changed.

## 11. Follow-me features

- **Corners and doorways:** follow a breadcrumb trail of the person's map positions, plus an 8x8 sidestep.
- **Halloween lost person:** decide whether it uses follow-me's clue search (`behaviors/person_search.py`) before
  roaming.
- **Overhang stop:** decide whether follow-me uses it too (`plan_drive(extra_stop=...)`).
- **Spin-in-place:** use a longer lost window while spinning (`FOLLOW_LOST_SEC`).

## 14. Architecture

- Validate these contracts: sensor generations across restart/reset, acknowledged map
  persistence/recovery.
- Heading: fix the generation/timing contracts, then build an offline host-fusion comparator and trustworthy
  external heading corrections.
- Extract production state-transition logic from `robotmain.py` and test it directly, including production
  dispatch tests.
- Make behavior ticks bounded and cancellation-aware.

## 15. Wall-follow for `robo map`

`behaviors/map_space.py` is a stub. Design it: hold a distance to the wall on the right, with corner/doorway
detection, a stop condition, corner-escape interaction and multi-room handling.

## 20. PMW3901 optical flow

The robosense stream, the motion estimator's flow travel (forward and sideways) and the `FLOW` sensor status are on
main, off by default (`[optical_flow] enable` in the robot's TOML; `OPTICAL_FLOW_ODOMETRY`). robot1's sensor is
mounted, calibrated and carries travel in its private config. Wiring, switches, calibration and next steps are in
`Documentation/OPTICAL_FLOW_PLAN.md`.

- Once the operator verifies flow travel against a known route, merge `OPTICAL_FLOW_ODOMETRY` and the TOML default ON.
- Slip: pick a threshold from encoder minus flow travel and decide what a behavior does with it.
- Glossy floors: on hardwood the sensor reads almost no forward travel while squal stays high (~78, above the trust
  band). Its frame shows a light's reflection, which stays fixed in view as the robot moves, and little grain, with
  the shutter at its maximum. Try a hood or skirt that blocks overhead reflections, and if the grain is still too
  faint, low-angle light across the floor; check with a raw frame and a measured drive.
- Bad start state: the chip sometimes comes up dim (raw_sum ~6 instead of ~53, squal under 10) or with its shutter
  capped at 1023, with nothing moved. Seen after restarts of robot.service and robosense together, not after
  robosense alone or a standalone init. Find the cause (log the chip's state shortly after each start, repeat joint
  restarts) and make the daemon detect and re-initialize it.

## 22. Music player

Play music through the robot's speaker with `mpv`: local MP3s, then a media server on the Tailscale network and
internet radio, with a music-level volume, ducking during speech, and voice commands that still work while music
plays. Plan and next step (echo-cancel measurement) are in `Documentation/MUSIC_PLAN.md`.
