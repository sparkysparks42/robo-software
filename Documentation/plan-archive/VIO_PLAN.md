# VIO Plan — wheel-slip detection

Status: **ABANDONED, archived to `Documentation/plan-archive/` 2026-11-04.** Visual odometry and vision slip detection
were removed from the code (commit 13b2e9e). An offline floor-plane VO evaluation on 640x400 robot2 recordings with ruler
ground truth could not get distance within ±5%: the camera sees the floor only from ~1 m out at a shallow angle, where
1° of pitch error is 12–15% of distance, and wood grain and carpet track poorly. Everything below describes the
removed implementation; the code is in git history before 13b2e9e.

Purpose: detect wheel slip/snags so a slip never distorts the map. Full VIO (pose from vision) was dropped 2026-10-01;
its history is in `git log -p Documentation/VIO_PLAN.md`. Operator rule: **"very important that we not let slip distort maps."**

## 2026-10-27: camera now 640x400, the full sensor field (HFOV 58.7, was 50.3)
The OV9281 capture moved from the ISP's 640x480 4:3 crop to its 640x400 sensor mode 1:1 (`hardware/HARDWARE.md` §3).
`SlipParams.ransac_px` scales with the image (3.0 -> 2.5 px); every other slip threshold is unchanged and was fitted on
the 640x480 recordings, so the relative ratio (1.5), no-motion log-scale (0.003) and inlier counts need re-checking
on a fresh 640x400 recording set (near + far, as below). Replays of the 640x480 sets need
`CAMERA_CAPTURE_WIDTH=640 CAMERA_CAPTURE_HEIGHT=480` in the environment so they get those frames' intrinsics.

## State 2026-10-26: no-motion check, 8x8 veto, head home while driving (deployed, not yet live-validated)
- **No-motion** (`SlipParams.no_motion_*`): encoders moved, fit >= 100 inliers, |log scale| < 0.003 -> slip
  `no_motion`. Catches a robot slipping from its first inch (on a block), which the relative check cannot see.
- **8x8 veto** (`slip_detect.tof_confirms_travel`): a valid ToF closure with encoder / ToF <= `ratio_threshold` (1.3)
  vetoes the relative-scale and no-motion verdicts (trace `rel=X (tof_veto)`); the heading check is unaffected. Fixes
  doorway depth-layer switches (2026-10-26 22:36:42, rel 3.5, 8x8 3.68 in vs encoder 3.10 in). Without 8x8 depth
  (open rooms, `no_tof_depth`) the image-only checks still decide alone.
- **Head:** the head is home and still whenever the chassis drives; `navigation.robotDriveDistance` /
  `robotArcDistance` enforce it (`_head_home_for_motion`). The monitor has no head gate any more; standing still,
  every frame re-keys, so a pair starts at the last still frame before motion. Scans park the pan at
  `CAM_HOME_PAN_DEG` (93), not 90 (the old 90 parking blinded the monitor for 439 in, 2026-10-26).
- **Recovery count** resets on a tag fix (attempts since the pose was last trusted; `slip_recovery.end_on_fix`).
- Next live check: explore with forced slips (held back) plus normal driving through doorways; look for
  `head off home at motion start` warnings and `(tof_veto)` traces.

## State 2026-10-20: relative-scale check, monitor ON on robot1, sandbox-tested
Summary of 2026-10-20 (details in the bullets below): three live false stops found and fixed (missed stop flush,
depth-layer switching, pair across a reversal); 54-leg drive soak and ~26 min of explore with no stops; recovery and
resume verified with `robo test --slip`. Open: a real hand-held slip, a recovery that must drive to an unseen tag,
and the relative check rarely judging in explore (see the explore soak bullet). Sandbox live map now holds tags 1-3;
the house map is `maps/saved/house_before_sandbox_2026-10-20` (`robo map --load` it to go back).

`VIO_SLIP_MONITOR_ENABLE` defaults to True in `config.py`; to turn it off, set `VIO_SLIP_MONITOR_ENABLE=0` in a
`robot.service` drop-in, `daemon-reload`, restart. Evidence from stops goes to `maps/slip_evidence/`.
- **Matcher: ORB** (replaced SIFT): 63 ms vs 709 ms of Pi CPU per pair, and it judges the white-cabinet pairs SIFT
  abstained on (27%).
- **Slip = one pair whose scene distance jumped relative to the last 3** (`RelativeScaleCheck`, operator idea):
  z = encoder travel / |1 - 1/s| is the distance to the scene the encoders imply (slip inflates it by the slip ratio).
  Each earlier pair's z is carried forward by the encoder travel since (closer forward, farther in reverse; direction
  from the scale itself), the median is the reference, and z / reference > **1.5** on a single pair is slip
  (operator: single trigger, 1.5). No depth needed, so it works where the 8x8 sees nothing. History restarts at
  stops, head moves, turns > 3 deg per pair and re-anchors, so the first 3 pairs (~9 in) of each run are unjudged.
  Without the distance carry-forward every reverse leg false-flagged (14-16 of 16 pairs).
- The absolute checks (encoder vs metric travel > 1.3, 3-pair window > 1.2) still run for logs and commits but no
  longer raise slip (`SlipParams.absolute_travel_slip`): they made the 2026-10-08 false stops and are blind in open
  scenes (F5 below: 9% slip, all pairs `scale_gross`, missed). The encoder-vs-gyro heading gap still raises slip.
- **Offline, live `SlipMonitor` replayed over both stream sets** (17 legs, frames fed at 20 / 10 / 7 fps and different
  phases, 6 replays): false stops 1 (leg04 t=5.4 s, 1.61, only at the 20 fps phase; tag range was also noisy there);
  leg 12 caught 5 of 6 replays (ratio 1.55-1.65, ~6 s in, after ~5 in of slip); F5 caught 3 of 6 (2.01 / 1.60 / 1.54).
  A short hold that straddles two pairs splits its signal, so catching it depends on frame phase.
  Re-run 2026-10-20 on the same code: 0 false stops, leg 12 3 of 6, F5 5 of 6. The verdicts near 1.5 move between runs
  (probably RANSAC sampling, which depends on what ran before; not checked), so treat these counts as +/- 2.
- **Live 2026-10-20 (sandbox, lit room):** a false stop on a stop-then-reverse (rel 3.32 on the first reverse pair).
  The stop between the legs lasted ~1 s and was never flushed: the runner keyed "stopped" off the latest sample, and by
  the time the still frame was processed the next drive had begun, so the forward history carried into the reverse
  leg. Fixed two ways: `SlipRunner` now judges the stop at each frame's own capture time
  (`_last_move_before`), and `RelativeScaleCheck` restarts its history when a pair's scale is on the other side of 1
  from every recent pair by at least a quarter of their median |log s| (live reversal 0.106 vs 0.07 needed; no pair
  in the recordings ever read the wrong way, held ones included, and the replay is unchanged with it).
- **Live 2026-10-20, second false stop: depth layers.** Reversing from the sandbox basket with the room behind it, the
  all-inlier fit locked onto the near layer or the far one from pair to pair (0.854 / 0.982 / 0.851 / 0.973), so the
  implied distance swung 20 -> 185 in and read 5.85. Now `vision_travel` also fits a second layer on the main fit's
  outliers (kept only if >= `min_inliers` and >= 0.04 apart in log scale, `relative_layer_min_log_gap`; the far
  hallway's RANSAC splits are <= 0.013 apart and would mask holds). Each pair keeps both layers; a pair is fine if any
  of its layers agrees with the earlier pairs' layers (ratio within [1/1.5, 1.5]), slip if none does and one reads
  above 1.5, and ratios below 1/1.5 (a nearer layer came into view) count for nothing. The false-stop pair now reads
  1.21. Strict "nearest layer only" (operator question) would false-stop when a near object leaves the view.
  Replay unchanged (0 false, leg 12 3/6, F5 5/6). Arcs and spins in the sandbox: no stops (arc pairs abstain on
  turning, so curved driving is not checked by the relative test).
- **Live 2026-10-20, third false stop: a pair across a reversal.** In a 27-leg soak (+8 / -20 / +12 in, speeds 0.5 /
  0.75 / 1.0, pauses 0.3 / 1 / 3 s) a 0.3 s pause between reverse and forward was under `stop_settle_s` (0.4 s), so
  no flush; the pair took the end of the reverse and the start of the forward (|travel| adds, the camera sees them
  cancel) and read 1.72. Now the parent sends signed travel with each sample (`MappingWorker._signed_odometer_in` ->
  `SlipLink.on_sample` -> `send_slip_sample` -> `SlipRunner.add_sample(signed_in=)`), and the runner drops the
  keyframe when the direction changed after it (`drop_key(odo, "reversed")`; the few inches until the next key go
  unchecked like a head move). After any slip the monitor stays poisoned until a re-anchor, so the rest of that soak
  was not judged; it needs a rerun.
- **Soak after the three fixes (d3d4056), 54 legs, no stops:** facing the basket/room 27 legs, 24 judged pairs at
  0.85-1.11 (36 reversal splits, 14 stop flushes); facing the plain wall with tag 5 at 14-22 in, 27 legs, 31 judged
  pairs at 0.86-1.25. Each 6-20 in leg gets only 0-2 judged pairs (the first ~9-12 in of a run build the reference).
  Not yet done: a hand-held slip (needs the operator), explore/goto with recovery and resume.
- **Explore soak 2026-10-20 (eb8bf62, sandbox, map cleared, no tags):** 3 runs, ~26 min, ~1380 in: no stops, but only
  9 pairs got a relative verdict (0.89-1.16) out of ~150. The first run (before the reversal hysteresis) judged none:
  the reversal split fired 233 times on standstill jitter and spin wobble. What still keeps the check out in explore
  (pre-existing): head sweeps (unchecked stretches up to 110 in), `low_inliers`/`too_few_features` facing the sandbox
  panels up close, and 4-5 deg heading corrections inside straight legs resetting the 3-deg-per-pair history so few
  runs reach 3 reference pairs. Options (not done, operator's call): looser turn limit for the relative history
  (it only needs the scene to stay in view), 2 reference pairs, or comparing across a small heading change.
- **Recovery live 2026-10-20 (sandbox, tags 1-3 marked by explore; `robo test --slip` injects a slip through the real
  slip-link path, detection bypassed):** explore -> stop, writes suspended, recovery goto to the nearest tag, fix,
  writes resumed, explore resumed (26 s). goto 2 -> same, goto resumed and arrived. Third slip within 300 s -> "staying
  stopped", writes back on. Second slip right at the resume -> found a bug: `speak_status` (seconds, blocking) ran
  before `mainState` was switched back, so the slip recorded the finished recovery goto as the task and it "resumed"
  a goto to the recovery tag. State is now set before speaking (both recovery blocks). All recoveries so far fixed on
  a tag from the localize sweep without driving to it.
- Seen in the soaks, not slip: `robo drive -20 0.5` drove the full 20 in but reported `status=fault reason=timeout
  measured_inches=0.000`; one `robo drive` at speed 1.0 faulted `encoder-unavailable` without moving.
- **Recovery:** slip -> STOP -> map writes suspended (`MappingWorker.suspend_map_writes`, every write path) -> pose
  set to the last verified one -> `goto` the mapped tag nearest it (localizes first) -> on the first tag fix
  (`recovery_fixed`) the interrupted explore / goto / scan resumes from the fixed pose, routes replanned
  (`behaviors/slip_recovery.resume_task`). No fix, operator STOP or another command: stays stopped, writes back on.
  At most 2 recoveries per 300 s, counted since the last tag fix (2026-10-26). Camera shake does not explain the false flags (measured from the video; held robots
  shook MORE than free drives), and the OV9281 is global shutter.

## PICK UP HERE — next job: snag detector that needs neither ToF nor vision

**Failure (2026-10-08, hardwood):** robot rammed a black piano leg, snagged, and spun around it while the wheels
drove "straight". The gyro saw the rotation, the encoders reported forward travel, **no slip was flagged**.
Why the monitor was blind:
- The leg is black: the 8x8 returns almost nothing on it (snapshot: 2 cells at ~23 cm, rest invalid), so no scene depth.
- It is textureless: SIFT finds no scale (`too_few_matches`, `low_inliers`).
- Every pair on the way abstained (`no_tof_depth`, `too_few_matches`, `low_inliers`, `head_moved`), so no verdict.
- Not yet done: locating the snag in the log. Look for a pair or stretch with `d_enc` ~ 0 and `d_imu` large.

**Build (operator likes this idea): encoder travel with sustained gyro rotation the commanded motion did not ask for.**
- Runs on the parent side from the odometry samples (encoder travel, encoder heading, gyro heading), independent of
  the vision process, so it works when vision and ToF abstain.
- While a straight `drive`/reverse/goto leg is commanded: if the encoders report >= ~3 in of travel in a window
  while the gyro turned more than a tolerance (encoder heading ~0, gyro heading large), call it a snag and fire the
  same `on_slip` path (`SlipLink` -> `robotmain._on_wheel_slip` -> STOP -> recovery goto to nearest tag).
- Must NOT fire on commanded spins/arcs or normal spin scrub (encoder runs 8-25% over gyro). The vision-side check
  `SlipParams.heading_gap_deg=6` + `heading_turn_tolerance=0.5 deg/deg` already handles that, but only on judged pairs,
  and abstains skip it. Get the commanded motion kind from the navigation controller rather than guessing from rates.
- Validate offline on the logged heading telemetry first, then a live snag test (hold or wedge the robot), then
  confirm no false stops on a normal explore/goto run with many spins.

**Also open: the 8x8 reports zero valid cells while driving.** Pair traces show `tof0=st0/rng0/40 tof1=st0/rng0/40`
(status-ok cells / in-range / cells) during motion, but `st39/rng39/40` at rest. Cause unknown (other status codes
while moving, stale/invalid array, head not home). Log the raw status codes of `st0` frames; fixing it makes the
`no_tof_depth` abstains (36 pairs, 13-66 in, in one explore) go away.

## What is built and deployed (robot1 runs this branch)

Flow: `MappingWorker` (parent) streams (ts, odometer, encoder heading, gyro heading) samples ->
`SlipLink` -> `VisionProxy.send_slip_sample` -> vision process `SlipRunner` (own thread) -> `SlipMonitor` -> events in
the vision metadata slot -> parent `apply_slip_events` -> `PendingMapWrites`.
- `mapping/slip_detect.py`: pure maths. `RelativeScaleCheck` (above, the travel check that stops the robot);
  absolute ratio (ORB similarity-fit scale s; travel = Z0*|1-1/s| = Z1*|s-1|, Z from the 8x8 under the features),
  logged only; `no_motion` (above); 8x8 veto `tof_confirms_travel`; encoder-vs-gyro heading gap > 6 deg + 0.5 deg per deg of gyro turn (only for pairs >= 5.5 in).
  ToF-only fallback (`tof_travel`, rows 4-7, median per-cell change) when vision abstains. `tof_note()` formats the
  per-pair ToF diagnostic. All thresholds in `SlipParams` (still in the module, not `config.py`).
- `mapping/slip_monitor.py`: keyframe + pairing every >= 3 in of travel; abstains break the chain and open a blind
  stretch (`VIO_BLIND_BUDGET_IN`); no head gate (navigation keeps the head home while driving); re-keys on every
  still frame; never
  pairs across a stop; `flush_stationary` judges the tail from a still frame. Per-pair trace line in the log
  (`pair a->b in: ... vision[reason inl scale z0 z1 tof0 tof1] heading_gap d_enc d_imu`). Silent after a slip until re-anchored.
- `mapping/pending_writes.py`: map writes made on unverified travel are held, committed on a verdict, dropped on
  slip (pose poisoned until `pose_anchored()`). `settle()` commits unchallenged writes after `VIO_MAP_HOLD_IN`=12 in /
  `VIO_MAP_HOLD_SEC`=4 s, so a monitor that cannot judge does not freeze the map.
- Slip response (`robotmain.py`, `behaviors/slip_recovery.py`, `SLIP_RECOVERY_*` in config): see Recovery above.
- Config: `VIO_SLIP_MONITOR_ENABLE` (default on; needs PROC_VISION_PROCESS + PROC_I2C_PROCESS), `VIO_BLIND_BUDGET_IN`,
  `VIO_HEAD_SETTLE_SEC`, `VIO_MAP_HOLD_IN`, `VIO_MAP_HOLD_SEC`, `SLIP_RECOVERY_*`, `CAMERA_EXPOSURE_VALUE`.
- robot1 systemd drop-ins in `~/.config/systemd/user/robot.service.d/`: `vio-slip.conf` (monitor on since 2026-10-19),
  `vio-exposure.conf` (`CAMERA_EXPOSURE_VALUE=+1.0`; auto-exposure metered a sunspot to
  0.4 ms and starved the wall of texture), `audio-interface.conf` (OpenAI realtime on).
- Known gaps: `mark_ahead_obstacle` is not buffered; a manual `add_tag_mark` while poisoned is dropped silently.

## Measured facts worth keeping
- ORB costs ~63 ms per pair on the Pi (SIFT was 550-700 ms).
- 8x8 on the head: rows 3-4 match the camera's view; the floor hits row 3's lower edge at ~2.7 m, so ToF scene depth
  is limited to 0.2-2.7 m. Black surfaces give no 8x8 return.
- No-slip pair ratios 0.92-1.12; slipped steps 1.34-6; mild even slip (~1.25 on 10 in+) is untested; a snagged spin
  read 390% encoder over gyro. In the 2026-10-04 live run every pair abstained (`too_few_features`): that was the
  feature-poor scene the camera faced, not the rug it drove on (operator correction 2026-10-17). Validation needs a
  textured scene in view; the floor type doesn't matter to the forward camera.
- The old 1.21x vision excess was parallax (not IMU scale, not lens distortion). Frames are undistorted at capture.
- Detection lags a slip by ~5-6 in of travel; the hold buffer keeps post-onset writes out (replay: 0 committed after
  onset in both restrained runs).

## Remaining work, in order
1. Live validation, rest of it: a hand-held slip (operator chose `robo drive 30 0.5` toward the basket, hold it ~1-2 s
   past halfway), a recovery that has to drive to a tag it cannot see from the slip point, a black object in view.
   Done 2026-10-20: drive/arc/spin soak, plain wall, explore and goto false-stop runs, recovery + resume (injected).
   Operator decision pending: widen explore coverage (looser `relative_max_turn_deg`, 2 reference pairs).
2. Snag detector above, and the zero-valid-ToF-cells root cause.
3. A spin between keyframe and pair breaks the ORB fit (abstain); first pair after restart abstains `no_tof_depth`
   (key taken before the ToF array is valid).
4. Move `SlipParams` to `config.py`.
5. Unit tests. Done 2026-10-19 (`test/test_slip_relative.py`): `scene_distance_in`, `RelativeScaleCheck`
   (forward/reverse, slipped pair kept out of the history, reset), absolute checks off by default, `SlipMonitor`
   relative stop / turn reset / stop reset, `suspend_map_writes`, `resume_task`. Resume hand-off decisions moved to `slip_recovery.take_request` /
   `recovery_progress` and tested (2026-10-20), plus the runner's stop-at-frame-time flush, reversal split and its
   hysteresis, the second depth layer and its gap gate, and `robo test --slip` injection. 2026-10-27: no_motion and its 8x8 veto, the relative-scale 8x8 veto, recovery-count reset
   (`end_on_fix`), `_head_home_for_motion` and scan parking, the monitor's still-frame re-key, explore lost mode /
   spin-stall stop, escape free-spin give-up. Still to write: `drop_key`/`_close_gap`; `tof_cells_mm`, `tof_travel`,
   `vision_travel` with z1, `tof_note`; `PendingMapWrites.settle()`; reversal-pair regression; heading tolerance;
   `nearest_tag_id`/`attempt_allowed`; recovery snap; goto abort branch; the new snag detector.

## Evaluation data set: `maps/vio_stream_2026-10-17` (robot1 only, 980 MB)
Recorded with `tools/vio_stream_record.py` (continuous, not stop-and-shoot): raw frames at 20.8 fps, every IMU (~205 Hz),
encoder (~49 Hz) and 8x8 ToF (15 Hz, status codes included) sample on one monotonic clock. Hardwood, tag 7 dead ahead
from ~82 in, white cabinet doors (feature-poor) with a textured shelf at the right. `ground_truth.json` holds the
operator's tape readings. Legs: forward/reverse 60 in at effective speeds 0.6 / 0.8 / 1.0 (7.9 / 11 / 12.4 in/s) and
0.4 (4.5 in/s); leg 12 forward 48 in hand-restrained twice (tape 41.0 in, encoders 48.1 in); spins +-90 deg (leg 13
snagged on a tape measure, 13b/14b clean). Tag 7 range per frame is an independent travel check (reads ~2.5% long).
Facts from it: the 8x8 kept 40-57 valid cells while driving in this recorder (the zero-cells bug did not appear);
legs 1-5 asked for 0.3/0.5 but ran at 0.6 (`MOTION_MIN_SPEED`). Next use: replay the current slip check and Coral
depth models against it (done: ORB adopted, MiDaS on the Coral not needed for the relative check).

## Far-view set: `maps/vio_stream_2026-10-19_far` (robot1 only)
Same recorder, hallway toward the stairs: features ~150 in away, the 8x8 has ~0 usable cells. Valid legs F1d (60.5 in
tape), F2b (back on the mark), F3 (speed 1.0, 60.5 in), F4 (back on the mark), F5 forward 48 in hand-held twice (tape
44.5 in, encoders 49.0 = 9% slip). F1/F2/F1b/F1c are right-encoder-fault examples (dropped ticks; hardware fixed).

## Tools (`tools/`; recordings live under `maps/vio_*` on robot1 only)
`slip_replay.py` (per-step detector on a recorded drive), `slip_monitor_replay.py` (monitor + buffer on a recording),
`slip_runner_check.py` (real link/runner/worker with a sim clock), `vio_drive_record.py` / `vio_moving_record.py`
(record stationary-step / moving drives), `vio_stream_record.py` (one continuous leg: 20 fps raw frames + every
IMU/encoder/ToF sample, streamed to disk; `--min-speed` to go below the 0.6 floor), `moving_replay.py`, `tag_range_check.py` / `tag_range_moving.py` (AprilTag
range as an independent travel check), `exposure_blur_test.py`, `vio_extrinsic_calibrate.py`.

## Deferred (not needed for slip detection)
`mapping/vio.py::relative_pose` (LK + essential matrix; poor for spins), native 1280x800 capture (config plumbing
exists: `CAMERA_CAPTURE_WIDTH/HEIGHT`; ~3.3x the pixels of 640x400, too costly on the Pi 4), `VIO_CAMERA_IMU_YAW_OFFSET_DEG`. Camera is the OV9281 mono global shutter
(not OV5647).
