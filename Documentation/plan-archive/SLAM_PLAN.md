# SLAM Plan — Robo

Status: **SUPERSEDED, archived to `Documentation/plan-archive/` 2026-11-04** by `Documentation/LOCALIZATION_PLAN.md`. Phases 1–4 and 7 shipped; phase 6 (MCL) was dropped; phase 5's place recognition and the camera obstacle task continue in the new plan. The sensor geometry answers and calibration history below are kept as reference.

This document is the authoritative plan for upgrading Robo's localization and mapping from
dead-reckoning to a full SLAM-capable system. It is intended for human developers and future
LLM/code agents picking up this work piecemeal.

**Read this file before touching any SLAM-related code.**
**Update the status field of each phase as work completes.**

> **⚠️ 2026-08-24 — READ `Documentation/plan-archive/NAV_MAP_UPGRADE_PLAN.md` FIRST. It supersedes this file's approach for
> phases 5–7.** That plan (all seven workstreams implemented and merged by 2026-09-10) covers an adaptive persistent map for
> 2000 sq ft, AprilTag-anchored relocalization, frontier exploration replacing the random-bounce
> roam, `robo goto <tag_id>`, and low-battery return-to-home — and it carries CPU figures measured on
> robot1 rather than estimated.
>
> **What still governs from THIS file:** the hardware geometry answers in "Open questions" (sensor
> offsets, FoV, track width, sweep arcs), the calibration history, and the phase-by-phase validation
> record. Those are measured and current.
>
> **What the newer plan overrides:** the *approach* for phase 5 (camera integration), phase 6 (MCL)
> and phase 7 (path planning). In particular its §13 ladder puts **scan matching first, then visual
> place recognition** — both `mapping/scan_match.py` and `mapping/visual_place.py` already exist here,
> written for these phases and still unwired into the live service.

> **Current values live in `config.py`, not the dated log entries below.** Calibration numbers in dated entries are
> historical. Scan mode contains corner escape (`navigation/escape.py`), so a Phase 4 drive test runs with escape
> manoeuvres unless `ESCAPE_ENABLE=False`; state which you used before measuring drift.

The single-process sampling blocker that held phases 4-6 was fixed by the process-isolation migration (2026-08-03). Drift numbers measured before it are suspect and should be re-taken.

---

## Decisions already made

These are settled. Do not re-open them without a good reason.

- **Map representation:** Keep the existing 2D occupancy grid (`mapping/map2d.py`). Upgrade cells
  from binary mark/clear to log-odds probabilistic updates (Bayesian occupancy).
- **SLAM flavor:** Two-phase SLAM. Scan mode handles both mapping (first run) and localization
  (subsequent runs) using the same machinery. Auto-detects which mode based on whether a saved
  map exists.
- **Sensor sweep:** VL53L5CX will be physically moved to the pan/tilt servo mount alongside the
  camera. Pan servo sweeps across the arc; tilt is fixed during sweeps. 2D map only for now.
- **AprilTag role:** Four tags placed at the center of each side of the training box. Tag 0
  (HOME_TAG_ID = 0, changed from 1 on 2026-09-10) is the map origin. Tags serve as absolute
  pose anchors in the EKF and as particle reinitializers in MCL.
- **Camera role:** Co-mounted with VL53L5CX on pan/tilt. Used for visual place recognition
  (loop closure) and RGBD-style fusion with VL53L5CX depth zones.
- **Mode separation:** SLAM runs only in scan mode. Line follow, face follow, and april tag
  follow are unchanged and have no awareness of the map.
- **Library choice:** `filterpy` for EKF (pure numpy, trivially fast on RPi4). `scipy.spatial.KDTree`
  for likelihood field nearest-obstacle lookup. `numpy` for ICP. OpenCV ORB for visual features.
- **Coordinate convention:** Tag 0 = map origin (0, 0). Robot faces +X when looking at tag 0.
  Other tag positions are entered as config constants once the training box is measured.
- **Line follow:** Remains unchanged. Will eventually be superseded by map-based path planning
  (Phase 7), but that is out of scope until Phase 6 is stable.

---

## Open questions — MUST BE ANSWERED BEFORE CODING BEGINS

Fill in the blank answers before starting Phase 1. A future agent should check this section
first and refuse to proceed if critical questions for that phase are unanswered.

### Hardware geometry (critical for Phase 1)

> **Re-measured 2026-09-24 — current values below; the full head model (pan gain/zero, tilt table,
> levers, range semantics) is in `hardware/HARDWARE.md` §4.** The original Phase-0 answers are kept
> in parentheses for history; several were wrong by enough to matter.

**Q1. VL53L5CX position on pan/tilt mount** (head at home; robot centre = spin centre, the
midpoint of the tread ground contact)
- Forward offset from robot center (cm): `11.43` (was `10.80`)
- Lateral offset from robot centerline (cm, + = right): `0`
- Height above floor (cm): `33.0` (13 in; was `38.74`)

**Q2. Camera position on pan/tilt mount**
- Forward offset from robot center (cm): `12.70` (5.0 in; was `10.80`)
- Lateral offset from robot centerline (cm, + = right): `0`
- Height above floor (cm): `~33.6` (was `39.37`)

**Q3. Camera-to-VL53L5CX separation on the mount**
- Horizontal distance between the two sensor faces (cm): `1.27` (lens ahead; was recorded `0`)
- Vertical distance between the two sensor faces (cm): `~0.6`
- ~~Treat as co-located~~ — positions are close, but the **boresights are not parallel**: the 8×8
  aimed 3.3° right of and 1.7° below the camera (measured 2026-09-24 against an assumed (320, 240) axis; re-measured 2026-10-01 on undistorted frames: ~0.1° left, 2.4° below). The video overlay and every
  AprilTag observation now account for it.

**Q4. VL53L5CX tilt angle for scanning**
- At what SERVO_TILT value (degrees) does the sensor face roughly horizontal for wall detection? `90` ✓ **confirmed on hardware 2026-05-12**
- Servo direction: 90° = horizontal (sensor faces forward), 70° = tilts UP, 110° = tilts DOWN.
- A 20° downward tilt (110°) was tested and produced worse maps — floor returns at close
  range create noise that dominates the map. 90° horizontal + software height filter is the
  validated working configuration.
- This determines which height band of the environment is observed and how to project
  range measurements onto the 2D floor plane.
- **2026-09-24:** the tilt servo is not 1:1 and its zero moved with the 2026-08-06 re-centre —
  elevation now comes from the measured `VL53L5CX_TILT_ELEVATION_TABLE`; tilt 100 (the scan pose)
  measures −0.8°, i.e. about level.

**Q5. Camera field of view** ✓ **re-calibrated 2026-05-15**
- Horizontal FoV at 640x480 (degrees): `48.8` (calibrated; spec sheet 75.5° is diagonal FOV)
- Vertical FoV at 640x480 (degrees): `37.6` (derived: 2×atan(tan(24.4°)×480/640))
- fx = fy = `706.0` px (calibrated via VL53 ground truth at 15" from Tag 1, 10 samples, stdev 1.9px)
- Camera lens protrudes 12.7mm (0.5in) ahead of VL53L5CX sensor face
- Sensor: OV5647, 640×480 — **superseded: both robots run an OV9281 since 2026-09-08**
  (2026-10-01: undistorted at capture, fx=fy=680, HFOV 50.3°; was 653/52.2°. 2026-10-27: 640x400 full sensor field,
  fx=fy=568, HFOV 58.7°; see `hardware/HARDWARE.md` §3)

**Q6. Pan sweep arc**
- Mapping mode sweep arc: `90°` (45°–135°) — narrowed from 30°–150° after hardware validation;
  extreme angles (30°–45°, 135°–150°) produced unreliable/noisy readings.
- Step size: `4°` (halved from 8° for finer angular resolution).
- Localization mode short sweep arc: `60°` (60°–120°, ±30° forward)

**Q7. Track width (critical for EKF motion model)**
- Distance between left and right tread centerlines (cm): `15.24` (6 in)
- Individual tread width: 3.81 cm (1.5 in) — not used in odometry model
- `ROBOT_DIAMETER_CM = 35.6` was wrong and is removed. Robot is rectangular:
  - Width: `19.05 cm` (7.5 in)
  - Length: `29.21 cm` (11.5 in)
  - Config now uses `ROBOT_WIDTH_CM` and `ROBOT_LENGTH_CM`.

### Training space (critical for Phase 3)

There are now **two distinct physical test spaces**. Keep both documented — do not overwrite one
with the other. `config.py` only holds ONE live `TAG_POSITIONS`/box-dimension set at a time, so
whichever space is physically in use must be the one live in config; the other's numbers here are
for reference only until you switch back.

**Q8/Q9 — "carpet" test space (original training box, superseded as of 2026-08-06)**
- Width (cm): `134.62` (53 in, assumed E-W)
- Depth (cm): `147.32` (58 in, assumed N-S)
- Tag at south wall (home/origin): `1` (100 mm)
- Tag at north wall: `2` (100 mm)
- Tag at west wall: `3` (100 mm)
- Tag at east wall: never placed
- Map-frame positions (assuming 53 in E-W, 58 in N-S, tags at wall centers):
  ```python
  TAG_POSITIONS = {
      1: (0.0,    0.0,   0.0),    # south wall center — origin
      2: (0.0,  147.32, 180.0),   # north wall center
      3: (-67.31, 73.66, 90.0),   # west wall center
      # 4: east wall — no tag yet
  }
  ```
- `maps/golden_box.json` (Phase 2 golden map) and the CCW-encoder-desync carpet measurements were
  taken in THIS space. Do not compare hardwood drift numbers against that golden map — it's the
  wrong room now.

**Q8/Q9 — "hardwood" test space (current, active as of 2026-08-06)**
- Width: `96 in` (243.84 cm) — orientation (E-W vs N-S) not yet confirmed
- Depth: `99 in` (251.46 cm) — not a perfect square; confirm which dimension is which wall before
  finalizing `TAG_POSITIONS`
- **Only ONE AprilTag is placed in this space** — see the dedicated section below for whether that's
  a problem and what it means for `TAG_POSITIONS`.
- **Tag: id=`0`, height `12 in` (30.48 cm) above floor (2026-08-06).** Matches `HOME_TAG_ID`
  (changed from `1` to `0` on 2026-09-10), so it doubles as both the `robo relocalize` target
  and, per the standing "Tag 0 = map origin" convention, the map-frame origin:
  `TAG_POSITIONS = {0: (0.0, 0.0, 0.0)}`. **Now live in `config.py`** (the carpet-space values
  are commented out just below it for easy restore, not deleted).
- Tag physical size (outer black square, cm): carried over as `10.3` from the carpet-space
  measurement — **reverify if this is a different printout** than the one physically measured
  2026-05-15; not yet reconfirmed for this specific tag.
- **Wall assumption (2026-08-06): Tag 0 is on the south wall**, by operator direction, consistent
  with the carpet space's convention (same "south wall, home/origin" placement, same "robot faces
  +X when looking at tag 0" heading convention). Not physically re-verified in this room, just
  assumed consistent with the existing pattern.
- Which of the 96in/99in dimensions is E-W vs N-S is still unconfirmed — doesn't block the drive
  test (nothing currently reads `TAG_POSITIONS`), but pin it down before it matters for Phase 5/6 or
  a future EKF.

**Is a single tag a problem for localization in the hardwood space? Checked against
`mapping/ekf_localizer.py` (2026-08-06):**
- **Not for the Phase 4 drive test you're about to run.** The live scan/drive path (dead-reckoning
  via `MotionEstimator` + `scan_to_map_match` against the occupancy grid) does not consult
  `TAG_POSITIONS` or run the EKF at all — `EKFLocalizer` is validated only in `tools/ekf_debug.py` /
  `tools/scan_match_debug.py` / `tools/drive_test.py`, never wired into `robotmain.py`. One tag
  doesn't constrain that path either way.
- **Not for `robo relocalize`.** It only ever looks for `HOME_TAG_ID` and zeroes the mapper's pose to
  wherever the robot is standing when it sees that one tag (`behaviors/relocalize.py`) — it never
  reads `TAG_POSITIONS` or cares whether other tags exist. A single tag is exactly what this needs.
- **A real, theoretical caveat if/when the EKF is ever wired live:** `update_from_tag`'s observation
  model is range+bearing to a known point (not the tag's own orientation), so a *single* observation
  in isolation can't fully disambiguate a rotation of the whole pose about that one landmark — the
  bearing residual explains a mix of position error and heading error, not either alone. In practice
  this resolved cleanly in the original Phase 3 hardware validation: EKF bootstrapped from a diffuse
  init to `pos_sigma=0.2cm` off nothing but repeated sightings of Tag 0 (called Tag 1 at the time)
  alone (no tags 2/3 needed).
  It works because the odometry-propagated prior between sightings, combined with seeing the same
  tag from *different* positions/angles as the robot moves, breaks the ambiguity over time. The
  failure mode to watch for, if EKF is ever brought live: approaching the tag from the same spot and
  angle every time gives the filter no new geometry to resolve heading error with — vary the
  approach if that's ever used for correction, not just relocalize.
- **Bottom line: one tag is fine for what's actually running now.** It only becomes a real limitation
  for Phase 6 (MCL) or a live EKF, where multiple tags help pin orientation faster/more robustly —
  neither is in scope yet.

**Q10. AprilTag physical size** ✓ **physically measured 2026-05-15**
- Tag 1 (south): `10.3 cm` outer black square (physically measured with ruler)
- Tags 2/3/4: `7.6 cm` outer black square as detected (physically measured 78.5mm; detector
  corners track ~76mm — back-calculated from fx=706 calibration; 2.5mm discrepancy likely
  detector corner tracking vs. physical outer edge)
- Note: tag labels say "100mm" but this refers to the full bounding box including white border,
  NOT the actual tag pattern. Use TAG_SIZES_CM dict in config.py — not a single TAG_SIZE_CM.

**Q11. AprilTag mounting height**
- Tags are **not** at a consistent height — per-tag values required in the EKF observation model:
  - Tag 1 (south, origin): `36.83 cm` (14.5 in)
  - Tag 2 (north): `34.29 cm` (13.5 in)
  - Tag 3 (west): `26.67 cm` (10.5 in)
  - Tag 4 (east): TBD
- Camera height: ~33.6 cm (re-measured 2026-09-24; was recorded 39.37). Tag heights relative to
  the camera: +3.2 cm, +0.7 cm, −6.9 cm.
  Tag 3's 12.7 cm drop is significant — EKF observation model must project measured 3D range
  to horizontal range per tag (not assume tags are at camera height).

### Operational decisions (needed before Phase 5+)

**Q12. Sensor co-mounting permanence**
- VL53L5CX and camera are **always co-mounted**. RGBD fusion can be assumed always available.

**Q13. Maximum acceptable sweep duration in mapping mode**
- **20 seconds is acceptable** for now. Optimize later (Phase 7+).

**Q14. Map persistence**
- Current system saves one map: `maps/latest_map.json`. Naming/versioning TBD. `___` ← **still needed**

**Q15. Low-light operation**
- **Yes, must work in the dark.** Robot has an IR camera with IR LEDs. ORB features work on
  IR imagery — no fallback to ranging-only required.

**Q16. Mapping vs. navigation mode trigger**
- **Explicit operator commands** for each mode (not auto-detect).

---

## Module plan

New files to create. Do not create these until the relevant phase is ready.

```
mapping/
  sweep.py           — VL53L5CX + camera synchronized sweep, point cloud builder
  ekf_localizer.py   — filterpy EKF: (x, y, θ) + covariance, motion + observation models
  mcl_localizer.py   — particle filter: localization against saved map
  scan_match.py      — ICP (scan-to-scan) + likelihood field (scan-to-map)
  tag_map.py         — AprilTag positions in map frame, EKF observation model
  visual_place.py    — ORB feature extraction, descriptor database, place recognition
  rgbd_fusion.py     — (removed 2026-09-24: never wired in; zone→pixel mapping now lives in
                       mapping/camera_overlay.py)

behaviors/
  slam.py            — SLAM mode orchestration (replaces/extends behaviors/scan.py)
```

Existing files to modify:

```
mapping/map2d.py     — upgrade from binary to log-odds probabilistic occupancy
config.py            — add sensor geometry constants, EKF/MCL tuning, tag positions
behaviors/scan.py    — integrate SLAM mode or hand off to behaviors/slam.py
robotmain.py         — wire new scan/slam mode
```

---

## Phased plan

### Phase 0 — Hardware + prerequisites
**Status:** `IN PROGRESS`

No code changes. Prerequisite for everything.

**Completed 2026-05-15:**
- Encoder calibrated: ENCODER_DRIVE_DIAMETER_MM=54.58 (was 47.0, undercounted 14%). Validated encoder vs VL53 vs tape — ±2% accuracy.
- Camera intrinsics calibrated: fx=fy=706px, HFOV=48.8° (spec sheet 75.5° was diagonal FOV). VL53 ground-truth method, stdev 1.9px.
- Tag sizes physically measured and corrected: Tag1=10.3cm, Tags2/3/4=7.6cm (detector-calibrated).
- Camera lens offset documented: lens 12.7mm ahead of VL53 face.

Tasks:
- [ ] Answer all open questions above
- [ ] Physically move VL53L5CX to pan/tilt mount alongside camera
- [ ] Place 4 AprilTags in training box, measure box dimensions and tag positions
- [ ] Measure sensor geometry (Q1–Q7)
- [ ] Verify VL53L5CX still starts cleanly after hardware move (run `robot.service`, check logs)
- [ ] Update this file with all answers before proceeding to Phase 1

Validation: all open questions filled in, service starts cleanly with VL53L5CX on new mount.

---

### Phase 1 — Sensor geometry + sweep engine
**Status:** `COMPLETE`
**Prerequisite:** Phase 0 complete. Q1, Q4, Q6, Q7 answered.

Goal: build and validate the sweep engine and point cloud geometry. No map changes yet.
A future agent can verify the geometry is correct before anything depends on it.

Deliverables:
- `mapping/sweep.py`: pan servo step loop, VL53L5CX sample collection, averaging valid zones
- `mapping/sweep.py`: zone-to-ray geometry model — given (zone_row, zone_col, pan_angle, tilt_angle,
  sensor_position) → (x, y) in robot frame for 2D map
- A one-shot debug script (in `tools/`) that runs a single sweep and prints or saves the point cloud
  as a simple ASCII/JSON dump for visual inspection

Config additions:
```python
# Sensor geometry (from Q1, Q4, Q6) -- Phase-1 snapshot; current values in config.py / HARDWARE.md §4
VL53L5CX_FORWARD_OFFSET_CM = 10.80   # 4.25 in
VL53L5CX_LATERAL_OFFSET_CM = 0.0
VL53L5CX_HEIGHT_CM = 38.74           # 15.25 in
VL53L5CX_TILT_DEG = 90.0             # placeholder — confirm on hardware
SWEEP_PAN_START_DEG = 30.0
SWEEP_PAN_END_DEG = 150.0
SWEEP_PAN_STEP_DEG = 8.0
SWEEP_SAMPLES_PER_STEP = 3
SWEEP_SERVO_SETTLE_SEC = 0.20
SWEEP_SHORT_ARC_DEG = 60.0           # localization-mode short sweeps (60°–120°)
```

Validation: run the debug script, place a known object (e.g. a box) at a measured distance,
confirm the point cloud places it at the correct (x, y). Adjust geometry constants if off.

Do not proceed to Phase 2 until the point cloud geometry is verified against physical reality.

---

### Phase 2 — Probabilistic occupancy map
**Status:** `COMPLETE — 2026-05-15`
**Prerequisite:** Phase 1 complete and validated.

Goal: upgrade `map2d.py` from binary mark/clear to log-odds Bayesian occupancy updates.
Feed sweep point clouds into the upgraded map. Verify map quality improvement visually.

Deliverables:
- `mapping/map2d.py`: cells store log-odds values instead of binary occupied/free ✓
- `mapping/map2d.py`: `update_from_point_cloud(points, robot_pose)` — raycasts from robot pose
  to each point, marks free along ray, occupied at endpoint, using log-odds update ✓
- `mapping/map2d.py`: `get_occupancy_grid()` — returns probability grid for visualization/matching ✓
- `mapping/render_map.py`: update to render log-odds map (probability → grayscale) ✓
- `tools/sweep_debug.py`: one-shot sweep point cloud debug tool ✓
- `tools/map_sweep.py`: sweep → probabilistic map → PNG pipeline ✓

Sensor model parameters (current working values in config.py):
```python
MAP_LOG_ODDS_OCCUPIED = 0.85   # probability that a hit cell is occupied
MAP_LOG_ODDS_FREE = 0.45       # weakened from 0.40 to reduce free-space voting
MAP_LOG_ODDS_CLAMP_MAX = 0.97  # prevent cells from becoming certainty
MAP_LOG_ODDS_CLAMP_MIN = 0.03
```

Additional config added (2026-05-12):
```python
VL53L5CX_TILT_SENSOR_DEG = 0.0       # actual sensor elevation (0 = horizontal at TILT_DEG=90)
SWEEP_MAX_RANGE_CM = 150.0            # discard sensor readings beyond this distance
SWEEP_MAX_HIT_HEIGHT_CM = 45.0       # discard rays projecting above this height (avoids
                                      # seeing over short obstacles to the wall behind them)
MAP_PAN_SIGN = 1                      # confirmed on hardware (was -1 in original code)
```

Additional config added (2026-05-13):
```python
SWEEP_FREESPACE_CAP_BUFFER_CM = 5.0  # per-pan-step free-space cap; stop free votes this
                                      # far before the nearest hit at each pan angle
```

Raycasting: replaced fixed-step sampling with DDA (digital differential analyzer) cell
traversal in `map2d.py`. DDA visits every grid cell a ray passes through, eliminating
checkerboard aliasing at diagonal angles.

**What works (2026-05-12):**
- Wall sweeps produce clean, straight occupied lines with correct free-space cones.
- Point cloud geometry validated on hardware — x/y projections match physical distances.
- Zone valid-status filtering (VALID_TARGET_STATUSES) is applied per zone before mapping.
- Height filter correctly discards rays that project above or below the useful height band.
- MAP_PAN_SIGN = 1 confirmed correct on hardware.

**Free-space capping (2026-05-14):**
- `raycast_mark()` gains `max_free_cm` parameter — free-space DDA stops at this distance,
  obstacle vote still lands at the actual endpoint.
- `update_from_point_cloud()` uses per-bearing-sector capping: rays bucketed by map-frame
  bearing into SWEEP_FREESPACE_CAP_SECTOR_DEG (10°) wide sectors. Each ray is capped by
  the nearest hit in its own sector ±1 adjacent sector (~±10° neighborhood). Rays aimed
  at open space are not penalized by a close object at an unrelated bearing.
- Config: SWEEP_FREESPACE_CAP_BUFFER_CM = 5.0, SWEEP_FREESPACE_CAP_SECTOR_DEG = 10.0

**Zone axis correction (2026-05-14):**
- Camera overlay validation revealed both VL53L5CX axes are mirrored from the ST datasheet:
  col 0 = physically RIGHT, row 0 = physically BOTTOM.
- VL53L5CX_ZONE_COL_SIGN changed 1 → -1 (horizontal mirror fix).
- zone_v_deg formula changed (3.5 - row) → (row - 3.5) (vertical mirror fix).
- Point yield increased 455 → 661 per sweep — height filter was previously running with
  inverted vertical geometry, discarding valid wall hits and passing floor noise.

**Camera overlay tooling (2026-05-14):**
- `mapping/camera_overlay.py`: shared heatmap renderer (render_overlay, make_montage).
- `tools/sweep_camera_viz.py`: standalone per-pose camera+VL53 visualization tool.
- `tools/map_sweep.py`: now captures camera frames at every pan step, saves annotated
  PNGs + montage to `maps/latest_scan/` (overwritten each run).
- OV5647 camera: HFOV=75.5°, VFOV=60.4° confirmed from spec sheet (Q5 answered).

**Completed 2026-05-15:**
- Multi-position sweep validated in training box (134.62×147.32 cm).
- Tilt set to -10 deg (VL53L5CX_TILT_DEG=100, TILT_SENSOR_DEG=-10) — best map quality. (After the
  2026-08-06 tilt re-centre, servo 100 measures −0.8°, not −10° — 2026-09-24.)
- 4-direction sweep protocol: robot stationary at box center (x=0, y=73.66cm), swept
  facing N/E/S/W (2 passes each). All 4 walls clearly occupied, interior free. ~3500 pts total.
- tools/map_sweep.py: added --load/--heading/--pos-x/--pos-y for multi-orientation accumulation.
- Saved map: maps/latest_map.json (committed on slam/phase-1-sweep-engine).

---

### Phase 3 — EKF pose estimator
**Status:** `COMPLETE`
**Prerequisite:** Phase 0 complete. Q7, Q8, Q9, Q10 answered. filterpy installed in robot virtualenv.

**filterpy 1.4.5 installed 2026-05-15** via pip into ~/robot/robotenv.

**Code complete 2026-05-15:**
- `mapping/ekf_localizer.py`: EKF state [x_cm, y_cm, theta_rad], differential-drive motion model,
  range+bearing AprilTag observation model with Mahalanobis gate (chi2=9.21, 99% confidence).
  Joseph-form covariance update for numerical stability.
- `mapping/tag_map.py`: tag ID to map-frame positions, camera intrinsics for dt_apriltags,
  observation geometry helper (measured_observation_from_pose_t).
- `tools/ekf_debug.py`: standalone debug tool. Initializes SensorHub (encoder + IMU only),
  MotionEstimator, and camera. Runs EKF alongside dead-reckoning at 10 Hz. Prints pose
  comparison table and covariance every 0.5s. AprilTag 3D pose via dt_apriltags
  (estimate_tag_pose=True) feeds EKF updates when tags are seen.
- `config.py`: all Phase 3 constants added (TAG_POSITIONS, TAG_HEIGHT_CM, TAG_SIZES_CM dict,
  CAMERA_FX/FY/CX/CY calibrated to fx=706 HFOV=48.8deg, EKF noise params, EKF_GATE_CHI2).
  Note: original HFOV=75.5deg and TAG_SIZE_CM=10.0 were superseded by 2026-05-15 calibration.

**Hardware validated 2026-05-15:**
- Stationary: EKF bootstrapped from diffuse init (pos_sigma=200cm) to correct pose (1.0cm, 13.9cm, -84.8deg) via first AprilTag 1 observation. pos_sigma converged to 0.2cm, d2=0.00.
- Motion (~58cm backward/forward, encoder-only heading): pos_sigma grew 0.2→3.3cm during motion (covariance spreading), collapsed to 1.1cm on return when tag re-entered FOV (covariance correction). EKF tracked northward motion correctly; DR went completely wrong direction (-88cm west vs +86cm north true) because it had no heading reference.
- Key finding during validation: apparent encoder overestimation (~50%) was an artifact of heading mismatch corrupting EKF state, not true wheel slip. Controlled encoder+VL53+tape test (2026-05-15) showed real undercounting of ~14% — corrected by setting ENCODER_DRIVE_DIAMETER_MM=54.58 (was 47.0). Post-correction encoder accuracy is ±2% vs tape. Process noise (EKF_ENCODER_NOISE_CM_PER_CM=0.05) should be re-evaluated in Phase 4 with the corrected encoder.
- Fixes applied during validation: EKF.init() now accepts initial_pos_sigma_cm param; ekf_debug.py uses --heading=-90 (facing south toward tag 1) and --start-y=60 defaults; MotionEstimator uses imu_use_for_dead_reckoning=False (encoder-only) in debug tool.

Goal: replace the current scalar dead-reckoning pose with a proper EKF that tracks
`(x, y, θ)` with covariance. Motion model from encoder + IMU. AprilTag observation model.

Deliverables:
- `mapping/ekf_localizer.py`:
  - State: `[x, y, θ]`
  - Motion model: differential drive from left/right encoder deltas, heading from IMU delta
  - Process noise: tunable covariance for encoder slip and IMU drift
  - AprilTag observation model: given detected tag pose and known tag map position,
    compute (range, bearing) residual and update state + covariance
- `mapping/tag_map.py`: tag ID → (x, y, θ) in map frame, loaded from config constants

Config additions (from Q7–Q11):
```python
# Robot geometry (replaces old ROBOT_DIAMETER_CM)
ROBOT_WIDTH_CM = 19.05            # 7.5 in
ROBOT_LENGTH_CM = 29.21           # 11.5 in
ENCODER_ODOMETRY_TRACK_WIDTH_CM = 15.24  # 6 in centerline-to-centerline

# AprilTag map positions (map frame, cm)
# Assumes 53 in (134.62 cm) is E-W width, 58 in (147.32 cm) is N-S depth.
# Tags at center of each wall. Verify orientation on hardware before use.
TAG_POSITIONS = {
    1: (0.0,    0.0,   0.0),    # south wall center — origin
    2: (0.0,  147.32, 180.0),   # north wall center
    3: (-67.31, 73.66, 90.0),   # west wall center
    # tag 4 (east wall) not yet placed
}
TAG_SIZE_CM = 10.0               # 100 mm printed tags

# Per-tag height above floor (cm) — tags are NOT at a consistent height.
# EKF observation model must use these to project measured 3D range to horizontal range.
TAG_HEIGHT_CM = {
    1: 36.83,   # 14.5 in
    2: 34.29,   # 13.5 in
    3: 26.67,   # 10.5 in
    # 4: TBD
}
CAMERA_HEIGHT_CM = 39.37          # 15.5 in — needed for tag height compensation (now ~33.6, 2026-09-24)

# EKF process noise (tune on hardware)
EKF_ENCODER_NOISE_CM = 0.5
EKF_IMU_NOISE_DEG = 1.0
# EKF observation noise (tune on hardware)
EKF_TAG_RANGE_NOISE_CM = 3.0
EKF_TAG_BEARING_NOISE_DEG = 2.0
```

Validation: run EKF alongside existing dead-reckoning (both active, EKF not yet controlling anything).
Watch EKF covariance grow during driving, collapse at tag sightings. Compare EKF pose vs.
dead-reckoning pose after a known route (drive 100cm, spin 90°, return). EKF should be closer.

---

### Phase 4 — Scan-to-map matching
**Status:** `COMPLETE (2026-08-06, operator call — see caveat below)`
**Prerequisite:** Phase 2 and Phase 3 complete.

> **What's done vs. left (2026-07-22):** the *stationary* scan-to-map match is validated
> (see "Hardware validated" below). The *moving* drive test — validation steps 4–6,
> comparing end-of-route drift with scan-matching enabled vs. EKF-only — was attempted
> 2026-05-26, failed on drift, and deferred. Its blockers are now cleared (see
> "Drive-test blockers resolved" below), so the remaining Phase 4 work is: run the drive
> test, confirm corrected poses beat the EKF-only baseline, then mark COMPLETE.

Goal: match sweep point clouds to the occupancy map to produce pose corrections between
tag sightings. Feed matches into the EKF as observations.

Deliverables:
- `mapping/scan_match.py`:
  - `icp(source_points, target_points, max_iters=20)` — scan-to-scan ICP, returns Δ(x, y, θ)
  - `likelihood_field_score(points, map, pose)` — given a pose hypothesis and a point cloud,
    score how well it matches the map using nearest-obstacle distances (KDTree)
  - `scan_to_map_match(points, map, initial_pose, search_radius_cm=10.0)` — local search
    around initial pose using likelihood field, returns corrected pose + confidence
- `mapping/ekf_localizer.py`: add scan observation model using `scan_to_map_match` output

Config additions:
```python
SCAN_MATCH_SEARCH_RADIUS_CM = 10.0
SCAN_MATCH_MIN_CONFIDENCE = 0.6    # below this, discard match (map too sparse)
LIKELIHOOD_FIELD_SIGMA_CM = 5.0    # Gaussian sigma for obstacle likelihood
```

Validation (step-by-step):
1. Stop `robot.service`. Position robot at a known spot (e.g. x=0, y=60cm, heading=-90°).
2. Run the debug tool and check that the corrected pose is closer to ground truth than the prior:
   ```
   ~/robot/robotenv/bin/python tools/scan_match_debug.py \
       --map maps/latest_map.json --heading -90 --pos-x 0 --pos-y 60
   ```
3. Confirm confidence is ≥ 0.6 when the map is good and the robot is inside the training box.
4. Drive a ~60cm out-and-back (training box is 134.62 × 147.32 cm — a 2-meter loop does not fit).
   Compare drift at the end with scan matching enabled vs. EKF-only baseline.
5. If confidence is consistently low or corrections are large/wrong, tune:
   - `LIKELIHOOD_FIELD_SIGMA_CM` (wider = more forgiving; tighten if false positives)
   - `SCAN_MATCH_SEARCH_RADIUS_CM` (wider = slower but finds larger offsets)
6. When corrected poses are consistently better than EKF-alone, update Phase 4 status to COMPLETE.

**Hardware validated 2026-05-25 (static test):**
- Robot at box center (x=0, y=73.66cm), heading=180° (facing Tag 3 / west wall).
- 407 points yielded by sweep. Baseline likelihood at stated pose: 0.9133.
- Corrected pose: dx=+2.5cm, dy=−2.5cm, dθ=0°. Confidence: 0.9164 → ACCEPTED.
- EKF update_from_scan accepted (d2=0.10); pos_sigma reduced 10.0 → 4.79cm.
- `scan_match_debug.py` had two stale API calls fixed: `InitWithShutdown` argument names
  (`xshut_gpio`→positional, `i2c_addr`→`address`, `recovery_settle_sec`→`settle_sec`) and
  bundle extraction (`bundle["sensor"]` required after init).

**Drive test attempted 2026-05-26 — FAILED on drift, deferred:**
- Robot spun to face Tag 1 (south wall), drove 20in out-and-back.
- Post-drive scan_match returned confidence=0.0 — robot had drifted beyond
  SCAN_MATCH_SEARCH_RADIUS_CM=10.0cm so the local search found no match.
- Fix applied: SCAN_MATCH_SEARCH_RADIUS_CM bumped to 25.0cm (now in config.py).

**Drive-test blockers resolved (updates since the 2026-05-26 attempt):**
- **Motor driver failure + repair (2026-07-12 → 2026-07-22):** the TB6612 died from an
  overcurrent (a held spin stall at 100% PWM; the chip has no current limiting). Replaced
  with a fresh TB6612 (same wiring, same `Tb66MotorDriver`; still Pi 4). Two future upgrade
  paths were evaluated at the time (Pi 5 + DRV8871, or DRV8876 on Pi 4) but not taken then —
  the TB6612 was later replaced for good with a MAX14870 (2026-08-29/30, see
  `drivers/max14870_motor.py`). ⚠️ The fresh chip (at the time) had the same overcurrent
  exposure — do not hold spins/drives into a stall.
- **Spin short-brake (commit a387f1b, wired into runtime 0609747):** `stop(brake=True)`
  short-brakes the TB6612 on spin completion instead of coasting. Coasting on the low-friction
  wooden floor was large and variable (11–26° run-to-run); braking cut it to a tight ~8°,
  which is what made calibration repeatable. Runtime `_handle_spin` now brakes on
  target-reached — validated end-to-end via `./robo spin 360` (log shows `stop(brake)` then
  `target-reached`).
- **Spin stallguard (commit 0609747):** new `SPIN_STALL_WINDOW_SEC=0.4` /
  `SPIN_STALL_MIN_PROGRESS_IN=0.10` — a spin making <0.10in progress for 0.4s cuts drive
  (coast) and faults, protecting the current-limitless TB6612. (Straight-drive already had a
  0.75s / 0.20in guard; spin previously had only the multi-second timeout that let the chip cook.)
- **Spin recalibrated (commit d8dfbe1):** `SPIN_ENCODER_INCHES_PER_DEG = 0.0625` on the wooden
  floor with brake stop. Converged by physical 3×360° tests (0.0585 short ~10°/turn → 0.0602
  short ~5 → 0.0619 short ~2 → 0.0625 on-target, ~0.3°/turn, symmetric CW/CCW). Supersedes the
  earlier "0.080 pending" note. (Command spins via the `./robo spin <deg> [speed]` FIFO socket.)

**Known limitation to watch during the drive test:**
- `scan_match.py` heading search is hardcoded to **±4°** (`n_angle = 2`). If the drive leaves
  the heading prior >4° off, the matcher slides POSITION to compensate instead of rotating —
  a false-confident match. Consider widening to ~±15° if drive-test corrections look wrong.
  (Also: the training box is 180°-rotationally symmetric, so scan-match alone cannot anchor
  absolute orientation — that's the EKF's AprilTag job, by design.)

**Remaining Phase 4 work — run the drive test:**
- Re-run validation steps 4–6 below (lights on): ~60cm out-and-back with scan-matching enabled,
  confirm corrected poses beat the EKF-only baseline, then mark Phase 4 COMPLETE.
- Tools present: `tools/drive_test.py`, `tools/scan_match_debug.py`.

**2026-08-06 — both remaining blockers cleared, test on hardwood:**
- Odometry double-count (`navigation/runtime.py::apply_measured_motion_odometry`) FIXED and
  hardware-validated same day — a drive-out/drive-back pair now returns to the mapped start instead
  of landing ~50in short. Trust map-pose translation numbers from this point forward; anything
  measured before 2026-08-06 that relied on the hazard/stuck odometry path is still suspect.
- Corner escape's remaining README §8 items (blind reverse, full-PWM stall exposure, arc
  success/mapping interaction) are operator-accepted risk for this hardwood test — see README §8
  "Corner escape" for the current ledger. Still pick `ESCAPE_ENABLE` on/off deliberately before
  running (unaffected by the risk acceptance above — it's a measurement-cleanliness choice, not a
  safety one).
- Pan servo hardware was replaced and tilt was re-centered the same day (mount had drifted ~20° off
  true). Recalibration was checked to preserve requested-degree semantics, so Phase 1's geometry
  constants (`SWEEP_PAN_START/END_DEG`, `VL53L5CX_TILT_DEG`, `MAP_PAN_SIGN`) need no changes — but
  since this is new hardware, re-run a quick sweep-geometry sanity check (known object at known
  distance, per the Phase 1 validation method) before trusting drive-test drift numbers on it.

**⚠️ Found the same day: `robo scan` never fed the 8×8 sweep engine into the occupancy map at all.**
`mapping/runtime.py::MappingWorker` (what backs `robo scan`) only called `update_from_floor_sensor`
(cliff/edge marking from the two downward proximity sensors) and pose/odometry updates —
`mapping/sweep.py::run_sweep` + `SimpleMapper.update_from_point_cloud` (the point-cloud
occupancy-grid builder validated in Phase 1/2) were called only from standalone offline tools
(`tools/map_sweep.py`, `tools/scan_match_debug.py`, `tools/drive_test.py`), never from
`behaviors/scan.py`. So every prior `robo scan` map was an odometry breadcrumb trail with cliff
marks, not a real occupancy grid — not a regression, the wiring never existed.

**Fixed 2026-08-06 with a new, separate mode rather than changing `scan`:** `robo map` (config
`OWW_COMMAND_MAP` / `STATE_MAP_SPACE`, `behaviors/map_space.py::run_map_mode`) runs the same shared
roam loop as scan/security/apriltag search (`navigation/runtime.py::run_shared_scan_drive` —
unchanged for those three callers) plus one addition: an optional `on_hazard_stop` callback,
default `None` (no-op for everyone else), that `map_space.py` wires to a sweep. It fires once per
hazard stop, inside `apply_shared_proximity_safety`, right after the backup and before the
turn-away spin — so it looks toward the obstacle that triggered the stop, before the robot turns
away.

- New `mapping/sweep.py::run_live_sweep` — NOT a call to the existing `run_sweep`. That function
  does its own synchronous `readDistanceArrayEx` against a raw VL53L5CX handle, which is safe for a
  standalone tool that owns the hardware exclusively but would race `drivers/sensor_hub.py`'s own
  background 8×8 thread in the live process. `run_live_sweep` instead moves the pan servo and waits
  for `SensorHub`'s own thread to hand back a frame captured after the move
  (`drivers/sensor_freshness.py::fresh_distance_array`, shared with `navigation/escape.py`'s sector
  scan; it judges the frame by its own timestamp, and on timeout the step is skipped rather than
  given the cached frame) — same output point shape, so it still feeds `update_from_point_cloud`
  unchanged.
- `MappingWorker.update_from_point_cloud` added (previously missing) and `update_from_point_cloud`
  added to `mapping/proc.py`'s `_FORWARDED` whitelist — required or the call silently
  `AttributeError`s in the (now-default) separate mapping-process architecture, since
  `RemoteMapper` only forwards methods on that explicit list.
- `robo map` resets the map/pose/encoder-zero on start, exactly like `robo scan` does.
- **Hardware-validated 2026-08-06, one real bug found and fixed same day.** First live `robo map`
  run: 14 hazard sweeps fired cleanly (points landed in the map, zero errors/`AttributeError`s), but
  **every single one took 11-13 seconds** (obstacle-stop → sweep-complete timestamps lined up almost
  exactly across all 14 events) — the robot sat frozen at the hazard for 12s, then resumed with a
  large turn-away spin, which read to the operator as "it slipped and lost its way," even though the
  odometry itself was fine (checked: no spin-bind, no encoder-desync, no fault around that specific
  event). **Root cause: `run_live_sweep` was using the full mapping-sweep parameters** (90° arc /
  4° steps = 23 steps from `SWEEP_PAN_START/END_DEG`/`SWEEP_PAN_STEP_DEG`), and each step waits for
  the 8×8's own ~5Hz background thread to hand back a frame captured after the pan move — gated by
  sensor cadence, not `SWEEP_SERVO_SETTLE_SEC`, so 23 steps × ~0.4-0.5s ≈ the observed ~12s. Fixed by
  giving the hazard sweep its own narrower/coarser arc: new `MAP_HAZARD_SWEEP_ARC_DEG=60` /
  `_STEP_DEG=10` (7 steps) in `config.py`, wired into `behaviors/map_space.py::do_hazard_sweep` —
  brings one sweep to ~3s. **Re-validated on hardware same day**: a second `robo map` run measured
  ~5-6s per sweep (down from ~11-13s) — better than expected 3s estimate (backup drive + tilt
  move/settle overhead accounts for the rest), zero errors/faults/binds in that run. Separately, one
  real (unrelated) issue observed the first session: an `I2C process did not ack reset_encoder_zero
  within 500 ms` error with ~2s of degraded sensor sampling (IMU age spiked to 1.4s, 8×8 briefly
  `valid=False`) — a single occurrence, self-recovered, not root-caused; did not recur in the second
  run; watch for recurrence rather than chasing it now.

**2026-08-06 — the actual scan-to-map drive test (`tools/drive_test.py`), run 3 times, real bugs
found and fixed, Phase 4 called COMPLETE by operator decision despite a mixed result:**

- **Bug found and fixed: `SensorHub.stop()` never released a disabled-8×8's held XSHUT GPIO.**
  `create_default()` holds a disabled VL53L5CX in reset via a `DigitalOutputDevice` on its XSHUT pin
  (needed so it doesn't squat on address 0x29 and break proximity bring-up — see the comment there),
  but `stop()` only joined sensor threads, never released that pin. `drive_test.py` disables the 8×8
  during the drive (`vl53l5cx_enable=False`) then tries to init a REAL VL53L5CX for the end-of-route
  sweep after calling `hub.stop()` — crashed every time with `gpiozero.exc.GPIOPinInUse`, first
  observed running this test for what was very likely the first time since the hold-in-reset
  behavior was added. Fixed: `stop()` now closes `_held_distance_array_xshut` if set. This benefits
  any caller of `SensorHub.stop()` on a hub with a disabled 8×8, not just this tool.
- **Heading search widened**: `SCAN_MATCH_HEADING_SEARCH_DEG`/`_STEP_DEG` added to `config.py`
  (replacing a hardcoded ±4° in `scan_match.py`), default ±14° per the plan's own long-standing
  "~±15°" suggestion — see `config.py` for the measurement that justified it (run 2 below).
- **Three runs, out-and-back 60cm each way, `--no-tags` (odometry only, no AprilTag fusion), home
  pose `(0,0,-90°)` facing Tag 1/south:**

  | Run | Dead-reckoning drift | Scan-match (heading search) | Result |
  |---|---|---|---|
  | 1 | 2.8cm / 5° | — (crashed on the GPIO bug above, before the fix) | n/a |
  | 2 | 7.5cm / 32.5° (real slip: 3 "implausible encoder step" corruptions logged) | ±4° (old) | confidence 0.58 < 0.60 threshold — correctly REJECTED |
  | 3 | 3.9cm / 5.7° (clean) | ±14° (widened) | confidence 0.67 ≥ 0.60 — ACCEPTED, but pushed the pose to the edge of both the position and heading search windows (dx=+25, dy=+25, dth=+14°), landing 23.3cm from truth vs. dead-reckoning's 3.9cm — **worse than doing nothing** |

  **No run demonstrated a scan-matched pose beating dead-reckoning — the literal Phase 4 pass
  criterion (see the validation steps above) was not met.** Widening the heading search fixed run
  2's false-negative but exposed a false-positive in run 3: with dead-reckoning already accurate, the
  wider search found a confidently-scored but wrong alignment elsewhere in the map. Best working
  theory, not yet confirmed: the reference map (`maps/latest_map.json`, built from the scattered,
  narrow hazard-triggered sweeps in the `robo map` runs above, not a deliberate multi-position sweep
  like the old carpet room's `golden_box.json`) is too sparse for the likelihood field to reliably
  discriminate the true pose from a nearby wrong one, in either search-width direction.
- **Called COMPLETE anyway, 2026-08-06, by explicit operator decision** — the deliverables (the
  matching machinery, wired end-to-end, hardware-validated as running without crashing, with a real
  bug fixed along the way) were judged sufficient even though the accuracy criterion wasn't
  demonstrated. **If Phase 5/6 work later depends on scan-matching actually improving pose
  estimates, come back to this**: the likely next step is a denser/cleaner reference map (a
  deliberate multi-position sweep protocol) before re-testing, not further parameter tuning against
  the current sparse map.

---

### Phase 5 — Camera integration
**Status:** `IN PROGRESS — code written, pending hardware validation`
**Prerequisite:** Phase 1 complete. Q2, Q3, Q5, Q12, Q15 answered. Phase 4 complete.

Goal: add visual place recognition for loop closure, and RGBD fusion of camera features
with VL53L5CX depth during sweeps.

Deliverables:
- `mapping/sweep.py`: extend to capture synchronized camera frame at each pan step
- `mapping/visual_place.py`:
  - `extract_fingerprint(image)` — ORB descriptors → compact descriptor histogram
  - `PlaceDatabase` — stores (map_pose, fingerprint) pairs, supports nearest-match query
  - `recognize_place(fingerprint, database, threshold)` — returns matched pose or None
- `mapping/rgbd_fusion.py` *(written, never wired in; removed 2026-09-24 — rebuild on
  `mapping/camera_overlay.py::_zone_pixel_rect`, which has the measured alignment, if this phase
  is ever picked up)*:
  - `camera_zone_map(camera_fov, vl53l5cx_fov, image_shape)` — maps VL53L5CX zone index
    to image pixel region (computed once at startup from Q5 and VL53L5CX FoV)
  - `extract_3d_features(image, vl53_zones, zone_map)` — ORB features within each zone,
    depth assigned from zone range → (x, y, z) in camera frame
- Loop closure: when `recognize_place` returns a confident match, inject pose correction
  into EKF (same mechanism as AprilTag observation but with higher uncertainty)

Config additions:
```python
# Camera geometry (fill from Q2, Q3, Q5)
CAMERA_FORWARD_OFFSET_CM = ___
CAMERA_LATERAL_OFFSET_CM = ___
CAMERA_HEIGHT_CM = ___
CAMERA_HFOV_DEG = ___
CAMERA_VFOV_DEG = ___
CAMERA_TO_VL53_OFFSET_CM = ___     # set 0.0 if co-located within 3cm

# Visual place recognition
VISUAL_PLACE_ORB_FEATURES = 500
VISUAL_PLACE_MATCH_THRESHOLD = 0.75
VISUAL_PLACE_MIN_MATCHES = 15
```

Validation: map the training box. Walk the robot around the box a second time. Confirm
place recognition fires at previously-seen locations and injects a correction.

---

### Phase 6 — MCL navigation localization
**Status:** `NOT STARTED`
**Prerequisite:** Phase 4 and Phase 5 complete. Golden map saved from a full mapping run.

Goal: replace EKF-only localization with a particle filter (MCL) when a saved map exists.
Handles the "robot moved while off" / "kidnapped robot" problem. More robust in practice.

Deliverables:
- `mapping/mcl_localizer.py`:
  - `ParticleFilter(num_particles, map, tag_map)` — initializes around home tag pose
  - `predict(delta_x, delta_y, delta_theta, noise)` — motion update from encoder + IMU
  - `update_from_scan(points)` — weight particles using likelihood field score
  - `update_from_tag(tag_id, range_cm, bearing_deg)` — hard reinitialize particles near tag pose
  - `update_from_visual_place(matched_pose)` — soft update from place recognition
  - `estimate()` — weighted mean pose + covariance estimate
- `behaviors/slam.py`: full SLAM mode — maps if no golden map, localizes if map exists

Config additions:
```python
MCL_NUM_PARTICLES = 300
MCL_RESAMPLE_THRESHOLD = 0.5       # effective sample size threshold
MCL_MOTION_NOISE_CM = 1.0
MCL_MOTION_NOISE_DEG = 2.0
MCL_SHORT_SWEEP_EVERY_CM = 30.0    # trigger short sweep every N cm traveled
MCL_SHORT_SWEEP_EVERY_SEC = 10.0   # or every N seconds, whichever comes first
```

Validation: build a golden map. Stop the service. Restart. Confirm robot localizes within
30 seconds of starting near the home tag. Drive a full loop of the training box. Confirm
pose estimate stays within ~10cm of true position (measured against tag sightings).

---

### Phase 7 — Path planning and map-based navigation
**Status:** `SUPERSEDED — delivered via Documentation/plan-archive/NAV_MAP_UPGRADE_PLAN.md instead of this phase's own
MCL/Phase 6 prerequisite chain.` `mapping/planner.py` (A* costmap planner) shipped as that plan's
Workstream C, and `behaviors/goto.py` (`robo goto <tag_id>`) as Workstream E — both merged to
`main` and hardware-validated as of 2026-09-10, using AprilTag-anchored relocalization rather than
MCL for pose correction (Phase 6/`mapping/mcl_localizer.py` was never built). `OWW_COMMAND_GOTO` is
wired end-to-end, not just recognized at the model layer. Line follow remains available, not
removed.
**Prerequisite (as originally scoped, now moot):** Phase 6 complete and stable on hardware.

Goal: navigate to a goal pose using the occupancy map. This supersedes line follow.

Deliverables (as shipped, see above):
- `mapping/planner.py`: A* path planner on the occupancy grid
- `behaviors/goto.py`: drive to a known AprilTag's standoff position, replanning on obstacle
  detection (bounded by `GOTO_MAX_REPLANS`). Reworked 2026-09-22/23 (`Documentation/plan-archive/GOTO_PATH_PLAN.md`): goto-only
  route costmap, lines + arcs execution, replan after an en-route tag fix, vision final approach.
- `robo goto <tag_id>` voice/CLI command (`OWW_COMMAND_GOTO = 7` in config), fully wired

Notes:
- This shipped without MCL (Phase 6 was bypassed, not completed first) — see status note above.
- The occupancy grid at 5cm cells gives sufficient resolution for path planning.
- Line follow behavior remains available — it is not removed, just no longer the primary
  navigation method for tag-targeted moves.

---

## Dependency graph

```
Phase 0 (hardware + measurements)
    ↓
Phase 1 (sweep engine + geometry)
    ↓
Phase 2 (probabilistic map)     Phase 3 (EKF + AprilTag)
         ↘                         ↙
          Phase 4 (scan-to-map matching)
                    ↓
          Phase 5 (camera / visual place)
                    ↓
          Phase 6 (MCL localization)
                    ↓
          Phase 7 (path planning)
```

Phase 2 and Phase 3 can be worked in parallel by separate agents.
Phase 5 can begin in parallel with Phase 4 for the sweep camera capture piece only —
but the loop closure injection into EKF/MCL depends on Phase 4 and Phase 6 respectively.
**Phase 7 in practice bypassed this chain** — see its status note: path planning + goto shipped via
Documentation/plan-archive/NAV_MAP_UPGRADE_PLAN.md's AprilTag-anchored relocalization instead of MCL.

---

## Motion & odometry backlog (future improvements)

Non-blocking improvements identified during the 2026-07-22 spin/drive calibration. None
gate Phase 4, but they raise motion precision and are worth doing when convenient.

**✅ DONE — IMU reliability (2026-07-22):** The IMU was being starved by the VL53L5CX 8×8
ToF: all sensors serialize through one I²C bus lock, and the ToF read its whole ~600 B result
frame in a single locked `i2c_rdwr` (~15 ms at 400 kHz), stalling the 100 Hz IMU once per
frame. Fixed by chunking the ToF read (`VL53L5CX_READ_CHUNK_*` in config, `drivers/vl53l5cx.py`)
with a 0.5 ms inter-chunk yield so the lock hands off → clean 99 Hz, zero gaps, ToF data intact.
That in turn exposed a stale gyro scale: `IMU_YAW_SCALE_CW/CCW` (1.17/1.20) had been tuned around
the *starved* IMU and made the clean IMU over-read ~30% (a 360° spin integrated to ~450°).
Recalibrated to 0.9653/0.9805; a real `./robo spin 360` now integrates to 359.6° (encoder 359.5°,
command 360°). Instrumentation left in place: `ICM20948Reader.imu_rate_stats()` (dt-gap histogram),
non-consumed `heading_deg_total` in IMU telemetry, and `tools/imu_rate_probe.py`. **The settled
IMU heading is now trustworthy — this unblocks the closed-loop spin below.**

**PLANNED — Closed-loop stationary-IMU spin (do later):** With the IMU now reliable at rest and
its settled heading accurate to ~0.4°, tighten in-place spins beyond the open-loop ~1°/spin floor:
spin open-loop on the encoder → brake → **settle** (~0.3–0.5 s, so the IMU reads while stationary,
where it's trustworthy — NOT during the spin, where I²C/vibration still make it noisy) → read the
settled IMU heading error vs target → issue a small correction spin if outside a deadband → repeat
up to N iterations. The `SPIN_CLOSED_LOOP_*` constants already exist
(`SPIN_CLOSED_LOOP_ENABLE/MAX_ITERS/DEADBAND_DEG/CORRECTION_GAIN/MIN_CORRECTION_DEG`) but are wired
as a dead IMU-only fallback at `navigation/runtime.py:141` (fires only when `encoderTracker is None`).
Rework so the encoder-primary spin gets an optional settled-IMU correction stage. Validate with the
`heading_total` telemetry + physical measurement. Note the per-direction yaw scale is calibrated, so
CW/CCW corrections are symmetric.

**✅ FIXED 2026-08-06 — odometry double-count on the hazard/stuck paths (found 2026-07-30):**
`apply_measured_motion_odometry` (`navigation/runtime.py`) used to apply the fused odometry first,
then add its *commanded* fallback (`fallback_inches`/`fallback_heading_deg`) on top whenever
`mapper.flush_motion_estimate(...)` read ~zero — which it did **routinely**, because the background
`MappingWorker` drains that same consumer. So a hazard back-up or clear-turn could be applied to the
map pose **twice**: once from real fused odometry, once from the commanded value. Confirmed in the
journal — `odom fused travel_in=-3.233 ... heading_delta_deg=-18.15 source=imu` immediately followed
by `odom fallback travel_in=-5.000 heading_delta_deg=0.00` for the same move; a plain `robo drive 50`
landed the mapped pose at ~99.6in. Fixed and hardware-validated 2026-08-06 (see the Phase 4 section
above) — a drive-out/drive-back pair now returns to the mapped start instead of landing short.

**✅ DONE — encoder polling on its own thread (2026-07-24):** lever 1 below is implemented; encoder
now runs in `sensor_hub._run_encoder` at 50 Hz off the shared loop. Measured effect: spin overshoot
SD 0.57 in → 0.064 in with ToF on, worst ~29° → ~3°. Levers 2 and 3 remain open.

**Drive-stop precision (encoder polling):** The drive lands within ~±0.15 in of target,
and that scatter is set by encoder *freshness*, not the stop margin. The encoder is polled
in the shared sensor-hub loop (`drivers/sensor_hub.py`) alongside proximity + the slow 8×8
ToF array, and on the same I²C bus/mutex as the 100 Hz IMU. Nominal rate is 50 Hz
(hardcoded `encoder_poll_hz=50.0` at `robotmain.py:229`), but a loop pass that blocks on a
slow ToF read delays the next encoder poll — observed effective gaps of ~20–70 ms
(≈15–50 Hz). Levers, in order of value:
1. **Move encoder polling to its own thread** so slow ToF/proximity reads can't delay it —
   biggest, most reliable win for drive-stop precision (and cleaner odometry timing).
2. **Make the encoder poll rate a real `config.py` constant** (e.g. `ENCODER_POLL_HZ`)
   instead of the hardcoded literal, and consider raising it.
3. **Slow the final drive approach** (tighten the decel end / lower approach speed near
   target) so each encoder-freshness gap covers less distance.

**Spin small-angle residual:** After coast compensation (`SPIN_COAST_COMP_DEG`, now **6.0** — the
1.0 quoted historically is stale), in-place spins land within ~1°/spin; the residual is loop-rate cut
granularity and can't be removed by a fixed offset. Tighter needs closed-loop heading — now viable via the settled IMU
(see the PLANNED closed-loop stationary-IMU spin above; the earlier "IMU ruled out" no longer
applies now that the starvation + yaw-scale are fixed).

**Drive veer:** Straight drives show a small left/right imbalance (e.g. L=20.4 vs R=19.8 on
a 20 in drive). Not yet characterized — a per-side scale or a heading-hold trim on drive
could straighten it if it matters for longer runs.

---

## Obstacle avoidance & perception

**⚠️ DONE BUT UNSAFE — Corner escape (2026-07-30):** the recovery counterpart to the overhead guard.
The chassis is a 7.5×11.5 in rectangle, so an in-place spin sweeps its corners through a 6.86 in
radius and needs ~3.1 in of spare clearance on *every* side; the old "back 2–3 in then spin" recovery
created **zero lateral clearance**, so a side flush to a wall stayed flush and the spin bound — and
because spins are encoder-terminated, the bound spin *reported success* and the robot drove straight
back into the same corner forever. Replaced by `navigation/escape.py`: IMU-based wedge detection
(`spin_bind_check` — commanded vs. real chassis rotation, since only the IMU distinguishes "wheels
turned" from "chassis turned") plus a staged ladder of alternating reverse/forward near-pivot arcs.
Wired into the shared roam loop, so scan, security, and apriltag search all inherit it. Acceptance:
35.5 min continuous scan, 31 escapes, 31 successes, 0 give-ups. (Since superseded by a four-step
rewrite — see `AGENTS.md` for the current ladder; this entry is historical.)

**SLAM-relevant consequences:**
- Escape legs feed the mapper through `apply_measured_motion_odometry` like any other motion, but
  there are *many* of them (≈1 escape/70 s in a confined space), each a multi-inch reverse or arc.
  Pose error from any odometry defect compounds much faster than it did before.
- It adds a `consume_motion_delta(consumer="escape")` cursor. That call returns IMU and encoder
  heading **separately**; `pop_heading_delta_deg` silently substitutes encoder heading when the IMU
  is stale, which is precisely the signal that lies when tracks slip. Use `consume_motion_delta` for
  anything that must distinguish real rotation from wheel travel.
- ⚠️ **Not safe to run unattended:** no displacement bound, and reverse legs have no edge protection
  (the cliff sensors face forward). It tipped the robot over. See README §8 "Safety".

**✅ DONE — Forward overhead-obstacle guard (2026-07-23):** The two proximity sensors
(VL53L4CD) are low and pitched 45° down, so they miss overhangs at the robot's own height
(a chair seat, a table edge) and the robot rams its top into them. The top-mounted 8×8
VL53L5CX (at 38.7 cm, panned forward pan=90 during scan — geometry as believed then; re-measured
2026-09-24: 33.0 cm, 11.43 cm ahead, straight ahead = pan 94) now catches them. Implementation:
`mapping/sweep.py::detect_forward_overhead_hazard` (flags ≥ `SCAN_OVERHEAD_MIN_ZONES` zones
inside the collision volume: 0 < x ≤ `SCAN_OVERHEAD_STOP_DISTANCE_CM`, |y| ≤ HALF_WIDTH, z in
[MIN,MAX] height), reusing new `zone_to_robot_xyz`; wired into `apply_shared_proximity_safety`
(navigation/runtime.py) as a `hazard_kind="overhead"` branch (stop + back-up + turn). Config
`SCAN_OVERHEAD_*`: ENABLE + STOP_ENABLE True, STOP_DISTANCE_CM=30 (validated setpoint; x from
CENTER, incl. +10.8 cm sensor offset ⇒ ~15 cm off the bumper), height 8–42 cm, half-width 12,
min_zones 3. Validated live against a chair (probe + camera-heatmap overlay + armed `./robo
scan` stops). Tools: `tools/overhead_probe.py` (live stationary readout), `tools/zone_grid_dump.py`
(per-zone grid+geometry), `tools/sweep_camera_viz.py --settle` (camera+8×8 overlay).

⚠️ **KNOWN BLIND SPOT (physics, not tunable):** the 8×8 cannot see **matte-black / thin /
specular** objects — they absorb or mirror the 940 nm IR and return *zero* valid zones (confirmed
2026-07-23: a matte-black music-stand pole, obvious in the camera, gave 0 ToF zones on it, only
floor returns behind it). No `MIN_ZONES`/distance/height value detects a target that returns no
signal. This is the motivation for the camera-fusion task below.

**PLANNED — Camera-based obstacle detection fused with the 8×8 ToF:** Close the ToF blind spot
using the forward camera (already running for AprilTags/faces/security objects), which *does* see
matte-black/thin obstacles. Detect forward obstacles in the image (edges / monocular obstacle
heuristics / a lightweight object detector) and **fuse** with `detect_forward_overhead_hazard`:
the ToF gives reliable metric range+height for IR-reflective objects; the camera covers the
IR-invisible ones and can cross-validate. Output a single forward-hazard decision feeding the same
`hazard_kind="overhead"` stop path. Considerations: camera↔8×8 are co-mounted & co-aligned (reuse
the `zone_to_robot_xyz`/overlay geometry to register image regions to ToF zones), monocular range
is coarse (use it as a presence/bearing cue, ToF for range where available), and mind CPU budget
alongside mapping. A "large patch of no-return ToF zones directly ahead" (an IR black hole) can be
an interim ToF-only heuristic but is noisy — camera is the real fix.

---

## For future agents: how to pick up this work

1. Read `AGENTS.md` and `README.md` first (mandatory, per project convention).
2. Read this file in full.
3. Check the status of each phase. Find the earliest phase that is `NOT STARTED` and whose
   prerequisites are met.
4. Check the open questions section. If questions required for that phase are unanswered,
   stop and ask the user before writing any code.
5. Work one phase at a time. Do not implement Phase N+1 while validating Phase N.
6. When a phase is complete and validated on hardware, update its status to `COMPLETE` and
   note any config values that changed from the defaults above.
7. If a decision above turns out to be wrong on hardware, update the "Decisions already made"
   section with the correction and note why.

---

## Current status summary

| Phase | Status | Blocker |
|---|---|---|
| 0 — Hardware + measurements | IN PROGRESS | Q14 (map naming) |
| 1 — Sweep engine | COMPLETE | — |
| 2 — Probabilistic map | COMPLETE | 4-direction training box sweep validated 2026-05-15 |
| 3 — EKF pose estimator | COMPLETE | Encoder + camera recalibrated 2026-05-15 |
| 4 — Scan-to-map matching | **COMPLETE (2026-08-06, operator call)** | Pipeline validated end-to-end on hardware (3 drive-test runs, one real GPIO bug found+fixed); the accuracy criterion itself — scan-matched pose beating dead-reckoning — was NOT demonstrated in any run. See the writeup above before depending on scan-matching's accuracy for Phase 5/6. |
| 5 — Camera integration | IN PROGRESS — code written | Hardware validation |
| 6 — MCL localization | NOT STARTED | Phase 4 + 5 |
| 7 — Path planning | **SUPERSEDED** — shipped via Documentation/plan-archive/NAV_MAP_UPGRADE_PLAN.md Workstream C/E (`mapping/planner.py`, `behaviors/goto.py`), hardware-validated 2026-09-10, bypassing MCL | — |
