# Pan/tilt head calibration runbook

How to re-measure the camera + 8×8 ToF head: where the 8×8 points relative to the camera (the video
overlay), and how the head moves the 8×8 and the camera relative to the robot (8×8 mapping and
obstacle projection, AprilTag fixes/marks, goto's final approach). First done 2026-09-24; the
resulting geometry is in [`HARDWARE.md`](HARDWARE.md) §3–§4.

**Re-run it after** any change to the pan/tilt mount, a servo swap or re-centre
(`SERVO_PAN/TILT_OFFSET_DEG`), a camera swap, or re-seating the 8×8. Angles here are in the numbering
where 90/90 is the head's centre; the 2026-09-24 reference results at the end and robot1's saved
`maps/tofcal_*` captures are in the old one (pan 3 and tilt 10 higher). Everything below is
`tools/tof_cam_edge_cal.py <mode>`, run from the repo root on the robot with the venv Python.

Captures read the 8×8 and the camera and move the head through the robosense daemon (which owns
all three); analyses and checks only read the saved captures.

## Before you start

- **Captures need `robot.service` STOPPED and the daemon running on its own:**
  `systemctl --user stop robot.service && systemctl --user start robosense.service`. The robot service
  would move the head mid-sweep, so `capture*` refuses to run while it is active. Afterwards
  `systemctl --user restart robot.service`. Analyses and checks only read the saved
  `maps/<run>/capture.json` + frames and can be re-run any time (`maps/` is gitignored — the data stays
  on the robot).
- **If you edit the tool, run `selftest` first.** It builds synthetic captures with planted
  values and runs every analysis on them (no hardware, ~15 s); CI runs the same check
  (`test/test_tof_cam_edge_cal.py`).
- **Check each setup before capturing:** with the service running, turn the overlay on
  (`/overlay/toggle` — it resets to OFF on every restart) and `grab-frame` saves what the robot
  sees. You want the target in view and a clean near/far range step in the overlay numbers.
- **Measure from the camera lens.** The checks default to lens distances (`--from-centre` if you
  measured from the spin centre). The spin centre is the midpoint of the tread ground contact, 5.5 in
  behind the tread fronts.
- **Camera model:** robot1's `config_local.py` selects the OV9281. The alignment numbers are
  specific to the camera that was mounted.
- **Zone model:** every analysis treats the 8×8's zones as evenly spaced in angle — the same model
  `mapping/sweep.py` projects with. Keep it that way; the tilt results depend on it.

## 1. 8×8 ↔ camera, left/right (post sweep)

**Setup:** a square post about 5 in wide, **dark tape down both vertical edges**, floor to above head
height, with **≥ 2 m of open space behind it** across ±35°. Robot facing it, head at home. Two
runs: lens **24 in** from the post face, then **48 in**. (A tag on the post isn't used — the one we
had isn't detectable as tag36h11 — and a cluttered background is fine because only the tape's inner
edges are used.)

```bash
python tools/tof_cam_edge_cal.py capture --post-dist-cm 60.96 --post-width-cm 13.34 --out-dir maps/tofcal_24in
python tools/tof_cam_edge_cal.py analyze maps/tofcal_24in
# move to 48 in
python tools/tof_cam_edge_cal.py capture --post-dist-cm 121.92 --post-width-cm 13.34 --out-dir maps/tofcal_48in
python tools/tof_cam_edge_cal.py analyze maps/tofcal_48in
```

Look at `maps/<run>/annotated/`: green ticks should sit on the tape's inner edges in every band
(red = rejected). **Feeds:** `VL53L5CX_CAM_YAW_DEG` (mean of the two runs' yaw offset) and
`VL53L5CX_ZONE_FOV_H_DEG` (zone pitch). Roll is reported but was too small and inconsistent to use.
The analysis also shows how many camera-degrees the post moves per servo degree — that mixes pan
gain with the lens's lever arm, so take the pan gain from step 3 instead.

## 2. 8×8 ↔ camera, up/down (tilt sweep over a horizontal edge)

**Setup:** a horizontal edge **at least one zone tall** (≥ ~13 cm at 24 in) with **≥ 50 cm of range
step** behind it: plain wall ABOVE the edge, a patterned target below (the camera finds the edge
where plain stops and texture starts). 2026-09-24 used a toy-box lid at ~70 cm with the wall at
~120 cm; the robot was propped up so the floor stayed out of the lower zones. A shallow shelf, or
thin tape stripes, do NOT work — no range step, or narrower than a zone.

```bash
python tools/tof_cam_edge_cal.py capture-tilt --out-dir maps/tofcal_tilt_box
python tools/tof_cam_edge_cal.py analyze-tilt maps/tofcal_tilt_box
```

**Feeds:** `VL53L5CX_CAM_PITCH_DEG` and `VL53L5CX_ZONE_FOV_V_DEG`. A single edge doesn't cancel the
8×8's partial-coverage bias the way the two-edged post does, so the analysis corrects for it with
`--cover-frac 0.10` (a zone reads "near" at ~10% coverage — measured on the post as 0.11 / 0.09);
that correction is the ±0.6° uncertainty on the pitch.

## 3. Head kinematics (wall)

**Setup:** robot **on the floor** (level), facing a flat plain wall about **28 in** from the lens,
with ≥ 3 ft of clear wall either side. **Square it by tape** — both tread fronts the same distance
from the wall (any residual angle lands directly in the pan zero). Note the lens → wall distance.

```bash
python tools/tof_cam_edge_cal.py capture-wall --out-dir maps/tofcal_wall   # pan sweep, then tilt sweep at the pan zero
python tools/tof_cam_edge_cal.py analyze-wall maps/tofcal_wall
```

**Feeds** (also saved to `maps/tofcal_wall/result_wall.json`):
- `VL53L5CX_PAN_ZERO_DEG`, `VL53L5CX_PAN_GAIN` — the `yaw = gain * (pan - zero)` line.
- `VL53L5CX_TILT_ELEVATION_TABLE` points at **54 and 98** — evaluate the printed
  `elevation = a + b*tilt` line there.
- `VL53L5CX_TILT_LEVER_CM` / `_UP_CM` and `VL53L5CX_PAN_LEVER_CM` — loosely determined; don't
  chase small changes.
- Range model: the depth model's plane rms must stay well below the along-ray one printed after it
  (`VL53L5CX_RANGE_IS_DEPTH`).

## 4. Steep tilt (floor)

Same spot, head looking down at open floor (the wall ahead is ignored automatically):

```bash
python tools/tof_cam_edge_cal.py capture-floor --out-dir maps/tofcal_floor
python tools/tof_cam_edge_cal.py analyze-floor maps/tofcal_floor
```

**Feeds:** the table points at **114 and 130** — printed on the "steep end of
VL53L5CX_TILT_ELEVATION_TABLE" line (steep poses only; the floor seen at a grazing angle reads
tilted, see the pitfalls). 98–114 is a straight bridge between the wall and floor data. The height it
prints is a cross-check only — use the tape.

## 5. Tape measurements

- **8×8 height** above the floor, head at home → `VL53L5CX_HEIGHT_CM` (13 in = 33.0 cm).
- **Lens forward of the spin centre** → `CAMERA_FORWARD_OFFSET_CM` (5.0 in = 12.70 cm); the 8×8 is
  1.27 cm behind the lens → `VL53L5CX_FORWARD_OFFSET_CM` (11.43). With the robot squared to the wall:
  (wall → tread fronts) + 5.5 in − (wall → lens).
- `CAMERA_HEIGHT_CM` ≈ 8×8 height + 0.6 cm.

## 6. Update the config, then the tests

Put the numbers in `config.py` with a dated comment (never silently). `VL53L5CX_TILT_SENSOR_DEG`
and `CAM_STRAIGHT_PAN_DEG` are derived and follow automatically. Then:
- `test/test_head_geometry.py`'s `OverlayAlignmentTest.MEASURED_COLUMN_X` pins the column centres
  from the 48 in post run — replace them with the new run's `zone_x` row averages.
- Run the unit tests off the robot (a local clone + venv from `requirements.txt`, or push and let
  CI run them) — never `unittest` on the robot itself.
- AprilTags marked before the change carry the old geometry; re-mark them (`robo map`).

## 7. Validate

- **Box:** a box at least 8 in tall at a tape-measured spot about 30 in ahead and 12–18 in to one
  side, front face square to the robot, open space behind. Measure lens → front face, centerline →
  nearest side edge, and the face width.
  ```bash
  python tools/tof_cam_edge_cal.py capture-check --out-dir maps/tofcal_box_check
  python tools/tof_cam_edge_cal.py check-box maps/tofcal_box_check --face 28 --near-edge 10 --width 11 --side left --compare-old
  ```
  Pass: front face and near edge within ~1 cm. The far edge sticking out a few cm is the 8×8's
  coverage bleed, not a model error.
- **Wall:** `check-wall maps/tofcal_wall --wall 28 --compare-old` — pass: rms < 2 cm, rotation
  < 1°, wall within ~1 cm of the tape.
- **Overlay:** `grab-frame` with the overlay on, pointed at something with a sharp near/far edge.
- **Tags:** after re-marking, `robo relocalize --no-move` from a tape-measured spot.

## Diagnostics

- `check-wall-floor maps/tofcal_wall/tilt maps/tofcal_floor` — angle between wall and floor in
  poses that see both. Expect ~85–87°, not 90: the grazing-angle bias.
- `compare-zone-grids maps/tofcal_wall` — plane rms with angle-spaced vs flat-grid zones (equal on
  a wall; the post data is what separates them).

## Pitfalls (each cost time on 2026-09-24)

- **A zone reads "near" when only ~10% of it is covered.** Object edges bleed outward a few cm, and
  a surface seen at a grazing angle (the floor) looks tilted toward the robot by several degrees.
  Use a wall, never the floor, as an angle reference.
- **The IMU is not square with the chassis** — don't use it to check level.
- **Servo angles are not physical angles** — home (90/90) is set by eye with the trims, so on robot1
  `CAM_HOME_PAN_DEG` aims the camera ~1.2° right of the calibrated straight ahead, and neither axis
  is 1:1. That's what this calibration measures.
- **`servosInit()` twice in one process** leaves `drivers/servo.py`'s position cache stale, so a
  same-angle move is silently skipped (the head stays where it fell). The tool clears the cache;
  keep that if you restructure it.
- **Camera detection on real scenes:** a brightness template locks onto background clutter —
  that's why the post has dark tape and the analysis uses the tape's *inner* edges plus a pooled
  RANSAC line. Always look at the annotated frames before trusting a fit.
- **Tilt lever vs elevation scale:** the tilt lever trades off against small changes in the
  elevation scale (the zone-layout assumption moved it 7.7 → 10.8 cm with an equally good fit). It
  matters only at steep tilts.

## 2026-10-01 re-run on undistorted frames

The camera now outputs undistorted frames with `CAMERA_CX/CY = (359.92, 228.67)` (see
`hardware/HARDWARE.md` §3), and `tools/tof_cam_edge_cal.py capture` undistorts its frames. The
2026-09-24 yaw/pitch were measured against an assumed optical axis at (320, 240); re-running
`analyze` / `analyze-tilt` on the SAME saved captures with undistorted frames and the real
intrinsics (`maps/tofcal_*_undist` on robot1) gave:

| Quantity | 24 in | 48 in | In config |
|---|---|---|---|
| 8×8 yaw vs camera | −0.06° | −0.10° | −0.1° |
| 8×8 pitch vs camera | −2.40° | — | −2.4° |
| Horizontal zone pitch | 6.04° | 5.92° | 5.85° (deliberately kept) |
| Vertical zone pitch | 6.03° | — | 6.07° (kept) |

So the 8×8 boresight is essentially the optical axis; the old 3.3° was the principal-point
offset. Any capture taken BEFORE 2026-10-01 must be reprocessed with the new intrinsics (the
capture's `fx/fy/cx/cy` metadata) before it can be compared. Validated with a pan sweep across
a tag (id 13, 100 mm) from pan 78–108: robot-frame range 75.3 ± 0.08 cm and bearing
+0.9 ± 0.3° across the whole frame (tape: ~73.7 cm, ~2.5% high — one distance, so scale vs offset
is undetermined).

## 2026-09-24 reference results (distorted frames; superseded for yaw/pitch by the above)

| Quantity | Run 1 | Run 2 | In config |
|---|---|---|---|
| 8×8 yaw vs camera | +3.48° (24 in) | +3.17° (48 in) | +3.3° |
| Horizontal zone pitch | 5.847° | 5.854° | 5.85° |
| 8×8 pitch vs camera | −1.59° (±0.6) | — | −1.7° |
| Vertical zone pitch | 6.07° | — | 6.07° |
| Pan zero / gain | 94.04 / 1.123 | — | 94.0 / 1.124 |
| Tilt table (wall 64–108) | +31.7° / −8.0° | — | same |
| Tilt table (floor 124 / 140) | −27.1° / −45.8° | — | same |
| Tilt lever / up | 10.76 / −0.53 cm | — | 10.8 / −0.5 |
| Pan lever | 1.34 cm | — | 1.25 |
| Plane rms, depth vs along-ray | 0.48 vs 1.37 cm | — | depth |
| Box check (face / near edge) | +0.3 / +0.1 cm | — | — |
| Wall check (rms / rotation / vs tape) | 1.29 cm / +0.20° / −0.2 cm (old model: 4.48 cm / −4.05° / −1.1 cm) | — | — |
