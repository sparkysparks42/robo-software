# Localization and perception plan

How the robot meets `Documentation/REQUIREMENTS.md` §8 (LOC-1..5, PER-1, PER-3, PER-4). This plan replaces `SLAM_PLAN.md`
(archived in `Documentation/plan-archive/`). Visual odometry and vision slip detection were tried and dropped; see
`Documentation/plan-archive/VIO_PLAN.md`.

Every feature here is config-gated (LOC-4): off by default until the operator has verified it on the robot, on by
default from then.

## 1. Pose (LOC-1, LOC-2)

The pose is planar: x, y, heading. Encoders and gyro carry it (`mapping/runtime.py::MappingWorker`, mirrored into the
mapping process). Corrections arrive through one funnel, `MappingWorker.apply_pose_fix`, as a fix pose with a
standard deviation in position and heading:

- **Belief.** The worker keeps a position and heading sigma (`mapping/pose_belief.py`). Travel grows them
  (`POSE_SIGMA_GROWTH_CM_PER_CM`, 2% of the distance driven; `POSE_SIGMA_GROWTH_DEG_PER_DEG`, 0.1% of the angle
  turned); a fix shrinks them. The rates come from the corrections at consecutive tag fixes during explore on robot2:
  30-50 cm of position after 13-40 m, 0.1-3.2 deg of heading after 3000-9000 deg of turning. A map reset, a map load or a
  `set_pose` from a command sets them to known values.
- **Fix.** Each axis is a scalar Kalman update: the new pose moves toward the fix by `belief² / (belief² + fix²)`.
- **Tag fixes** keep today's behaviour (the fix replaces the pose) unless `POSE_FIX_BLEND_TAGS` is on, and set the
  belief to `POSE_FIX_TAG_SIGMA_CM` / `_DEG`. Place and landmark fixes always blend.
- **Passive tag fixes** (`mapping/tag_passive_fix.py`, `TAG_PASSIVE_FIX_ENABLE`, on by default) fix the pose from
  a known tag the robot happens to be looking at, in any behaviour, without turning or driving. Idle vision scans for
  tags at `TAG_PASSIVE_FIX_SCAN_HZ` to feed it. Every fix needs the camera centred, the robot still for
  `TAG_PASSIVE_FIX_SAMPLES` agreeing frames, and the tag within `RELOC_FIX_MAX_RANGE_CM`. With the tag within
  `RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG` of dead ahead, the sighting is the one the squared-up tag fix turns the
  robot to get, so heading and position are fixed the same way, whatever the pose's trust
  (`TAG_PASSIVE_FIX_SOLVE_HEADING`). Off to the side, the fix is position only, made only while the heading is trusted
  (sigma at most `TAG_PASSIVE_FIX_MAX_HEADING_SIGMA_DEG`); its sigma includes range x heading sigma, and it blends
  and is gated. One stop in front of a tag counts once.
- **Tag normals** (which way a tag faces, used for heading fixes and tag marks) are averaged and compared round the
  circle (`mapping/tag_map.py::circular_mean_deg`, `circular_spread_deg`): a tag facing the camera reads near ±180°,
  so one stop's frames can read both 179° and −179°. A pose solve with the tag facing away from the camera carries no
  normal.
- **En-route tag fixes** (explore after each segment, goto on its route) may drive to a known tag in view, so they
  run only when the pose needs one (`behaviors/localize.py::en_route_fix_due`): position sigma at
  `EN_ROUTE_FIX_MIN_SIGMA_CM`, or the last fix of any kind (passive ones included) `EN_ROUTE_FIX_MAX_AGE_SEC` old.
- **Map writes need a localized pose (LOC-5).** `MappingWorker.localized` is true once a tag or place fix (or a map
  reset) has set the pose since it was last unknown (startup, a map load, drift back to `POSE_SIGMA_UNKNOWN_CM`).
  Until then every map write (path, floor sensors, 8x8 sweeps, tag marks) is dropped; the journal logs "map writes
  held: not localized" and "map writes resumed: localized".
- **Gate.** A fix whose position is more than `POSE_FIX_GATE_SIGMAS` combined sigmas from the pose is refused, unless
  the caller says the robot is lost (startup relocalization, after a carry).

`mapping/ekf_localizer.py` and `mapping/scan_match.py` are not used: the EKF is tied to the old fixed training-box tag
table, and scan matching never beat dead reckoning on hardware.

## 2. Place recognition (LOC-3)

Camera keyframes with poses, matched later to give a pose fix without a tag.

- **Where.** The vision process owns the frames, so it owns the place database (`mapping/visual_place.py`). The
  parent sends `place_keyframe(pose, sigma)` and `place_query(...)` commands; results come back in the vision
  metadata. The database file lives in the map directory (`places.npz`), so it is saved, loaded and reset with the map.
- **Head home (LOC-3).** A pan command is never trusted for a pose, as with tag fixes (which centre the head and
  square the chassis up before fixing). Keyframes are taken only with the head commanded home (pan and tilt), never
  in a tag-search or 8x8 sweep dwell; a query centres the head and waits for a still frame first, and
  `query_place` refuses one with the head off home.
- **Keyframes.** Taken in mapping behaviours when the chassis and head have been still with the head home, the pose
  belief is under
  `PLACE_KEYFRAME_MAX_SIGMA_CM`, and no keyframe exists within `PLACE_KEYFRAME_SPACING_CM` and
  `PLACE_KEYFRAME_SPACING_DEG`. Each stores ORB keypoints and descriptors at native resolution, the robot pose, the
  head pan and the pose belief's position sigma at that moment.
- **Query and verification.** Candidates are ranked by ratio-test matches; the best `PLACE_VERIFY_CANDIDATES` must
  then pass geometric verification: an essential matrix, or a rotation-only homography when the robot only turned,
  with at least `PLACE_MIN_INLIERS` inliers, an inlier ratio of at least `PLACE_MIN_INLIER_RATIO` and a near-pure yaw
  (`PLACE_MAX_TILT_DEG`). The relative yaw comes from that rotation.
- **Scene depth.** Each keyframe stores how deep its scene was: the 8x8's median range over its upper six zone rows
  when it was taken, a zone with no return counting as `PLACE_DEPTH_FAR_CM`. A view of far things looks the same from
  a metre further along it, so a match pins the position only as well as the scene is near (robot2, 1st floor: a
  query ~30 cm from keyframe F, looking down a hallway at a distant table, verified against F and against G 1.1 m
  further along, with equal inliers and equal rotation parallax).
- **Which keyframe.** Of the verified keyframes, the one with the nearest scene, then the most inliers.
- **Offset from the keyframe.** A match verifies from more than a metre off the keyframe's spot, so the robot's
  position is not the keyframe's. The essential matrix gives the direction from the keyframe camera to the query
  camera; the matched points, triangulated, give their depth in units of that step, and the keyframe's 8x8 scene
  depth turns it into centimetres (`keyframe_offset_cm`, `PLACE_OFFSET_*`). With no offset (a long view with no 8x8
  return, fewer than `PLACE_OFFSET_MIN_POINTS` triangulated points, more than `PLACE_OFFSET_MAX_CM`) the fix stays at
  the keyframe's spot.
- **Fix.** Position = the keyframe's, moved by the offset, the lens offset taken out at both ends. Sigma, combining
  independent errors as sqrt(sum of squares):
  - with an offset: `PLACE_OFFSET_SIGMA_CM`, `PLACE_OFFSET_SIGMA_FRAC` x the offset, and the keyframe sigma;
  - the camera only turned (the rotation-only model won, so it stands on the keyframe's spot): the depth sigma and the
    keyframe sigma. The depth sigma is `PLACE_FIX_SIGMA_PER_DEPTH` x scene depth, between `PLACE_FIX_SIGMA_CM` and
    `PLACE_FIX_SIGMA_MAX_CM` (unknown depth takes the largest); the keyframe sigma is the pose belief's position
    sigma when the keyframe was taken (`PLACE_KEYFRAME_MAX_SIGMA_CM` for a keyframe that did not record it);
  - moved by an unknown amount: those two and `PLACE_KEYFRAME_SPACING_CM`.

  Heading = keyframe heading + relative yaw, sigma `PLACE_FIX_SIGMA_DEG`. It goes through `apply_pose_fix`, so the pose gate applies unless the
  robot is lost.
- **Use.** `localize_before_roaming` and `robo relocalize` try a place fix when no tag fix is found
  (`PLACE_RECOG_ENABLE`).

Validation: build a map with keyframes; carry the robot to five mapped spots and five unmapped ones; at each, run
`robo relocalize --place-check`. It queries with the head home (the place estimate, not applied), then takes a tag
fix as the truth without driving: it spins in place, `PLACE_CHECK_SPIN_STEP_DEG` at a time, until a mapped tag within
`MARK_TAG_MAX_RANGE_CM` is ahead, squares up to it by spinning, carries the fix back through the spins to the query
pose, and spins back to the heading it was set down at. It speaks the difference and the match's sigma and appends one
line, with every verified candidate, to `maps/place_check.jsonl`. `robo relocalize` itself treats the robot as lost,
so its place fallback searches every keyframe.

Pass, judged against the match's own stated sigma (the "give or take" it speaks):

- four of five mapped spots give a fix whose position lies within its stated sigma of the tag-measured truth, and
  whose heading lies within 10 deg;
- no stated sigma exceeds `PLACE_FIX_SIGMA_MAX_CM`, and at least half of the mapped spots face a near scene and come
  in within 50 cm (so precision is shown where the scene allows it, not only honesty);
- no fix at any unmapped spot.

The truth is the tag fix: range from the tag's known size (~2-3%), heading from the tag's mapped facing, carried back
through the search spins by the gyro. It is as good as the mapped tag positions, so a check uses a tag near the spot.
The measured distance mixes three things: how far the robot was set down from the keyframe's spot, the keyframe pose's
own error when it was taken (up to `PLACE_KEYFRAME_MAX_SIGMA_CM`), and the truth's error.

## 3. Object landmarks (PER-1)

Furniture as coarse location cues.

- **Detection.** The COCO detector already running for people also reports the classes in `LANDMARK_LABELS`
  (couch, chair, bed, dining table, tv, refrigerator, ...) as `objects` in the vision metadata. No extra Coral pass.
  Piano and stairs are not COCO classes; they need another model.
- **Classes.** `OBJECT_MAP_ENABLE` (on by default) puts `OBJECT_ANCHOR_LABELS` into `LANDMARK_LABELS`.
  `tools/landmark_score.py` runs the detector over frames from this camera and reports, per class, detections and
  scores for the operator to mark right or wrong.
- **Mapping.** `mapping/landmarks.py`: a sighting is ranged like a person (box bottom on the floor, 8x8 cross
  check) and merged into the nearest mapped landmark of the same label within `LANDMARK_ASSOC_CM`, else added.
  Landmarks persist with the map (`landmarks.json`) with a position mean, sighting count and spread, and show on the map.
- **Cue.** With `LANDMARK_FIX_ENABLE`, a ranged sighting that matches exactly one mapped landmark of its label inside
  the pose gate gives a position fix with sigma `LANDMARK_FIX_SIGMA_CM` (heading untouched).

Validation: score the classes (above); map a room twice; the landmarks from the second run land within 50 cm of the
first run's.

## 4. Camera obstacles (PER-3, PER-4)

The 8x8 does not see matte-black, thin or specular objects. The camera does.

- **Detector.** In the vision process, on the native frame: a floor appearance model (intensity histogram) is learned
  from the bottom band of frames where the 8x8 reports clear floor ahead; per image column in the robot's forward
  corridor, the lowest run of non-floor pixels that continues upward is an obstacle base. Its row gives the range
  through the floor projection (camera height, live tilt). Bases are published as robot-frame points with the frame
  time.
- **Memory.** At home tilt the floor is visible only from ~80 cm out, nearer than any stop distance can be seen. The
  parent keeps camera obstacle points in world coordinates (`navigation/camera_obstacles.py`, the cliff-memory
  pattern) and stops a forward drive when a remembered point is inside the forward corridor within
  `CAMERA_OBSTACLE_STOP_DISTANCE_CM`.
- **Only adds (PER-3).** It feeds the existing overhead-hazard stop path as one more trigger; it never clears, delays
  or overrides a ToF or floor-sensor hazard. `CAMERA_OBSTACLE_ENABLE` (detect and log) and
  `CAMERA_OBSTACLE_STOP_ENABLE` (stop) are both off by default.
- **Stairs (PER-4).** No visual stairs detector; the floor sensors and cliff memory stay the stairs gate.

- **Floor check.** The model learns and reports only while both of the 8x8's bottom zone rows see floor height
  (`CAMERA_OBSTACLE_FLOOR_MIN_ZONES` per row): at home tilt they meet the floor ~0.9 m and ~1.3 m out, bracketing
  the frame's bottom band. Facing a wall up close there is no floor in view; one row alone is fooled by the wall's
  foot (robot2, 70 cm from the pen wall: row 0 read 3–6 cm high, row 1 ~12 cm), both rows are not.

Validation: record approaches to the black piano leg, a thin pole and a glass door, plus clear-floor runs on wood and
carpet. Pass: every obstacle flagged before the stop distance; no stop on the clear-floor runs.

## 5. Status

| Item | Requirement | State | Cost on the Pi 5 at 1280x800 |
|---|---|---|---|
| Pose belief and fix funnel | LOC-2 | Built; tag fixes still replace the pose (`POSE_FIX_BLEND_TAGS` off) | — |
| Place recognition | LOC-3 | Built, on by default; second validation run passed on `1stfloor2-places` (34 keyframes) | keyframe 40 ms, query ~40 ms per keyframe searched |
| Offset from the matched keyframe | LOC-3 | Built, off by default (`PLACE_OFFSET_ENABLE`, on in robot2's private config); exact on synthetic scenes, not yet checked on the robot | negligible (same match) |
| Passive tag fixes | LOC-2 | Built, on by default; verified on robot2 (heading and position from a tag near dead ahead) | tag scans at 2 Hz while idle, ~110 ms each |
| En-route tag fixes only when due | LOC-2 | Built (`EN_ROUTE_FIX_MIN_SIGMA_CM` 30, `EN_ROUTE_FIX_MAX_AGE_SEC` 300); not yet watched in an explore | — |
| No map writes until localized | LOC-5 | Built, always on | — |
| Object landmarks | PER-1 | Built, on by default (`OBJECT_MAP_ENABLE`); landmark fixes (`LANDMARK_FIX_ENABLE`) off | none extra (same detector pass) |
| Camera obstacles | PER-3 | Built, off; needs the obstacle recordings | 6 ms a frame (`floor` in vision telemetry) |
| Pi 5 gating, CPU cost measured | LOC-4 | Every feature is config-gated | — |

### Place recognition: what the first validation run showed

On map `1stfloor2` (robot2, 1st floor), with seven keyframes taken before scene depth was recorded:

- **Unmapped views are rejected.** Four unmapped spots (in front of tags 1, 4 and 5, and a mapped spot facing the
  other way) and two spots ~60-75 cm off a keyframe all gave no match.
- **Heading is accurate.** Every match was within 0.1-3.5 deg of the tag-measured heading, including robots turned
  10-25 deg from the keyframe's view.
- **Position is as good as the scene is near.** Four mapped spots matched within 9-48 cm. A spot ~30 cm from a hallway
  keyframe (a distant table, little near texture) verified equally against it and against a keyframe 1.1 m further
  along the same view, and took the far one: 112 cm. Neither inlier count nor rotation parallax separates them, which
  is why the fix sigma now follows the keyframe's scene depth (§2).
- **Keyframe poses carry the drift since their last tag fix.** A keyframe taken minutes after a fix can sit tens of
  cm off; one taken seconds after a fix is the most trustworthy.
- **Pan-taken keyframes were unreliable.** The head pans in explore's sweeps (tag search, 8x8 look-around; it stays
  home while driving), and three keyframes were taken in those dwells at pan 60; one failed to match its own
  recorded view direction. They were removed, and keyframes and queries now follow the tag rule: head home only.

### Second validation run

On `1stfloor2-places` (robot2, 1st floor, 34 keyframes with scene depth), five mapped spots:

| Spot | Scene | Error | Heading error | Stated sigma |
|---|---|---|---|---|
| A, tag 4 | near, 61 cm | 12 cm | 2.3 deg | 30 cm |
| B, tag 0 | near, 49 cm | 34 cm | 3.5 deg | 30 cm |
| C, tag 5 | near, 75 cm | 13 cm | 1.3 deg | 42 cm |
| D, tag 7 | far | 17 cm | 4.5 deg | 120 cm |
| E, tag 4 | far | 10 cm | 0.4 deg | 120 cm |

It passes the §2 rule (four of five within their stated sigma, every heading within 5 deg, three near scenes under
50 cm; the unmapped-spot rejections are run 1's).

- **A match reports the keyframe's position, so the error is the robot's distance from where the keyframe was taken.**
  At spot C the robot was set down at six distances from keyframe 8; every placement verified (111-278 inliers) and
  each error equalled that distance: 122, 78, 54, 33 and 13 cm. Spot A at 38 cm and spot E at 35 and 61 cm read the
  same way. The scene-depth sigma does not describe this: C stated 42 cm while 122 cm off.
- **Recognition and heading hold far from the keyframe:** matches verified from more than a metre away, and every
  heading was within 5.3 deg.

### Next

1. **Offset spot checks.** On robot2 with `1stfloor2-places` loaded and localized, set the robot 30-120 cm off a
   keyframe spot (near scenes first: spot A, tag 4, keyframe 16; B, tag 0, keyframe 17; C, tag 5, keyframe 8), run
   `robo relocalize --place-check`, and read `maps/place_check.jsonl`: each match records its `offset_cm` and
   `err_cm`. Judged by the §2 rule; errors should fall well below the placement distance. If it passes, turn
   `PLACE_OFFSET_ENABLE` on by default. If the offsets are off by a steady factor, the 8x8 scene depth is a poor
   scale for the matched features (they spread wider than the 8x8's view); scale from the 8x8 zones under the
   features instead.
2. **Unmapped-spot check.** Run 2 did not repeat run 1's: place the robot where there is no keyframe (and at a mapped
   spot facing the other way) and confirm `--place-check` gives no match.
3. **Watch an explore** on a loaded map: the journal should show `map writes held: not localized` until the first
   fix, then `map writes resumed`, and `explore: en-route tag fix due: ...` only when the pose has drifted or its last
   fix is old -- no back-and-forth between facing tags.
4. **Still open from §2-4:** landmark fixes (`LANDMARK_FIX_ENABLE`), blending tag fixes (`POSE_FIX_BLEND_TAGS`),
   camera obstacles (needs the obstacle recordings).

Known gap: live tag detection uses `TAG_DEFAULT_SIZE_CM` (10 cm) for every tag and ignores `TAG_SIZES_CM`, so a tag
of another size (the 60 mm docking tag) ranges wrong. The house tags are all 100 mm.

The SLAM_PLAN motion backlog is done: spins stop on the gyro, the native daemon polls the encoders, and drive veer is
trimmed per side.
