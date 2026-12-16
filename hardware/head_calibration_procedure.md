# robot1 head calibration: order of operations

## Why the head is being recalibrated

The camera and the 8×8 disagreed by 5.5° left/right, and AprilTags landed off their walls in explore maps. The cause turned out to be two things: the camera ran on another robot's lens values (Step 1 removed about 3.3°), and the 8×8's optics aim about 2.5° left of the camera although its board is parallel to the camera's (Step 6). The evidence that started the work:

- **Measured 2026-12-09:** two post sweeps at 24 in put the 8×8's centre −5.45° and −5.48° from the camera's optical centre. Zone pitch was 5.906° / 5.904°, roll +0.55° / +0.77°.
- **Same scene, no analysis:** the 8×8 sees the post centred in its middle four columns. The camera shows it at x ≈ 290; the configured optical centre is x = 346.5.
- **The boards are parallel:** the 8×8 board is 7.5 mm from the camera board on both sides.
- **The camera calibration is borrowed:** `config.py`'s OV9281 entry (fx 575.8, cx 346.53, cy 196.3) is robot2's lens, from `tools/lens_calibrate.py` on 2026-11-04. This camera has never been calibrated at 640×400.
- **Before the 8×8 was reseated:** the same head measured −0.06° on 2026-09-24. Re-analysing that capture with today's code still gives −0.06°, so the analysis is consistent.

Two explanations fitted: the camera's optical centre was wrong for this camera, or the 8×8's optics aimed off its own board. Both were true; Steps 1 and 6 measured each.

## Rules for every step

Each step builds only on anchors from earlier steps, and passes its own check before the next one starts.

1. **An anchor is measured against something physical:** a tape, a square, a flat wall, a checkerboard. It is never derived from another calibration.
2. **Each step has a pass check that doesn't reuse its own method.** A step that fails stops the sequence.
3. **Nothing is assumed.** Not the values now in `config.py`, not that a board's face points where its optics do, not that servo 90 is straight ahead, not that a wall is square to the robot.
4. **The head is frozen from Step 0.** No reseating, no servo trim change, no camera mode change. Any of these sends the work back to the step named under rework triggers.
5. **Results go in robot1's `config_local.py`,** each with its date and capture folder.
6. **Room lights on for every capture.** Stopping `robot.service` turns the IR lights off.

## How the calibration chain changes

```mermaid
flowchart TB
    subgraph today["Today: camera derived from the 8×8"]
        direction TB
        t1["8×8 head sweeps on a wall<br/>set the head's pan zero and gain"]
        t2["8×8 pan and tilt values<br/>PAN_ZERO_DEG, PAN_GAIN, tilt table"]
        t3["Add the 8×8-to-camera offset<br/>measured with robot2's lens centre"]
        t4["Camera direction<br/>moves whenever the 8×8 is reseated"]
        t5["AprilTag bearings<br/>tags land off their walls"]
        t1 --> t2 --> t3 --> t4 --> t5
    end
    subgraph plan["Plan: camera measured first"]
        direction TB
        p0["Physical anchors<br/>tape, square, flat wall, checkerboard"]
        p1["1 This camera's lens<br/>focal length, optical centre, distortion"]
        p2["2 Board check<br/>mark on a squared wall vs optical centre"]
        p3["3 Robot straight-ahead line<br/>chassis squared to a wall"]
        p4["4–5 Camera pan and tilt<br/>sets AprilTag bearings"]
        p5["6–7 8×8 against the camera<br/>offset, zone size, ranges"]
        p6["8 End-to-end checks<br/>tags, overlay, explore map"]
        p0 --> p1 --> p2 --> p3 --> p4 --> p5 --> p6
    end
```

Today the camera's direction is worked out from the 8×8's values plus an offset measured with robot2's lens centre. Reseating the 8×8 or using the wrong lens values moves every tag bearing. The plan measures the camera against physical anchors first, and the 8×8 last, against the camera.

## Step 0: Freeze the head and record its geometry

Measure the head with tape and calipers before any software step, and record its fixed settings. These are the only numbers no tool computes.

| Quantity | How | Feeds | In config now |
| --- | --- | --- | --- |
| Lens height above the floor | 8×8 height + lens-to-8×8 spacing (calipers, 19.7 mm) | `CAMERA_HEIGHT_CM` | 35.0 |
| 8×8 sensor height above the floor | Tape to the sensor chip | `VL53L5CX_HEIGHT_CM` | 33.0 |
| Lens ahead of the spin centre (tread contact midpoint) | Tape | `CAMERA_FORWARD_OFFSET_CM` | 12.70 |
| 8×8 face behind the lens | Calipers | `CAMERA_LENS_AHEAD_OF_VL53_MM` | 12.7 (measured 13 on 2026-12-09) |
| Lens and 8×8 left/right of the robot centreline | Tape from both tread outer edges | `CAMERA_LATERAL_OFFSET_CM`, `VL53L5CX_LATERAL_OFFSET_CM` | 0, 0 |
| 8×8 board parallel to camera board | Calipers at both sides | Check only | 7.5 mm both sides |
| Servo trims | Recorded, then left alone | `SERVO_PAN_OFFSET_DEG`, `SERVO_TILT_OFFSET_DEG` | 35.3, 0 |
| Camera mode | Recorded | `CAMERA_CAPTURE_SIZE`, `CAMERA_ROTATE_180` | 640×400, False |

The lens centre sits 19.7 mm above the 8×8's centre (calipers), so the lens height is the 8×8's taped height plus 1.97 cm.

## Step 1: Calibrate this camera's lens

Step 1 measures this camera's focal length, optical centre and distortion at 640×400. Every pixel-to-angle conversion after this uses them.

- **Setup:** a printed checkerboard with 9×6 inner corners on a rigid, flat backing. Flatness matters; the printed square size doesn't affect the optical centre. Stop `robot.service` and run `robosense.service` alone.
- **Tool:** `tools/lens_calibrate.py`. It already reads frames through robosense, unprocessed. Either hold the board by hand (`capture`), or let the head sweep across a fixed board (`sweep`, the method robot2's lens was done with). Then run `calibrate`.
- **Pass:**
    - Reprojection error ≤ 0.15 px (robot2's lens got 0.107 px).
    - Corners land in every cell of the coverage grid, including the frame's corners.
    - fx and fy agree within 0.5%.
    - A second, independent set of 25+ frames gives cx and cy within 3 px of the first.
- **Writes:** `CAMERA_INTRINSICS_LOCAL` in the robot's `config_local.py`: the `fx`..`vfov_deg` and `lens` keys `calibrate` prints. They replace the `CAMERA_INTRINSICS_BY_MODEL` entry's keys for this robot only, so robot2's OV9281 values stay as they are.

## Step 2: Check where the camera and the 8×8 point relative to their boards

Step 2 checks whether the camera's optical centre and the 8×8's middle both point straight out of their boards. It settles which explanation is true. On robot1, Steps 1 and 6 answered it without this step: after the lens calibration the camera and the 8×8 still differ by about 2.5° left/right and 2.4° up/down, so the 8×8's optics aim off its board. Run it only when that question is open again.

- **Setup:** a plain, flat wall about 24 in from the lens, head at home, room lights on.
    - Square the camera board to the wall: wall to left edge and wall to right edge equal within 0.5 mm. Across the board's roughly 38 mm, that's about 0.75°.
    - Put a small dark mark on the wall directly in front of the lens, placed with a square held against the board.
- **Read, with `robot.service` running:**
    - The mark's position in one camera frame, corrected with Step 1's values, compared with the optical centre.
    - The 8×8's left and right columns on the same wall.
- **Tool:** a short script that reads one frame and one 8×8 frame. To write.

| Mark lands | 8×8 left vs right columns | Meaning | Then |
| --- | --- | --- | --- |
| At the optical centre, ±10 px (≈1°) | Equal | Both point straight out; the 5.5° came from the borrowed calibration | Continue |
| At the optical centre | Differ by about 7% (≈40 mm at 24 in) | The 8×8's optics aim off its board | Continue; Step 6 measures the offset |
| Away from the optical centre | Either | The camera's sensor or lens isn't square to its board | Steps 4–5 measure the camera's direction directly; never assume its board's direction |

## Step 3: Mark the robot's straight-ahead line

Step 3 fixes the robot's straight-ahead line on a wall. Every head angle from here on is measured against it.

- **Setup:** check the wall is flat with a straightedge and plumb with a spirit level. Square the robot to it by its chassis: both tread fronts the same distance from the wall. By hand this repeats to about 0.5–1° after the robot is moved, and that sets how well pan zero can be known.
- **Mark:** on the wall, the robot's centreline, found by measuring from both tread outer edges. Put one mark at lens height and one at the 8×8's height.
- **Level:** a spirit level on the floor beside the robot, front-to-back and side-to-side, within 0.5° of level. The robot itself may sit tilted on a level floor; that is part of its geometry, so don't shim it. Step 5 measures the head against the floor with the robot as it sits. The IMU sits on a shelf that isn't square to the chassis, so its tilt reading is not used.
- **Pass:** square the robot twice from scratch. The camera's yaw against the wall (from the board, as in Step 4) agrees within 0.5° between the two. Where the robot sits sideways doesn't affect pan; the centreline mark only checks the lens's left/right offset (Step 0).
- **Tool:** tape and a square.

## Steps 4–5: Measure pan and tilt with the camera

The camera becomes the head's reference for how pan and tilt move it. After Step 1 it resolves about 0.1° per pixel; the 8×8 resolves 5.9° per zone.

**Step 4: pan.** Set the robot up as in Step 3 at 24 in. Tape a 9×6-inner-corner board (1 in squares) flat on the wall at lens height, with more boards to either side so one is in view across the whole sweep.

- **Sweep:** pan across ±30° in 1° steps, always in the same direction, three times. The pan servo lands up to about 0.45° apart depending on which side it comes from, so a sweep that reverses mixes two calibrations.
- **Read:** at each step, the camera's yaw against the wall from the board's plane (`cv2.solvePnP` with Step 1's lens). The board's angle doesn't depend on where the robot sits sideways, only on how square it is.
- **Fit:** camera yaw = gain × (pan − zero). The camera's position from each board pose traces a circle around the pan axis; its radius is the pan axis to lens distance.
- **Outputs:**
    - `CAMERA_PAN_YAW_TABLE` in the robot's `config_local.py`: camera yaw (degrees CCW from straight ahead) at every 1° pan servo step, the mean of one rising and one falling set of sweeps. A pan servo's 1° steps move the head unevenly (0.1–2°) but repeatably, so a table, not a gain. `CAM_STRAIGHT_PAN_DEG` is derived from it.
    - Pan axis to lens distance.
- **Pass:** fit residual ≤ 0.3°. The three sweeps agree on the zero within 0.3°.

**Step 5: tilt.** Same setup, robot as it sits on the level floor. The board on the plumb wall gives the camera's pitch against level; floor marks at tape-measured distances cover steep tilts.

- **Sweep:** tilt in 1° steps across the range that keeps the board in view, three times rising and three times falling.
- **Outputs:** `CAMERA_TILT_ELEVATION_TABLE` in the robot's `config_local.py`: camera elevation (degrees above level, the robot's own sit tilt included) at every 1° tilt servo step, the mean of both directions. Past the table's ends the code follows the shape of the 8×8's `VL53L5CX_TILT_ELEVATION_TABLE`. Tilt axis to lens distance.
- **Pass:** fit residual ≤ 0.3°. Floor marks project to their tape distance within 3%.

**Tool:** the sweeps and the board-pose analysis are scripts for now, not in the repo.

**Pan in the code:** with a `CAMERA_PAN_YAW_TABLE`, `mapping/head_geometry` reads the camera's direction off the table and the 8×8's follows from it (camera minus `VL53L5CX_CAM_YAW_DEG`), so reseating the 8×8 no longer moves AprilTag bearings. Without a table, both come from the 8×8's `VL53L5CX_PAN_ZERO_DEG` and `VL53L5CX_PAN_GAIN`. For tilt, a `CAMERA_TILT_ELEVATION_TABLE` gives the camera's elevation to everything that projects camera pixels, and the 8×8's elevation is the camera's plus `VL53L5CX_CAM_PITCH_DEG` (Step 6). Without one, both come from the 8×8's `VL53L5CX_TILT_ELEVATION_TABLE`.

## Steps 6–7: Measure the 8×8 against the camera, then check its ranges

The 8×8 is measured last, against the calibrated camera. Its offsets then add to the camera's pan and tilt, not the other way round.

**Step 6: the 8×8's direction and zone size.**

- **Left/right:** post sweeps at 24 in and 48 in (`tof_cam_edge_cal.py capture` and `analyze`). These give `VL53L5CX_CAM_YAW_DEG` and `VL53L5CX_ZONE_FOV_H_DEG`.
- **Up/down:** a tilt sweep over a horizontal edge (`capture-tilt` and `analyze-tilt`). This gives `VL53L5CX_CAM_PITCH_DEG` and `VL53L5CX_ZONE_FOV_V_DEG`.
- **Pass:** the two distances agree within 0.3° on direction and 0.05° on zone size. If Step 2 found the 8×8 pointing straight out of its board, the left/right offset comes out within ±0.5°.

**Step 7: the 8×8's ranges.**

- **Flat wall:** at a tape-measured distance (`check-wall`).
- **Box:** at a tape-measured spot (`check-box`).
- **Head sweeps on a wall:** `capture-wall` and `analyze-wall`. They used to set the head's pan and tilt values; now they only cross-check Steps 4–5.
- **Pass:** against the 2026-09-24 reference results in [`HEAD_CALIBRATION.md`](HEAD_CALIBRATION.md).

## Step 8: Check the whole chain end to end

The calibration is done only when the robot's own outputs match tape-measured truth. These targets are proposed; adjust them before the first run.

1. **AprilTag at a known spot:** a tag on a wall at a tape-measured position, the robot at a tape-measured pose. The observed tag bearing is within 1° and its range within 3%, at pan −30°, 0° and +30°.
2. **Video overlay:** the 8×8 zones on the overlay sit on the post at home pan and at ±20°.
3. **Explore mapping in a room:** start a fresh map (`robo map --save <name>` first, then `robo map --clear`) and run `robo explore`. The walls come out as clean lines and tags land on the walls (or objects) they're mounted on. Explore marks a tag only with the camera centred on it; a tag it sees while the head pans during a look-around, it goes to after the look-around and marks then.
4. **Optional, the behaviours that use tags:** localise and dock, run live and watched.

## Tools, results and rework triggers

Three tools are not in the repo: the Step 2 reader, the Steps 4–5 analysis and the Step 8 tag check. robot1's Steps 4–5 and 8 ran on one-off scripts. Everything else runs today.

| Step | Tool | State |
| --- | --- | --- |
| 0, 3 | Tape, calipers, square | Ready |
| 1 | `tools/lens_calibrate.py` | Ready; reads through robosense |
| 2 | One-frame mark + 8×8 reader | To write |
| 4–5 | Camera-based pan/tilt analysis | To write; captures can reuse `tof_cam_edge_cal` sweeps |
| 6–7 | `tools/tof_cam_edge_cal.py` | Ported to robosense 2026-12-09; live capture and analysis checked |
| 8 | Tag-at-known-pose check | To write |

**Results:** every value goes in robot1's `config_local.py` with its date and capture folder. Captures stay under `maps/` on the robot, which is not in git.

**Rework triggers:**

- Camera reseated, refocused or swapped, or its capture size changed → Step 1.
- 8×8 reseated or swapped → Step 6.
- Servo swapped or trim changed → Step 4.
- Head remounted on the chassis → Step 3.

