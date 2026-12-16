# GOTO_PATH_PLAN.md — curved multi-waypoint routes + visual final approach for `robo goto`

Status (updated 2026-10-14): **COMPLETE, archived to `Documentation/plan-archive/` 2026-10-14.** Merged to main 2026-09-23 (`ac49eb3`), running live on
robot1, and every §5 validation step is done: the 12→14 run, arc calibration (with an arc bias fix,
§8) and the mid-arc / mid-final-approach STOP test. Live tuning since landing is in §8. The
map-quality follow-ups moved to `Documentation/TODO.md`; nothing open remains in this plan. Constants not named in §8 are
still unmeasured starting guesses.

---

## 1. The failure this starts from (2026-09-22, `robo goto 14` from tag 12)

The planned-route overlay was a single straight line from tag 12 (upper room) to tag 14 (lower room) through the
wall between them. A\* never ran: the line came from `_direct_approach_to_standoff`, the "turn toward the goal and
drive" fallback that fires whenever `plan_path` fails for any reason other than "unknown tag / no map". The log read
`no route (goal_in_obstacle)` -> `direct approach: segment failed (stopped_for_safety)` -> `exceeded max replans`.

Replaying the planner offline against that session's `maps/current/map.npz` found two independent root causes, each
fatal on its own:

1. **Goal in obstacle, for most tags.** `standoff_goal_cell` projects the goal `PLAN_GOAL_STANDOFF_CM` (30cm then, 45cm since 2026-10-08) out
   from the wall-mounted tag, but obstacle inflation (`PLAN_INFLATION_CM`, 17.4cm = 4 cells) plus the wall's own
   thickness puts that cell inside the inflated wall for tags 12, 14 and 15. `astar` rejects a blocked goal outright;
   unlike the start cell, the goal cell was never repaired.
2. **The doorway between the rooms is sealed by speckle.** Isolated single-vote "occupied" cells (raycast noise near
   clutter) cross the only doorway, and any one of them, once inflated, closes it, even though the robot drove through
   it earlier. Treating occupied clusters under 10 cells as non-blocking lets A\* find the route.

The fallback then made it worse: it drove at a real wall, safety-stopped, and each hazard sweep added occupied cells,
flipping the failure to `start_in_obstacle` for the rest of the session.

## 2. Goals

1. `robo goto` plans a real multi-waypoint route around walls whenever one exists in the map, and
   never falls back to driving a straight line through a known wall.
2. The route is driven as **straight lines joined by smooth arcs**, not "stop, spin, drive" at
   every corner. In-place spins remain only where an arc does not fit (sharp turns, tight
   clearance, turning around at the start).
3. When the target tag is actually in view and close, a **vision-guided final approach** takes
   over the last leg. It drives to the standoff point in front of the tag, square to the tag's
   face, closed-loop on what the camera sees instead of dead reckoning.
4. Every existing safety property is preserved. All forward motion runs `safety=True` through the
   same controller gates. Every loop is bounded (replans, time, distance, rounds per attempt).
   `robo stop` aborts from any step.

Non-goals for this pass: changes to explore's planner behavior, and any changes to the
controller/primitive layer itself.

## 3. Design

### 3.1 Planner: route costmap (`mapping/planner.py`, pure, additive)

`plan_path`/`build_costmap` stay **byte-for-byte unchanged**, because explore (`mapping/frontier.py`)
depends on them. Goto moves to a new, richer entry point:

- **`build_route_costmap(grid, cell_cm, ...)` → `RouteCostmap`**:
  - `obstacles`: occupied cells that belong to an 8-connected cluster of at least
    `GOTO_PLAN_SPECKLE_MIN_CELLS` cells. These are the real walls and furniture.
  - `blocked` (hard): `obstacles` (plus unknown, per D-16) inflated by `PLAN_INFLATION_CM`. This is
    the same hard constraint as today, minus the speckle.
  - `cost` (soft, per cell, added to the step cost):
    - `GOTO_PLAN_SPECKLE_COST` over the inflated footprint of the *small* clusters. A\* can cross
      speckle, but only when no clean route exists. A small, real obstacle (a chair leg) is
      therefore still avoided whenever possible, and a safety stop's hazard-sweep marks keep
      pushing replans away from it.
    - A **clearance cost** that ramps from 0 (≥ `GOTO_PLAN_CLEARANCE_CM` beyond the inflation
      margin) to `GOTO_PLAN_CLEARANCE_COST` (at the inflation edge). It comes from a Euclidean
      distance transform. Routes get centered in corridors and doorways instead of hugging the
      inflation boundary, which is also what leaves room for arcs at the corners.
- **`astar(..., cell_cost=None)`**: optional weighted step cost `step * (1 + cost[neighbor])`.
  With `cell_cost=None` it behaves exactly as before, and the octile heuristic stays admissible.
- **`simplify_path_clearance(...)`**: clearance-aware string-pulling. A shortcut is accepted only if
  it is hard-free *and* never tighter than the raw A\* stretch it replaces (capped at the comfort
  clearance). Plain `simplify_path` pulls routes back against walls. A "never cross a soft cell"
  mask, tried first, left 10cm zig-zags through the speckled doorway.
- **Mixed-evidence and hole cells.** Observed-but-ambiguous cells (0.45 < p < 0.85) and small
  never-seen clusters (≤ `GOTO_PLAN_UNKNOWN_HOLE_MAX_CELLS`) inside observed space are soft, like
  speckle. Only large never-observed regions stay hard (D-16).
- **`free_standoff_goal_cell(blocked, tag, ...)`**: walks outward along the tag's face normal from
  `PLAN_GOAL_STANDOFF_CM` to `GOTO_GOAL_STANDOFF_MAX_CM` and returns the first unblocked cell. If
  nothing along the normal is free, it falls back to the nearest free cell around the nominal
  standoff (same ring search as `repair_start_cell`). **Root-cause fix #1.** The visual final
  approach (3.4) closes the remaining distance to the nominal `PLAN_GOAL_STANDOFF_CM` standoff.
- **`plan_route(...)`**: start repair → weighted A\* → clearance-aware simplify. Returns `PlanResult`,
  like `plan_path`.

### 3.2 Path smoothing: lines + arcs (`mapping/path_smoothing.py`, new, pure)

Input: the robot pose `(x, y, θ)` plus the remaining simplified waypoints. Output: an ordered list
of primitives:

- `Spin(turn_ccw_deg)`: in-place.
- `Line(start, end)`: straight.
- `Arc(center, radius, start, end, sweep_ccw_deg)`: constant radius, tangent to its neighbors.

Construction:

1. **Start maneuver.** If the heading error to the first leg is at most
   `GOTO_START_ARC_MAX_TURN_DEG`, use a Dubins-style *CS* (curve-then-straight) turn: an arc tangent
   to the current heading, followed by the tangent line to the first waypoint. Otherwise spin in
   place first. A stopped robot pivoting on the spot to reverse direction is the right call, and an
   arc that large would sweep a lot of floor.
2. **Corner fillets.** At each interior waypoint with turn angle φ, put a circular fillet of radius
   `r` tangent to both legs. The tangent distance is `d = r·tan(|φ|/2)`, capped so fillets never
   consume more than half of a shared leg. `r` is the largest value in
   `[GOTO_ARC_MIN_RADIUS_CM, GOTO_ARC_MAX_RADIUS_CM]` that fits the legs, and its sampled centerline
   must stay off `blocked`. If the check fails, `r` shrinks geometrically down to the minimum.
   Corners sharper than `GOTO_ARC_MAX_CORNER_TURN_DEG`, or with no valid radius, keep a spin at the
   vertex.
3. **Sampling** the result densely for the web map overlay, so the displayed path shows the curves
   the robot will actually drive.

**Arc → motor command.** `navigation.robotArcDistance(outer_inches, turn_bias, safety=True)`
already exists. It is encoder-terminated on the outer track, forward-gated by the same
proximity/overhead checks as `robotDriveDistance` when `safety=True`, and emits a greppable
`ARCCONSIST` line. For radius `r` and effective track width `W`:
`outer = |sweep|·(r + W/2)`, `|bias| = (r − W/2)/(r + W/2)`, sign `+` for a right (CW) turn and `−`
for a left one. `W` is `GOTO_ARC_EFFECTIVE_TRACK_WIDTH_CM`.

⚠️ **This is the least-known number in the plan.** The physical track width is 15.24cm. The spin
calibration implies about 17.9cm at a pure pivot. The escape arc's measured 4.8°/in at bias 0.05
implies about 29cm near a one-track pivot. Skid-steer slip depends strongly on bias. The default of
20cm is a guess for the gentle biases these radii produce (about 0.5–0.8), and it is exactly what
the live validation in §5 must calibrate. The design does **not depend on it being right**, because
of the receding-horizon execution below.

### 3.3 Execution: receding horizon (`behaviors/goto.py`)

One primitive per `run_goto_mode` tick. Every tick re-smooths from the **current fused pose**
through the remaining waypoints and executes only the first primitive. Arc-geometry error, slip and
drift never accumulate against a stale plan. The next tick simply starts from wherever the robot
actually is. (A tick is one blocking primitive, so this costs nothing extra.)

- A `Line` is driven straight, capped at `GOTO_SEGMENT_MAX_HOP_CM`, the same reason explore caps its
  hops: frequent checkpoints for tag fixes and the final-approach check.
- An `Arc` is driven with `robotArcDistance(..., safety=True)`. After it completes, the planned and
  measured heading change are logged (`goto: arc ... planned_deg= measured_deg=`), which gives the
  calibration data for `W` without a dedicated calibration run.
- Waypoints are consumed when the fillet arc at that vertex completes, or when the pose comes
  within `GOTO_WAYPOINT_REACHED_CM` of it.
- Heading drift too small to spin for is absorbed by the next tick's CS start arc rather than
  ignored. (As built: errors under `GOTO_START_STRAIGHT_TOL_DEG` are driven straight; see §7 and §8.)
- Failure handling is **unchanged**. A safety stop syncs pose, runs the hazard sweep, clears the
  route and counts a replan against `GOTO_MAX_REPLANS`. `GOTO_MAX_SEC`/`GOTO_MAX_PATH_LENGTH_IN`
  still bound the session, and arcs count their outer-track distance toward the latter.

### 3.4 Final-leg visual override (`behaviors/goto.py`)

After every successful primitive, if the pose is within `GOTO_FINAL_APPROACH_ENTER_RANGE_CM` of
the target tag, goto peeks at the camera's latest tag frame (pan at home, no sweep, cheap). If the
**target** tag id is in that frame, it hands off to `_visual_final_approach`:

1. Sample the tag with `_sample_tag_observation(expected_tag_id=target)`, which gives range,
   bearing and face-normal bearing. Re-acquire with the existing narrow pan search if it drops out.
2. Compute the standoff point in the **robot frame**: `PLAN_GOAL_STANDOFF_CM` out from the tag
   along its measured face normal. If the normal is missing or implausible (pointing more than 75°
   away from the robot), use the robot→tag line instead.
3. Drive toward that point with one arc that is tangent to the current heading and passes through
   it (radius `d²/(2·lateral)`). Each step is capped at `GOTO_FINAL_APPROACH_MAX_STEP_CM`. If the
   arc would be tighter than `GOTO_ARC_MIN_RADIUS_CM`, spin and drive straight instead. It runs at
   `GOTO_FINAL_APPROACH_SPEED` with `safety=True`.
4. Re-sample and repeat, up to `GOTO_FINAL_APPROACH_MAX_ROUNDS`. It is done when the range is
   within `GOTO_FINAL_APPROACH_RANGE_TOL_CM` of the standoff and the bearing is centered. A final
   re-aim spin squares up on the tag.
5. On success, apply a tag pose fix (close and centered, so the best fix the robot will get),
   announce arrival, and end the session.
6. On failure (tag lost after re-acquire, safety stop, rounds exhausted), log it and return to the
   map-based route. Final approach is attempted at most `GOTO_FINAL_APPROACH_MAX_ATTEMPTS` times per
   session, so it can never loop.

This does **not** reuse `_approach_known_tag`. That function drives to `RELOC_FIX_APPROACH_TARGET_CM`
(70cm) with no notion of approach direction or standoff. The new routine shares its sampling and
reacquire helpers instead.

### 3.5 Direct-approach fallback: gated, not removed (`behaviors/goto.py`)

The straight-line fallback from 2026-09-10 (an operator directive for a tight start where A\* can't
plan) is kept, but it is now **only allowed when the straight line from the robot to the standoff
crosses no `obstacles` cell** (real, non-speckle occupied cells, uninflated). Otherwise goto reports
"I could not find a path there" and stops. With a wall in between, that is the honest answer, and
it is exactly the case in the screenshot.

## 4. Safety / bounds review

- **What bounds total displacement:** unchanged. `GOTO_MAX_PATH_LENGTH_IN` (now also counting arc
  outer-track distance), `GOTO_MAX_SEC` and `GOTO_MAX_REPLANS`. Final approach adds at most
  `GOTO_FINAL_APPROACH_MAX_ATTEMPTS × GOTO_FINAL_APPROACH_MAX_ROUNDS` bounded steps of at most
  `GOTO_FINAL_APPROACH_MAX_STEP_CM` each, counted toward the same distance bound.
- **Forward-only:** every new motion is a forward drive/arc with `safety=True`, or an in-place
  spin. No new reverse motion. Reverse has no sensor coverage.
- **Speckle relaxation widens what the planner will attempt, not what the robot will hit.** The
  live proximity/overhead gates are untouched, and a safety stop still marks the obstacle and
  replans.
- **Kill switches:** `GOTO_ARC_ENABLE=False` reverts execution to spin+line at every vertex, with
  the planner fixes kept. `GOTO_FINAL_APPROACH_ENABLE=False` disables the visual override.
  `GOTO_PLAN_SPECKLE_MIN_CELLS=1` restores the old strict "every occupied cell blocks" behavior.

## 5. Validation plan (operator-run)

Order: static → FIFO → live motion. Status as of 2026-10-14.

1. **DONE: offline simulation (by the agent, see §7).** `python tools/goto_sim.py --map <dir with
   map.npz> --out <dir>` reruns it on any saved map; copy `maps/current/map.npz` off the robot first.
2. **DONE: deploy and first live runs.** Merged and running on robot1; live runs drove the §8 tuning.
3. **DONE 2026-10-14: arc calibration.** Measured with deliberate `robo arc` runs instead of goto's
   logs, after fixing the arc's CW bias error; see §8. `GOTO_ARC_EFFECTIVE_TRACK_WIDTH_CM` = 19.5
   (hardwood).
4. **DONE: `robo goto 14` from tag 12**, the original failure, run live by the operator.
5. **DONE 2026-10-14: stop test.** `robo stop` during a goto corner arc (r=80cm, 26° of 40° done) and
   during final-approach round 1: both arcs canceled (`operator-stop`, 1.0ms / 5.5ms), sessions ended.
6. **DONE 2026-10-14: unit tests.** `test/test_arc_inner_trim.py` pins the arc trim; STOP during
   `arc_distance` was already covered by `test/test_operator_stop.py`.

## 6. Open questions / follow-ups

- The **effective track width** for arcs: DONE 2026-10-14, one constant fits (see §8). Rug not
  measured.

The map-quality follow-ups (speckle source, clearing the robot's own driven footprint) moved to
`Documentation/TODO.md` 2026-10-14; they are mapping work, not goto work.

## 7. Implementation status + simulation results (2026-09-22/23, merged to main as `ac49eb3`)

Implemented as designed above, plus these changes that **simulation forced**
(`tools/goto_sim.py`, which drives the real `run_goto_mode` against a simulated robot; see its
docstring for the noise model):

| Found in simulation | Fix |
|---|---|
| A start-heading error below the ~6° spin deadband produced a no-op spin forever, or a 3cm "creep" CS arc every tick | Start errors under `SPIN_COAST_COMP_DEG` are driven straight (`start_straight_tol_deg`). Decoupled 2026-10-08 into `GOTO_START_STRAIGHT_TOL_DEG`, see §8 |
| That uncorrected residual then slid the robot sideways into a hallway wall on long legs (it kept re-aiming at a waypoint 8m away) | Cross-track rejoin: more than `GOTO_CROSS_TRACK_TOL_CM` off the planned leg → steer back to a look-ahead point on it |
| After a safety stop, the replan's forward CS arc swept straight back into the obstacle | The first move after a safety stop pivots in place (`pivot_start`) |
| When the planner repaired a blocked start cell, goto dropped it and drove the next leg straight from the blocked pose | A repaired start cell is kept as the first waypoint |
| Five identical replans into a door jamb the hazard sweep hadn't marked | Goto keeps a small virtual obstacle ahead of each stop point (`GOTO_STOP_MARK_*`) and replans without them only if they seal every route |
| A tight arc in the last 50cm swung the camera off the tag, ending the final approach at 4cm from the goal as a "failure" | Inside `GOTO_FINAL_APPROACH_PIVOT_CM`: pivot, drive straight, pivot to face |
| Robot already at the tag (inside the wall's inflation) → "no route" → failure | Within `GOTO_ARRIVED_NEAR_STANDOFF_CM` of the nominal standoff counts as arrived |
| A near-collinear waypoint passed mid-hop was never "reached", so the next tick turned around for it | Waypoints also count as reached once passed along their leg |
| A 100°/80cm start arc after an en-route fix swept a ~1.4m loop | `GOTO_START_ARC_MAX_TURN_DEG` 100 → 60 (larger errors pivot) |
| A drive could start after a stop request | Abort is checked before every primitive, not only after |

Tried and **reverted** (neutral in simulation, so not worth a new motion behavior): pivoting 25°
away from the side the safety gate reported before replanning.

**Operator decision 2026-09-22:** don't bend the planner around one noisy map. The thinner
unknown-space inflation that reopened the 2026-09-22 doorway is kept only as a knob
(`GOTO_PLAN_UNKNOWN_INFLATION_CM`, default = full robot radius). On the raw map, goto now
refuses 12→14 ("no route; straight line crosses a mapped obstacle") instead of driving through the
wall. With a cleaned copy of that map (speckle removed, small unobserved holes in free space
filled), every tag pair plans. **Remap the doorway area before live-testing 12↔14.**

Results (10 seeds per ordered tag pair, default noise model, 10cm/3° starting error):

| Map | Arrived | Notes |
|---|---|---|
| robot1 (cleaned copy of the 2026-09-22 map), 12 pairs | 108/120 | every failure is 12/13/15↔14 through the narrow doorway |
| synthetic 4-room house, 30 pairs | 268/300 | failures are drift into 70–80cm doorways |
| synthetic hallway + 2 rooms, 20 pairs | 171/200 | same |
| well-calibrated odometry (`--noise 0.5`), house + hall | 249/250 | |

Every simulated failure ends bounded, in "I could not get there" (replans exhausted) or an honest
"no route". The simulator produced no path through a wall and no runaway. Arrivals that used the
visual final approach land within a few cm and a few degrees of the nominal standoff. Tag 15 sits
in clutter with no simulated line of sight, so arrivals there are map-only (about 20–45cm).

**What simulation cannot tell us:** the real arc slip (`GOTO_ARC_EFFECTIVE_TRACK_WIDTH_CM`,
simulated as 24cm true vs 20cm assumed), the real dead-reckoning drift through doorways (the
dominant failure mode above), and the real camera FOV/range/normal quality in the final approach.
§5's live steps are what settle those.

## 8. After landing: undocumented behavior and live tuning (to 2026-10-14)

**In the original merge (`ac49eb3`) but not described in §3:**

- **Replan on a tag fix.** A pose fix from any known tag that moves the pose at least
  `GOTO_REPLAN_ON_FIX_MIN_CM` or `GOTO_REPLAN_ON_FIX_MIN_DEG` discards the route and replans from the
  corrected pose. This does not count against `GOTO_MAX_REPLANS`.
- **Short arcs become chords.** Arcs shorter than `GOTO_ARC_MIN_EXEC_CM` are driven as a straight line.
- **Final-approach gates.** Goto only peeks for the target tag when its expected bearing is within
  `GOTO_FINAL_APPROACH_PEEK_FOV_DEG` of dead ahead. During the approach, a tag more than
  `GOTO_FINAL_APPROACH_RECENTER_DEG` off-center is re-centered with a spin before the next step.

**Live tuning and additions (2026-10-08, see engineering notes):**

- **`PLAN_GOAL_STANDOFF_CM` 30 → 45.** The standoff is measured from the spin center, and the lens
  is 12.7cm ahead of it. At 30cm the tag overfilled the camera view and the final approach lost it
  ("no usable tag samples"). 45cm leaves the camera about 32cm from the tag.
- **Start-straight tolerance decoupled from the spin deadband.** `SPIN_COAST_COMP_DEG` went 6 → 1
  (small spins now land within a few degrees), so the old coupling made goto plan 3-10cm start arcs
  the floor under-delivers, replanned every tick. `GOTO_START_STRAIGHT_TOL_DEG` = 6 is now its own
  setting.
- **Skipping small spins.** A leg's first spin under `GOTO_SKIP_SPIN_MAX_DEG` (20 → 8) is skipped
  when the line after it is at most `GOTO_SKIP_SPIN_SHORT_LEG_CM`, or when it would reverse the
  previous spin (ping-pong).
- **Slip-recovery goto** (`behaviors/slip_recovery.py`, `GOTO_RECOVERY_*`). After a detected wheel slip,
  goto drives to the mapped tag nearest the last trusted position. It snaps the guessed start onto
  known-free space and repeats the tag search every `GOTO_RECOVERY_RELOCALIZE_EVERY_IN` until a fix
  lands. It only fires when the slip monitor is on, and `VIO_SLIP_MONITOR_ENABLE` is currently off
  (false positives; see `Documentation/plan-archive/VIO_PLAN.md`). Removed with slip detection 2026-11-04.

**Arc calibration and the arc bias fix (2026-10-14, hardwood):**

- Goto's own `goto: arc` logs (53 arcs, 09-30 and 10-08) fitted an effective track width of ~37cm,
  with CW much worse than CCW. Deliberate `robo arc 24 ±b` runs at b = 0.2/0.4/0.6/0.8 showed why:
  the arc set the inner track to bias × the outer duty and never checked it, and on CW arcs the inner
  track ran fast (0.50/0.73/0.91 for 0.4/0.6/0.8), so CW arcs under-turned up to 2×. The geometry
  itself was fine (~19cm from the distances the tracks actually travelled).
- Fix in `navigation/controller.py::_handle_arc_distance`: the inner duty is trimmed by
  `ARC_INNER_TRIM_KP_PER_IN` × (inner distance − |bias| × outer distance), outside the launch phase
  (`ARC_INNER_TRIM_ENABLE` is the kill switch). Every arc user benefits, including the corner escape.
  `ARCCONSIST` now logs `inner_ratio`.
- With the trim: travelled inner/outer ratio within ~1.5% of commanded in both directions, CW and CCW
  turns match, and 29 arcs fit 19.3 ± 0.6cm (CW 19.5, CCW 19.1). `GOTO_ARC_EFFECTIVE_TRACK_WIDTH_CM`
  20.0 → 19.5.
