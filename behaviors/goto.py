# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Waypoint-following navigation to a known AprilTag. NAV_MAP_UPGRADE_PLAN.md Workstream E.

`robo goto <tag_id>`: plans an A* route (mapping/planner.py, shared with Workstream D) from the
robot's current pose to a standoff position in front of the target tag, then drives it
segment-by-segment with the same blocking `navigation.robotSpin`/`robotDriveDistance` primitives
Workstream D's `behaviors/explore.py` already uses -- see that module's docstring for why (every
per-primitive safety gate stays armed, no divergent continuous-steering path). Waypoint geometry
is shared through `mapping.planner.segment_to_waypoint`; hazard sweeps share
`mapping.sweep.run_hazard_sweep`. Recovery policy stays behavior-specific.

**Reuses, rather than rebuilds, three pieces already shipped for Workstream B/D:**
- `behaviors.localize.localize_before_roaming`, best-effort (plan item 3) -- identical risk to
  `robo map`/`robo explore` resuming a persisted map (§5.1/D-8), and now the identical stance too
  (see 2026-09-17 note below): try it, but never refuse to attempt the route over it failing.
- `behaviors.localize.try_pose_fix_from_visible_tags`, called opportunistically after every
  successful segment (plan item 4) -- a fix from ANY known tag passed en route, not just the
  destination.
- `mapping.planner.plan_path`/`standoff_goal_cell`/`cell_to_world` (Workstream C) for the route
  itself -- goal is the target tag's position projected `PLAN_GOAL_STANDOFF_CM` out along its own
  stored heading, not the tag's own (wall-mounted) position.

**2026-09-17, operator directive: a missing/out-of-range tag at startup must NEVER refuse to
attempt the route.** This used to be a hard precondition -- `localize_before_roaming` failing
stopped the whole session outright ("I could not find a known tag"), even though the destination
tag itself is already known from the persisted map and dead-reckoning from the robot's last saved
pose is exactly the same bet `robo explore` already makes with no known tag in view at all. Now
best-effort, one-shot, same shape as explore's own 2026-09-10 fix: try the in-place search; if it
finds a tag, fix pose and log "Localized" same as before; if not, log and proceed anyway on
whatever pose is already in `mapper.pose`. The existing opportunistic
`try_pose_fix_from_visible_tags` call after every segment below is what keeps this honest as the
drive continues -- any known tag glimpsed en route still pauses (via `_approach_known_tag`'s
bounded drive, only when the tag is too far/off-center to trust immediately) to correct the fix
before the next segment resumes, exactly the "spot a tag mid-route, correct, keep going" behavior
this never needed a search to provide.

**2026-09-22 rework (Documentation/plan-archive/GOTO_PATH_PLAN.md -- read it before changing the route logic).** The
operator's `robo goto 14` drew a straight line through a wall: A* never ran (goal_in_obstacle for
most wall-mounted tags; the only doorway sealed by speckle), so the direct-approach fallback
drove at the wall. Now:
- planning uses `mapping.planner.build_route_costmap`/`plan_route` (speckle + mixed-evidence
  cells soft, clearance-weighted A*, goal walked out along the tag normal to a free cell);
- execution is receding-horizon: every tick re-smooths the remaining waypoints from the CURRENT
  fused pose into lines + arcs (`mapping.path_smoothing`) and runs only the first primitive
  (`robotArcDistance(..., safety=True)` for arcs), with cross-track rejoin for sub-deadband drift;
- an en-route tag fix that moves the pose replans A* from the corrected pose;
- a visual final approach (`_run_final_approach`) takes over the last leg once the TARGET tag is
  actually in camera view -- a purpose-built routine, not `followAprilTag` (whose per-tick,
  global-state call shape doesn't fit here) nor `_approach_known_tag` (no standoff/normal notion);
- the direct-approach fallback only runs when the straight line crosses no mapped obstacle.
Behaviour validated only in the offline simulator (`tools/goto_sim.py`), not on hardware.

**Direct-approach fallback, added 2026-09-10 after live testing (operator directive).** A* can
refuse to plan AT ALL from a tight start position -- confirmed live: the robot's own cell reads
occupied after obstacle inflation, and `PLAN_START_REPAIR_MAX_CM`'s search radius finds no nearby
free cell, even though the destination is perfectly reachable. Rather than give up outright
whenever `plan_path` itself fails (not when the tag/map is simply unknown -- that has nowhere to
fall back to), `_direct_approach_to_standoff` turns toward the standoff point and drives there
directly in bounded steps, re-evaluating distance every round. This bypasses the occupancy grid,
not the live safety gates -- `robotDriveDistance` still runs with `safety=True`, same as every
other segment, so a real obstacle in the way still stops it. A safety stop here also runs a
hazard sweep to mark the obstacle, same as the normal per-segment handling, so a later A* attempt
from wherever the robot ends up has a real chance to route around it.

**Obstacle handling is simpler than explore's, by design, because goto has exactly ONE
destination per session** (unlike explore's many candidate frontiers): a safety stop marks the
obstacle into the map and forces a full replan, bounded by a single `GOTO_MAX_REPLANS` session
counter rather than a per-target failure count. No corner-escape ladder invocation either --
unlike explore's per-target escalation, the plan's own text for this workstream describes the
whole obstacle strategy as "mark the obstacle into the map, replan from the current pose,
continue," and `GOTO_MAX_REPLANS` already bounds a segment that keeps failing. "I could not get
there" on exhaustion is the documented correct outcome, not a failure to tune away.

Hardware-validated (multiple live sessions since 2026-09-10, most recently 2026-09-16) --
`_segment_to_waypoint`'s world-frame bearing -> `robotSpin()` sign conversion is confirmed
correct, same convention explore.py uses.
"""

from __future__ import annotations

import math
from time import monotonic

import navigation
from behaviors.localize import (
    _reacquire_tag,
    _sample_tag_observation,
    en_route_fix_due,
    localize_before_roaming,
    try_pose_fix_from_visible_tags,
    wait_for_fresh_tags,
)
from config import (
    CAM_HOME_PAN_DEG,
    GOTO_ARC_EFFECTIVE_TRACK_WIDTH_CM,
    GOTO_ARC_MIN_EXEC_CM,
    GOTO_ARC_MIN_RADIUS_CM,
    GOTO_ARRIVED_NEAR_STANDOFF_CM,
    GOTO_DIRECT_FALLBACK_MAX_ROUNDS,
    GOTO_DIRECT_FALLBACK_MAX_STEP_CM,
    GOTO_FINAL_APPROACH_ENABLE,
    GOTO_FINAL_APPROACH_ENTER_RANGE_CM,
    GOTO_FINAL_APPROACH_MAX_ATTEMPTS,
    GOTO_FINAL_APPROACH_MAX_ROUNDS,
    GOTO_FINAL_APPROACH_MAX_STEP_CM,
    GOTO_FINAL_APPROACH_NORMAL_MAX_DEG,
    GOTO_FINAL_APPROACH_PEEK_FOV_DEG,
    GOTO_FINAL_APPROACH_PIVOT_CM,
    GOTO_FINAL_APPROACH_RANGE_TOL_CM,
    GOTO_FINAL_APPROACH_RECENTER_DEG,
    GOTO_FINAL_APPROACH_SPEED,
    GOTO_GOAL_STANDOFF_MAX_CM,
    GOTO_MAX_PATH_LENGTH_IN,
    GOTO_MAX_REPLANS,
    GOTO_MAX_SEC,
    GOTO_NO_PROGRESS_CM,
    GOTO_NO_PROGRESS_MAX_MOVES,
    GOTO_PLAN_CLEARANCE_CM,
    GOTO_PLAN_CLEARANCE_COST,
    GOTO_PLAN_SPECKLE_COST,
    GOTO_PLAN_SPECKLE_MIN_CELLS,
    GOTO_PLAN_UNKNOWN_HOLE_MAX_CELLS,
    GOTO_PLAN_UNKNOWN_INFLATION_CM,
    GOTO_REPLAN_ON_FIX_MIN_CM,
    GOTO_REPLAN_ON_FIX_MIN_DEG,
    GOTO_STANDOFF_ARRIVAL_TOLERANCE_CM,
    GOTO_STOP_MARK_AHEAD_CM,
    GOTO_STOP_MARK_RADIUS_CM,
    OWW_COMMAND_STOP,
    PLAN_GOAL_STANDOFF_CM,
    PLAN_START_REPAIR_MAX_CM,
    SCAN_CLEAR_SPIN_SPEED,
    SCAN_FORWARD_SPEED,
    STATE_DOCK,
    STATE_GOTO,
    STATE_IDLE,
)
from drivers.servo import servoJump
from drivers.tilt import TILT_STOP_REASON
from mapping.map2d import read_persisted_grid, read_persisted_tag_marks
from mapping.path_smoothing import (
    Spin,
    arc_drive_command,
    arc_from_heading,
    arc_through_point,
    sample_route,
)
from mapping.planner import (
    build_route_costmap,
    cell_to_world,
    free_standoff_goal_cell,
    line_crosses_obstacle,
    normalize_deg,
    plan_route,
    standoff_goal_cell,
    world_to_cell,
)
from mapping.planner import segment_to_waypoint as _segment_to_waypoint
from mapping.sweep import run_hazard_sweep as _hazard_sweep
from mapping.tag_map import camera_to_robot_observation
from navigation.route_follow import describe, execute_primitive, plan_next_primitive, pop_reached_waypoints
from navigation.runtime import apply_measured_motion_odometry, recover_from_tilt_stop
from robot_logging import get_logger
from robot_support import require_mode_hardware, speak_status
from vision.vision_proc import MODE_APRILTAG
from vision.vision_proxy import tags_as_objects

logger = get_logger("behaviors/goto")

_SAVE_EVERY_N_LOOPS = 25  # matches run_explore_mode's cadence


def new_goto_state(target_tag_id, *, battery_return=False, standoff_cm=None, standoff_max_cm=None, dock=False):
    """Fresh per-session state for `run_goto_mode`. `standoff_cm`/`standoff_max_cm` override the goal's distance out
    along the tag normal (default PLAN_GOAL_STANDOFF_CM to GOTO_GOAL_STANDOFF_MAX_CM). `dock` makes arrival hand off to
    the dock approach (STATE_DOCK) instead of announcing it, with no visual final approach: that steps toward the tag's
    standoff with arcs, which the dock rules forbid near the dock (Documentation/DOCKING.md)."""
    return {
        "target_tag_id": target_tag_id,
        "path": [],
        "replans": 0,
        "distance_in": 0.0,
        "session_start_ts": None,
        "localize_done": False,
        "battery_return": battery_return,
        "standoff_cm": PLAN_GOAL_STANDOFF_CM if standoff_cm is None else float(standoff_cm),
        "standoff_max_cm": GOTO_GOAL_STANDOFF_MAX_CM if standoff_max_cm is None else float(standoff_max_cm),
        "dock": dock,
    }


def _face_tag(mapper, target_tag_id: int, *, log_label: str) -> None:
    """Final in-place spin to square the chassis up facing the target tag, once goto has
    arrived at its standoff point.

    Every goto segment (A* or direct-approach) aims at the STANDOFF point -- the tag's own
    position projected PLAN_GOAL_STANDOFF_CM out along its stored heading -- never at the tag
    itself, so the heading goto arrives with is whatever the last segment happened to be aimed
    at, not necessarily pointed at the tag (operator finding 2026-09-15: "not facing the tag
    head on"). This is cosmetic polish on an already-successful arrival, not a new precision
    guarantee -- goto's own docstring already scopes it to room-scale, not centimetre, accuracy;
    this just also squares up the last few tens of degrees for free with the same dead-reckoning
    pose already in hand.

    Best-effort: a failed spin here does not undo the arrival or force a replan -- the robot is
    already at the standoff, only its heading is uncorrected.
    """
    known = read_persisted_tag_marks().get(target_tag_id)
    if known is None:
        return
    spin_deg, _ = _segment_to_waypoint(mapper.pose, known["x_cm"], known["y_cm"])
    spin_result = navigation.robotSpin(spin_deg)
    if navigation.abort_requested():
        return
    if not spin_result.ok:
        logger.warning("%s: face-tag spin failed (%s), leaving heading as-is", log_label, spin_result.status)


def _stop_and_clear_path(mapper) -> None:
    """navigation.allStop() + clearing the web map's planned-path overlay together. Every
    `navigation.allStop()` call in this module ends the goto session outright (none of them are
    followed by `return STATE_GOTO`), so pairing the two here means the map never keeps showing a
    stale route after goto has actually stopped, arrived, or given up."""
    mapper.set_current_path([])
    navigation.allStop()


def _after_safety_stop(label, result, mapper, imuReader, encoderTracker, sensorHub, servokit, servo_pan_channel):
    """Pose sync, then the tilt recovery (TILT_STOP_*: back off and turn away) for a tilt stop, or
    the hazard sweep for any other safety stop. The replan that follows starts from wherever this
    left the robot. A tilt stop at the retry cap has nothing pending: it ends goto through STOP."""
    _sync_pose_after_hazard(label, mapper, imuReader, encoderTracker, sensorHub)
    if str(getattr(result, "reason", "") or "") == TILT_STOP_REASON:
        recover_from_tilt_stop(
            label, mapper, imuReader, encoderTracker, sensorHub, None,
            backup_speed=SCAN_FORWARD_SPEED, turn_speed=SCAN_CLEAR_SPIN_SPEED,
        )
        return
    _hazard_sweep(mapper, servokit, sensorHub, servo_pan_channel)


def _sync_pose_after_hazard(label, mapper, imuReader, encoderTracker, sensorHub) -> None:
    """Force an immediate, synchronous pose sync right after a safety-stop, before anything
    (a replan, a hazard sweep) reads `mapper.pose` again.

    Operator finding 2026-09-16: goto's obstacle handling was, by design, simpler than explore's
    (see this module's docstring) -- but explore's corner-escape ladder (navigation/escape.py::
    _apply_odometry) and robo map's own stuck/hazard recovery (navigation/runtime.py) both force
    exactly this kind of sync around a hazard-triggered stop, and goto never did. The background
    MappingWorker thread updates `mapper.pose` continuously on its own, but only on its own ~50Hz
    cadence -- a decision made immediately after a safety stop could still be reading a pose that
    hasn't caught up to the very last few ticks of real motion yet. Same call shape as escape.py's
    identical helper, including its reasoning for passing NO fallback (fallback_inches=0.0,
    fallback_heading_deg=0.0): the background thread already owns the real fused odometry for
    this same motion, so a nonzero fallback here would risk double-counting whatever it already
    applied, not filling a gap.
    """
    try:
        apply_measured_motion_odometry(
            label, mapper, imuReader, encoderTracker, sensorHub=sensorHub,
            fallback_inches=0.0, fallback_heading_deg=0.0,
        )
    except Exception as err:
        logger.error("%s: pose sync after hazard failed: %s", label, err)


def _with_stop_marks(grid, stop_marks, to_cell, cell_cm):
    """Copy of `grid` with a small occupied disc at each safety-stop mark (see
    GOTO_STOP_MARK_AHEAD_CM). Goto's own memory of where it got stopped -- it cannot write the
    persisted map (the mapping child owns it), and a hazard sweep can miss what stopped it."""
    grid = grid.copy()
    rows, cols = grid.shape
    r_cells = max(1, math.ceil(GOTO_STOP_MARK_RADIUS_CM / cell_cm))
    for mx, my in stop_marks:
        ccx, ccy = to_cell(mx, my)
        for dy in range(-r_cells, r_cells + 1):
            for dx in range(-r_cells, r_cells + 1):
                x, y = ccx + dx, ccy + dy
                if dx * dx + dy * dy <= r_cells * r_cells and 0 <= y < rows and 0 <= x < cols:
                    grid[y, x] = max(float(grid[y, x]), 3.0)
    return grid


class _RouteMap:
    """One persisted grid turned into goto's route costmap, plus the cell geometry to use it.
    Built once per (re)plan and cached in goto_state -- `is_free` is what path smoothing validates
    its arcs against between replans."""

    def __init__(self, grid, cell_cm, origin_col, origin_row, stop_marks=()):
        self.cell_cm = cell_cm
        self.origin_col = origin_col
        self.origin_row = origin_row
        if stop_marks:
            grid = _with_stop_marks(grid, stop_marks, self.cell, cell_cm)
        self.route = build_route_costmap(
            grid, cell_cm,
            speckle_min_cells=GOTO_PLAN_SPECKLE_MIN_CELLS,
            speckle_cost=GOTO_PLAN_SPECKLE_COST,
            clearance_cm=GOTO_PLAN_CLEARANCE_CM,
            clearance_cost=GOTO_PLAN_CLEARANCE_COST,
            unknown_hole_max_cells=GOTO_PLAN_UNKNOWN_HOLE_MAX_CELLS,
            unknown_inflation_cm=GOTO_PLAN_UNKNOWN_INFLATION_CM,
        )

    def cell(self, x_cm, y_cm):
        return world_to_cell(x_cm, y_cm, self.cell_cm, self.origin_col, self.origin_row)

    def world(self, cx, cy):
        return cell_to_world(cx, cy, self.cell_cm, self.origin_col, self.origin_row)

    def is_free(self, x_cm, y_cm) -> bool:
        cx, cy = self.cell(x_cm, y_cm)
        blocked = self.route.blocked
        rows, cols = blocked.shape
        return 0 <= cx < cols and 0 <= cy < rows and not bool(blocked[cy, cx])


def _plan_to_tag(
    mapper, target_tag_id: int, stop_marks=(), *, standoff_cm=PLAN_GOAL_STANDOFF_CM, standoff_max_cm=None,
):
    """Look up the target tag and plan a route to a free standoff cell in front of it. Returns
    (world_frame_path_without_start, refusal_reason, standoff_xy, direct_ok, route_map).

    path is None and refusal_reason a human-readable string on any failure; otherwise a (possibly
    empty, meaning "already there") list of (x_cm, y_cm) waypoints.

    `standoff_xy` is returned whenever a map and the tag exist, even if planning then failed --
    the caller's cue that a direct approach is at least conceivable. `direct_ok` says whether it
    is actually ALLOWED: only when the straight line from the robot to the standoff crosses no
    real (non-speckle) obstacle cell. Documentation/plan-archive/GOTO_PATH_PLAN.md §3.5: the 2026-09-22 failure was
    exactly this fallback driving a straight line at a wall.

    The goal is the first free cell along the tag's normal between `standoff_cm` (PLAN_GOAL_STANDOFF_CM) and
    `standoff_max_cm` (GOTO_GOAL_STANDOFF_MAX_CM) (root cause #1 of the 2026-09-22 failure: the nominal 30cm standoff
    sits inside the inflated wall for most tags). The visual final approach closes the rest."""
    known = read_persisted_tag_marks().get(target_tag_id)
    if known is None:
        return None, f"tag_id={target_tag_id} is not a known/mapped tag", None, False, None

    loaded = read_persisted_grid()
    if loaded is None:
        return None, "no persisted map to plan against", None, False, None
    rmap = _RouteMap(*loaded, stop_marks=stop_marks)

    if standoff_max_cm is None:
        standoff_max_cm = GOTO_GOAL_STANDOFF_MAX_CM
    pose = mapper.pose
    tag_heading = known.get("theta_deg", 0.0)
    goal_cell = free_standoff_goal_cell(
        rmap.route.blocked, known["x_cm"], known["y_cm"], tag_heading,
        standoff_cm, max(standoff_cm, standoff_max_cm),
        rmap.cell_cm, rmap.origin_col, rmap.origin_row,
    )
    if goal_cell is None:
        goal_cell = standoff_goal_cell(
            known["x_cm"], known["y_cm"], tag_heading, standoff_cm,
            rmap.cell_cm, rmap.origin_col, rmap.origin_row,
        )
    goal_xy = rmap.world(*goal_cell)
    start_cell = rmap.cell(pose.x_cm, pose.y_cm)
    result = plan_route(
        rmap.route, start_cell, goal_cell,
        repair_start_max_cells=max(1, math.ceil(PLAN_START_REPAIR_MAX_CM / rmap.cell_cm)),
    )
    if result.path_cells is None and stop_marks:
        # The stop marks are goto's own guesses, placed in a possibly-drifted frame; if they are
        # what seals the route (e.g. a mark landing in the middle of a doorway), plan without them.
        logger.warning("goto: no route with %d stop mark(s) (%s), retrying without", len(stop_marks), result.reason)
        return _plan_to_tag(mapper, target_tag_id, standoff_cm=standoff_cm, standoff_max_cm=standoff_max_cm)
    if result.path_cells is None:
        direct_ok = not line_crosses_obstacle(rmap.route.obstacles, start_cell, goal_cell)
        return None, f"no route ({result.reason})", goal_xy, direct_ok, rmap

    # result.path_cells[0] is always the (possibly-repaired) START cell. Normally that's the
    # robot's own cell and is dropped (same as explore.py). When the planner had to REPAIR it --
    # typically right after a safety stop, with the hazard sweep's fresh marks inflated over the
    # robot -- keep the repaired cell as the first waypoint, so execution first steers clear of
    # the obstacle instead of driving the next leg straight back into it (found in simulation).
    first = 0 if tuple(result.path_cells[0]) != tuple(start_cell) else 1
    path = [rmap.world(cx, cy) for cx, cy in result.path_cells[first:]]
    return path, None, goal_xy, True, rmap


def _direct_approach_to_standoff(
    mapper, target_x_cm, target_y_cm, *, servokit, sensorHub, servo_pan_channel, log_label,
    vision_proxy=None, imuReader=None, encoderTracker=None,
):
    """Bounded, safety-gated direct approach toward a world-frame waypoint, used when `plan_path`
    itself cannot find a route (see this module's docstring). `GOTO_DIRECT_FALLBACK_MAX_ROUNDS`
    spin+drive rounds, each capped at `GOTO_DIRECT_FALLBACK_MAX_STEP_CM`, re-evaluating distance
    to the target every round so a capped step still makes real progress rather than repeating
    the same partial move. Bypasses the occupancy grid, not the live safety gates --
    `robotDriveDistance` still runs `safety=True`, matching every other segment in this module.

    Returns True once within `GOTO_STANDOFF_ARRIVAL_TOLERANCE_CM` of the target. On a safety
    stop, syncs pose and marks the obstacle via a hazard sweep before returning False, same as
    the normal per-segment handling, so a later A* attempt has a real chance to route around it.

    2026-09-16 (operator finding): this fallback used to drive fully open-loop, with no
    opportunistic tag re-correction and no pose sync around a safety stop, unlike the normal
    A*-segment loop's identical call to `try_pose_fix_from_visible_tags` after each round -- the
    asymmetry that let a real dead-reckoning drift go completely uncaught for an entire goto
    session whenever `plan_path` failed (goal/start-in-obstacle is common right after a fresh
    map/explore pass). Now matches the normal loop on both counts.
    """
    for _ in range(GOTO_DIRECT_FALLBACK_MAX_ROUNDS):
        pose = mapper.pose
        distance_cm = math.hypot(target_x_cm - pose.x_cm, target_y_cm - pose.y_cm)
        if distance_cm <= float(GOTO_STANDOFF_ARRIVAL_TOLERANCE_CM):
            return True

        spin_deg, full_drive_in = _segment_to_waypoint(pose, target_x_cm, target_y_cm)
        drive_in = min(full_drive_in, float(GOTO_DIRECT_FALLBACK_MAX_STEP_CM) / 2.54)

        spin_result = navigation.robotSpin(spin_deg)
        if navigation.abort_requested():
            return False
        if not spin_result.ok:
            logger.warning("%s: direct approach: spin failed, giving up", log_label)
            return False

        if drive_in <= 0.01:
            continue
        drive_result = navigation.robotDriveDistance(drive_in)
        if navigation.abort_requested():
            return False
        if not drive_result.ok:
            logger.warning(
                "%s: direct approach: segment failed (%s)", log_label, drive_result.status,
            )
            if drive_result.status == "stopped_for_safety":
                _after_safety_stop(
                    f"{log_label}-direct-hazard", drive_result, mapper, imuReader, encoderTracker, sensorHub,
                    servokit, servo_pan_channel,
                )
            return False

        # Fix from a known tag passed en route when the pose needs it (en_route_fix_due) -- same rule as the A*-segment
        # loop below.
        if en_route_fix_due(mapper) is not None:
            try_pose_fix_from_visible_tags(mapper, vision_proxy, servokit, servo_pan_channel, log_label=log_label)
        if navigation.abort_requested():
            return False

    logger.warning("%s: direct approach: exhausted %d rounds", log_label, GOTO_DIRECT_FALLBACK_MAX_ROUNDS)
    return False


def run_goto_mode(
    *,
    sensorHub,
    mapper,
    servokit,
    imuReader,
    encoderTracker,
    metrics,
    verbalCommand,
    servo_pan_channel,
    vision_proxy=None,
    goto_state=None,
):
    """Called every main-loop tick while `mainState == STATE_GOTO`, same calling convention as
    `run_explore_mode`. `goto_state` is a caller-owned dict, process-lifetime, same pattern as
    `explore_state`/`map_localize_state` -- `target_tag_id` and `localize_done` are set at
    OWW_COMMAND_GOTO dispatch in robotmain.py; the rest are populated lazily here."""
    if goto_state is None:
        goto_state = {}
    goto_state.setdefault("target_tag_id", None)
    goto_state.setdefault("path", [])
    goto_state.setdefault("replans", 0)
    goto_state.setdefault("distance_in", 0.0)
    goto_state.setdefault("session_start_ts", None)
    goto_state.setdefault("localize_done", True)

    if not require_mode_hardware("goto", sensorHub=sensorHub, require_proximity_hw=True):
        _stop_and_clear_path(mapper)
        return STATE_IDLE

    if goto_state["target_tag_id"] is None:
        logger.warning("goto: no destination tag id given, stopping")
        speak_status("No destination given")
        _stop_and_clear_path(mapper)
        return STATE_IDLE

    if vision_proxy is not None:
        vision_proxy.set_mode(MODE_APRILTAG)  # needed by localize-before-roaming and the en-route fix

    if goto_state["session_start_ts"] is None:
        goto_state["session_start_ts"] = monotonic()

    if not goto_state["localize_done"]:
        goto_state["localize_done"] = True  # one-shot attempt, regardless of outcome
        # Best-effort only, matching robo explore's stance (2026-09-10) and now explicit operator
        # direction 2026-09-17: a missing/out-of-range tag must NEVER refuse to attempt the route
        # -- proceed on dead-reckoning from mapper.pose either way. The opportunistic
        # try_pose_fix_from_visible_tags call in the per-segment loop below is what keeps this
        # honest as the drive continues.
        if localize_before_roaming(mapper, vision_proxy, servokit, servo_pan_channel):
            mapper.save()
            speak_status("Localized")
            goto_state["path"] = []
        elif navigation.abort_requested():
            logger.info("goto: stopped during the tag search")
            mapper.save()
            _stop_and_clear_path(mapper)
            return STATE_IDLE
        else:
            logger.info(
                "goto: could not find a known tag to localize against, "
                "continuing on dead reckoning",
            )
            speak_status("Continuing without a tag fix")
        return STATE_GOTO

    elapsed_sec = monotonic() - goto_state["session_start_ts"]
    if elapsed_sec >= GOTO_MAX_SEC:
        logger.info("goto: time bound reached (%.0fs)", elapsed_sec)
        speak_status("I could not get there")
        mapper.save()
        _stop_and_clear_path(mapper)
        return STATE_IDLE
    if goto_state["distance_in"] >= GOTO_MAX_PATH_LENGTH_IN:
        logger.info("goto: distance bound reached (%.0fin)", goto_state['distance_in'])
        speak_status("I could not get there")
        mapper.save()
        _stop_and_clear_path(mapper)
        return STATE_IDLE

    if not goto_state["path"]:
        path, refusal, standoff_xy, direct_ok, rmap = _plan_to_tag(
            mapper, goto_state["target_tag_id"], goto_state.get("stop_marks", ()),
            standoff_cm=goto_state.get("standoff_cm", PLAN_GOAL_STANDOFF_CM),
            standoff_max_cm=goto_state.get("standoff_max_cm"),
        )
        goto_state["route_map"] = rmap
        if path is None:
            if standoff_xy is None:
                # Nothing to fall back to -- the tag itself isn't known, or there's no map at all.
                logger.warning("goto: %s", refusal)
                speak_status("I could not find a path there")
                _stop_and_clear_path(mapper)
                return STATE_IDLE
            near_cm = _distance_to_nominal_standoff(
                mapper, goto_state["target_tag_id"], goto_state.get("standoff_cm", PLAN_GOAL_STANDOFF_CM),
            )
            if near_cm is not None and near_cm <= GOTO_ARRIVED_NEAR_STANDOFF_CM:
                # Right at the tag already (inside the wall's inflation, so no route "to" it).
                return _arrive(
                    mapper, goto_state, vision_proxy, servokit, servo_pan_channel,
                    via=f"already at the tag ({near_cm:.0f}cm from standoff)",
                )
            if not direct_ok:
                # Documentation/plan-archive/GOTO_PATH_PLAN.md §3.5: never drive a straight line through a known wall.
                logger.warning(
                    "goto: %s, and the straight line to the standoff crosses a mapped "
                    "obstacle -- not attempting a direct approach", refusal,
                )
                speak_status("I could not find a path there")
                mapper.save()
                _stop_and_clear_path(mapper)
                return STATE_IDLE
            logger.warning("goto: %s, falling back to a direct approach (clear line of sight)", refusal)
            target_x_cm, target_y_cm = standoff_xy
            # Direct approach IS a straight line to the target (see this function's own
            # docstring), so a two-point overlay is exactly accurate here.
            mapper.set_current_path([(mapper.pose.x_cm, mapper.pose.y_cm), (target_x_cm, target_y_cm)])
            approached = _direct_approach_to_standoff(
                mapper, target_x_cm, target_y_cm,
                servokit=servokit, sensorHub=sensorHub, servo_pan_channel=servo_pan_channel,
                log_label="goto", vision_proxy=vision_proxy, imuReader=imuReader,
                encoderTracker=encoderTracker,
            )
            if navigation.abort_requested():
                mapper.save()
                _stop_and_clear_path(mapper)
                return STATE_IDLE
            if approached:
                return _arrive(mapper, goto_state, vision_proxy, servokit, servo_pan_channel, via="direct approach")
            goto_state["replans"] += 1
            logger.warning(
                "goto: direct approach fell short, replan %d/%d",
                goto_state["replans"], GOTO_MAX_REPLANS,
            )
            if goto_state["replans"] > GOTO_MAX_REPLANS:
                logger.error("goto: exceeded max replans, giving up")
                speak_status("I could not get there")
                mapper.save()
                _stop_and_clear_path(mapper)
                return STATE_IDLE
            if (metrics.loop_count % _SAVE_EVERY_N_LOOPS) == 0:
                mapper.save()
            if verbalCommand == OWW_COMMAND_STOP:
                logger.info("stopping goto")
                mapper.save()
                _stop_and_clear_path(mapper)
                return STATE_IDLE
            return STATE_GOTO
        goto_state["path"] = path
        goto_state["leg_start"] = (mapper.pose.x_cm, mapper.pose.y_cm)
        logger.info(
            "goto: planned %d waypoint(s) to tag_id=%s: %s",
            len(path), goto_state["target_tag_id"],
            " ".join(f"({x:.0f},{y:.0f})" for x, y in path),
        )
        if not goto_state["path"]:
            return _arrive(mapper, goto_state, vision_proxy, servokit, servo_pan_channel, via="already there")

    # --- receding-horizon execution: re-smooth from the CURRENT pose, run the first primitive ---
    # (Documentation/plan-archive/GOTO_PATH_PLAN.md §3.3) -- arc slip / drift never accumulates against a stale plan.
    pose = mapper.pose
    pop_reached_waypoints(
        goto_state["path"], pose, goto_state, final_tolerance_cm=GOTO_STANDOFF_ARRIVAL_TOLERANCE_CM,
    )
    if not goto_state["path"]:
        return _arrive(mapper, goto_state, vision_proxy, servokit, servo_pan_channel, via="route")

    rmap = goto_state.get("route_map")
    is_free = rmap.is_free if rmap is not None else (lambda _x, _y: True)
    prim, prims = plan_next_primitive("goto", pose, goto_state["path"], goto_state, is_free)
    mapper.set_current_path(sample_route((pose.x_cm, pose.y_cm), prims, 5.0))
    if prim is None:
        return STATE_GOTO

    if navigation.abort_requested():  # never START a motion after a stop request
        mapper.save()
        _stop_and_clear_path(mapper)
        return STATE_IDLE
    result, travelled_cm, pops = execute_primitive(prim, pose, mapper, sensor_hub=sensorHub)
    if navigation.abort_requested():
        mapper.save()
        _stop_and_clear_path(mapper)
        return STATE_IDLE

    pose_now = mapper.pose
    logger.debug(
        "goto: %s ok=%s pose=(%.1f,%.1f,%.1f)",
        describe(prim), result.ok, pose_now.x_cm, pose_now.y_cm, pose_now.theta_deg,
    )

    if not result.ok:
        if result.status == "stopped_for_safety":
            _after_safety_stop(
                "goto-hazard", result, mapper, imuReader, encoderTracker, sensorHub, servokit, servo_pan_channel,
            )
            goto_state["after_hazard"] = True  # next move pivots in place, never arcs forward
            stop_pose = mapper.pose
            h = math.radians(stop_pose.theta_deg)
            goto_state.setdefault("stop_marks", []).append((
                stop_pose.x_cm + GOTO_STOP_MARK_AHEAD_CM * math.cos(h),
                stop_pose.y_cm + GOTO_STOP_MARK_AHEAD_CM * math.sin(h),
            ))
        goto_state["path"] = []  # the local picture changed either way -- force a replan
        mapper.set_current_path([])  # stale until the replan below picks a fresh route
        goto_state["replans"] += 1
        logger.warning(
            "goto: primitive failed (%s), replan %d/%d",
            result.status, goto_state["replans"], GOTO_MAX_REPLANS,
        )
        if goto_state["replans"] > GOTO_MAX_REPLANS:
            logger.error("goto: exceeded max replans, giving up")
            speak_status("I could not get there")
            mapper.save()
            _stop_and_clear_path(mapper)
            return STATE_IDLE
    else:
        goto_state["distance_in"] += travelled_cm / 2.54
        moved = (
            math.hypot(pose_now.x_cm - pose.x_cm, pose_now.y_cm - pose.y_cm) >= GOTO_NO_PROGRESS_CM
            or isinstance(prim, Spin)
        )
        goto_state["no_progress_moves"] = 0 if moved else goto_state.get("no_progress_moves", 0) + 1
        if goto_state["no_progress_moves"] >= GOTO_NO_PROGRESS_MAX_MOVES:
            goto_state["no_progress_moves"] = 0
            goto_state["path"] = []
            mapper.set_current_path([])
            goto_state["replans"] += 1
            logger.warning(
                "goto: %d moves in a row left the pose where it was, replan %d/%d",
                GOTO_NO_PROGRESS_MAX_MOVES, goto_state["replans"], GOTO_MAX_REPLANS,
            )
            if goto_state["replans"] > GOTO_MAX_REPLANS:
                logger.error("goto: exceeded max replans, giving up")
                speak_status("I could not get there")
                mapper.save()
                _stop_and_clear_path(mapper)
                return STATE_IDLE
            return STATE_GOTO
        if pops and goto_state["path"]:
            goto_state["leg_start"] = goto_state["path"].pop(0)
        pop_reached_waypoints(
            goto_state["path"], mapper.pose, goto_state, final_tolerance_cm=GOTO_STANDOFF_ARRIVAL_TOLERANCE_CM,
        )
        if not goto_state["path"]:
            return _arrive(mapper, goto_state, vision_proxy, servokit, servo_pan_channel, via="route")

        # En-route relocalization from ANY known tag (plan item 4, §5.2). If the fix actually
        # moved the pose, the remaining route was planned from a wrong position: throw it away
        # and replan A* from the corrected pose next tick (operator request 2026-09-22: "the
        # robot needs to be able to re calculate the plan if it encounters a tag on the way").
        # Not counted against GOTO_MAX_REPLANS -- a correction, not a failure.
        before = mapper.pose
        due = en_route_fix_due(mapper)  # only when the pose needs it: a tag merely in view is not worth a detour
        if due is not None:
            logger.info("goto: en-route tag fix due: %s", due)
        fixed = due is not None and try_pose_fix_from_visible_tags(
            mapper, vision_proxy, servokit, servo_pan_channel, log_label="goto",
        )
        if navigation.abort_requested():
            mapper.save()
            _stop_and_clear_path(mapper)
            return STATE_IDLE
        if fixed:
            after = mapper.pose
            moved_cm = math.hypot(after.x_cm - before.x_cm, after.y_cm - before.y_cm)
            turned_deg = abs(normalize_deg(after.theta_deg - before.theta_deg))
            if moved_cm >= GOTO_REPLAN_ON_FIX_MIN_CM or turned_deg >= GOTO_REPLAN_ON_FIX_MIN_DEG:
                logger.info(
                    "goto: tag fix moved pose %.1fcm/%.1fdeg, "
                    "replanning from the corrected pose", moved_cm, turned_deg,
                )
                goto_state["path"] = []
                goto_state["fix_replans"] = goto_state.get("fix_replans", 0) + 1

        # Final-leg override: target tag in view and close -> steer on the camera (§3.4).
        if _final_approach_ready(mapper, goto_state, vision_proxy, servokit, servo_pan_channel):
            if _run_final_approach(mapper, goto_state, vision_proxy, servokit, servo_pan_channel):
                return _finish_arrival(mapper, goto_state, via="visual final approach")
            if navigation.abort_requested():
                mapper.save()
                _stop_and_clear_path(mapper)
                return STATE_IDLE
            goto_state["path"] = []  # wherever the attempt left us, replan from there

    if (metrics.loop_count % _SAVE_EVERY_N_LOOPS) == 0:
        mapper.save()
    if verbalCommand == OWW_COMMAND_STOP:
        logger.info("stopping goto")
        mapper.save()
        _stop_and_clear_path(mapper)
        return STATE_IDLE
    return STATE_GOTO


# --- execution helpers (Documentation/plan-archive/GOTO_PATH_PLAN.md §3.3/§3.4) ---------------------------------------


def _distance_to_nominal_standoff(mapper, target_tag_id, standoff_cm=PLAN_GOAL_STANDOFF_CM):
    known = read_persisted_tag_marks().get(target_tag_id)
    if known is None:
        return None
    h = math.radians(known.get("theta_deg", 0.0))
    sx = known["x_cm"] + standoff_cm * math.cos(h)
    sy = known["y_cm"] + standoff_cm * math.sin(h)
    pose = mapper.pose
    return math.hypot(pose.x_cm - sx, pose.y_cm - sy)


def _arrive(mapper, goto_state, vision_proxy, servokit, servo_pan_channel, *, via):
    """Reached the end of the map route: square up on the tag, then (if enabled and the tag is in
    view) let the visual final approach close the remaining distance to the nominal standoff.
    Arrival stands either way -- the final approach is a refinement, not a precondition."""
    _face_tag(mapper, goto_state["target_tag_id"], log_label="goto")
    if navigation.abort_requested():
        mapper.save()
        _stop_and_clear_path(mapper)
        return STATE_IDLE
    blocker = _final_approach_blocker(mapper, goto_state, vision_proxy, servokit, servo_pan_channel)
    if blocker is None:
        if _run_final_approach(mapper, goto_state, vision_proxy, servokit, servo_pan_channel):
            return _finish_arrival(mapper, goto_state, via=f"{via} + visual final approach")
        if navigation.abort_requested():
            mapper.save()
            _stop_and_clear_path(mapper)
            return STATE_IDLE
    elif not goto_state.get("dock"):
        logger.info("goto: no visual final approach at arrival: %s", blocker)
    return _finish_arrival(mapper, goto_state, via=via)


def _finish_arrival(mapper, goto_state, *, via):
    logger.info("goto: arrived at tag_id=%s via %s", goto_state["target_tag_id"], via)
    if goto_state.get("dock"):
        logger.info("goto: at the dock standoff, handing off to the dock approach")
        mapper.save()
        mapper.set_current_path([])
        navigation.allStop()
        return STATE_DOCK
    # Piper-only respelling "a rived", not a typo (OpenAI voice mode gets the plain text). 2026-09-22
    # the bare word was mangled, so it was respelled "are-eye-ved" -- which Piper now reads as
    # "AR-RYE-VEHD" (stressed final syllable). 2026-10-14 the operator ear-picked "a rived" (phonemes
    # ɐ ɹˈaɪvd) slowed 1.3x, so the small ryan-low voice actually lands the final d; plain "arrived"
    # and trailing silence both left it swallowed.
    speak_status("I have arrived", piper_text="I have a rived", piper_length_scale=1.3)
    mapper.save()
    _stop_and_clear_path(mapper)
    return STATE_IDLE


def _final_approach_ready(mapper, goto_state, vision_proxy, servokit, servo_pan_channel) -> bool:
    """Cheap check (no sweep, no motion): is the TARGET tag close, roughly dead ahead by the map,
    and actually present in a fresh camera frame with the pan at home?"""
    return _final_approach_blocker(mapper, goto_state, vision_proxy, servokit, servo_pan_channel) is None


def _final_approach_blocker(mapper, goto_state, vision_proxy, servokit, servo_pan_channel):
    """None when the final approach can start (_final_approach_ready), else why not, for the arrival log."""
    if not GOTO_FINAL_APPROACH_ENABLE:
        return "GOTO_FINAL_APPROACH_ENABLE is off"
    if vision_proxy is None:
        return "no vision"
    if goto_state.get("dock"):
        return "dock goto (the dock approach takes over)"
    if goto_state.get("final_attempts", 0) >= GOTO_FINAL_APPROACH_MAX_ATTEMPTS:
        return f"already tried {GOTO_FINAL_APPROACH_MAX_ATTEMPTS} time(s)"
    target = goto_state["target_tag_id"]
    known = read_persisted_tag_marks().get(target)
    if known is None:
        return f"tag_id={target} is not on the map"
    pose = mapper.pose
    dx, dy = known["x_cm"] - pose.x_cm, known["y_cm"] - pose.y_cm
    range_cm = math.hypot(dx, dy)
    if range_cm > GOTO_FINAL_APPROACH_ENTER_RANGE_CM:
        return (f"map range {range_cm:.0f}cm > GOTO_FINAL_APPROACH_ENTER_RANGE_CM "
                f"{GOTO_FINAL_APPROACH_ENTER_RANGE_CM:.0f}")
    expected_bearing = normalize_deg(math.degrees(math.atan2(dy, dx)) - pose.theta_deg)
    if abs(expected_bearing) > GOTO_FINAL_APPROACH_PEEK_FOV_DEG:
        return (f"map bearing {expected_bearing:+.0f}deg outside GOTO_FINAL_APPROACH_PEEK_FOV_DEG "
                f"{GOTO_FINAL_APPROACH_PEEK_FOV_DEG:.0f}")
    since = monotonic()
    servoJump(servokit, servo_pan_channel, CAM_HOME_PAN_DEG)
    wait_for_fresh_tags(vision_proxy, since)
    tags = tags_as_objects(vision_proxy.latest_tags() or [])
    seen_ids = sorted({int(getattr(t, "tag_id", -1)) for t in tags})
    if target not in seen_ids:
        return (f"tag_id={target} not in a fresh frame (map range {range_cm:.0f}cm, bearing "
                f"{expected_bearing:+.0f}deg; frame has {seen_ids or 'no tags'})")
    logger.info("goto: final approach: tag_id=%s in view, handing off to vision", target)
    return None


def _final_approach_target(range_cm, bearing_deg, normal_bearing_deg):
    """Robot-frame (forward_cm, left_cm) of the nominal standoff point in front of the tag.

    Camera conventions (behaviors/localize.py): bearing_deg + = tag to the RIGHT (robotSpin(bearing)
    centers it); the tag's outward normal, in robot frame, points at -normal_bearing_deg CCW (from
    mapping.tag_map.tag_heading_from_observation: tag heading = robot theta - normal bearing). The
    normal is used only when it points back toward the robot within
    GOTO_FINAL_APPROACH_NORMAL_MAX_DEG; otherwise the standoff is taken on the robot->tag line."""
    b = math.radians(-bearing_deg)
    tx, ty = range_cm * math.cos(b), range_cm * math.sin(b)
    stand = float(PLAN_GOAL_STANDOFF_CM)
    if normal_bearing_deg is not None:
        n = math.radians(-normal_bearing_deg)
        to_robot = math.atan2(-ty, -tx)
        if abs(normalize_deg(math.degrees(n - to_robot))) <= GOTO_FINAL_APPROACH_NORMAL_MAX_DEG:
            return tx + stand * math.cos(n), ty + stand * math.sin(n)
    return tx - stand * math.cos(b), ty - stand * math.sin(b)


def _run_final_approach(mapper, goto_state, vision_proxy, servokit, servo_pan_channel) -> bool:
    """Vision-guided last leg (Documentation/plan-archive/GOTO_PATH_PLAN.md §3.4). Bounded:
    GOTO_FINAL_APPROACH_MAX_ROUNDS sample+step rounds, each step <= GOTO_FINAL_APPROACH_MAX_STEP_CM, all forward motion
    safety=True, abort-checked after every motion. True once within
    GOTO_FINAL_APPROACH_RANGE_TOL_CM of the standoff point and squared up on the tag."""
    goto_state["final_attempts"] = goto_state.get("final_attempts", 0) + 1
    target = goto_state["target_tag_id"]
    servoJump(servokit, servo_pan_channel, CAM_HOME_PAN_DEG)
    for round_idx in range(GOTO_FINAL_APPROACH_MAX_ROUNDS):
        sample = _sample_tag_observation(vision_proxy, log_label="goto-final", expected_tag_id=target)
        if sample is None:
            sample = _reacquire_tag(vision_proxy, servokit, servo_pan_channel, target, log_label="goto-final")
        if navigation.abort_requested():
            return False
        if sample is None:
            logger.warning("goto: final approach: lost tag_id=%s, back to the map route", target)
            return False
        _, range_cm, bearing_deg, normal_bearing_deg = sample
        # Samples are camera-frame with the pan at home; the standoff geometry below is robot-frame,
        # so convert through the calibrated head model first (lens is 12.7cm ahead of the spin
        # centre and home looks ~2 deg left -- 2026-09-24). The re-centering spins keep using the
        # camera-frame bearing_deg: "keep the tag in frame" is a camera question.
        rc_range_cm, rc_bearing_deg, rc_normal_deg = camera_to_robot_observation(
            range_cm, bearing_deg, normal_bearing_deg, CAM_HOME_PAN_DEG,
        )
        fx, fy = _final_approach_target(rc_range_cm, rc_bearing_deg, rc_normal_deg)
        remaining_cm = math.hypot(fx, fy)
        logger.debug(
            "goto: final approach round %d: range_cm=%.1f "
            "bearing_deg=%.1f standoff_rel=(%.1f,%.1f) remaining_cm=%.1f",
            round_idx + 1, range_cm, bearing_deg, fx, fy, remaining_cm,
        )
        if remaining_cm <= GOTO_FINAL_APPROACH_RANGE_TOL_CM:
            result = navigation.robotSpin(bearing_deg, speed=GOTO_FINAL_APPROACH_SPEED)  # square up
            if navigation.abort_requested():
                return False
            if not result.ok:
                logger.warning("goto: final approach: square-up spin failed, accepting position")
            # Close + centered is the best tag fix this trip will get -- take it without moving.
            try_pose_fix_from_visible_tags(
                mapper, vision_proxy, servokit, servo_pan_channel, log_label="goto-final",
                no_move=True, expected_tag_id=target,
            )
            return True

        if abs(bearing_deg) > GOTO_FINAL_APPROACH_RECENTER_DEG:
            # Keep the tag in frame: re-center before stepping, re-sample next round.
            result = navigation.robotSpin(bearing_deg, speed=GOTO_FINAL_APPROACH_SPEED)
            if navigation.abort_requested() or not result.ok:
                return False
            continue

        if remaining_cm <= GOTO_FINAL_APPROACH_PIVOT_CM:
            # Close in: pivot to the standoff point, drive straight onto it, then pivot to where
            # the tag must be from there. Re-sampled next round (normally then already done).
            aim_ccw = math.degrees(math.atan2(fy, fx))
            result = navigation.robotSpin(-aim_ccw, speed=GOTO_FINAL_APPROACH_SPEED)
            if navigation.abort_requested() or not result.ok:
                return False
            result = navigation.robotDriveDistance(remaining_cm / 2.54, speed=GOTO_FINAL_APPROACH_SPEED)
            if navigation.abort_requested():
                return False
            if not result.ok:
                logger.warning("goto: final approach: close-in drive failed (%s)", result.status)
                return False
            goto_state["distance_in"] += remaining_cm / 2.54
            b = math.radians(-rc_bearing_deg)
            tx = rc_range_cm * math.cos(b) - fx
            ty = rc_range_cm * math.sin(b) - fy
            a = math.radians(aim_ccw)
            face_ccw = math.degrees(math.atan2(
                -tx * math.sin(a) + ty * math.cos(a), tx * math.cos(a) + ty * math.sin(a),
            ))
            result = navigation.robotSpin(-face_ccw, speed=GOTO_FINAL_APPROACH_SPEED)
            if navigation.abort_requested() or not result.ok:
                return False
            continue

        step_cm = min(remaining_cm, float(GOTO_FINAL_APPROACH_MAX_STEP_CM))
        arc_geom = arc_through_point(fx, fy)
        if arc_geom is not None and arc_geom[0] >= GOTO_ARC_MIN_RADIUS_CM and abs(arc_geom[1]) <= 90.0:
            radius_cm, sweep_deg = arc_geom
            full_len = abs(math.radians(sweep_deg)) * radius_cm
            if full_len > step_cm:
                sweep_deg *= step_cm / full_len
            arc = arc_from_heading((0.0, 0.0), 0.0, radius_cm, sweep_deg)
            if arc.length_cm < GOTO_ARC_MIN_EXEC_CM:
                result = navigation.robotDriveDistance(step_cm / 2.54, speed=GOTO_FINAL_APPROACH_SPEED)
            else:
                outer_in, bias = arc_drive_command(arc, GOTO_ARC_EFFECTIVE_TRACK_WIDTH_CM)
                result = navigation.robotArcDistance(outer_in, bias, safety=True, speed=GOTO_FINAL_APPROACH_SPEED)
            travelled_cm = arc.length_cm
        elif fx > 0 and abs(fy) < 1e-3 * max(1.0, fx):
            result = navigation.robotDriveDistance(step_cm / 2.54, speed=GOTO_FINAL_APPROACH_SPEED)
            travelled_cm = step_cm
        else:
            aim_deg = -math.degrees(math.atan2(fy, fx))  # CW-positive for robotSpin
            result = navigation.robotSpin(aim_deg, speed=GOTO_FINAL_APPROACH_SPEED)
            if navigation.abort_requested() or not result.ok:
                return False
            result = navigation.robotDriveDistance(step_cm / 2.54, speed=GOTO_FINAL_APPROACH_SPEED)
            travelled_cm = step_cm
        if navigation.abort_requested():
            return False
        if not result.ok:
            logger.warning("goto: final approach: step failed (%s)", result.status)
            return False
        goto_state["distance_in"] += travelled_cm / 2.54
    logger.warning("goto: final approach: exhausted %d rounds", GOTO_FINAL_APPROACH_MAX_ROUNDS)
    return False
