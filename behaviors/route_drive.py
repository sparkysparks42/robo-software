# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Drive a planned route one primitive per tick, and recover when a primitive fails.

Shared by explore (frontier targets) and scan (patrol stops). The caller plans a route to a target
cell and stores it in its behavior dict; `drive_route_step` follows it with navigation/route_follow.py
(lines joined by arcs, re-smoothed from the live pose every tick) and owns the failure ladder both
behaviors use:

- a spin fault with open space ahead is carpet traction, not a wedge: nudge forward (or arc) and replan;
  EXPLORE_SPIN_STALL_MAX_IN_A_ROW of those with no good move between means the chassis is not moving;
- a safety stop backs up and turns away from the sensor that fired (hazard_backup_and_turn), or runs
  the tilt recovery; the next move pivots in place; a cliff drops the whole target for the session;
- EXPLORE_TARGET_MAX_FAILURES failures in a row blacklist the target (it expires after
  EXPLORE_BLACKLIST_EXPIRE_SEC: furniture and people move);
- EXPLORE_STUCK_FAULTS_BEFORE_ESCAPE faults with the chassis held run one corner escape; its give-up is
  terminal.

State keys (the caller's dict): path, leg_start, after_hazard, last_spin_sign (navigation/route_follow.py),
target_cell, target_cells, blacklist (cell -> monotonic ts), cliff_blacklist, consecutive_failures,
spin_stall_recoveries, stuck_faults, escape_state, hazard_turn_state, stall_battery_min_pct (the lowest battery
percent over the current run of failed moves: a stop there says "Battery too low to move" when it is low).
"""

from __future__ import annotations

from time import monotonic

import navigation
from config import (
    EXPLORE_BLACKLIST_EXPIRE_SEC,
    EXPLORE_SEGMENT_MAX_HOP_CM,
    EXPLORE_SPIN_STALL_MAX_IN_A_ROW,
    EXPLORE_SPIN_STALL_MIN_CLEAR_CM,
    EXPLORE_SPIN_STALL_NUDGE_IN,
    EXPLORE_STUCK_FAULTS_BEFORE_ESCAPE,
    EXPLORE_TARGET_MAX_FAILURES,
    SCAN_CLEAR_SPIN_SPEED,
    SCAN_FORWARD_SPEED,
)
from drivers.tilt import TILT_STOP_REASON
from mapping.motion_estimator import latest_sensor_snapshot
from mapping.path_smoothing import Spin, sample_route
from mapping.planner import cell_to_world, world_to_cell
from mapping.sweep import run_hazard_sweep as _hazard_sweep
from navigation.escape import run_corner_escape
from navigation.route_follow import execute_primitive, plan_next_primitive, pop_reached_waypoints
from navigation.runtime import hazard_backup_and_turn, recover_from_tilt_stop
from robot_logging import get_logger
from robot_support import battery_percent_if_monitored, speak_status, stuck_message

logger = get_logger("behaviors/route_drive")

ARRIVED = "arrived"  # nothing left of the route: the target is reached
MOVED = "moved"      # one move ran (or too-short leading moves were counted as done)
FAILED = "failed"    # a move failed and was recovered from; the route is cleared, so the caller replans
STOP = "stop"        # robo stop, or recovery gave up: the caller saves the map and goes idle


class GridFree:
    """`is_free(x_cm, y_cm)` over one blocked-cell costmap, for validating arcs between replans."""

    def __init__(self, blocked, cell_cm, origin_col, origin_row):
        self.blocked = blocked
        self.cell_cm = cell_cm
        self.origin_col = origin_col
        self.origin_row = origin_row

    def is_free(self, x_cm, y_cm) -> bool:
        cx, cy = world_to_cell(x_cm, y_cm, self.cell_cm, self.origin_col, self.origin_row)
        rows, cols = self.blocked.shape
        return 0 <= cx < cols and 0 <= cy < rows and not bool(self.blocked[cy, cx])


def set_route(state, path_cells, target_cell, target_cells, pose, cell_cm, origin_col, origin_row, free) -> None:
    """Store a freshly planned route (cell path including the start cell) for drive_route_step."""
    state["target_cell"] = target_cell
    state["target_cells"] = list(target_cells)
    # path_cells[0] is the (possibly repaired) START cell -- driving "to" your own position wastes a tick.
    state["path"] = [cell_to_world(cx, cy, cell_cm, origin_col, origin_row) for cx, cy in path_cells[1:]]
    state["leg_start"] = (pose.x_cm, pose.y_cm)
    state["route_free"] = free


def active_blacklist_cells(state) -> set:
    """The currently-live subset of state["blacklist"] (cell -> monotonic() timestamp), with anything
    older than EXPLORE_BLACKLIST_EXPIRE_SEC pruned from the dict itself as a side effect -- see that
    constant's own config.py comment for why a blacklist entry must expire (furniture/people move, and
    the SLAM map's own boundary at a spot can simply be wrong and later resolve)."""
    now = monotonic()
    blacklist = state["blacklist"]
    expired = [cell for cell, ts in blacklist.items() if now - ts >= float(EXPLORE_BLACKLIST_EXPIRE_SEC)]
    for cell in expired:
        del blacklist[cell]
    return set(blacklist.keys()) | state.get("cliff_blacklist", set())


def chassis_held(result) -> bool:
    """The motion faulted because the chassis did not move: a drive the stall detector stopped, or a
    drive or spin that ran out of time. Encoder faults and safety stops are not this."""
    return result is not None and result.status == "fault" and result.reason in ("stall", "timeout")


def retire_target_past_cliff(label, state, reason: str) -> None:
    """A drive toward the target stopped at a cliff: drop the whole target for this session.

    Blacklisting only the goal cell let the next replan pick a neighbouring cell of the same
    frontier and drive back to the same edge. A cliff does not move, so these cells do not expire
    like state["blacklist"]."""
    cells = state["target_cells"] or [state["target_cell"]]
    state["cliff_blacklist"].update(cell for cell in cells if cell is not None)
    logger.info(
        "%s: %s on the way to %s, dropping that target (%d cells)",
        label, reason, state["target_cell"], len(cells),
    )
    state.update(target_cell=None, target_cells=[], path=[], consecutive_failures=0)


# Controller safety-stop reason prefix -> the hazard kind hazard_backup_and_turn logs.
# A floor_sensor_error stop is not here: like apply_shared_proximity_safety, a sensor that cannot read
# gets no hazard turn (moving with one eye shut), only the sweep.
_HAZARD_KIND_BY_REASON = (("cliff_", "edge"), ("obstacle_", "obstacle"), ("overhead", "overhead"))


def clear_hazard(
    label, drive_result, state, mapper, servokit, imuReader, encoderTracker, sensorHub, servo_pan_channel,
) -> None:
    """After a drive stopped for safety: back up and turn away from the sensor that fired.

    Without this the behavior only swept and replanned from where it stood, still nosed up to the
    hazard, so the next segment usually hit the same stop and the target failed in place. The
    sweep still runs, backed off but before the turn, while the head still faces the hazard.
    """
    reason = str(getattr(drive_result, "reason", "") or "")
    if reason == TILT_STOP_REASON:
        # The controller's tilt stop (TILT_STOP_*): back off TILT_STOP_BACKUP_IN and turn away from the
        # raised side. Nothing pending means it was the stop at the retry cap, which ends the behavior.
        logger.info("%s: drive stopped for safety reason=%s -> tilt recovery", label, reason)
        if hasattr(imuReader, "consume_motion_delta"):
            imuReader.consume_motion_delta(consumer="robotmain")
        recover_from_tilt_stop(
            label, mapper, imuReader, encoderTracker, sensorHub, state.setdefault("hazard_turn_state", {}),
            backup_speed=SCAN_FORWARD_SPEED, turn_speed=SCAN_CLEAR_SPIN_SPEED,
            on_hazard_stop=lambda: _hazard_sweep(mapper, servokit, sensorHub, servo_pan_channel),
        )
        return
    hazard_kind = next((kind for prefix, kind in _HAZARD_KIND_BY_REASON if reason.startswith(prefix)), None)
    logger.info("%s: drive stopped for safety reason=%s -> %s", label, reason, hazard_kind or "sweep only")
    if hazard_kind is None:
        _hazard_sweep(mapper, servokit, sensorHub, servo_pan_channel)
        return
    # The hazard moves log their odometry from the "robotmain" consumer, which these behaviors never
    # drain (their pose comes from the mapping worker's own consumer). Drop the backlog so those log
    # lines show the backup and turn, not every move since the behavior started. The map pose is unaffected.
    if hasattr(imuReader, "consume_motion_delta"):
        imuReader.consume_motion_delta(consumer="robotmain")
    if hazard_kind == "edge":
        # The replan reads map.npz. Save now, behind the cliff hits already queued to the mapping
        # child, so the cliff is on disk by the time the backup and turn finish.
        mapper.save()
    detail = getattr(drive_result, "detail", None) or {}
    snapshot = latest_sensor_snapshot(sensorHub) or {}
    prox = snapshot.get("proximity") or {}
    sensors = prox.get("sensors") or {}
    hazard_backup_and_turn(
        label,
        hazard_kind,
        str(detail.get("side", "both")),
        sensors.get("left"),
        sensors.get("right"),
        mapper,
        imuReader,
        encoderTracker,
        sensorHub,
        state.setdefault("hazard_turn_state", {}),
        trigger_distance_cm=float(detail.get("distance_cm", -1.0)),
        trigger_threshold_cm=float(detail.get("threshold_cm", 0.0)),
        backup_speed=SCAN_FORWARD_SPEED,
        turn_speed=SCAN_CLEAR_SPIN_SPEED,
        on_hazard_stop=lambda: _hazard_sweep(mapper, servokit, sensorHub, servo_pan_channel),
    )


def note_stall_battery(state, sensor_hub) -> None:
    """Keep the lowest battery percent read across the current run of failed moves (reset by a good one)."""
    percent = battery_percent_if_monitored(sensor_hub)
    if percent is None:
        return
    low = state.get("stall_battery_min_pct")
    state["stall_battery_min_pct"] = percent if low is None else min(low, percent)


def recover_from_spin_stall(label, servokit, sensorHub, servo_pan_channel, speed) -> bool:
    """A navigation SPIN FAULT (the controller's own demand-relative stall detector -- wheels
    turned, chassis did not) is carpet traction on a large in-place turn, not evidence of being
    wedged the way navigation/escape.py's corner-escape ladder exists to recover from -- see
    EXPLORE_SPIN_STALL_MIN_CLEAR_CM's own config.py comment for the live session that motivated
    this (escape's own sector scan found 50-100cm clear in every direction, every time, yet the
    failure still ran the full reverse+relocate ladder built for an actual corner).

    Reuses navigation.escape's own sector scan -- the exact same one corner-escape itself takes as
    its first look around -- to check whether the space is genuinely open before trying anything.
    If the forward sector is clear, tries a short forward nudge first (the most direct way to
    break a momentary traction lock); if that itself gets safety-stopped despite the scan saying
    clear, tries a short arc toward whichever side scored more open instead.

    Returns True if either nudge made real progress (the primitive completed, not safety-stopped),
    False if the scan says it ISN'T actually clear (or neither nudge worked) -- the caller's
    normal failure-counting/corner-escape path is the right fallback in that case, not this.
    """
    from navigation.escape import choose_direction, scan_sectors

    sectors = scan_sectors(f"{label}-spin-recover", servokit, sensorHub, servo_pan_channel)
    forward = next((s for s in sectors if abs(s["pan_deg"] - 90.0) < 1e-6), None)
    if forward is None or float(forward["clear_cm"]) < float(EXPLORE_SPIN_STALL_MIN_CLEAR_CM):
        return False
    nudge_in = float(EXPLORE_SPIN_STALL_NUDGE_IN)
    forward_result = navigation.robotDriveDistance(nudge_in, speed=speed)
    if navigation.abort_requested():
        return False
    if forward_result.ok:
        return True
    direction, _clear_cm = choose_direction(f"{label}-spin-recover", sectors)
    # safety=True -- robotArcDistance defaults to False (opt-in), unlike robotDriveDistance's own
    # forward nudge above, which forces it on internally regardless. This is forward motion (an
    # arc following a positive `nudge_in`, same as _forward_arc's own reasoning in
    # navigation/escape.py), so the proximity/overhead gates must be armed here too.
    arc_result = navigation.robotArcDistance(nudge_in, 0.3 * float(direction or 1), speed=speed, safety=True)
    if navigation.abort_requested():
        return False
    return bool(arc_result.ok)


def drive_route_step(
    label, state, mapper, *, servokit, imuReader, encoderTracker, sensorHub, servo_pan_channel, speed,
    overhead_stop_cm=None,
) -> tuple[str, float]:
    """Follow state["path"] by one primitive. Returns (outcome, travelled_cm); see the module constants.
    `overhead_stop_cm`: the 8x8 overhead stop distance for its lines and arcs, None for the default."""
    pose = mapper.pose
    pop_reached_waypoints(state["path"], pose, state)
    if not state["path"]:
        return ARRIVED, 0.0
    free = state.get("route_free")
    is_free = free.is_free if free is not None else (lambda _x, _y: True)
    prim, prims = plan_next_primitive(label, pose, state["path"], state, is_free)
    mapper.set_current_path(sample_route((pose.x_cm, pose.y_cm), prims, 5.0))
    if prim is None:
        return MOVED, 0.0
    if navigation.abort_requested():  # never START a motion after a stop request
        return STOP, 0.0
    result, travelled_cm, pops = execute_primitive(
        prim, pose, mapper, speed=speed, label=label, max_hop_cm=EXPLORE_SEGMENT_MAX_HOP_CM,
        sensor_hub=sensorHub, overhead_stop_cm=overhead_stop_cm,
    )
    if navigation.abort_requested():
        return STOP, 0.0

    if result.ok:
        state["consecutive_failures"] = 0
        state["spin_stall_recoveries"] = 0
        state["stuck_faults"] = 0
        state["stall_battery_min_pct"] = None
        if pops and state["path"]:
            state["leg_start"] = state["path"].pop(0)
        pop_reached_waypoints(state["path"], mapper.pose, state)
        return MOVED, travelled_cm

    note_stall_battery(state, sensorHub)
    spun = isinstance(prim, Spin)
    if spun and recover_from_spin_stall(label, servokit, sensorHub, servo_pan_channel, speed):
        state["path"] = []  # force a fresh replan from wherever this nudge left us
        if navigation.abort_requested():
            return STOP, 0.0
        # 2026-10-23 (hardware-observed, robot on a block): every spin faulted and every nudge
        # "succeeded" on encoder travel alone, so this branch looped forever. Spin faults that keep
        # coming back with no good move in between are not transient traction: the chassis is not
        # moving at all (wheels in the air, high-centered). Stop instead of nudging again.
        state["spin_stall_recoveries"] += 1
        if state["spin_stall_recoveries"] >= EXPLORE_SPIN_STALL_MAX_IN_A_ROW:
            logger.warning(
                "%s: %d spin stalls in a row, each 'recovered' by a nudge with no good move "
                "between -> chassis is not moving, stopping",
                label, state["spin_stall_recoveries"],
            )
            speak_status(stuck_message(label, sensorHub, state.get("stall_battery_min_pct")))
            return STOP, 0.0
        return FAILED, 0.0

    state["consecutive_failures"] += 1
    if not spun and result.status == "stopped_for_safety":
        clear_hazard(label, result, state, mapper, servokit, imuReader, encoderTracker, sensorHub, servo_pan_channel)
        state["after_hazard"] = True  # next move pivots in place, never arcs forward
        if navigation.abort_requested():
            return STOP, 0.0
        reason = str(getattr(result, "reason", "") or "")
        if reason.startswith("cliff_"):
            retire_target_past_cliff(label, state, reason)  # resets the failure count
    state["path"] = []  # the local picture changed either way -- force a replan
    mapper.set_current_path([])
    if state["consecutive_failures"] >= EXPLORE_TARGET_MAX_FAILURES:
        # Not being able to reach a goal is not being stuck: pick another goal, no corner escape.
        logger.warning(
            "%s: target %s failed %d times, blacklisting", label, state["target_cell"], state["consecutive_failures"],
        )
        state["blacklist"][state["target_cell"]] = monotonic()
        state["target_cell"] = None
        state["consecutive_failures"] = 0
    # A spin fault reaches here only after recover_from_spin_stall found no way out.
    state["stuck_faults"] = state["stuck_faults"] + 1 if chassis_held(result) else 0
    if state["stuck_faults"] >= EXPLORE_STUCK_FAULTS_BEFORE_ESCAPE:
        state["stuck_faults"] = 0
        escaped = run_corner_escape(
            label, servokit=servokit, mapper=mapper, imuReader=imuReader,
            encoderTracker=encoderTracker, sensorHub=sensorHub,
            servo_pan_channel=servo_pan_channel,
            escape_state=state["escape_state"], trigger=f"{label}-stuck",
        )
        if navigation.abort_requested():
            return STOP, 0.0
        # run_corner_escape's False return is terminal ("the caller stops the behavior rather than
        # driving back into the corner"), except when escape_state["relocated"]: the robot demonstrably
        # moved during the retry, so treating it as a give-up would throw away a robot that just proved
        # it isn't stuck.
        if not escaped and not state["escape_state"].get("relocated"):
            logger.warning("%s: corner escape gave up -> idle", label)
            return STOP, 0.0
    return FAILED, 0.0
