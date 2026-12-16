# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Receding-horizon route following, shared by goto, explore and scan.

A route is a list of world-frame waypoints (cm). Every tick re-smooths it from the CURRENT fused
pose into straight lines joined by arcs (`mapping.path_smoothing`) and runs only the first
primitive, with the ordinary blocking, safety-gated navigation calls -- so arc slip and drift never
accumulate against a stale plan (Documentation/plan-archive/GOTO_PATH_PLAN.md §3.3).

`state` is the caller's own behavior dict. This module reads and writes these keys in it:
`leg_start` (the last waypoint reached, for cross-track rejoin and the passed-waypoint test),
`after_hazard` (set by the caller after a safety stop: the next start manoeuvre pivots in place,
never arcs forward into whatever stopped it) and `last_spin_sign` (small-spin pingpong skip).

The GOTO_ARC_* / GOTO_SKIP_SPIN_* / GOTO_CROSS_TRACK_* / GOTO_REJOIN_* constants tune it for every
caller; they keep their goto names because goto introduced them.
"""

from __future__ import annotations

import math
from typing import Any

import navigation
from config import (
    GOTO_ARC_EFFECTIVE_TRACK_WIDTH_CM,
    GOTO_ARC_ENABLE,
    GOTO_ARC_MAX_CORNER_TURN_DEG,
    GOTO_ARC_MAX_RADIUS_CM,
    GOTO_ARC_MIN_EXEC_CM,
    GOTO_ARC_MIN_RADIUS_CM,
    GOTO_CROSS_TRACK_TOL_CM,
    GOTO_MIN_MOVE_CM,
    GOTO_REJOIN_LOOKAHEAD_MAX_CM,
    GOTO_REJOIN_LOOKAHEAD_MIN_CM,
    GOTO_SEGMENT_MAX_HOP_CM,
    GOTO_SKIP_SPIN_MAX_DEG,
    GOTO_SKIP_SPIN_SHORT_LEG_CM,
    GOTO_START_ARC_MAX_TURN_DEG,
    GOTO_START_STRAIGHT_TOL_DEG,
    GOTO_WAYPOINT_REACHED_CM,
)
from mapping.path_smoothing import (
    Arc,
    Line,
    SmoothingParams,
    Spin,
    arc_drive_command,
    normalize_deg,
    smooth_route,
)
from navigation.runtime import hold_for_gyro_recal
from robot_logging import get_logger

logger = get_logger("navigation/route_follow")

SMOOTHING = SmoothingParams(
    min_radius_cm=GOTO_ARC_MIN_RADIUS_CM,
    max_radius_cm=GOTO_ARC_MAX_RADIUS_CM,
    max_corner_turn_deg=GOTO_ARC_MAX_CORNER_TURN_DEG,
    start_arc_max_turn_deg=GOTO_START_ARC_MAX_TURN_DEG,
    start_straight_tol_deg=GOTO_START_STRAIGHT_TOL_DEG,
)


def describe(prim) -> str:
    if isinstance(prim, Spin):
        return f"spin turn_ccw_deg={prim.turn_ccw_deg:.1f}"
    if isinstance(prim, Line):
        return f"line len_cm={prim.length_cm:.1f}"
    return f"arc r_cm={prim.radius_cm:.1f} sweep_ccw_deg={prim.sweep_ccw_deg:.1f} len_cm={prim.length_cm:.1f}"


def rejoin_point(leg_start, leg_end, pose):
    """Cross-track correction (Documentation/plan-archive/GOTO_PATH_PLAN.md §3.3). If the pose is more than
    GOTO_CROSS_TRACK_TOL_CM off the planned leg leg_start->leg_end, return a point back ON the leg,
    a look-ahead distance (~4x the error, clamped) past the pose's projection -- smoothing then
    steers there with a CS arc. None when on track, when there is no leg, or when the projection
    is already within one look-ahead of the leg's end (just aim at the waypoint)."""
    if leg_start is None:
        return None
    ax, ay = leg_start
    bx, by = leg_end
    lx, ly = bx - ax, by - ay
    leg_len = math.hypot(lx, ly)
    if leg_len < 1e-6:
        return None
    ux, uy = lx / leg_len, ly / leg_len
    px, py = pose.x_cm - ax, pose.y_cm - ay
    along = px * ux + py * uy
    cross = -px * uy + py * ux
    if abs(cross) <= GOTO_CROSS_TRACK_TOL_CM:
        return None
    lookahead = min(max(4.0 * abs(cross), GOTO_REJOIN_LOOKAHEAD_MIN_CM), GOTO_REJOIN_LOOKAHEAD_MAX_CM)
    target_along = max(along, 0.0) + lookahead
    if target_along >= leg_len:
        return None
    return ax + ux * target_along, ay + uy * target_along


def without_pop(prim):
    if isinstance(prim, Line):
        return Line(prim.start, prim.end, pops_waypoint=False)
    if isinstance(prim, Spin):
        return prim
    return Arc(prim.center, prim.radius_cm, prim.start, prim.end, prim.start_heading_deg, prim.sweep_ccw_deg)


def pop_reached_waypoints(path, pose, state=None, *, final_tolerance_cm=GOTO_WAYPOINT_REACHED_CM) -> None:
    """Drop leading waypoints the robot has reached or already driven past.

    Reached = within GOTO_WAYPOINT_REACHED_CM (the final waypoint uses `final_tolerance_cm`; goto
    passes its looser standoff tolerance, since its visual final approach, or _face_tag, finishes
    the job from there). Passed (intermediate waypoints only) = the pose's projection onto the leg
    leg_start->waypoint is within GOTO_WAYPOINT_REACHED_CM of the leg's end or beyond it: a
    near-collinear waypoint sits mid-way along a straight hop and would otherwise never come
    within the radius -- and the next tick would then turn around to go back for it."""
    while path:
        is_last = len(path) == 1
        tol = final_tolerance_cm if is_last else GOTO_WAYPOINT_REACHED_CM
        wx, wy = path[0]
        reached = math.hypot(wx - pose.x_cm, wy - pose.y_cm) <= tol
        if not reached and not is_last and state is not None and state.get("leg_start"):
            ax, ay = state["leg_start"]
            leg_len = math.hypot(wx - ax, wy - ay)
            if leg_len > 1e-6:
                along = ((pose.x_cm - ax) * (wx - ax) + (pose.y_cm - ay) * (wy - ay)) / leg_len
                reached = along >= leg_len - GOTO_WAYPOINT_REACHED_CM
        if not reached:
            return
        popped = path.pop(0)
        if state is not None:
            state["leg_start"] = popped


def drive_cm(prim):
    """How far a straight drive `execute_primitive` would make for `prim`: a line's length, a short
    arc's chord; None for a spin or an arc driven as an arc."""
    if isinstance(prim, Line):
        return prim.length_cm
    if isinstance(prim, Arc) and prim.length_cm < float(GOTO_ARC_MIN_EXEC_CM):
        return math.hypot(prim.end[0] - prim.start[0], prim.end[1] - prim.start[1])
    return None


def plan_next_primitive(label, pose, path, state, is_free):
    """Smooth the remaining route from `pose` and pick the one primitive to run this tick.

    Returns (prim, prims): `prims` is the whole smoothed route (for the web map's route overlay);
    `prim` is None when every leading move was too short to drive -- the waypoint it ended on is
    then counted as reached, so the caller just ticks again. `path` must not be empty."""
    rejoin = rejoin_point(state.get("leg_start"), path[0], pose)
    waypoints = ([rejoin] if rejoin is not None else []) + path
    prims = smooth_route(
        (pose.x_cm, pose.y_cm, pose.theta_deg), waypoints, SMOOTHING, is_free,
        arcs_enabled=GOTO_ARC_ENABLE, pivot_start=bool(state.pop("after_hazard", False)),
    )
    if rejoin is not None:
        # The rejoin point is steering-only: never let it consume the real next waypoint.
        prims = [without_pop(p) for p in prims]
    route = list(prims)
    # A leading move too short to drive would complete without moving and be planned again next
    # tick, forever: count it as done (its waypoint, if it ends on one, as reached) instead.
    while prims:
        move_cm = drive_cm(prims[0])
        if move_cm is None or move_cm >= GOTO_MIN_MOVE_CM:
            break
        tiny = prims.pop(0)
        logger.info("%s: skipping a %.1f cm move (too short to drive)", label, move_cm)
        if getattr(tiny, "pops_waypoint", False) and path:  # a Line or an Arc, never a Spin
            state["leg_start"] = path.pop(0)
    if not prims:
        if path:
            path.pop(0)
        return None, route

    prim = prims[0]
    if isinstance(prim, Spin) and len(prims) > 1 and isinstance(prims[1], Line):
        small = abs(prim.turn_ccw_deg) < GOTO_SKIP_SPIN_MAX_DEG
        last_sign = state.get("last_spin_sign", 0)
        pingpong = small and last_sign != 0 and last_sign * prim.turn_ccw_deg < 0
        if small and (pingpong or prims[1].length_cm <= GOTO_SKIP_SPIN_SHORT_LEG_CM):
            logger.info(
                "%s: skipping %.1f deg spin (%s), driving the %.0f cm line from the current heading",
                label, prim.turn_ccw_deg, "reversal of the last spin" if pingpong else "short leg",
                prims[1].length_cm,
            )
            prim = prims[1]
    state["last_spin_sign"] = (
        (1 if prim.turn_ccw_deg > 0 else -1) if isinstance(prim, Spin) else 0
    )
    return prim, route


def execute_primitive(
    prim, pose, mapper, *, speed=None, label="goto", max_hop_cm=GOTO_SEGMENT_MAX_HOP_CM, sensor_hub=None,
    overhead_stop_cm=None,
):
    """Run ONE smoothed primitive with the ordinary blocking, safety-gated navigation calls.
    Returns (result, travelled_cm, pops_waypoint). Spins are in-place; lines/arcs are forward with
    safety=True. A line longer than `max_hop_cm` is driven one hop at a time (the next tick
    re-smooths and drives the rest), so the caller's tag checks run along a long straight leg.
    Holds first when the gyro bias is stale (navigation.runtime.hold_for_gyro_recal, `sensor_hub`).
    `overhead_stop_cm`: the lines' and arcs' 8x8 overhead stop distance, None for the default."""
    hold_for_gyro_recal(label, sensor_hub)
    speed_kwargs = {} if speed is None else {"speed": float(speed)}
    if isinstance(prim, Spin):
        return navigation.robotSpin(-prim.turn_ccw_deg, **speed_kwargs), 0.0, False
    forward_kwargs: dict[str, Any] = dict(speed_kwargs)
    if overhead_stop_cm is not None:
        forward_kwargs["overhead_stop_cm"] = float(overhead_stop_cm)
    if isinstance(prim, Line):
        hop_cm = min(prim.length_cm, float(max_hop_cm))
        result = navigation.robotDriveDistance(hop_cm / 2.54, **forward_kwargs)
        return result, hop_cm, prim.pops_waypoint and hop_cm >= prim.length_cm - 1e-6
    # Arc
    if prim.length_cm < float(GOTO_ARC_MIN_EXEC_CM):
        chord_cm = math.hypot(prim.end[0] - prim.start[0], prim.end[1] - prim.start[1])
        result = navigation.robotDriveDistance(chord_cm / 2.54, **forward_kwargs)
        return result, chord_cm, prim.pops_waypoint
    outer_in, bias = arc_drive_command(prim, GOTO_ARC_EFFECTIVE_TRACK_WIDTH_CM)
    result = navigation.robotArcDistance(outer_in, bias, safety=True, **forward_kwargs)
    after = mapper.pose
    measured = normalize_deg(after.theta_deg - pose.theta_deg)
    # Calibration line for GOTO_ARC_EFFECTIVE_TRACK_WIDTH_CM (see config.py /
    # Documentation/plan-archive/GOTO_PATH_PLAN.md §5).
    logger.debug(
        "%s: arc r_cm=%.1f bias=%+.3f outer_in=%.2f "
        "planned_deg=%+.1f measured_deg=%+.1f ok=%s",
        label, prim.radius_cm, bias, outer_in, prim.sweep_ccw_deg, measured, result.ok,
    )
    return result, prim.length_cm, prim.pops_waypoint
