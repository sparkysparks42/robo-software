# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Turn a planned polyline into straight lines joined by smooth arcs. Documentation/plan-archive/GOTO_PATH_PLAN.md §3.2.

Pure module, same stance as mapping/planner.py: plain floats/tuples in, primitives out, no
hardware or navigation imports -- so it can be replayed offline against a saved map.npz and unit
tested without a robot. Frames: world cm, headings in degrees, standard-math CCW-positive (the
same frame as `mapper.pose`). Conversion to navigation's CW-positive spin / turn_bias
conventions happens only in `arc_drive_command` and in the caller.

Primitives:
- `Spin(turn_ccw_deg)`: in-place pivot, used only where an arc doesn't fit.
- `Line(start, end)`: straight segment.
- `Arc(center, radius_cm, start, end, start_heading_deg, sweep_ccw_deg)`: constant-radius turn,
  tangent to whatever precedes/follows it. `pops_waypoint` marks the corner fillet of the first
  remaining waypoint, so the caller knows that waypoint has been rounded once the arc completes.

`smooth_route` builds (a) a start manoeuvre -- a Dubins-style curve-then-straight (CS) turn onto
the first leg, or an in-place spin when the heading error is too large for a sensible arc -- and
(b) a circular fillet at every interior waypoint, each validated against an `is_free(x_cm, y_cm)`
callback and shrunk (down to a minimum radius) until its sampled centerline stays clear, else
replaced by a spin at the vertex.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Union

Point = tuple[float, float]


@dataclass(frozen=True)
class Spin:
    turn_ccw_deg: float
    at: Point


@dataclass(frozen=True)
class Line:
    start: Point
    end: Point
    pops_waypoint: bool = False   # True when `end` IS the first remaining waypoint (no fillet there)

    @property
    def length_cm(self) -> float:
        return math.hypot(self.end[0] - self.start[0], self.end[1] - self.start[1])


@dataclass(frozen=True)
class Arc:
    center: Point
    radius_cm: float
    start: Point
    end: Point
    start_heading_deg: float
    sweep_ccw_deg: float          # + = left/CCW turn, - = right/CW turn
    pops_waypoint: bool = False   # True for the corner fillet of the first remaining waypoint

    @property
    def length_cm(self) -> float:
        return abs(math.radians(self.sweep_ccw_deg)) * self.radius_cm


Primitive = Union[Spin, Line, Arc]


@dataclass(frozen=True)
class SmoothingParams:
    min_radius_cm: float
    max_radius_cm: float
    max_corner_turn_deg: float     # sharper corners keep an in-place spin
    start_arc_max_turn_deg: float  # larger initial heading errors spin in place first
    min_turn_deg: float = 1.0      # below this a corner is treated as straight
    # Start heading errors below this are driven straight, uncorrected: an in-place spin this small
    # is a no-op on this robot (navigation's SPIN_COAST_COMP_DEG deadband), and a CS arc this small
    # is a few-cm creep -- simulation found both looping forever, one tick at a time. The next
    # receding-horizon tick corrects the residual from wherever the straight hop ends.
    start_straight_tol_deg: float = 6.0
    sample_step_cm: float = 5.0    # arc validation + overlay sampling resolution
    shrink_factor: float = 0.7


def normalize_deg(deg: float) -> float:
    """Wrap to (-180, 180] -- same rule as mapping.planner.normalize_deg (duplicated to keep this
    module import-free of the planner's scipy dependency)."""
    while deg > 180.0:
        deg -= 360.0
    while deg <= -180.0:
        deg += 360.0
    return deg


def _heading_deg(a: Point, b: Point) -> float:
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


def _dist(a: Point, b: Point) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def arc_points(arc: Arc, step_cm: float) -> list[Point]:
    """Points along an arc's centerline from start to end inclusive, at most `step_cm` apart."""
    n = max(1, math.ceil(arc.length_cm / max(step_cm, 1e-6)))
    a0 = math.atan2(arc.start[1] - arc.center[1], arc.start[0] - arc.center[0])
    sweep = math.radians(arc.sweep_ccw_deg)
    return [
        (
            arc.center[0] + arc.radius_cm * math.cos(a0 + sweep * i / n),
            arc.center[1] + arc.radius_cm * math.sin(a0 + sweep * i / n),
        )
        for i in range(n + 1)
    ]


def _line_points(a: Point, b: Point, step_cm: float) -> list[Point]:
    n = max(1, math.ceil(_dist(a, b) / max(step_cm, 1e-6)))
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)]


def _all_free(points: list[Point], is_free: Callable[[float, float], bool]) -> bool:
    return all(is_free(x, y) for x, y in points)


def arc_from_heading(start: Point, heading_deg: float, radius_cm: float, sweep_ccw_deg: float) -> Arc:
    """Arc starting at `start`, tangent to `heading_deg`, turning `sweep_ccw_deg` at `radius_cm`."""
    h = math.radians(heading_deg)
    side = 1.0 if sweep_ccw_deg >= 0 else -1.0
    center = (start[0] - side * radius_cm * math.sin(h), start[1] + side * radius_cm * math.cos(h))
    a0 = math.atan2(start[1] - center[1], start[0] - center[0])
    a1 = a0 + math.radians(sweep_ccw_deg)
    end = (center[0] + radius_cm * math.cos(a1), center[1] + radius_cm * math.sin(a1))
    return Arc(center, radius_cm, start, end, heading_deg, sweep_ccw_deg)


def _cs_turn(start: Point, heading_deg: float, target: Point, radius_cm: float) -> Arc | None:
    """Curve-then-straight: the arc of `radius_cm` tangent to the current heading, turning toward
    `target`, that ends pointing exactly at `target`. None if `target` is inside the turning
    circle (no tangent exists at this radius)."""
    h = math.radians(heading_deg)
    rel = (target[0] - start[0], target[1] - start[1])
    lateral = -math.sin(h) * rel[0] + math.cos(h) * rel[1]   # + = target is to the left
    side = 1.0 if lateral >= 0 else -1.0
    center = (start[0] - side * radius_cm * math.sin(h), start[1] + side * radius_cm * math.cos(h))
    dcx, dcy = target[0] - center[0], target[1] - center[1]
    d = math.hypot(dcx, dcy)
    if d <= radius_cm + 1e-6:
        return None
    # Tangent point T on the circle such that T->target is tangent, travelling in `side` direction.
    base = math.atan2(dcy, dcx)
    off = math.acos(radius_cm / d)
    tangent_angle = base - side * off
    a0 = math.atan2(start[1] - center[1], start[0] - center[0])
    sweep = tangent_angle - a0
    # Travel direction: CCW (side=+1) needs a positive sweep in [0, 2pi), CW the mirror image.
    if side > 0:
        sweep %= 2 * math.pi
    else:
        sweep = -((-sweep) % (2 * math.pi))
    return arc_from_heading(start, heading_deg, radius_cm, math.degrees(sweep))


def _start_manoeuvre(
    pose: tuple[float, float, float],
    first_target: Point,
    params: SmoothingParams,
    is_free: Callable[[float, float], bool],
    max_leg_use_cm: float,
    pivot_start: bool = False,
) -> tuple[list[Primitive], Point, float]:
    """Primitives that take the robot from `pose` onto the straight leg toward `first_target`.
    Returns (primitives, point where the straight leg begins, heading along that leg)."""
    x, y, theta = pose
    start = (x, y)
    leg_heading = _heading_deg(start, first_target)
    err = normalize_deg(leg_heading - theta)
    if abs(err) < max(params.min_turn_deg, params.start_straight_tol_deg):
        return [], start, leg_heading
    if abs(err) <= params.start_arc_max_turn_deg and not pivot_start:
        r = params.max_radius_cm
        while r >= params.min_radius_cm - 1e-9:
            arc = _cs_turn(start, theta, first_target, r)
            if (
                arc is not None
                and abs(arc.sweep_ccw_deg) <= params.start_arc_max_turn_deg + params.min_turn_deg
                and arc.length_cm <= max_leg_use_cm
                and _all_free(arc_points(arc, params.sample_step_cm), is_free)
            ):
                return [arc], arc.end, _heading_deg(arc.end, first_target)
            r *= params.shrink_factor
    return [Spin(err, start)], start, leg_heading


def _fillet(
    vertex: Point, h_in_deg: float, h_out_deg: float, max_tangent_cm: float,
    params: SmoothingParams, is_free: Callable[[float, float], bool],
) -> Arc | None:
    """Largest valid fillet arc at `vertex` between an incoming leg heading and an outgoing one,
    or None if the corner is too sharp / no radius >= min fits / every candidate is blocked."""
    turn = normalize_deg(h_out_deg - h_in_deg)
    if abs(turn) > params.max_corner_turn_deg:
        return None
    half_tan = math.tan(math.radians(abs(turn)) / 2.0)
    if half_tan <= 1e-9:
        return None
    r = min(params.max_radius_cm, max_tangent_cm / half_tan)
    while r >= params.min_radius_cm - 1e-9:
        d = r * half_tan
        hi = math.radians(h_in_deg)
        t1 = (vertex[0] - d * math.cos(hi), vertex[1] - d * math.sin(hi))
        arc = arc_from_heading(t1, h_in_deg, r, turn)
        if _all_free(arc_points(arc, params.sample_step_cm), is_free):
            return Arc(arc.center, arc.radius_cm, arc.start, arc.end, arc.start_heading_deg, arc.sweep_ccw_deg)
        r *= params.shrink_factor
    return None


def smooth_route(
    pose: tuple[float, float, float],
    waypoints: list[Point],
    params: SmoothingParams,
    is_free: Callable[[float, float], bool],
    *,
    arcs_enabled: bool = True,
    pivot_start: bool = False,
) -> list[Primitive]:
    """Robot pose (x_cm, y_cm, theta_deg CCW) + remaining waypoints -> ordered primitives.

    `pivot_start=True` forces the start manoeuvre to be an in-place spin (never a CS arc): used
    for the first move after a safety stop, when the nose is against something and any forward
    arc would sweep straight back into it (found in simulation at a doorway jamb).

    With `arcs_enabled=False` this degrades to exactly the old behavior: spin to face each
    waypoint, drive straight to it (GOTO_ARC_ENABLE kill switch)."""
    if not waypoints:
        return []
    prims: list[Primitive] = []
    x, y, theta = pose

    if not arcs_enabled:
        cur, heading = (x, y), theta
        for i, wp in enumerate(waypoints):
            if _dist(cur, wp) < 1e-6:
                continue
            h = _heading_deg(cur, wp)
            turn = normalize_deg(h - heading)
            if abs(turn) >= params.min_turn_deg:
                prims.append(Spin(turn, cur))
            prims.append(Line(cur, wp, pops_waypoint=(i == 0)))
            cur, heading = wp, h
        return prims

    # Legs: pose -> wp0 -> wp1 ... ; each interior vertex may borrow up to half of each adjacent
    # leg for its fillet (the first leg's start and the last leg's end may give their full length
    # -- nothing else competes for them -- except the start manoeuvre also draws on leg 0).
    first_leg_len = _dist((x, y), waypoints[0])
    start_prims, leg_start, _ = _start_manoeuvre(
        pose, waypoints[0], params, is_free, max_leg_use_cm=first_leg_len, pivot_start=pivot_start,
    )
    prims.extend(start_prims)

    cur = leg_start
    for i, vertex in enumerate(waypoints):
        is_last = i == len(waypoints) - 1
        if is_last:
            if _dist(cur, vertex) > 1e-6:
                prims.append(Line(cur, vertex, pops_waypoint=(i == 0)))
            break
        nxt = waypoints[i + 1]
        h_in = _heading_deg(cur, vertex)
        h_out = _heading_deg(vertex, nxt)
        turn = normalize_deg(h_out - h_in)
        if abs(turn) < params.min_turn_deg:
            continue  # collinear: this vertex is just a point on a straight line
        in_len = _dist(cur, vertex)
        out_len = _dist(vertex, nxt)
        out_budget = out_len if i + 1 == len(waypoints) - 1 else out_len / 2.0
        max_tangent = min(in_len, out_budget)
        arc = _fillet(vertex, h_in, h_out, max_tangent, params, is_free) if max_tangent > 1e-6 else None
        if arc is None:
            if in_len > 1e-6:
                prims.append(Line(cur, vertex, pops_waypoint=(i == 0)))
            prims.append(Spin(turn, vertex))
            cur = vertex
            continue
        if _dist(cur, arc.start) > 1e-6:
            prims.append(Line(cur, arc.start))
        prims.append(Arc(
            arc.center, arc.radius_cm, arc.start, arc.end, arc.start_heading_deg, arc.sweep_ccw_deg,
            pops_waypoint=(i == 0),
        ))
        cur = arc.end
    return prims


def sample_route(pose_xy: Point, prims: list[Primitive], step_cm: float) -> list[Point]:
    """Dense world-frame polyline of a primitive list, for the web map's planned-path overlay."""
    pts: list[Point] = [pose_xy]
    for p in prims:
        if isinstance(p, Line):
            pts.extend(_line_points(p.start, p.end, step_cm)[1:])
        elif isinstance(p, Arc):
            pts.extend(arc_points(p, step_cm)[1:])
    return pts


def arc_drive_command(arc: Arc, track_width_cm: float) -> tuple[float, float]:
    """(outer_track_inches, turn_bias) for navigation.robotArcDistance.

    Differential kinematics about the chassis centerline: outer track radius r + W/2, inner
    r - W/2, bias = inner/outer. navigation's sign convention (controller._arc_track_speeds):
    turn_bias > 0 = right track inner = curves right/CW; < 0 curves left/CCW. `track_width_cm` is
    the EFFECTIVE (slip-inclusive) width -- see GOTO_ARC_EFFECTIVE_TRACK_WIDTH_CM in config.py."""
    half_w = float(track_width_cm) / 2.0
    r = max(float(arc.radius_cm), half_w + 1e-3)
    outer_cm = abs(math.radians(arc.sweep_ccw_deg)) * (r + half_w)
    bias_mag = (r - half_w) / (r + half_w)
    bias = -bias_mag if arc.sweep_ccw_deg > 0 else bias_mag
    return outer_cm / 2.54, bias


def arc_through_point(
    rel_forward_cm: float, rel_left_cm: float,
) -> tuple[float, float] | None:
    """Robot-frame target (forward, left) -> (radius_cm, sweep_ccw_deg) of the single arc tangent
    to the current heading that passes through it. None when the target is essentially dead
    ahead (a straight line is the answer) or behind the robot (no sensible forward arc)."""
    d2 = rel_forward_cm * rel_forward_cm + rel_left_cm * rel_left_cm
    if rel_forward_cm <= 0 or d2 < 1e-6:
        return None
    if abs(rel_left_cm) < 1e-3:
        return None
    radius = d2 / (2.0 * abs(rel_left_cm))
    # Central angle subtended: chord to target makes angle phi with heading; sweep = 2*phi.
    phi = math.atan2(rel_left_cm, rel_forward_cm)
    return radius, math.degrees(2.0 * phi)
