# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import math
from collections.abc import Callable
from time import monotonic, sleep
from typing import Optional

from config import (
    AUTONOMOUS_TILT_MAX_DEG,
    CAM_HOME_PAN_DEG,
    MAP_HAZARD_SWEEP_ARC_DEG,
    MAP_HAZARD_SWEEP_STEP_DEG,
    SERVO_TILT,
    SWEEP_FLOOR_GRAZE_TOL_DEG,
    SWEEP_FLOOR_RAYS_FREE,
    SWEEP_MAX_HIT_HEIGHT_CM,
    SWEEP_PAN_END_DEG,
    SWEEP_PAN_START_DEG,
    SWEEP_PAN_STEP_DEG,
    SWEEP_SERVO_SETTLE_SEC,
    VL53L5CX_FORWARD_OFFSET_CM,
    VL53L5CX_HEIGHT_CM,
    VL53L5CX_LATERAL_OFFSET_CM,
    VL53L5CX_PAN_LEVER_CM,
    VL53L5CX_RANGE_IS_DEPTH,
    VL53L5CX_TILT_DEG,
    VL53L5CX_TILT_LEVER_CM,
    VL53L5CX_TILT_LEVER_UP_CM,
    VL53L5CX_TILT_SENSOR_DEG,
    VL53L5CX_ZONE_COL_SIGN,
    VL53L5CX_ZONE_FOV_H_DEG,
    VL53L5CX_ZONE_FOV_V_DEG,
)
from drivers.sensor_freshness import fresh_distance_array
from drivers.servo import servoMove
from drivers.tof_status import VALID_TARGET_STATUSES
from mapping.head_geometry import (  # noqa: F401 -- re-exported, callers import it from here
    head_yaw_deg,
    sensor_elevation_deg,
)
from robot_cancellation import wait_cancelled
from robot_logging import get_logger

logger = get_logger("mapping/sweep")

# Robot frame convention: +X = forward, +Y = left, origin at robot center.
# Pan servo VL53L5CX_PAN_ZERO_DEG (94, measured -- not 90) points the sensor along +X.
# Bearing convention: degrees CCW from +X, so left = positive, right = negative.
#
# VL53L5CX zone ordering (8×8, zone_idx = row*8 + col) — confirmed on hardware 2026-05-14:
#   row 0 = BOTTOM of FoV, row 7 = TOP  (mirrored from ST datasheet diagram)
#   col 0 = RIGHT of FoV, col 7 = LEFT  (mirrored from ST datasheet diagram)
#   i.e. zone (0,0) is bottom-right of the camera image when sensor faces forward.
#   VL53L5CX_ZONE_COL_SIGN = -1 corrects horizontal: col 0 → right bearing (-Y).
#   zone_v_deg uses (zone_row - 3.5) to correct vertical: row 0 → negative elevation (down).
#
# Adjust VL53L5CX_ZONE_COL_SIGN = -1 in config if the point cloud appears mirrored.


def _clamped_sweep_tilt_deg() -> float:
    """VL53L5CX_TILT_DEG clamped to AUTONOMOUS_TILT_MAX_DEG -- see that constant's comment in
    config.py (2026-09-10 pan/tilt mount self-obstruction). A no-op today (100 < 105). ⚠️ If
    VL53L5CX_TILT_DEG is ever raised past the limit, the elevation projection below still uses
    the FIXED VL53L5CX_TILT_SENSOR_DEG rather than deriving it from the actual commanded angle
    the way navigation/escape.py's sensor_elevation_deg() does -- that would need fixing at the
    same time, or a clamp here would silently desync the commanded tilt from the math."""
    return min(float(VL53L5CX_TILT_DEG), float(AUTONOMOUS_TILT_MAX_DEG))


def _tilt_lever(elev_deg: float) -> tuple[float, float]:
    """(forward, up) of the sensor from the tilt axis, in the head's own frame, at this elevation."""
    e = math.radians(elev_deg)
    return (VL53L5CX_TILT_LEVER_CM * math.cos(e) - VL53L5CX_TILT_LEVER_UP_CM * math.sin(e),
            VL53L5CX_TILT_LEVER_CM * math.sin(e) + VL53L5CX_TILT_LEVER_UP_CM * math.cos(e))


def sensor_pose_robot(pan_deg: float, tilt_sensor_deg: float) -> tuple[float, float, float, float]:
    """(x_cm, y_cm, z_cm, yaw_deg) of the 8x8 in the robot frame for a pan servo command and a sensor
    elevation. The head swings the sensor on levers about both axes (config VL53L5CX_*_LEVER_*), so
    its position is not fixed: VL53L5CX_FORWARD/LATERAL_OFFSET_CM and VL53L5CX_HEIGHT_CM are where it
    sits at straight-ahead and VL53L5CX_TILT_SENSOR_DEG, and this moves it from there."""
    yaw = head_yaw_deg(pan_deg)
    f_ref, u_ref = _tilt_lever(VL53L5CX_TILT_SENSOR_DEG)
    f, u = _tilt_lever(tilt_sensor_deg)
    reach = VL53L5CX_PAN_LEVER_CM + (f - f_ref)  # sensor ahead of the pan axis, head frame
    y_rad = math.radians(yaw)
    x = (VL53L5CX_FORWARD_OFFSET_CM - VL53L5CX_PAN_LEVER_CM) + reach * math.cos(y_rad)
    y = VL53L5CX_LATERAL_OFFSET_CM + reach * math.sin(y_rad)
    z = VL53L5CX_HEIGHT_CM + (u - u_ref)
    return x, y, z, yaw


def zone_to_robot_xyz(
    zone_row: int,
    zone_col: int,
    range_mm: float,
    pan_deg: float,
    *,
    tilt_sensor_deg: float = VL53L5CX_TILT_SENSOR_DEG,
) -> Optional[tuple[float, float, float]]:
    """
    Convert one VL53L5CX zone measurement to (x_cm, y_cm, z_cm) in the robot frame:
    x forward, y left, z height above the floor. No height filtering — callers apply
    their own band. Returns None only for a non-positive range or a near-vertical ray.

    pan_deg: the PAN SERVO command (head_yaw_deg() turns it into a real bearing).
    tilt_sensor_deg: sensor elevation from horizontal (positive = up) -- sensor_elevation_deg() of
    the tilt servo command, plus chassis pitch if the caller has it.

    The reported range is forward DEPTH along the sensor's boresight (VL53L5CX_RANGE_IS_DEPTH), not
    distance along the zone's ray: an outer zone's hit is depth / cos(its off-axis angle) away.
    """
    if range_mm <= 0:
        return None

    # Zone ray in the sensor's own frame (x boresight, y left, z up), evenly spaced in angle.
    # Hardware-confirmed 2026-05-14: col 0 is physically RIGHT (-Y), row 0 is physically BOTTOM.
    # VL53L5CX_ZONE_COL_SIGN = -1 applies the mirror so positive = left = +Y.
    a = math.radians(VL53L5CX_ZONE_COL_SIGN * (3.5 - zone_col) * VL53L5CX_ZONE_FOV_H_DEG)
    b = math.radians((zone_row - 3.5) * VL53L5CX_ZONE_FOV_V_DEG)
    rx, ry, rz = math.cos(b) * math.cos(a), math.cos(b) * math.sin(a), math.sin(b)
    r_cm = range_mm / 10.0
    t = r_cm / rx if VL53L5CX_RANGE_IS_DEPTH else r_cm  # distance along the ray

    # Tilt the ray by the sensor elevation (about the head's y axis, nose up = +).
    e = math.radians(tilt_sensor_deg)
    hx = rx * math.cos(e) - rz * math.sin(e)
    hz = rx * math.sin(e) + rz * math.cos(e)

    # Discard rays aimed more than 85° from horizontal — hits floor or ceiling.
    if abs(math.degrees(math.atan2(hz, math.hypot(hx, ry)))) > 85.0:
        return None

    sx, sy, sz, yaw = sensor_pose_robot(pan_deg, tilt_sensor_deg)
    c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    x = sx + t * (hx * c - ry * s_)
    y = sy + t * (hx * s_ + ry * c)
    z_hit_cm = sz + t * hz
    return x, y, z_hit_cm


def classify_zone(
    zone_row: int,
    zone_col: int,
    range_mm: float,
    pan_deg: float,
    *,
    tilt_sensor_deg: float = 0.0,
) -> Optional[tuple[str, float, float]]:
    """
    ("hit", x_cm, y_cm) for an obstacle inside the map height band, ("floor", x_cm, y_cm) for a
    zone that landed on the floor (z < 5 cm), or None for anything else (too high, grazing, too
    steep). A floor hit is not an obstacle but it is free-space evidence: the ray reached the floor
    without striking anything (see SWEEP_FLOOR_RAYS_FREE).
    """
    xyz = zone_to_robot_xyz(zone_row, zone_col, range_mm, pan_deg, tilt_sensor_deg=tilt_sensor_deg)
    if xyz is None:
        return None
    x, y, z_hit_cm = xyz
    if z_hit_cm < 5.0:
        return ("floor", x, y)
    xy = zone_to_robot_xy(zone_row, zone_col, range_mm, pan_deg, tilt_sensor_deg=tilt_sensor_deg)
    return None if xy is None else ("hit", xy[0], xy[1])


def zone_to_robot_xy(
    zone_row: int,
    zone_col: int,
    range_mm: float,
    pan_deg: float,
    *,
    tilt_sensor_deg: float = 0.0,
) -> Optional[tuple[float, float]]:
    """
    Convert one VL53L5CX zone measurement to (x_cm, y_cm) in robot frame for mapping.
    Wraps zone_to_robot_xyz and discards hits outside the useful map height band:
    < 5 cm → floor noise; > SWEEP_MAX_HIT_HEIGHT_CM → ray passed over a short obstacle
    and hit the wall behind it. Returns None if the ray is aimed too steeply.
    """
    xyz = zone_to_robot_xyz(zone_row, zone_col, range_mm, pan_deg, tilt_sensor_deg=tilt_sensor_deg)
    if xyz is None:
        return None
    x, y, z_hit_cm = xyz
    if z_hit_cm < 5.0 or z_hit_cm > SWEEP_MAX_HIT_HEIGHT_CM:
        return None
    sx, sy, sz, _yaw = sensor_pose_robot(pan_deg, tilt_sensor_deg)
    if z_hit_cm < sz:
        reach_cm = math.sqrt((x - sx) ** 2 + (y - sy) ** 2 + (z_hit_cm - sz) ** 2)
        if z_hit_cm < reach_cm * math.sin(math.radians(SWEEP_FLOOR_GRAZE_TOL_DEG)):
            return None
    return x, y


def detect_forward_overhead_hazard(
    distance_array,
    *,
    pan_deg: float = 90.0,
    tilt_sensor_deg: float = VL53L5CX_TILT_SENSOR_DEG,
    stop_distance_cm: float,
    min_height_cm: float,
    max_height_cm: float,
    half_width_cm: float,
    min_zones: int,
) -> tuple[bool, dict]:
    """
    Scan a forward-facing VL53L5CX 8x8 frame for anything inside the robot's collision
    volume: ahead (0 < x <= stop_distance_cm), within +-half_width_cm laterally, and at a
    height that would strike the robot body (min_height_cm..max_height_cm). Catches LOW
    OVERHANGS (a chair seat, table edge) that the low, floor-pitched proximity sensors pass
    under. `distance_array` is a latest_distance_array() dict (or None).

    Returns (is_hazard, info); info has zone_count, min_x_cm, closest (x,y,z,row,col), and
    the full hit list (nearest first). Assumes the pan servo is at 90 (forward).
    """
    info: dict = {"zone_count": 0, "min_x_cm": None, "closest": None, "hits": []}
    if not distance_array:
        info["reason"] = "no-frame"
        return False, info
    distances = distance_array.get("distance_mm") or []
    statuses = distance_array.get("target_status") or []
    hits = []
    for idx, (d, s) in enumerate(zip(distances, statuses)):
        if int(s) not in VALID_TARGET_STATUSES or float(d) <= 0.0:
            continue
        row, col = divmod(idx, 8)
        xyz = zone_to_robot_xyz(row, col, float(d), pan_deg, tilt_sensor_deg=tilt_sensor_deg)
        if xyz is None:
            continue
        x, y, z = xyz
        if 0.0 < x <= stop_distance_cm and abs(y) <= half_width_cm and min_height_cm <= z <= max_height_cm:
            hits.append((round(x, 1), round(y, 1), round(z, 1), row, col))
    hits.sort(key=lambda h: h[0])
    info["hits"] = hits
    info["zone_count"] = len(hits)
    if hits:
        info["min_x_cm"] = hits[0][0]
        info["closest"] = hits[0]
    return (len(hits) >= int(min_zones)), info


def forward_clearance_cm(
    distance_array,
    *,
    pan_deg: float = 90.0,
    tilt_sensor_deg: float = VL53L5CX_TILT_SENSOR_DEG,
    min_height_cm: float,
    max_height_cm: float,
    half_width_cm: float,
) -> tuple[Optional[float], dict]:
    """
    Documentation/BALANCE_PLAN.md Phase 2: minimum forward clearance in the robot's collision corridor, for the
    approach governor. Shares `zone_to_robot_xyz`'s projection with `detect_forward_overhead_hazard`
    (same corridor/height-band arguments, typically the same SCAN_OVERHEAD_* constants the caller
    already uses for that detector) so the two cannot drift apart -- but drops the
    `stop_distance_cm` bound and reports the actual minimum x instead of a boolean, so a caller can
    taper speed continuously as that distance shrinks instead of only reacting at one fixed line.

    Returns (min_x_cm, info). `min_x_cm` is None when no zone landed in the corridor -- an empty
    corridor is ambiguous between "clear" and "not looking" (e.g. the head panned away), and this
    function does not resolve that ambiguity; see `motion_dynamics.ApproachGovernor`'s own
    docstring for why the caller is expected to treat None as "clear" (coverage fails open) rather
    than as missing data. `info` carries zone_count/hits for diagnostics, same shape as
    `detect_forward_overhead_hazard`'s info dict.
    """
    info: dict = {"zone_count": 0, "min_x_cm": None, "closest": None, "hits": []}
    if not distance_array:
        info["reason"] = "no-frame"
        return None, info
    distances = distance_array.get("distance_mm") or []
    statuses = distance_array.get("target_status") or []
    hits = []
    for idx, (d, s) in enumerate(zip(distances, statuses)):
        if int(s) not in VALID_TARGET_STATUSES or float(d) <= 0.0:
            continue
        row, col = divmod(idx, 8)
        xyz = zone_to_robot_xyz(row, col, float(d), pan_deg, tilt_sensor_deg=tilt_sensor_deg)
        if xyz is None:
            continue
        x, y, z = xyz
        if 0.0 < x and abs(y) <= half_width_cm and min_height_cm <= z <= max_height_cm:
            hits.append((round(x, 1), round(y, 1), round(z, 1), row, col))
    hits.sort(key=lambda h: h[0])
    info["hits"] = hits
    info["zone_count"] = len(hits)
    if not hits:
        return None, info
    info["min_x_cm"] = hits[0][0]
    info["closest"] = hits[0]
    return hits[0][0], info


def _fresh_hub_distance_array(sensorHub, timeout_sec: float = 1.2):
    """Wait for a frame captured after this call; None (timeout, STOP) skips this pan step."""
    import navigation

    return fresh_distance_array(sensorHub, timeout_sec, label="sweep", cancelled=navigation.abort_requested)


def run_live_sweep(
    servokit,
    sensorHub,
    servo_pan_channel,
    *,
    pan_start: float = SWEEP_PAN_START_DEG,
    pan_end: float = SWEEP_PAN_END_DEG,
    pan_step: float = SWEEP_PAN_STEP_DEG,
    settle_sec: float = SWEEP_SERVO_SETTLE_SEC,
    frame_timeout_sec: float = 1.2,
    on_step: Optional[Callable[[float, float], None]] = None,
) -> list[dict]:
    """Mapping sweep for the LIVE process, sourced from SensorHub rather than a raw sensor handle.

    Moves the pan servo and waits for a published frame captured after each move.
    The daemon remains the sole sensor owner.

    Returns points (x_cm/y_cm/pan_deg/zone_row/zone_col/range_mm),
    so callers can feed the result straight into SimpleMapper.update_from_point_cloud unchanged.
    `on_step(pan_deg, settled_ts)` runs at each pan step once the servo has settled (`settled_ts` is that monotonic()
    instant), so a caller can look at the camera at every head angle the sweep visits.
    With SWEEP_FLOOR_RAYS_FREE, floor hits are included too, tagged `"floor": True` -- free-space
    rays only, never obstacles. Anything else consuming these points must skip them.
    """
    import navigation

    cancelled = navigation.abort_requested
    if cancelled():
        return []
    servoMove(servokit, SERVO_TILT, _clamped_sweep_tilt_deg(), cancelled=cancelled)
    if wait_cancelled(settle_sec, cancelled, sleep):
        return []

    points: list[dict] = []
    for pan_deg in _pan_steps(pan_start, pan_end, pan_step):
        if cancelled():
            return []
        servoMove(servokit, servo_pan_channel, pan_deg, cancelled=cancelled)
        if wait_cancelled(settle_sec, cancelled, sleep):
            return []
        settled_ts = monotonic()

        frame = _fresh_hub_distance_array(sensorHub, timeout_sec=frame_timeout_sec)
        if cancelled():
            return []
        if on_step is not None:
            on_step(pan_deg, settled_ts)
            if cancelled():
                return []
        if not frame:
            continue
        distances = frame.get("distance_mm") or []
        statuses = frame.get("target_status") or []
        for idx, (d, s) in enumerate(zip(distances, statuses)):
            if int(s) not in VALID_TARGET_STATUSES or float(d) <= 0.0:
                continue
            row, col = divmod(idx, 8)
            zone = classify_zone(row, col, float(d), pan_deg, tilt_sensor_deg=VL53L5CX_TILT_SENSOR_DEG)
            if zone is None:
                continue
            kind, x, y = zone
            if kind == "floor" and not SWEEP_FLOOR_RAYS_FREE:
                continue
            point = {
                "x_cm": round(x, 2),
                "y_cm": round(y, 2),
                "pan_deg": pan_deg,
                "zone_row": row,
                "zone_col": col,
                "range_mm": round(float(d), 1),
            }
            if kind == "floor":
                point["floor"] = True
            points.append(point)

    if cancelled():
        return []
    servoMove(servokit, servo_pan_channel, CAM_HOME_PAN_DEG, cancelled=cancelled)  # home for the next drive
    return [] if cancelled() else points


def _pan_steps(start: float, end: float, step: float) -> list[float]:
    steps = []
    angle = start
    while angle <= end + 1e-6:
        steps.append(round(angle, 1))
        angle += step
    return steps


def run_hazard_sweep(
    mapper, servokit, sensorHub, servo_pan_channel, on_step: Optional[Callable[[float, float], None]] = None,
) -> int:
    """Map one configured forward hazard sweep, shared by explore and goto. `on_step`: see run_live_sweep."""
    half = float(MAP_HAZARD_SWEEP_ARC_DEG) / 2.0
    points = run_live_sweep(
        servokit, sensorHub, servo_pan_channel,
        pan_start=CAM_HOME_PAN_DEG - half, pan_end=CAM_HOME_PAN_DEG + half,
        pan_step=float(MAP_HAZARD_SWEEP_STEP_DEG),
        on_step=on_step,
    )
    if not points:
        return 0
    mapper.update_from_point_cloud(points)
    return len(points)
