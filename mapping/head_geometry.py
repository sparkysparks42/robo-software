# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Pan/tilt head geometry shared by the 8x8 projection (mapping/sweep.py) and AprilTag
observations (mapping/tag_map.py). Config-only -- no driver imports, so the vision process can use it.

Tilt servo -> elevation (sensor_elevation_deg for the 8x8, camera_elevation_deg for the camera) lives here too,
so config-only callers (mapping/person_map.py) need not import mapping/sweep.py and its drivers.

Pan: a robot with a measured CAMERA_PAN_YAW_TABLE (config_local.py; hardware/head_calibration_procedure.md
Step 4) takes the camera's direction from it, and the 8x8's from the camera's; without one, both come from
the 8x8's linear VL53L5CX_PAN_GAIN / VL53L5CX_PAN_ZERO_DEG. See the VL53L5CX_PAN_* / VL53L5CX_CAM_* /
CAMERA_FORWARD_OFFSET_CM comments in config.py.
"""
from __future__ import annotations

import math

from config import (
    CAMERA_FORWARD_OFFSET_CM,
    CAMERA_LATERAL_OFFSET_CM,
    CAMERA_PAN_YAW_TABLE,
    CAMERA_TILT_ELEVATION_TABLE,
    MAP_PAN_SIGN,
    VL53L5CX_CAM_PITCH_DEG,
    VL53L5CX_CAM_YAW_DEG,
    VL53L5CX_FORWARD_OFFSET_CM,
    VL53L5CX_PAN_GAIN,
    VL53L5CX_PAN_LEVER_CM,
    VL53L5CX_PAN_ZERO_DEG,
    VL53L5CX_TILT_DEG,
    VL53L5CX_TILT_ELEVATION_TABLE,
    VL53L5CX_TILT_SENSOR_DEG,
)

# Beyond a table's ends, extend it along its last _EXTRAPOLATE_SPAN units: a single end step of a servo table can
# be anywhere from 0.1 to 2 deg, so its own slope would be a poor guide.
_EXTRAPOLATE_SPAN = 10.0


def _interp(pts, x: float) -> float:
    """Piecewise-linear y(x) through `pts` ((x, y), ... rising in x), extended linearly past either end."""
    x = float(x)
    if x < pts[0][0] or x > pts[-1][0]:
        if x < pts[0][0]:
            a = pts[0]
            b = next((q for q in pts if q[0] - a[0] >= _EXTRAPOLATE_SPAN), pts[-1])
        else:
            b = pts[-1]
            a = next((q for q in reversed(pts) if b[0] - q[0] >= _EXTRAPOLATE_SPAN), pts[0])
        return a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0])
    i = next(i for i in range(1, len(pts)) if x <= pts[i][0])
    (x0, y0), (x1, y1) = pts[i - 1], pts[i]
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)


def head_yaw_deg(pan_deg: float) -> float:
    """Physical head yaw for a PAN SERVO command, degrees CCW from robot +X (left = positive).
    This is the 8x8's boresight: the camera's yaw minus VL53L5CX_CAM_YAW_DEG with a CAMERA_PAN_YAW_TABLE,
    else the 8x8's measured gain and zero (not 1:1 about 90 or CAM_HOME_PAN_DEG)."""
    if CAMERA_PAN_YAW_TABLE:
        return camera_yaw_deg(pan_deg) - VL53L5CX_CAM_YAW_DEG
    return MAP_PAN_SIGN * VL53L5CX_PAN_GAIN * (float(pan_deg) - VL53L5CX_PAN_ZERO_DEG)


def camera_yaw_deg(pan_deg: float) -> float:
    """Camera optical-axis yaw for a PAN SERVO command, degrees CCW from robot +X. Interpolated from
    CAMERA_PAN_YAW_TABLE when the robot has one. Otherwise the 8x8's yaw plus VL53L5CX_CAM_YAW_DEG: the 8x8
    aims that far to the camera's RIGHT (+ = right), so the camera sits that much further LEFT.
    The camera looks straight ahead at CAM_STRAIGHT_PAN_DEG."""
    if CAMERA_PAN_YAW_TABLE:
        return _interp(CAMERA_PAN_YAW_TABLE, pan_deg)
    return head_yaw_deg(pan_deg) + VL53L5CX_CAM_YAW_DEG


def pan_for_camera_yaw_deg(yaw_deg: float) -> float:
    """Servo command for a physical camera yaw; caller applies mechanical limits."""
    if CAMERA_PAN_YAW_TABLE:
        return _interp(tuple((y, p) for p, y in CAMERA_PAN_YAW_TABLE), yaw_deg)
    return VL53L5CX_PAN_ZERO_DEG + (yaw_deg - VL53L5CX_CAM_YAW_DEG) / (MAP_PAN_SIGN * VL53L5CX_PAN_GAIN)


def tilt_for_sensor_elevation_deg(elevation_deg: float) -> float:
    """Tilt servo command for an 8x8 elevation: the inverse of sensor_elevation_deg."""
    if CAMERA_TILT_ELEVATION_TABLE:
        # Elevation falls monotonically as tilt rises (the tables are checked for it): bisect.
        lo, hi = -180.0, 360.0
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if sensor_elevation_deg(mid) > elevation_deg:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)
    pts = sorted((e, t) for t, e in VL53L5CX_TILT_ELEVATION_TABLE)
    if elevation_deg <= pts[0][0]:
        (e0, t0), (e1, t1) = pts[0], pts[1]
    elif elevation_deg >= pts[-1][0]:
        (e0, t0), (e1, t1) = pts[-2], pts[-1]
    else:
        i = next(i for i in range(1, len(pts)) if elevation_deg <= pts[i][0])
        (e0, t0), (e1, t1) = pts[i - 1], pts[i]
    return t0 + (t1 - t0) * (elevation_deg - e0) / (e1 - e0)


def pan_axis_xy() -> tuple[float, float]:
    """Robot-frame (x, y) of the pan axis: the 8x8 sits VL53L5CX_PAN_LEVER_CM ahead of it."""
    return VL53L5CX_FORWARD_OFFSET_CM - VL53L5CX_PAN_LEVER_CM, 0.0


def camera_lens_xy(pan_deg: float) -> tuple[float, float]:
    """Robot-frame (x, y) of the camera lens for a PAN SERVO command. CAMERA_FORWARD_OFFSET_CM is
    the lens at straight-ahead; it swings about the pan axis with the head."""
    px, _ = pan_axis_xy()
    reach = CAMERA_FORWARD_OFFSET_CM - px
    y = math.radians(head_yaw_deg(pan_deg))
    return px + reach * math.cos(y), CAMERA_LATERAL_OFFSET_CM + reach * math.sin(y)


def _tof_table_elevation_deg(t: float) -> float:
    """The 8x8's own VL53L5CX_TILT_ELEVATION_TABLE at tilt servo `t`, extended linearly past either end."""
    pts = VL53L5CX_TILT_ELEVATION_TABLE
    if t <= pts[0][0]:
        (t0, e0), (t1, e1) = pts[0], pts[1]
    elif t >= pts[-1][0]:
        (t0, e0), (t1, e1) = pts[-2], pts[-1]
    else:
        i = next(i for i in range(1, len(pts)) if t <= pts[i][0])
        (t0, e0), (t1, e1) = pts[i - 1], pts[i]
    return e0 + (e1 - e0) * (t - t0) / (t1 - t0)


def sensor_elevation_deg(servo_tilt_deg) -> float:
    """Sensor elevation from horizontal for a given TILT SERVO angle. Positive = up.

    Everything downstream of zone_to_robot_xyz needs this and nothing was passing it: callers used
    the fixed VL53L5CX_TILT_SENSOR_DEG, which is only true while the servo sits at
    VL53L5CX_TILT_DEG. config.py already flagged the consequence for the overhead guard ("no caller
    passes it the live angle"). With the head tilted down to ~142 (old numbering; 132 now) the real
    elevation is ~-52 deg, so a projection that assumes -10 places every hit ~40 deg out, and the
    height band that separates a low obstacle from the floor then keeps and discards the wrong zones
    -- which is exactly why two boxes on the floor scored the same as the floor around them
    (operator screenshot, 2026-08-04).

    Higher servo = further DOWN, but NOT 1:1. With a CAMERA_TILT_ELEVATION_TABLE, the camera's elevation plus
    VL53L5CX_CAM_PITCH_DEG (where the 8x8's zones look against the camera, head_calibration_procedure.md
    Step 6). Otherwise the 8x8's own VL53L5CX_TILT_ELEVATION_TABLE, extended linearly past either end. None
    (never commanded) falls back to the reference angle.
    """
    if servo_tilt_deg is None:
        return float(VL53L5CX_TILT_SENSOR_DEG)
    if CAMERA_TILT_ELEVATION_TABLE:
        return camera_elevation_deg(servo_tilt_deg) + VL53L5CX_CAM_PITCH_DEG
    return _tof_table_elevation_deg(float(servo_tilt_deg))


def camera_elevation_deg(servo_tilt_deg) -> float:
    """Camera optical-axis elevation from level for a TILT SERVO command. Positive = up.

    Read off CAMERA_TILT_ELEVATION_TABLE when the robot has one (measured against a level floor, the robot's own
    sit tilt included). Past either end of it, the camera follows the shape of the 8x8's table, joined to the
    camera table's end: the wall boards cover a narrower tilt range than the 8x8's floor fits. Without a table,
    the camera's elevation is taken as the 8x8's (sensor_elevation_deg). None (never commanded) reads the
    reference tilt VL53L5CX_TILT_DEG."""
    if not CAMERA_TILT_ELEVATION_TABLE:
        return sensor_elevation_deg(servo_tilt_deg)
    t = float(VL53L5CX_TILT_DEG if servo_tilt_deg is None else servo_tilt_deg)
    lo, hi = CAMERA_TILT_ELEVATION_TABLE[0], CAMERA_TILT_ELEVATION_TABLE[-1]
    if t < lo[0]:
        return lo[1] + _tof_table_elevation_deg(t) - _tof_table_elevation_deg(lo[0])
    if t > hi[0]:
        return hi[1] + _tof_table_elevation_deg(t) - _tof_table_elevation_deg(hi[0])
    return _interp(CAMERA_TILT_ELEVATION_TABLE, t)
