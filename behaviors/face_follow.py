# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Where a face is, for follow-face's steering (behaviors/tracking.py): its bearing and range.

Pure helpers; the drive decision itself is follow-me's (behaviors/person_chase.plan_drive).
"""

from __future__ import annotations

import math

from behaviors.person_chase import person_bearing_deg
from config import CAMERA_CAPTURE_SIZE, CAMERA_FX, FACE_BOX_WIDTH_CM
from mapping.head_geometry import sensor_elevation_deg
from mapping.person_map import tof_range_cm
from mapping.tag_map import camera_to_robot_observation


def face_box_xyxy(box):
    """A face box (top, right, bottom, left) as a person-style box (x1, y1, x2, y2)."""
    top, right, bottom, left = (float(v) for v in box)
    return left, top, right, bottom


def face_bearing_deg(box) -> float:
    """Spin command (+ = right) that faces the face box's centre, head at home pan."""
    return person_bearing_deg(face_box_xyxy(box))


def face_range_cm(box, distance_array, tilt_deg: float, pan_deg: float):
    """(range in cm from the spin centre, source) for a face box: the 8x8 zones under it (the 8x8 rides on the
    head with the camera), made horizontal for the head's tilt; else from the box width, assuming a face box
    FACE_BOX_WIDTH_CM wide. (None, "none") for an empty box."""
    w, h = CAMERA_CAPTURE_SIZE
    xyxy = face_box_xyxy(box)
    bearing = person_bearing_deg(xyxy)
    rng = tof_range_cm(xyxy, w, h, distance_array)
    source = "8x8"
    if rng is not None:
        rng *= math.cos(math.radians(sensor_elevation_deg(tilt_deg)))
    else:
        width = xyxy[2] - xyxy[0]
        if width <= 0.0:
            return None, "none"
        rng = CAMERA_FX * FACE_BOX_WIDTH_CM / width
        source = "width"
    robot_range, _, _ = camera_to_robot_observation(rng, bearing, None, pan_deg)
    return float(robot_range), source
