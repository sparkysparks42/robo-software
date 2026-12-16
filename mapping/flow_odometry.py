# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""PMW3901 flow samples (robosense's `optical_flow` stream) -> robot-centre displacement.

One sample is the chip's image shift in counts since the previous burst, in the sensor's own axes, plus
the robot-frame yaw the IMU measured over the same interval. Per sample:

1. Map the sensor axes onto the robot (forward, left) so positive counts mean the robot moved that way, and
   rotate by the mount yaw: a sensor turned slightly on its mount reads straight travel a little to one side.
2. Scale counts to cm: counts * rad_per_count * height_cm * scale.
3. Lever arm: a sensor off the spin centre moves over the floor by yaw x offset during a turn. The
   robot centre moved by (sensor_fwd + yaw * offset_left, sensor_left - yaw * offset_forward).

A sample is trusted only when the chip saw a surface (not its "no surface" signature) and its squal passes a
hysteresis band: trust ends on a sample below min_squal and returns only at resume_squal or more, so squal
wandering around one threshold does not switch travel back and forth. It starts untrusted. An untrusted sample
returns None; the caller falls back to the encoders.

Pitch and roll are not taken out. The robot rocks on its track ends, which are on the floor: tilting moves
the lens back as far as it turns the view forward, so the floor under the sensor barely moves in its image,
and subtracting the gyro's pitch adds motion that is not there.
"""

from __future__ import annotations

import math
from typing import Any, Mapping, Optional, Tuple

_AXES = ("dx", "dy")


def _axis(spec, name: str) -> Tuple[str, float]:
    key, sign = spec
    if key not in _AXES or float(sign) not in (1.0, -1.0):
        raise ValueError(f"OPTICAL_FLOW_AXIS_{name} must be ('dx'|'dy', +1.0|-1.0), got {spec!r}")
    return str(key), float(sign)


class FlowOdometry:
    def __init__(
        self,
        *,
        rad_per_count: float,
        height_cm: float,
        scale: float = 1.0,
        axis_forward=("dx", 1.0),
        axis_left=("dy", 1.0),
        offset_forward_cm: float = 0.0,
        offset_left_cm: float = 0.0,
        mount_yaw_deg: float = 0.0,
        min_squal: int = 50,
        resume_squal: int = 60,
    ):
        if not rad_per_count > 0.0 or not height_cm > 0.0 or not scale > 0.0:
            raise ValueError("optical flow rad_per_count, height_cm and scale must be > 0")
        self.cm_per_count = float(rad_per_count) * float(height_cm) * float(scale)
        self.axis_forward = _axis(axis_forward, "FORWARD")
        self.axis_left = _axis(axis_left, "LEFT")
        if self.axis_forward[0] == self.axis_left[0]:
            raise ValueError("OPTICAL_FLOW_AXIS_FORWARD and _LEFT must use different sensor axes")
        self.offset_forward_cm = float(offset_forward_cm)
        self.offset_left_cm = float(offset_left_cm)
        yaw = math.radians(float(mount_yaw_deg))
        self._yaw_cos = math.cos(yaw)
        self._yaw_sin = math.sin(yaw)
        self.min_squal = int(min_squal)
        self.resume_squal = int(resume_squal)
        if self.resume_squal < self.min_squal:
            raise ValueError("OPTICAL_FLOW_RESUME_SQUAL must be >= OPTICAL_FLOW_MIN_SQUAL")
        self._squal_ok = False

    @classmethod
    def from_config(cls, cfg) -> "FlowOdometry":
        return cls(
            rad_per_count=cfg.OPTICAL_FLOW_RAD_PER_COUNT,
            height_cm=cfg.OPTICAL_FLOW_HEIGHT_CM,
            scale=cfg.OPTICAL_FLOW_SCALE,
            axis_forward=cfg.OPTICAL_FLOW_AXIS_FORWARD,
            axis_left=cfg.OPTICAL_FLOW_AXIS_LEFT,
            offset_forward_cm=cfg.OPTICAL_FLOW_OFFSET_FORWARD_CM,
            offset_left_cm=cfg.OPTICAL_FLOW_OFFSET_LEFT_CM,
            mount_yaw_deg=cfg.OPTICAL_FLOW_MOUNT_YAW_DEG,
            min_squal=cfg.OPTICAL_FLOW_MIN_SQUAL,
            resume_squal=cfg.OPTICAL_FLOW_RESUME_SQUAL,
        )

    def trusted(self, sample: Mapping[str, Any]) -> bool:
        """Whether this sample's deltas can be used. Call once per sample, in order: it moves the squal band."""
        squal = int(sample.get("squal", 0))
        if self._squal_ok:
            self._squal_ok = squal >= self.min_squal
        else:
            self._squal_ok = squal >= self.resume_squal
        return self._squal_ok and bool(sample.get("surface_ok", False))

    def displacement_cm(self, sample: Mapping[str, Any]) -> Optional[Tuple[float, float]]:
        """Robot-centre (forward, left) displacement in cm over this sample's interval, or None when
        the sample is not trustworthy."""
        if not self.trusted(sample):
            return None
        key_f, sign_f = self.axis_forward
        key_l, sign_l = self.axis_left
        f = sign_f * float(sample.get(key_f, 0))
        lft = sign_l * float(sample.get(key_l, 0))
        # Straight travel reads mount_yaw_deg to the left: rotate it back by that much.
        fwd_counts = f * self._yaw_cos + lft * self._yaw_sin
        left_counts = lft * self._yaw_cos - f * self._yaw_sin
        fwd_cm = fwd_counts * self.cm_per_count
        left_cm = left_counts * self.cm_per_count
        yaw = float(sample.get("gyro_yaw_rad", 0.0))
        return fwd_cm + yaw * self.offset_left_cm, left_cm - yaw * self.offset_forward_cm
