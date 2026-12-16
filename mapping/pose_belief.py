# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""How sure the robot is of its pose, and how a fix with a stated uncertainty corrects it (REQUIREMENTS LOC-2).

One standard deviation for position (isotropic, cm) and one for heading (deg). Travel grows them: position by a
fraction of the distance, heading by a fraction of the angle turned. The position rate is measured between tag fixes,
so it already holds the sideways error that heading error causes. A fix is a scalar Kalman update per axis.
Documentation/LOCALIZATION_PLAN.md §1.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

from config import (
    POSE_FIX_GATE_SIGMAS,
    POSE_SIGMA_GROWTH_CM_PER_CM,
    POSE_SIGMA_GROWTH_DEG_PER_DEG,
    POSE_SIGMA_MAX_CM,
    POSE_SIGMA_MAX_DEG,
)


def _wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


@dataclass
class FixResult:
    x_cm: float
    y_cm: float
    theta_deg: float
    applied: bool
    reason: str  # "applied", or why it was refused
    distance_cm: float  # fix position to the pose before it
    gate_cm: float  # the largest distance the gate allowed (inf when not gated)


class PoseBelief:
    def __init__(self, sigma_cm: float, sigma_deg: float):
        self.sigma_cm = float(sigma_cm)
        self.sigma_deg = float(sigma_deg)

    def set(self, sigma_cm: float, sigma_deg: float) -> None:
        self.sigma_cm = min(float(sigma_cm), POSE_SIGMA_MAX_CM)
        self.sigma_deg = min(float(sigma_deg), POSE_SIGMA_MAX_DEG)

    def grow(self, travel_cm: float, turn_deg: float) -> None:
        d = abs(float(travel_cm))
        self.sigma_cm = min(self.sigma_cm + POSE_SIGMA_GROWTH_CM_PER_CM * d, POSE_SIGMA_MAX_CM)
        self.sigma_deg = min(self.sigma_deg + POSE_SIGMA_GROWTH_DEG_PER_DEG * abs(float(turn_deg)), POSE_SIGMA_MAX_DEG)

    def fuse(
        self, x_cm: float, y_cm: float, theta_deg: float,
        fix_x_cm: float, fix_y_cm: float, fix_theta_deg: Optional[float],
        fix_sigma_cm: float, fix_sigma_deg: float, *, gate: bool = True, blend: bool = True,
    ) -> FixResult:
        """The pose after a fix, and the belief updated to match. `fix_theta_deg` None = position-only fix.
        With `gate`, a fix farther than POSE_FIX_GATE_SIGMAS combined sigmas is refused and nothing changes.
        Without `blend`, the fix replaces the pose and the belief becomes the fix's own sigma."""
        dist = math.hypot(fix_x_cm - x_cm, fix_y_cm - y_cm)
        gate_cm = POSE_FIX_GATE_SIGMAS * math.hypot(self.sigma_cm, fix_sigma_cm) if gate else math.inf
        if dist > gate_cm:
            return FixResult(x_cm, y_cm, theta_deg, False, "outside the pose gate", dist, gate_cm)
        if not blend:
            self.set(fix_sigma_cm, fix_sigma_deg if fix_theta_deg is not None else self.sigma_deg)
            theta = fix_theta_deg if fix_theta_deg is not None else theta_deg
            return FixResult(fix_x_cm, fix_y_cm, theta, True, "applied", dist, gate_cm)
        k = self.sigma_cm ** 2 / max(self.sigma_cm ** 2 + fix_sigma_cm ** 2, 1e-9)
        nx = x_cm + k * (fix_x_cm - x_cm)
        ny = y_cm + k * (fix_y_cm - y_cm)
        self.sigma_cm = math.sqrt(max((1.0 - k) * self.sigma_cm ** 2, 0.0))
        nt = theta_deg
        if fix_theta_deg is not None:
            kh = self.sigma_deg ** 2 / max(self.sigma_deg ** 2 + fix_sigma_deg ** 2, 1e-9)
            nt = _wrap_deg(theta_deg + kh * _wrap_deg(fix_theta_deg - theta_deg))
            self.sigma_deg = math.sqrt(max((1.0 - kh) * self.sigma_deg ** 2, 0.0))
        return FixResult(nx, ny, nt, True, "applied", dist, gate_cm)
