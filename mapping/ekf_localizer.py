# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import math
import time
from typing import Optional

import numpy as np

from config import (
    EKF_ENCODER_NOISE_CM_PER_CM,
    EKF_GATE_CHI2,
    EKF_HEADING_NOISE_DEG,
    EKF_INIT_HEADING_SIGMA_DEG,
    EKF_INIT_POS_SIGMA_CM,
    EKF_SCAN_HEADING_NOISE_DEG,
    EKF_SCAN_POS_NOISE_CM,
    EKF_TAG_BEARING_NOISE_DEG,
    EKF_TAG_RANGE_NOISE_CM,
    SCAN_MATCH_MIN_CONFIDENCE,
    TAG_POSITIONS,
)
from robot_logging import get_logger

logger = get_logger("mapping/ekf_localizer")


def _normalize_rad(r: float) -> float:
    while r > math.pi:
        r -= 2 * math.pi
    while r <= -math.pi:
        r += 2 * math.pi
    return r


class EKFLocalizer:
    """
    Extended Kalman Filter tracking robot pose (x_cm, y_cm, theta_rad).

    Coordinate frame:
      - Origin: Tag 0 (HOME_TAG_ID = 0) position.
      - +X: direction robot faces when looking at tag 0 (east).
      - +Y: left of +X (north).
      - theta: heading in radians, 0 = facing +X, CCW positive.

    Motion model: differential drive odometry (travel + heading delta).
    Observation model: AprilTag range + bearing in robot frame.

    Usage:
        ekf = EKFLocalizer()
        # Each odometry tick:
        ekf.predict(travel_cm=2.0, heading_delta_deg=1.5)
        # On AprilTag detection:
        ekf.update_from_tag(tag_id=1, range_cm=85.0, bearing_deg=-5.0)
        x, y, theta = ekf.pose_cm_deg
    """

    def __init__(
        self,
        initial_x_cm: float = 0.0,
        initial_y_cm: float = 0.0,
        initial_theta_deg: float = 0.0,
        initial_pos_sigma_cm: Optional[float] = None,
        initial_heading_sigma_deg: Optional[float] = None,
    ):
        # State: [x_cm, y_cm, theta_rad] as column vector
        self._x = np.array([
            [float(initial_x_cm)],
            [float(initial_y_cm)],
            [math.radians(float(initial_theta_deg))],
        ], dtype=float)

        # Initial covariance — caller can override config defaults for diffuse init
        ps = float(initial_pos_sigma_cm if initial_pos_sigma_cm is not None else EKF_INIT_POS_SIGMA_CM)
        hs_deg = initial_heading_sigma_deg if initial_heading_sigma_deg is not None else EKF_INIT_HEADING_SIGMA_DEG
        hs = math.radians(float(hs_deg))
        self._P = np.diag([ps * ps, ps * ps, hs * hs])

        # Observation noise covariance R (range, bearing)
        r_r = float(EKF_TAG_RANGE_NOISE_CM)
        r_b = math.radians(float(EKF_TAG_BEARING_NOISE_DEG))
        self._R = np.diag([r_r * r_r, r_b * r_b])

        self._gate_threshold = float(EKF_GATE_CHI2)
        self._total_updates = 0
        self._total_gated = 0
        self._last_update_tag: Optional[int] = None
        self._last_update_ts: float = 0.0

    # ------------------------------------------------------------------
    # Public interface
    # ------------------------------------------------------------------

    def predict(self, travel_cm: float, heading_delta_deg: float) -> None:
        """
        Motion update from odometry.
        travel_cm: signed forward travel (negative = backward).
        heading_delta_deg: CCW positive (matches IMU convention).
        """
        ds = float(travel_cm)
        dtheta = math.radians(float(heading_delta_deg))

        x, y, theta = self._x[0, 0], self._x[1, 0], self._x[2, 0]
        theta_mid = theta + dtheta / 2.0

        # State update (midpoint integration)
        self._x[0, 0] = x + ds * math.cos(theta_mid)
        self._x[1, 0] = y + ds * math.sin(theta_mid)
        self._x[2, 0] = _normalize_rad(theta + dtheta)

        # Jacobian of motion model w.r.t. state
        F = np.array([
            [1.0, 0.0, -ds * math.sin(theta_mid)],
            [0.0, 1.0,  ds * math.cos(theta_mid)],
            [0.0, 0.0,  1.0],
        ])

        # Process noise: position variance grows with distance traveled;
        # heading variance is a fixed per-step floor (IMU drift).
        abs_ds = abs(ds)
        pos_sigma = abs_ds * EKF_ENCODER_NOISE_CM_PER_CM + 0.1  # min 0.1 cm floor
        theta_sigma = math.radians(EKF_HEADING_NOISE_DEG)
        Q = np.diag([pos_sigma ** 2, pos_sigma ** 2, theta_sigma ** 2])

        self._P = F @ self._P @ F.T + Q

    def update_from_tag(
        self,
        tag_id: int,
        range_cm: float,
        bearing_deg: float,
    ) -> bool:
        """
        Observation update from a detected AprilTag.
        range_cm: horizontal distance to tag center, in cm.
        bearing_deg: angle of tag in robot frame — 0=forward, +90=right, -90=left.
        Returns True if the observation was accepted (passed Mahalanobis gate).
        """
        if tag_id not in TAG_POSITIONS:
            logger.warning("ekf: tag %s not in TAG_POSITIONS — skipping", tag_id)
            return False

        tx, ty, _ = TAG_POSITIONS[tag_id]
        x, y, theta = self._x[0, 0], self._x[1, 0], self._x[2, 0]

        dx = tx - x
        dy = ty - y
        expected_range = math.sqrt(dx * dx + dy * dy)
        if expected_range < 1.0:
            logger.warning("ekf: degenerate observation for tag %s (robot at tag position)", tag_id)
            return False

        # Expected relative bearing from robot heading to tag
        abs_bearing = math.atan2(dy, dx)
        expected_bearing = _normalize_rad(abs_bearing - theta)

        # Measurement vector
        z = np.array([
            [float(range_cm)],
            [math.radians(float(bearing_deg))],
        ])

        # Predicted measurement
        h = np.array([
            [expected_range],
            [expected_bearing],
        ])

        # Observation Jacobian H (2 x 3)
        r = expected_range
        H = np.array([
            [-dx / r,    -dy / r,    0.0],
            [ dy / r**2, -dx / r**2, -1.0],
        ])

        # Innovation (angular residual must be normalized)
        y_inn = z - h
        y_inn[1, 0] = _normalize_rad(y_inn[1, 0])

        # Innovation covariance
        S = H @ self._P @ H.T + self._R

        # Mahalanobis distance gate
        try:
            S_inv = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            logger.warning("ekf: singular S matrix for tag %s — skipping", tag_id)
            return False

        d2 = float(y_inn.T @ S_inv @ y_inn)
        self._total_updates += 1

        if d2 > self._gate_threshold:
            self._total_gated += 1
            logger.debug(
                "ekf update: tag=%s GATED d2=%.2f gate=%.2f "
                "range=%.1f bearing=%.1f "
                "exp_range=%.1f exp_bearing=%.1f",
                tag_id, d2, self._gate_threshold,
                range_cm, bearing_deg,
                expected_range, math.degrees(expected_bearing),
            )
            return False

        # Kalman gain and state update
        K = self._P @ H.T @ S_inv
        self._x = self._x + K @ y_inn
        self._x[2, 0] = _normalize_rad(self._x[2, 0])

        # Covariance update (Joseph form for numerical stability)
        I_KH = np.eye(3) - K @ H
        self._P = I_KH @ self._P @ I_KH.T + K @ self._R @ K.T

        self._last_update_tag = tag_id
        self._last_update_ts = time.monotonic()

        logger.debug(
            "ekf update: tag=%s accepted d2=%.2f "
            "range=%.1f bearing=%.1f "
            "exp_range=%.1f exp_bearing=%.1f "
            "pose=(%.1f,%.1f,%.1fdeg) "
            "cov_trace=%.1f",
            tag_id, d2,
            range_cm, bearing_deg,
            expected_range, math.degrees(expected_bearing),
            self._x[0, 0], self._x[1, 0], math.degrees(self._x[2, 0]),
            self.covariance_trace,
        )
        return True

    # ------------------------------------------------------------------
    # Accessors
    # ------------------------------------------------------------------

    @property
    def pose_cm_deg(self) -> tuple[float, float, float]:
        """Return (x_cm, y_cm, theta_deg)."""
        return (
            float(self._x[0, 0]),
            float(self._x[1, 0]),
            math.degrees(float(self._x[2, 0])),
        )

    @property
    def covariance_trace(self) -> float:
        """Trace of P: sum of x^2, y^2, theta^2 variances (cm^2, cm^2, rad^2)."""
        return float(np.trace(self._P))

    @property
    def position_sigma_cm(self) -> float:
        """1-sigma position uncertainty (geometric mean of x, y std devs)."""
        sx = math.sqrt(max(0.0, float(self._P[0, 0])))
        sy = math.sqrt(max(0.0, float(self._P[1, 1])))
        return math.sqrt(sx * sy)

    @property
    def heading_sigma_deg(self) -> float:
        """1-sigma heading uncertainty in degrees."""
        return math.degrees(math.sqrt(max(0.0, float(self._P[2, 2]))))

    def pose_dict(self) -> dict:
        x, y, theta = self.pose_cm_deg
        return {
            "x_cm": round(x, 2),
            "y_cm": round(y, 2),
            "theta_deg": round(theta, 2),
            "pos_sigma_cm": round(self.position_sigma_cm, 2),
            "heading_sigma_deg": round(self.heading_sigma_deg, 2),
            "cov_trace": round(self.covariance_trace, 4),
            "last_update_tag": self._last_update_tag,
            "total_updates": self._total_updates,
            "total_gated": self._total_gated,
        }

    def update_from_scan(
        self,
        corrected_pose: tuple[float, float, float],
        confidence: float,
    ) -> bool:
        """
        EKF observation update from a scan-to-map match result.
        corrected_pose: (x_cm, y_cm, theta_deg) returned by scan_to_map_match.
        confidence: match quality in [0, 1]. Lower → larger observation noise.
        Returns True if the observation was accepted (passed Mahalanobis gate).
        """
        if confidence < SCAN_MATCH_MIN_CONFIDENCE:
            logger.debug("ekf update: scan SKIPPED conf=%.2f < %s", confidence, SCAN_MATCH_MIN_CONFIDENCE)
            return False

        x_obs, y_obs, theta_obs_deg = corrected_pose
        theta_obs = math.radians(theta_obs_deg)

        z = np.array([[x_obs], [y_obs], [theta_obs]])
        h = self._x.copy()

        y_inn = z - h
        y_inn[2, 0] = _normalize_rad(y_inn[2, 0])

        # H = I₃ (direct state observation)
        H = np.eye(3)

        # Noise scales inversely with confidence — less confident → wider noise
        scale = 1.0 / confidence
        pos_sigma = EKF_SCAN_POS_NOISE_CM * scale
        heading_sigma = math.radians(EKF_SCAN_HEADING_NOISE_DEG) * scale
        R_scan = np.diag([pos_sigma ** 2, pos_sigma ** 2, heading_sigma ** 2])

        S = self._P + R_scan

        try:
            S_inv = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            logger.warning("ekf update: scan singular S — skipping")
            return False

        # Chi-squared gate (3 DOF, 99% = 11.34; reuse same threshold for consistency)
        d2 = float(y_inn.T @ S_inv @ y_inn)
        if d2 > self._gate_threshold:
            logger.debug(
                "ekf update: scan GATED d2=%.2f gate=%.2f "
                "conf=%.2f obs=(%.1f,%.1f,%.1fdeg)",
                d2, self._gate_threshold,
                confidence, x_obs, y_obs, theta_obs_deg,
            )
            return False

        K = self._P @ S_inv
        self._x = self._x + K @ y_inn
        self._x[2, 0] = _normalize_rad(self._x[2, 0])

        # Joseph-form covariance update
        I_KH = np.eye(3) - K @ H
        self._P = I_KH @ self._P @ I_KH.T + K @ R_scan @ K.T

        self._last_update_ts = time.monotonic()
        logger.debug(
            "ekf update: scan accepted d2=%.2f conf=%.2f "
            "obs=(%.1f,%.1f,%.1fdeg) "
            "pose=(%.1f,%.1f,%.1fdeg) "
            "cov_trace=%.1f",
            d2, confidence,
            x_obs, y_obs, theta_obs_deg,
            self._x[0, 0], self._x[1, 0], math.degrees(self._x[2, 0]),
            self.covariance_trace,
        )
        return True

    def reset_pose(
        self,
        x_cm: float = 0.0,
        y_cm: float = 0.0,
        theta_deg: float = 0.0,
    ) -> None:
        self._x[0, 0] = float(x_cm)
        self._x[1, 0] = float(y_cm)
        self._x[2, 0] = math.radians(float(theta_deg))
        ps = float(EKF_INIT_POS_SIGMA_CM)
        hs = math.radians(float(EKF_INIT_HEADING_SIGMA_DEG))
        self._P = np.diag([ps * ps, ps * ps, hs * hs])
        logger.info("ekf: pose reset to (%.1f, %.1f, %.1fdeg)", x_cm, y_cm, theta_deg)
