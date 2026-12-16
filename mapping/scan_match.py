# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import math
from typing import TYPE_CHECKING

import numpy as np
from scipy.spatial import KDTree

from config import (
    LIKELIHOOD_FIELD_SIGMA_CM,
    SCAN_MATCH_HEADING_SEARCH_DEG,
    SCAN_MATCH_HEADING_STEP_DEG,
    SCAN_MATCH_OCC_THRESHOLD,
    SCAN_MATCH_SEARCH_RADIUS_CM,
)

if TYPE_CHECKING:
    from mapping.map2d import SimpleMapper


def _occupied_positions_cm(map_obj: SimpleMapper) -> np.ndarray | None:
    """Return (N, 2) world-cm coordinates of cells whose occupancy prob > threshold."""
    prob = map_obj.get_occupancy_grid()
    ys, xs = np.where(prob > SCAN_MATCH_OCC_THRESHOLD)
    if len(xs) == 0:
        return None
    cx0 = map_obj.cols // 2
    cy0 = map_obj.rows // 2
    x_cm = (xs - cx0).astype(float) * map_obj.cell_cm
    y_cm = (cy0 - ys).astype(float) * map_obj.cell_cm
    return np.stack([x_cm, y_cm], axis=1)


def _to_map_frame(
    points: np.ndarray,
    x_cm: float,
    y_cm: float,
    theta_rad: float,
) -> np.ndarray:
    cos_t = math.cos(theta_rad)
    sin_t = math.sin(theta_rad)
    R = np.array([[cos_t, -sin_t], [sin_t, cos_t]])
    return (R @ points.T).T + np.array([x_cm, y_cm])


def _likelihood_score(pts_map: np.ndarray, tree: KDTree) -> float:
    dists, _ = tree.query(pts_map)
    return float(np.exp(-0.5 * (dists / LIKELIHOOD_FIELD_SIGMA_CM) ** 2).mean())


def icp(
    source: np.ndarray,
    target: np.ndarray,
    max_iters: int = 20,
) -> tuple[float, float, float]:
    """
    Scan-to-scan ICP (point-to-point).
    Returns (dx_cm, dy_cm, dtheta_rad) that rigidly maps source → target.
    source, target: (N, 2) float arrays of (x_cm, y_cm).
    """
    if len(source) < 3 or len(target) < 3:
        return 0.0, 0.0, 0.0

    src = source.copy().astype(float)
    tgt = target.astype(float)
    tgt_tree = KDTree(tgt)
    R_acc = np.eye(2)
    t_acc = np.zeros(2)

    for _ in range(max_iters):
        _, idxs = tgt_tree.query(src)
        matched = tgt[idxs]

        src_mean = src.mean(axis=0)
        tgt_mean = matched.mean(axis=0)
        H = (src - src_mean).T @ (matched - tgt_mean)

        U, _, Vt = np.linalg.svd(H)
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[-1] *= -1
            R = Vt.T @ U.T

        t = tgt_mean - R @ src_mean
        src_new = (R @ src.T).T + t
        shift = float(np.linalg.norm(src_new - src, axis=1).mean())

        R_acc = R @ R_acc
        t_acc = R @ t_acc + t
        src = src_new

        if shift < 0.01:
            break

    dx = float(t_acc[0])
    dy = float(t_acc[1])
    dtheta = math.atan2(float(R_acc[1, 0]), float(R_acc[0, 0]))
    return dx, dy, dtheta


def likelihood_field_score(
    points: np.ndarray,
    map_obj: SimpleMapper,
    pose: tuple[float, float, float],
) -> float:
    """
    Score a pose hypothesis against the saved map using the likelihood field.
    pose: (x_cm, y_cm, theta_deg)
    points: (N, 2) robot-frame points.
    Returns confidence in [0, 1]. Returns 0.0 if the map has no occupied cells.
    """
    occ = _occupied_positions_cm(map_obj)
    if occ is None:
        return 0.0
    tree = KDTree(occ)
    x_cm, y_cm, theta_deg = pose
    pts_map = _to_map_frame(points, x_cm, y_cm, math.radians(theta_deg))
    return _likelihood_score(pts_map, tree)


def scan_to_map_match(
    points: np.ndarray,
    map_obj: SimpleMapper,
    initial_pose: tuple[float, float, float],
    search_radius_cm: float | None = None,
) -> tuple[tuple[float, float, float], float]:
    """
    Local grid search around initial_pose to find the best-matching pose.
    points: (N, 2) robot-frame points.
    initial_pose: (x_cm, y_cm, theta_deg) EKF prior.
    Returns (corrected_pose, confidence).
    confidence < SCAN_MATCH_MIN_CONFIDENCE → discard (map sparse or scan far off).
    """
    radius = float(search_radius_cm if search_radius_cm is not None else SCAN_MATCH_SEARCH_RADIUS_CM)

    occ = _occupied_positions_cm(map_obj)
    if occ is None:
        return initial_pose, 0.0

    tree = KDTree(occ)
    x0, y0, theta0_deg = initial_pose
    theta0 = math.radians(theta0_deg)

    # Position step: half the Gaussian sigma so nearby peaks aren't missed.
    step_cm = max(1.0, LIKELIHOOD_FIELD_SIGMA_CM / 2.0)
    n_steps = int(math.ceil(radius / step_cm))
    # Heading step: config-driven (see config.py for why this was widened from a hardcoded +/-4deg)
    angle_step_rad = math.radians(SCAN_MATCH_HEADING_STEP_DEG)
    n_angle = max(1, int(round(SCAN_MATCH_HEADING_SEARCH_DEG / SCAN_MATCH_HEADING_STEP_DEG)))

    best_pose = initial_pose
    best_score = -1.0

    for di in range(-n_steps, n_steps + 1):
        for dj in range(-n_steps, n_steps + 1):
            for dk in range(-n_angle, n_angle + 1):
                theta = theta0 + dk * angle_step_rad
                pts_map = _to_map_frame(
                    points,
                    x0 + di * step_cm,
                    y0 + dj * step_cm,
                    theta,
                )
                score = _likelihood_score(pts_map, tree)
                if score > best_score:
                    best_score = score
                    best_pose = (
                        x0 + di * step_cm,
                        y0 + dj * step_cm,
                        math.degrees(theta),
                    )

    return best_pose, best_score
