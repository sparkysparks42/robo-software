# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Camera obstacle bases: where something that is not floor meets the floor (REQUIREMENTS PER-3,
Documentation/LOCALIZATION_PLAN.md §4). Vision-process half; navigation/camera_obstacles.py ranges and remembers them.

Appearance-based, on the native undistorted frame. The image's lower part is cut into square blocks; each block is
described by its mean intensity and its texture (standard deviation). A floor model -- a 2-D histogram of those two
numbers -- is learned from the bottom band of the frame (the floor nearest the robot that the camera sees), slowly,
and only from blocks the model already takes for floor once it has warmed up, so an obstacle parked in the band is
not learned as floor. In each block column, scanning up from the bottom, the first run of CAMERA_OBSTACLE_RUN_BLOCKS
non-floor blocks is an obstacle; its lowest block's bottom edge is the base. Bases come out in capture pixels.

The 8x8 does not see matte black, thin or specular things; on an IR-lit wood or carpet floor they differ from the
floor in brightness and texture, which is what this keys on. It sees nothing about range itself: that is the floor
projection of the base row, done in the parent with the head angle at capture time.
"""

from __future__ import annotations

from typing import Optional

import numpy as np

from config import (
    CAMERA_OBSTACLE_BLOCK_PX,
    CAMERA_OBSTACLE_FLOOR_MIN_ZONES,
    CAMERA_OBSTACLE_FLOOR_P_MIN,
    CAMERA_OBSTACLE_FLOOR_Z_CM,
    CAMERA_OBSTACLE_LEARN_RATE,
    CAMERA_OBSTACLE_REF_BLOCK_ROWS,
    CAMERA_OBSTACLE_RUN_BLOCKS,
    CAMERA_OBSTACLE_TOP_FRAC,
    CAMERA_OBSTACLE_WARMUP_FRAMES,
)

_MEAN_BINS = 32
_STD_BINS = 8
_STD_MAX = 48.0


def block_stats(gray: np.ndarray, block: int, top_row: int) -> tuple[np.ndarray, np.ndarray, int]:
    """(means, stds) per block over rows top_row..bottom (block grid aligned to the frame bottom), and the first
    pixel row the grid covers."""
    h, w = gray.shape[:2]
    rows = (h - top_row) // block
    cols = w // block
    y0 = h - rows * block
    g = gray[y0:, : cols * block].astype(np.float32).reshape(rows, block, cols, block)
    return g.mean(axis=(1, 3)), g.std(axis=(1, 3)), y0


def _bins(means: np.ndarray, stds: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    mi = np.clip((means / 256.0 * _MEAN_BINS).astype(int), 0, _MEAN_BINS - 1)
    si = np.clip((stds / _STD_MAX * _STD_BINS).astype(int), 0, _STD_BINS - 1)
    return mi, si


class FloorObstacleDetector:
    def __init__(self, block_px: Optional[int] = None):
        self.block_px = block_px if block_px is not None else (CAMERA_OBSTACLE_BLOCK_PX or None)
        self._hist = np.zeros((_MEAN_BINS, _STD_BINS), np.float64)
        self.frames = 0

    def reset(self) -> None:
        self._hist[:] = 0.0
        self.frames = 0

    def _floor_prob(self, mi: np.ndarray, si: np.ndarray) -> np.ndarray:
        """Model probability of each block's bin, blurred one bin each way (lighting drifts)."""
        total = self._hist.sum()
        if total <= 0:
            return np.ones(mi.shape)
        p = self._hist / total
        padded = np.pad(p, 1)
        blurred = np.sum([padded[1 + dm: 1 + dm + _MEAN_BINS, 1 + ds: 1 + ds + _STD_BINS]
                          for dm in (-1, 0, 1) for ds in (-1, 0, 1)], axis=0)
        return blurred[mi, si]

    def detect(self, gray: np.ndarray, floor_visible: bool = True) -> dict:
        """{"bases": [(u, v, at_bottom)], "warm": bool, "block": px, "floor_visible": bool}: one base per block
        column with an obstacle, `at_bottom` when the obstacle already reaches the frame's bottom edge (nearer than
        the camera sees floor). With `floor_visible` False (the 8x8 does not see floor under the reference band:
        facing a wall) the model neither learns nor reports."""
        if not floor_visible:
            return {"bases": [], "warm": self.frames >= CAMERA_OBSTACLE_WARMUP_FRAMES, "block": 0,
                    "floor_visible": False}
        h, w = gray.shape[:2]
        block = self.block_px or max(8, int(round(8 * w / 640)))
        means, stds, y0 = block_stats(gray, block, int(h * CAMERA_OBSTACLE_TOP_FRAC))
        mi, si = _bins(means, stds)
        floor = self._floor_prob(mi, si) >= CAMERA_OBSTACLE_FLOOR_P_MIN
        warm = self.frames >= CAMERA_OBSTACLE_WARMUP_FRAMES
        ref = slice(means.shape[0] - CAMERA_OBSTACLE_REF_BLOCK_ROWS, means.shape[0])
        learn = np.zeros_like(floor)
        learn[ref] = floor[ref] if warm else True
        update = np.zeros_like(self._hist)
        np.add.at(update, (mi[learn], si[learn]), 1.0)
        if update.sum() > 0:
            rate = 1.0 if self.frames == 0 else CAMERA_OBSTACLE_LEARN_RATE
            self._hist = (1.0 - rate) * self._hist + rate * update / update.sum()
        self.frames += 1
        bases = []
        if warm:
            rows = means.shape[0]
            run = CAMERA_OBSTACLE_RUN_BLOCKS
            for c in range(means.shape[1]):
                col = ~floor[:, c]
                for r in range(rows - 1, run - 2, -1):  # bottom block row upward
                    if col[r - run + 1: r + 1].all():
                        v = y0 + (r + 1) * block - 1
                        bases.append((c * block + block // 2, v, r == rows - 1))
                        break
        return {"bases": bases, "warm": warm, "block": block, "floor_visible": True}


def floor_visible(distance_array: Optional[dict]) -> bool:
    """Do BOTH of the 8x8's bottom zone rows see floor -- at least CAMERA_OBSTACLE_FLOOR_MIN_ZONES valid returns
    each within CAMERA_OBSTACLE_FLOOR_Z_CM of floor height, at the head's home tilt? At home tilt row 0 meets the floor
    ~0.9 m out and row 1 ~1.3 m, bracketing the frame's bottom band; one row alone is fooled by a wall's foot (robot2
    at 70 cm from a wall: row 0 read 3-6 cm high, row 1 12 cm). False without a reading."""
    if not distance_array:
        return False
    from config import CAM_HOME_PAN_DEG
    from mapping.sweep import zone_to_robot_xyz

    distances = distance_array.get("distance_mm") or []
    statuses = distance_array.get("target_status") or []
    if len(distances) < 64 or len(statuses) < 64:
        return False
    for row in (0, 1):  # row 0 is physically the bottom
        n = 0
        for col in range(8):
            z = row * 8 + col
            if int(statuses[z]) not in (5, 6, 9):
                continue
            xyz = zone_to_robot_xyz(row, col, float(distances[z]), CAM_HOME_PAN_DEG)
            if xyz is not None and abs(xyz[2]) <= CAMERA_OBSTACLE_FLOOR_Z_CM:
                n += 1
        if n < CAMERA_OBSTACLE_FLOOR_MIN_ZONES:
            return False
    return True
