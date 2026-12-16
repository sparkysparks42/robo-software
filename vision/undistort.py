# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Whole-frame lens undistortion for the camera pipeline.

The OV9281 lens has strong barrel distortion (k1 ~ -0.45). Every captured frame is remapped to an
ideal pinhole image once, at capture (vision/pipeline.py::capture_bundle), so AprilTag detection and
pose, the 8x8 overlay and every behavior see straight lines and a single set of intrinsics
(config.CAMERA_FX/FY/CX/CY describe the UNDISTORTED image whenever config.CAMERA_LENS is set).
With config.CAMERA_ROTATE_180 (camera mounted upside down) the undistorted frame is then rotated 180
deg here, so everything downstream sees an upright image; CAMERA_CX/CY describe the rotated image.

Calibration tooling (tools/lens_calibrate.py) must capture RAW frames: capture_bundle(picam,
undistort=False).
"""

from __future__ import annotations

import threading
from typing import Optional

import cv2
import numpy as np

import config


class Undistorter:
    """Precomputed remap from the raw sensor image to an ideal pinhole image of the same size."""

    def __init__(self, lens: dict, pinhole: tuple[float, float, float, float]):
        self.size = (int(lens["size"][0]), int(lens["size"][1]))
        self.pinhole = tuple(float(v) for v in pinhole)
        raw_k = _camera_matrix(lens["fx"], lens["fy"], lens["cx"], lens["cy"])
        self._dist = np.array(lens["dist"], dtype=np.float64)
        new_k = _camera_matrix(*self.pinhole)
        self._map1, self._map2 = cv2.initUndistortRectifyMap(
            raw_k, self._dist, None, new_k, self.size, cv2.CV_16SC2
        )

    def apply(self, image):
        """Remap `image` (HxW or HxWxC at self.size); black fill outside the raw frame. Cubic, not
        bilinear: bilinear blurred a hallway scene's Laplacian variance from 374 (raw) to 208, cubic
        keeps 290."""
        w, h = self.size
        if image.shape[:2] != (h, w):
            raise ValueError(f"undistort: frame is {image.shape[1]}x{image.shape[0]}, maps are {w}x{h}")
        return cv2.remap(image, self._map1, self._map2, cv2.INTER_CUBIC)


def _camera_matrix(fx: float, fy: float, cx: float, cy: float):
    return np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)


def source_extent(lens: dict, pinhole: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    """(x_min, x_max, y_min, y_max) of raw-image coordinates the pinhole image samples. All four
    inside [0, w-1] x [0, h-1] means no black border."""
    w, h = int(lens["size"][0]), int(lens["size"][1])
    map_x, map_y = cv2.initUndistortRectifyMap(
        _camera_matrix(lens["fx"], lens["fy"], lens["cx"], lens["cy"]),
        np.array(lens["dist"], dtype=np.float64),
        None,
        _camera_matrix(*pinhole),
        (w, h),
        cv2.CV_32FC1,
    )
    return float(map_x.min()), float(map_x.max()), float(map_y.min()), float(map_y.max())


def smallest_borderless_f(lens: dict, cx: float, cy: float, margin_px: float = 0.0) -> float:
    """Smallest square-pixel focal length f for which the pinhole image (principal point cx, cy)
    samples only raw pixels at least `margin_px` inside the raw frame. A smaller f keeps more
    field of view; this is the tightest crop that still has no black border."""
    w, h = int(lens["size"][0]), int(lens["size"][1])
    lo, hi = 100.0, 4000.0
    for _ in range(60):
        f = 0.5 * (lo + hi)
        x0, x1, y0, y1 = source_extent(lens, (f, f, cx, cy))
        if x0 >= margin_px and x1 <= w - 1 - margin_px and y0 >= margin_px and y1 <= h - 1 - margin_px:
            hi = f
        else:
            lo = f
    return hi


_lock = threading.Lock()
_cached: Optional[Undistorter] = None
_resolved = False


def get_undistorter() -> Optional[Undistorter]:
    """The undistorter for the configured camera, or None when the model has no lens calibration or
    CAMERA_CAPTURE_SIZE is not the size it was taken at. Built once, then cached."""
    global _cached, _resolved
    if _resolved:
        return _cached
    with _lock:
        if not _resolved:
            lens = config.CAMERA_LENS
            if lens is not None and tuple(lens["size"]) == tuple(config.CAMERA_CAPTURE_SIZE):
                _cached = Undistorter(
                    lens, (config.CAMERA_FX, config.CAMERA_FY, config.CAMERA_SENSOR_CX, config.CAMERA_SENSOR_CY)
                )
            _resolved = True
    return _cached


def undistort_active() -> bool:
    return get_undistorter() is not None


def undistort_image(image):
    """Undistort a frame from the configured camera (and rotate it 180 deg under CAMERA_ROTATE_180);
    returns it unchanged when neither is configured. Accepts a mono/colour frame or the YUV420 stack
    (height*3//2 rows) a raw capture_array() returns -- the latter comes back as its 2D luma plane,
    which is the whole image for this monochrome sensor."""
    height = int(config.CAMERA_CAPTURE_SIZE[1])
    if image.ndim == 2 and image.shape[0] == height * 3 // 2:
        image = image[:height, :]
    und = get_undistorter()
    if und is not None:
        image = und.apply(image)
    if config.CAMERA_ROTATE_180:
        image = cv2.rotate(image, cv2.ROTATE_180)
    return image
