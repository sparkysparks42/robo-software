# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import time
from dataclasses import dataclass, replace
from time import monotonic
from typing import Any, Optional

import cv2

from config import (
    CAMERA_CAPTURE_SIZE,
    CAMERA_DETECTOR_FACTOR,
)
from vision.undistort import undistort_image

# Shared frame geometry follows the calibrated capture size in config.py.
CAMERA_MAIN_SIZE = CAMERA_CAPTURE_SIZE
# y0, y1, x0, x1 -- scales with CAMERA_MAIN_SIZE, preserving the original 640x480 crop's ratios
# (full width, top 390/480 = 81.25% of the frame height) rather than a resolution-specific literal.
LINE_FOLLOW_CROP = (0, round(CAMERA_MAIN_SIZE[1] * 390 / 480), 0, CAMERA_MAIN_SIZE[0])


def detector_image(image):
    """(image, factor): a full capture-size frame downsampled by config.CAMERA_DETECTOR_FACTOR for the person and
    face detectors, and that factor (boxes found on it scale back by it). Any other size passes through, factor 1."""
    f = CAMERA_DETECTOR_FACTOR
    h, w = image.shape[:2]
    if f <= 1 or (w, h) != tuple(CAMERA_CAPTURE_SIZE):
        return image, 1
    return cv2.resize(image, (w // f, h // f), interpolation=cv2.INTER_AREA), f

# TIMEBASE_PLAN.md Step 2 (Gap A): CLOCK_BOOTTIME - CLOCK_MONOTONIC, measured once and cached.
# picamera2's SensorTimestamp is BOOTTIME-referenced; every other timestamp in this codebase
# (IMU samples, encoder, everything else) is CLOCK_MONOTONIC. The two clocks differ only by total
# time spent suspended since boot -- confirmed 2026-08-25 this offset is ~0 on robot1 (a Pi running
# as an always-on service is never suspended), but measured rather than hardcoded to zero, since
# that is a property of this boot's uptime history, not a guarantee for every future boot.
_boottime_monotonic_offset_sec: Optional[float] = None


def _get_boottime_monotonic_offset_sec() -> float:
    global _boottime_monotonic_offset_sec
    if _boottime_monotonic_offset_sec is None:
        _boottime_monotonic_offset_sec = time.clock_gettime(time.CLOCK_BOOTTIME) - monotonic()
    return _boottime_monotonic_offset_sec


@dataclass(frozen=True)
class ImageBundle:
    raw: Any
    bgr: Any
    rgb: Any
    gray: Any
    ts: float  # CLOCK_MONOTONIC-comparable capture instant; see capture_bundle()
    exposure_us: Optional[float] = None  # libcamera-reported ExposureTime for this frame
    analogue_gain: Optional[float] = None


def bundle_from_image(image, *, ts: float, exposure_us=None, analogue_gain=None) -> ImageBundle:
    bundle = _bundle_from_image(image, ts=ts)
    return replace(bundle, exposure_us=exposure_us, analogue_gain=analogue_gain)


def _bundle_from_image(image, *, ts: float) -> ImageBundle:
    if image is None:
        raise ValueError("camera image is required")

    if len(getattr(image, "shape", ())) == 2:
        gray = image
        bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        rgb = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB)
        return ImageBundle(raw=image, bgr=bgr, rgb=rgb, gray=gray, ts=ts)

    channels = int(image.shape[2]) if len(image.shape) >= 3 else 0
    if channels == 1:
        gray = image[:, :, 0]
        bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        rgb = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB)
        return ImageBundle(raw=image, bgr=bgr, rgb=rgb, gray=gray, ts=ts)
    if channels == 3:
        bgr = image
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        return ImageBundle(raw=image, bgr=bgr, rgb=rgb, gray=gray, ts=ts)
    if channels == 4:
        bgr = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
        gray = cv2.cvtColor(image, cv2.COLOR_BGRA2GRAY)
        rgb = cv2.cvtColor(image, cv2.COLOR_BGRA2RGB)
        return ImageBundle(raw=image, bgr=bgr, rgb=rgb, gray=gray, ts=ts)
    raise ValueError(f"unsupported camera image shape: {getattr(image, 'shape', None)}")


def _capture_ts_from_metadata(metadata) -> float:
    """SensorTimestamp is a kernel/ISP-sourced exposure timestamp (nanoseconds since boot) --
    immune to the userspace scheduling jitter a software `monotonic()` stamp taken after capture
    returns is subject to. Measured 2026-08-25: SensorTimestamp ran ~47-51ms AHEAD of when
    capture_request() actually returned control to Python, i.e. that much of the old
    post-capture-monotonic() stamp was pure reporting latency, not real frame age.

    Falls back to `monotonic()` if metadata has no such key (a picamera2/libcamera version
    without it, or a non-dict metadata object) rather than raising -- a missing precise timestamp
    should degrade to the old behaviour, not break capture. TIMEBASE_PLAN.md Step 2 (Gap A).
    """
    try:
        sensor_ts_ns = metadata.get("SensorTimestamp")
    except AttributeError:
        sensor_ts_ns = None
    if sensor_ts_ns is None:
        return monotonic()
    return (sensor_ts_ns / 1e9) - _get_boottime_monotonic_offset_sec()


def _y_plane(image):
    """For YUV420 frames, make_array("main") returns one array of shape
    (height*3//2, width) -- the Y (luma) plane stacked on top of the packed U/V rows. Slicing to
    the Y-plane gives a real, lossless monochrome frame for both the OV5647 (Bayer, demosaiced by
    the ISP short of a full RGB convert) and the OV9281 (a true mono sensor, whose Y IS the raw
    sensor data) at zero extra CPU cost -- no resize/crop, just a view onto ISP output that was
    already produced at CAMERA_MAIN_SIZE.
    """
    height = CAMERA_MAIN_SIZE[1]
    if image.ndim == 2 and image.shape[0] == height * 3 // 2:
        return image[:height, :]
    return image


def capture_bundle_if_due(
    picam, *, undistort: bool = True, min_interval_s: float = 0.0, last_ts: Optional[float] = None
) -> Optional[ImageBundle]:
    """One frame as an ImageBundle, or None when it arrived sooner than min_interval_s after last_ts.

    See capture_bundle() for the undistort rules. Lens-undistorted to the pinhole image config.CAMERA_FX/FY/CX/CY
    describe whenever the camera model has a lens calibration (vision/undistort.py); pass
    undistort=False only for lens calibration, which needs the raw sensor image.

    With a short daemon camera frame duration the sensor runs far faster than the pipeline
    needs. Pass min_interval_s + last_ts (the previous kept frame's ts) and a frame arriving sooner
    than that is released straight away and None is returned, before any copy or conversion."""
    if picam is None:
        raise ValueError("camera unavailable")
    request = picam.capture_request()
    try:
        metadata = request.get_metadata()
        ts = _capture_ts_from_metadata(metadata)
        if last_ts is not None and ts - last_ts < min_interval_s:
            return None
        image = request.make_array("main")
    finally:
        request.release()
    gray = _y_plane(image)
    if undistort:
        gray = undistort_image(gray)
    return bundle_from_image(
        gray, ts=ts, exposure_us=metadata.get("ExposureTime"), analogue_gain=metadata.get("AnalogueGain")
    )



def crop_gray(gray_image, *, crop=LINE_FOLLOW_CROP):
    y0, y1, x0, x1 = crop
    return gray_image[y0:y1, x0:x1]



def capture_bundle(picam, *, undistort: bool = True) -> ImageBundle:
    """One frame, no throttling."""
    bundle = capture_bundle_if_due(picam, undistort=undistort)
    assert bundle is not None
    return bundle


def capture_line_follow_gray(picam):
    bundle = capture_bundle(picam)
    return crop_gray(bundle.gray)
