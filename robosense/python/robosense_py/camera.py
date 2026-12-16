# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""The daemon's camera frame ring, shaped like the slice of Picamera2 that vision/pipeline.py uses.

`RingCamera().capture_request()` blocks for the next frame and returns a request whose
`get_metadata()` / `make_array("main")` / `release()` behave like picamera2's for that code:
SensorTimestamp is CLOCK_BOOTTIME nanoseconds (pipeline.py converts it back to monotonic), and the
array is the luma plane, height x width, which pipeline._y_plane() passes through unchanged.
"""

from __future__ import annotations

import time
from typing import Any, Optional

from ._native import FrameReader


class FrameTimeout(RuntimeError):
    pass


class RingRequest:
    def __init__(self, image, meta: dict[str, Any], boot_minus_mono_sec: float):
        self._image = image
        self._meta = meta
        self._boot_minus_mono_sec = boot_minus_mono_sec

    def get_metadata(self) -> dict[str, Any]:
        md: dict[str, Any] = {
            "SensorTimestamp": int(round((self._meta["ts"] + self._boot_minus_mono_sec) * 1e9)),
            "FrameSequence": self._meta["sequence"],
        }
        if self._meta.get("exposure_us") is not None:
            md["ExposureTime"] = self._meta["exposure_us"]
        if self._meta.get("analogue_gain") is not None:
            md["AnalogueGain"] = self._meta["analogue_gain"]
        return md

    def make_array(self, name: str = "main"):
        if name != "main":
            raise ValueError(f"the frame ring has only the main stream, not {name!r}")
        return self._image

    def release(self) -> None:
        pass


class RingCamera:
    """Reads frames the robosense daemon captured. Every capture_request() returns a frame newer
    than the previous one; frames that arrived in between are skipped, as picamera2 does when the
    caller is slower than the sensor. A ring whose writer has stopped (heartbeat older than
    stale_sec) yields nothing, so a dead daemon reads as a camera that stopped delivering, never as
    its last frame."""

    def __init__(
        self, prefix: str = "robosense", timeout_sec: float = 2.0, poll_sec: float = 0.001, stale_sec: float = 1.0
    ):
        self.prefix = prefix
        self.timeout_sec = float(timeout_sec)
        self.poll_sec = float(poll_sec)
        self.stale_sec = float(stale_sec)
        self._reader: Optional[FrameReader] = None
        self._last = 0
        self._boot_minus_mono_sec = time.clock_gettime(time.CLOCK_BOOTTIME) - time.monotonic()

    def _ring(self) -> FrameReader:
        if self._reader is None or self._reader.heartbeat_age_sec() > 2.0:
            self._reader = FrameReader(self.prefix)
            self._last = min(self._last, self._reader.published())
        return self._reader

    def capture_request(self) -> RingRequest:
        deadline = time.monotonic() + self.timeout_sec
        while True:
            try:
                ring = self._ring()
                newest = ring.published()
                if newest > self._last and ring.heartbeat_age_sec() < self.stale_sec:
                    got = ring.latest()
                    if got is not None:
                        image, meta = got
                        self._last = meta["index"]
                        return RingRequest(image, meta, self._boot_minus_mono_sec)
            except (OSError, RuntimeError):
                self._reader = None
            if time.monotonic() >= deadline:
                raise FrameTimeout(f"no new frame from the robosense frame ring in {self.timeout_sec:.1f} s")
            time.sleep(self.poll_sec)

    # Picamera2 lifecycle calls robotcamera.roboCamInit() makes; the daemon owns the camera.
    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def close(self) -> None:
        self._reader = None
