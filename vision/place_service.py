# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Vision-process side of place recognition (mapping/visual_place.py; Documentation/LOCALIZATION_PLAN.md §2).

The parent sends keyframe and query requests (vision/vision_proxy.py); one low-priority thread here takes the first
frame captured at or after each request's `after_ts`, so the frame is from the moment the parent knew the robot was
still, and publishes one result per request in the vision metadata under "place".
"""

from __future__ import annotations

import os
import threading
from collections import deque
from time import monotonic, perf_counter, sleep
from typing import Any, Callable, Optional

import numpy as np

from config import CAMERA_CX, CAMERA_CY, CAMERA_FX, CAMERA_FY, MAP_DIR, PLACE_DB_FILE, PLACE_QUERY_TIMEOUT_SEC
from mapping.visual_place import PlaceDatabase, place_sigma_cm, scene_depth_cm
from robot_logging import get_logger

logger = get_logger("vision/place_service")

CAMERA_MATRIX = np.array([[CAMERA_FX, 0.0, CAMERA_CX], [0.0, CAMERA_FY, CAMERA_CY], [0.0, 0.0, 1.0]])


class PlaceService:
    def __init__(
        self, get_bundle: Callable[[], Any], db_path: Optional[str] = None,
        get_distance_array: Callable[[], Optional[dict]] = lambda: None,
    ):
        self._get_bundle = get_bundle
        self._get_distance_array = get_distance_array
        self._db_path = db_path or os.path.join(MAP_DIR, PLACE_DB_FILE)
        self._db: Optional[PlaceDatabase] = None
        self._requests: deque = deque()
        self._results: deque = deque(maxlen=8)
        self._lock = threading.Lock()
        self._running = True

    def start(self) -> "PlaceService":
        threading.Thread(target=self._run, daemon=True, name="vision-place").start()
        return self

    def stop(self) -> None:
        self._running = False

    def keyframe(
        self, req_id: int, pose: tuple, pan_deg: float, after_ts: float, pose_sigma_cm: Optional[float] = None,
    ) -> None:
        with self._lock:
            args = {"pose": tuple(pose), "pan": float(pan_deg), "pose_sigma": pose_sigma_cm}
            self._requests.append(("keyframe", int(req_id), float(after_ts), args))

    def query(self, req_id: int, after_ts: float, near_xy: Optional[tuple], radius_cm: Optional[float]) -> None:
        with self._lock:
            self._requests.append(("query", int(req_id), float(after_ts), {"near_xy": near_xy, "radius": radius_cm}))

    def snapshot(self) -> dict:
        with self._lock:
            return {"results": list(self._results), "pending": len(self._requests)}

    def _publish(self, result: dict) -> None:
        with self._lock:
            self._results.append(result)

    def _run(self) -> None:
        try:
            os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 19)  # tag detection comes first
        except OSError:
            pass
        while self._running:
            with self._lock:
                req = self._requests[0] if self._requests else None
            if req is None:
                sleep(0.05)
                continue
            kind, req_id, after_ts, args = req
            bundle = self._get_bundle()
            if bundle is None or bundle.ts < after_ts:
                if monotonic() - after_ts > PLACE_QUERY_TIMEOUT_SEC:
                    with self._lock:
                        self._requests.popleft()
                    self._publish({"req_id": req_id, "kind": kind, "ok": False, "reason": "no fresh frame"})
                sleep(0.02)
                continue
            with self._lock:
                self._requests.popleft()
            try:
                self._publish(self._handle(kind, req_id, bundle, args))
            except Exception as err:
                logger.error("place %s failed", kind, exc_info=True)
                self._publish({"req_id": req_id, "kind": kind, "ok": False, "reason": f"error: {err}"})

    def _handle(self, kind: str, req_id: int, bundle, args: dict) -> dict:
        if self._db is None:
            self._db = PlaceDatabase(self._db_path)
        t0 = perf_counter()
        out: dict[str, Any] = {"req_id": req_id, "kind": kind, "frame_ts": bundle.ts}
        if kind == "keyframe":
            depth = scene_depth_cm(self._get_distance_array())
            pose_sigma = args.get("pose_sigma")
            n = self._db.add(bundle.gray, args["pose"], args["pan"], depth_cm=depth, pose_sigma_cm=pose_sigma)
            out.update(ok=n > 0, keypoints=n, keyframes=len(self._db), reason=None if n else "featureless")
            if n:
                logger.info(
                    "place keyframe %d at (%.0f, %.0f, %.0f) pan %.0f: %d keypoints, scene depth %s cm (sigma %.0f), "
                    "pose sigma %s cm", len(self._db), *args["pose"], args["pan"], n,
                    "?" if depth is None else f"{depth:.0f}", place_sigma_cm(depth),
                    "?" if pose_sigma is None else f"{pose_sigma:.0f}",
                )
        else:
            m, info = self._db.query(bundle.gray, CAMERA_MATRIX, near_xy=args["near_xy"], radius_cm=args["radius"])
            out.update(ok=m is not None, info=info)
            if m is not None:
                out.update(pose=m.pose, pan=m.pan_deg, rel_yaw_deg=m.rel_yaw_deg, inliers=m.inliers,
                           matches=m.matches, inlier_ratio=round(m.inlier_ratio, 3), index=m.index,
                           parallax_px=round(m.parallax_px, 1), depth_cm=m.depth_cm, sigma_cm=round(m.sigma_cm),
                           keyframe_sigma_cm=round(m.keyframe_sigma_cm),
                           offset_cm=None if m.offset_cm is None else [round(v, 1) for v in m.offset_cm])
        out["ms"] = round((perf_counter() - t0) * 1000.0, 1)
        return out
