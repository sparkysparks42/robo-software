# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Camera obstacle memory: obstacle bases from the vision process (vision/floor_obstacles.py), ranged and kept in
the map frame so a forward drive can stop for them (REQUIREMENTS PER-3, Documentation/LOCALIZATION_PLAN.md §4).

At home tilt the camera sees floor only from ~80 cm out, nearer than any stop distance, so an obstacle is ranged while
it is still far (the base row, projected onto the floor at the head angle the frame was taken with, as person marks
are) and remembered as it passes out of view under the camera. A point must be seen CAMERA_OBSTACLE_MIN_HITS times to
count; one in view with no base near it for CAMERA_OBSTACLE_CLEAR_MISSES frames is forgotten, and one out of view is
kept CAMERA_OBSTACLE_MEMORY_SEC.

`hazard()` is the stop check: the nearest counted point inside the forward corridor within
CAMERA_OBSTACLE_STOP_DISTANCE_CM. It only ever adds a hazard (PER-3); the controller and the roam loop OR it into the
overhead stop, after the floor sensors and the 8x8 have had their say.
"""

from __future__ import annotations

import math
import threading
from time import monotonic, sleep
from typing import Any, Callable, Optional

from config import (
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    CAMERA_HFOV_DEG,
    CAMERA_OBSTACLE_CLEAR_MISSES,
    CAMERA_OBSTACLE_HALF_WIDTH_CM,
    CAMERA_OBSTACLE_MAX_RANGE_CM,
    CAMERA_OBSTACLE_MEMORY_SEC,
    CAMERA_OBSTACLE_MERGE_CM,
    CAMERA_OBSTACLE_MIN_HITS,
    CAMERA_OBSTACLE_STOP_DISTANCE_CM,
    CAMERA_OBSTACLE_STOP_ENABLE,
)
from drivers.servo import head_powered
from mapping.head_geometry import camera_elevation_deg
from mapping.person_map import AimHistory, camera_world_pose, floor_range_cm, pixel_bearing_deg
from mapping.tag_map import camera_to_robot_observation, tag_position_from_observation
from robot_logging import get_logger

logger = get_logger("navigation/camera_obstacles")


def to_robot_frame(px: float, py: float, pose) -> tuple[float, float]:
    """(forward, left) of world point (px, py) from a robot at `pose`."""
    th = math.radians(pose.theta_deg)
    dx, dy = px - pose.x_cm, py - pose.y_cm
    return dx * math.cos(th) + dy * math.sin(th), -dx * math.sin(th) + dy * math.cos(th)


class CameraObstacleMemory:
    def __init__(
        self, mapper, vision_proxy, *, get_pan_tilt: Optional[Callable[[], tuple]] = None, poll_hz: float = 20.0,
    ):
        self._mapper = mapper
        self._vision = vision_proxy
        self._get_pan_tilt = get_pan_tilt or (lambda: (None, None))
        self._period = 1.0 / max(float(poll_hz), 1.0)
        self._aim = AimHistory()
        self._points: list[dict] = []
        self._lock = threading.Lock()
        self._last_ts: Optional[float] = None
        self._last_logged_hazard: Optional[float] = None
        self._stop = threading.Event()

    def start(self) -> "CameraObstacleMemory":
        threading.Thread(target=self._run, name="camera-obstacles", daemon=True).start()
        logger.info("camera obstacle memory started (stop %s)", "ARMED" if CAMERA_OBSTACLE_STOP_ENABLE else "log only")
        return self

    def stop(self) -> None:
        self._stop.set()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self.tick(monotonic())
            except Exception:
                logger.warning("camera obstacle tick failed", exc_info=True)
            sleep(self._period)

    def points(self) -> list[dict]:
        with self._lock:
            return [dict(p) for p in self._points]

    def tick(self, now: float) -> None:
        if not head_powered():
            self._expire(now)
            return
        p = self._mapper.pose
        pan, tilt = self._get_pan_tilt()
        self._aim.add(now, p.x_cm, p.y_cm, p.theta_deg, CAM_HOME_PAN_DEG if pan is None else pan,
                      CAM_HOME_TILT_DEG if tilt is None else tilt)
        meta = self._vision.latest_floor_obstacles()
        if not meta or not meta.get("warm") or meta.get("ts") is None:
            self._expire(now)
            return
        ts = float(meta["ts"])
        if self._last_ts is not None and ts <= self._last_ts:
            self._expire(now)
            return
        self._last_ts = ts
        if self._aim.steady(ts) is not None:  # turning or head moving: the aim at the frame is not known well
            return
        aim = self._aim.at(ts)
        if aim is None:
            return
        self.observe(meta, aim, now)

    def observe(self, meta: dict, aim: tuple, now: float) -> None:
        """Fold one frame's bases (`meta`, vision_proxy.latest_floor_obstacles) taken at `aim` (x, y, theta, pan,
        tilt) into the memory."""
        x, y, theta, pan, tilt = aim
        pitch = camera_elevation_deg(tilt)
        h = int(meta.get("h") or 0)
        seen = []
        for u, v, _at_bottom in meta.get("bases") or ():
            bearing = pixel_bearing_deg(float(u))
            rng = floor_range_cm(float(v), bearing, pitch)
            if rng is None or rng > CAMERA_OBSTACLE_MAX_RANGE_CM:
                continue
            r_range, r_bearing, _ = camera_to_robot_observation(rng, bearing, None, pan)
            seen.append(tag_position_from_observation(x, y, theta, r_range, r_bearing))
        cam_x, cam_y, cam_yaw = camera_world_pose(x, y, theta, pan)
        near_cm = floor_range_cm(float(h - 1), 0.0, pitch) if h else None
        with self._lock:
            matched = set()
            for pt in self._points:
                hit = any(math.hypot(pt["x"] - sx, pt["y"] - sy) <= CAMERA_OBSTACLE_MERGE_CM for sx, sy in seen)
                if hit:
                    pt["hits"] += 1
                    pt["misses"] = 0
                    pt["seen"] = now
                    for i, (sx, sy) in enumerate(seen):
                        if math.hypot(pt["x"] - sx, pt["y"] - sy) <= CAMERA_OBSTACLE_MERGE_CM:
                            matched.add(i)
                elif self._in_view(pt, cam_x, cam_y, cam_yaw, near_cm):
                    pt["misses"] += 1
            for i, (sx, sy) in enumerate(seen):
                if i not in matched:
                    self._points.append({"x": sx, "y": sy, "hits": 1, "misses": 0, "seen": now})
            self._points = [
                pt for pt in self._points
                if pt["misses"] < CAMERA_OBSTACLE_CLEAR_MISSES and now - pt["seen"] <= CAMERA_OBSTACLE_MEMORY_SEC
            ]

    @staticmethod
    def _in_view(pt: dict, cam_x: float, cam_y: float, cam_yaw: float, near_cm: Optional[float]) -> bool:
        dx, dy = pt["x"] - cam_x, pt["y"] - cam_y
        rng = math.hypot(dx, dy)
        off = abs((math.degrees(math.atan2(dy, dx)) - cam_yaw + 180.0) % 360.0 - 180.0)
        if off > CAMERA_HFOV_DEG / 2.0 - 2.0 or rng > CAMERA_OBSTACLE_MAX_RANGE_CM:
            return False
        return near_cm is not None and rng >= near_cm + CAMERA_OBSTACLE_MERGE_CM

    def _expire(self, now: float) -> None:
        with self._lock:
            self._points = [pt for pt in self._points if now - pt["seen"] <= CAMERA_OBSTACLE_MEMORY_SEC]

    def hazard(self) -> Optional[dict[str, Any]]:
        """The nearest counted point in the forward corridor within the stop distance, as an overhead-style hazard."""
        pose = self._mapper.pose
        best = None
        with self._lock:
            for pt in self._points:
                if pt["hits"] < CAMERA_OBSTACLE_MIN_HITS:
                    continue
                fwd, left = to_robot_frame(pt["x"], pt["y"], pose)
                if 0.0 <= fwd <= CAMERA_OBSTACLE_STOP_DISTANCE_CM and abs(left) <= CAMERA_OBSTACLE_HALF_WIDTH_CM:
                    if best is None or fwd < best[0]:
                        best = (fwd, left, pt["hits"])
        if best is None:
            return None
        if self._last_logged_hazard is None or abs(best[0] - self._last_logged_hazard) > 5.0:
            self._last_logged_hazard = best[0]
            logger.info("camera obstacle ahead: %.0f cm forward, %.0f cm left (%d sightings), stop %s",
                        best[0], best[1], best[2], "ARMED" if CAMERA_OBSTACLE_STOP_ENABLE else "off (log only)")
        return {
            "reason": "overhead", "source": "camera", "side": "both", "distance_cm": float(best[0]),
            "threshold_cm": float(CAMERA_OBSTACLE_STOP_DISTANCE_CM), "zone_count": 0,
        }
