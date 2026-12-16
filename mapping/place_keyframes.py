# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Parent-side keyframe taker for place recognition (Documentation/LOCALIZATION_PLAN.md §2; REQUIREMENTS LOC-3).

One thread, started by robotmain with config.PLACE_RECOG_ENABLE. In a mapping behaviour, once the chassis and head
have held still for PLACE_KEYFRAME_STILL_SEC with the head commanded home, on a pose trusted to
PLACE_KEYFRAME_MAX_SIGMA_CM, and no keyframe lies within PLACE_KEYFRAME_SPACING_CM facing within
PLACE_KEYFRAME_SPACING_DEG, it asks the vision process for a keyframe from a frame captured inside that still spell.
The keyframe poses already stored are read from the map directory's place file and followed when it changes (map
clear / load).
"""

from __future__ import annotations

import math
import os
import threading
from time import monotonic, sleep
from typing import Callable, Optional

import numpy as np

from config import (
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    MAP_DIR,
    PLACE_DB_FILE,
    PLACE_KEYFRAME_MAX_SIGMA_CM,
    PLACE_KEYFRAME_SPACING_CM,
    PLACE_KEYFRAME_SPACING_DEG,
    PLACE_KEYFRAME_STILL_SEC,
    STATE_EXPLORE,
    STATE_MANUAL_MAP,
    STATE_MAP_SPACE,
    STATE_SCAN_SPACE,
)
from drivers.servo import head_powered
from robot_logging import get_logger

logger = get_logger("mapping/place_keyframes")

KEYFRAME_STATES = frozenset((STATE_EXPLORE, STATE_MAP_SPACE, STATE_SCAN_SPACE, STATE_MANUAL_MAP))
_STILL_CM = 0.5
_STILL_DEG = 0.5


def read_keyframe_poses(path: str) -> list[tuple]:
    """[(x, y, theta)] stored in the place file, [] when there is none."""
    try:
        with np.load(path) as data:
            return [tuple(float(v) for v in p) for p in data["poses"]]
    except (FileNotFoundError, KeyError, ValueError, OSError):
        return []


def needs_keyframe(pose: tuple, existing: list[tuple]) -> bool:
    """No stored keyframe is both within the spacing distance and facing within the spacing angle."""
    for x, y, th in existing:
        near = math.hypot(pose[0] - x, pose[1] - y) < PLACE_KEYFRAME_SPACING_CM
        same_way = abs((pose[2] - th + 180.0) % 360.0 - 180.0) < PLACE_KEYFRAME_SPACING_DEG
        if near and same_way:
            return False
    return True


class PlaceKeyframer:
    def __init__(
        self, mapper, vision_proxy, *, get_main_state: Callable[[], int],
        get_pan_tilt: Optional[Callable[[], tuple]] = None, path: Optional[str] = None, poll_hz: float = 5.0,
    ):
        self._mapper = mapper
        self._vision = vision_proxy
        self._get_state = get_main_state
        self._get_pan_tilt = get_pan_tilt or (lambda: (None, None))
        self._path = path or os.path.join(MAP_DIR, PLACE_DB_FILE)
        self._period = 1.0 / max(float(poll_hz), 0.5)
        self._stamp: Optional[tuple] = ()
        self._poses: list[tuple] = []
        self._aim: Optional[tuple] = None  # (x, y, theta, pan, tilt) when the current still spell began
        self._still_since: Optional[float] = None
        self._pending: Optional[tuple] = None  # (req_id, pose, sent at)
        self._stop = threading.Event()

    def start(self) -> "PlaceKeyframer":
        threading.Thread(target=self._run, name="place-keyframes", daemon=True).start()
        logger.info("place keyframer started (%s)", self._path)
        return self

    def stop(self) -> None:
        self._stop.set()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self.tick(monotonic())
            except Exception:
                logger.warning("place keyframer tick failed", exc_info=True)
            sleep(self._period)

    def _sync_poses(self) -> None:
        try:
            st = os.stat(self._path)
            stamp = (st.st_mtime_ns, st.st_size)
        except FileNotFoundError:
            stamp = None
        if stamp != self._stamp:
            self._stamp = stamp
            self._poses = [] if stamp is None else read_keyframe_poses(self._path)

    def tick(self, now: float) -> Optional[int]:
        """One poll; returns the request id when a keyframe was asked for."""
        if not head_powered():
            self._still_since = None
            return None
        if self._pending is not None:
            req_id, pose, sent = self._pending
            result = self._vision.place_result(req_id)
            if result is None and now - sent < 10.0:
                return None
            self._pending = None
            self._aim = None  # one request per still spell: a featureless spot is not retried until it moves
            if result is None or not result.get("ok"):
                if pose in self._poses:
                    self._poses.remove(pose)
                logger.info("place keyframe at (%.0f, %.0f) not stored: %s", pose[0], pose[1],
                            "no reply" if result is None else result.get("reason"))
        if self._get_state() not in KEYFRAME_STATES:
            self._still_since = None
            return None
        p = self._mapper.pose
        pan, tilt = self._get_pan_tilt()
        aim = (p.x_cm, p.y_cm, p.theta_deg, CAM_HOME_PAN_DEG if pan is None else pan,
               CAM_HOME_TILT_DEG if tilt is None else tilt)
        a = self._aim
        moved = a is None or (
            math.hypot(aim[0] - a[0], aim[1] - a[1]) > _STILL_CM
            or abs((aim[2] - a[2] + 180.0) % 360.0 - 180.0) > _STILL_DEG
            or abs(aim[3] - a[3]) > 0.1 or abs(aim[4] - a[4]) > 0.1
        )
        if moved:
            self._aim, self._still_since = aim, now
            return None
        if self._still_since is None or now - self._still_since < PLACE_KEYFRAME_STILL_SEC:
            return None
        if abs(aim[3] - CAM_HOME_PAN_DEG) > 0.1 or abs(aim[4] - CAM_HOME_TILT_DEG) > 0.1:
            return None  # keyframes look ahead, as queries do: head at home, so no pan-to-heading conversion
        pose_sigma_cm = float(self._mapper.pose_sigma[0])
        if pose_sigma_cm > PLACE_KEYFRAME_MAX_SIGMA_CM:
            return None
        self._sync_poses()
        pose = aim[:3]
        if not needs_keyframe(pose, self._poses):
            return None
        req_id = self._vision.place_keyframe(
            pose, aim[3], after_ts=self._still_since + 0.3, pose_sigma_cm=pose_sigma_cm,
        )
        self._pending = (req_id, pose, now)
        self._poses.append(pose)  # do not ask twice for the same spot while the reply is on its way
        return req_id
