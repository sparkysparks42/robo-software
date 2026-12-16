# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Person map: turn the vision process's person/dog detections into map marks, in every behavior.

Runs in the PARENT as one thread (`PersonMapWatcher`, started once by robotmain), independent of
whichever behavior is active, so it works the same in explore, goto, security, idle and the rest. The
vision child runs the detector in every mode (vision/vision_proc.py, PERSON_MAP_* in config.py) and
publishes the newest checked frame as `person_check`; this thread picks up each new one, works out
where the camera was looking at that frame's capture instant, and sends one fire-and-forget
`observe_people` to the mapping process, which adds, moves and clears marks (mapping/person_marks.py)
with its occupancy grid as the occlusion test. The same frame's household objects (config.py OBJECT_*) go out as
`observe_objects` (temporary things: session marks on the same rules) and `observe_landmarks` (anchors).

Range comes from the box's bottom edge: the feet, projected onto the floor from CAMERA_HEIGHT_CM at the
live tilt. The camera sits too low for box height to mean anything (heads are usually out of frame).
A detection that cannot be ranged (feet cut off, too far, 8x8 disagrees) still says "someone is in
that direction", which keeps a mark there from being cleared.

Pan offsets are corrected through the calibrated head model (mapping/tag_map.py), unlike tag marking's
centred-camera rule -- operator call 2026-10-19: a person mark needs ~30 cm, not tag precision, and
face follow / security move the head constantly. Marks are made whatever the pose trust (also the
operator's call). A frame whose aim was moving (chassis turning, head moving) is dropped whole.
"""

from __future__ import annotations

import math
import threading
from collections import deque
from time import monotonic, sleep
from typing import Any, Callable, Optional

from config import (
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    CAMERA_CAPTURE_SIZE,
    CAMERA_CX,
    CAMERA_CY,
    CAMERA_FX,
    CAMERA_FY,
    CAMERA_HEIGHT_CM,
    CAMERA_HFOV_DEG,
    CAMERA_VFOV_DEG,
    LANDMARK_FIX_ENABLE,
    LANDMARK_FIX_MIN_INTERVAL_SEC,
    LANDMARK_FIX_SIGMA_CM,
    LANDMARK_LABELS,
    LANDMARK_MAP_MAX_SIGMA_CM,
    OBJECT_MARK_LABELS,
    PERSON_MAP_FEET_MARGIN_PX,
    PERSON_MAP_LABELS,
    PERSON_MAP_LOG_SIGHTINGS,
    PERSON_MAP_MAX_AGE_SEC,
    PERSON_MAP_MAX_HEAD_CHANGE_DEG,
    PERSON_MAP_MAX_RANGE_CM,
    PERSON_MAP_MAX_YAW_RATE_DPS,
    PERSON_MAP_MIN_DEPRESSION_DEG,
    PERSON_MAP_MIN_RANGE_CM,
    PERSON_MAP_MOTION_WINDOW_SEC,
    PERSON_MAP_TOF_CROSSCHECK,
    PERSON_MAP_TOF_DISAGREE_FRAC,
    PERSON_MAP_TOF_MAX_AGE_SEC,
)
from drivers.servo import head_powered
from mapping.head_geometry import camera_elevation_deg, camera_lens_xy, camera_yaw_deg
from mapping.landmarks import landmark_fix, read_landmarks
from mapping.tag_map import camera_to_robot_observation, tag_position_from_observation
from robot_logging import get_logger

logger = get_logger("mapping/person_map")

_SUMMARY_EVERY_SEC = 60.0
_VALID_TOF_STATUSES = {5, 6, 9}  # same set as mapping/camera_overlay.py


# ---- pure geometry ---------------------------------------------------------------------------


def pixel_bearing_deg(u_px: float) -> float:
    """Camera-frame bearing of image column u (capture-size pixels), "+ = right" like tag bearings."""
    return math.degrees(math.atan((float(u_px) - CAMERA_CX) / CAMERA_FX))


def floor_range_cm(v_px: float, bearing_deg: float, pitch_deg: float) -> Optional[float]:
    """Horizontal range from the lens to the floor point at image row v (capture-size pixels), for a
    camera pitched `pitch_deg` (+ = up, mapping.head_geometry.camera_elevation_deg). None if that row is not
    far enough below the horizon to range (PERSON_MAP_MIN_DEPRESSION_DEG)."""
    depression = math.degrees(math.atan((float(v_px) - CAMERA_CY) / CAMERA_FY)) - float(pitch_deg)
    if depression < PERSON_MAP_MIN_DEPRESSION_DEG:
        return None
    forward = CAMERA_HEIGHT_CM / math.tan(math.radians(depression))
    return forward / max(math.cos(math.radians(bearing_deg)), 0.1)


def view_max_range_cm(pitch_deg: float) -> float:
    """How far the camera can see a person at this pitch: tilted down far enough that the top of the
    frame meets the floor, nothing beyond that point is in view."""
    top = float(pitch_deg) + CAMERA_VFOV_DEG / 2.0
    if top >= -0.5:
        return float(PERSON_MAP_MAX_RANGE_CM)
    return min(float(PERSON_MAP_MAX_RANGE_CM), CAMERA_HEIGHT_CM / math.tan(math.radians(-top)))


def camera_world_pose(x_cm: float, y_cm: float, theta_deg: float, pan_deg: float) -> tuple[float, float, float]:
    """(lens x, lens y, optical-axis yaw) in the map frame, yaw CCW degrees."""
    lx, ly = camera_lens_xy(pan_deg)
    th = math.radians(theta_deg)
    return (
        x_cm + lx * math.cos(th) - ly * math.sin(th),
        y_cm + lx * math.sin(th) + ly * math.cos(th),
        float(theta_deg) + camera_yaw_deg(pan_deg),
    )


def tof_range_cm(box, w: int, h: int, distance_array: Optional[dict]) -> Optional[float]:
    """The 8x8's view of a box: 25th-percentile valid range of the zones under its lower 60% (legs,
    roughly the 8x8's height band), as horizontal range from the lens. None when the box is outside
    the 8x8's view or no zone under it is valid."""
    if not distance_array:
        return None
    distances = distance_array.get("distance_mm") or []
    statuses = distance_array.get("target_status") or []
    if len(distances) < 64 or len(statuses) < 64:
        return None
    import numpy as np

    from mapping.camera_overlay import pixel_zone_index

    sx, sy = CAMERA_CAPTURE_SIZE[0] / float(w), CAMERA_CAPTURE_SIZE[1] / float(h)
    x1, y1, x2, y2 = (float(v) for v in box)
    ys = np.linspace(y1 + 0.4 * (y2 - y1), y2, 6) * sy
    xs = np.linspace(x1, x2, 6) * sx
    pts = np.array([(x, y) for y in ys for x in xs], dtype=np.float64)
    zones = {int(z) for z in pixel_zone_index(pts) if z >= 0}
    vals = [
        float(distances[z]) / 10.0 for z in zones
        if int(statuses[z]) in _VALID_TOF_STATUSES and float(distances[z]) > 0.0
    ]
    if not vals:
        return None
    depth = float(np.percentile(vals, 25))
    bearing = pixel_bearing_deg((x1 + x2) / 2.0 * sx)
    return depth / max(math.cos(math.radians(bearing)), 0.1)


def build_observation(
    check: dict,
    pose: tuple[float, float, float],
    pan_deg: float,
    tilt_deg: float,
    *,
    distance_array: Optional[dict] = None,
    stats: Optional[dict] = None,
    labels: tuple = PERSON_MAP_LABELS,
    key: str = "detections",
) -> dict:
    """One `person_check` (vision child) + the aim at its capture instant -> one observe_people payload
    (mapping/person_marks.py). `pose` is the robot's (x_cm, y_cm, theta_deg)."""
    stats = stats if stats is not None else {}
    w = int(check.get("w") or CAMERA_CAPTURE_SIZE[0])
    h = int(check.get("h") or CAMERA_CAPTURE_SIZE[1])
    sx, sy = CAMERA_CAPTURE_SIZE[0] / float(w), CAMERA_CAPTURE_SIZE[1] / float(h)
    pitch = camera_elevation_deg(tilt_deg)
    cam_x, cam_y, cam_yaw = camera_world_pose(pose[0], pose[1], pose[2], pan_deg)
    sightings, protect = [], []
    for d in check.get(key) or ():
        label = str(d.get("label", ""))
        if label not in labels:
            continue
        x1, y1, x2, y2 = (float(v) for v in d["box"])
        b_left, b_right = pixel_bearing_deg(x1 * sx), pixel_bearing_deg(x2 * sx)
        span = {"label": label, "yaw_min_deg": cam_yaw - b_right, "yaw_max_deg": cam_yaw - b_left}
        bearing = pixel_bearing_deg((x1 + x2) / 2.0 * sx)
        rng = None
        if y2 < h - PERSON_MAP_FEET_MARGIN_PX:
            rng = floor_range_cm(y2 * sy, bearing, pitch)
        if PERSON_MAP_LOG_SIGHTINGS:
            logger.info(
                "person-map sighting %s score=%.2f box=(%.0f,%.0f,%.0f,%.0f) feet_row=%.1f pitch_deg=%.2f "
                "pan=%.1f bearing_deg=%.1f range_cm=%s",
                label, float(d.get("score", 0.0)), x1, y1, x2, y2, y2 * sy, pitch, pan_deg, bearing,
                "none" if rng is None else "%.0f" % rng,
            )
        if rng is None or not (PERSON_MAP_MIN_RANGE_CM <= rng <= PERSON_MAP_MAX_RANGE_CM):
            stats["unranged"] = stats.get("unranged", 0) + 1
            protect.append(span)
            continue
        if PERSON_MAP_TOF_CROSSCHECK:
            tof = tof_range_cm((x1, y1, x2, y2), w, h, distance_array)
            if tof is not None and abs(tof - rng) / rng > PERSON_MAP_TOF_DISAGREE_FRAC:
                logger.debug("person-map: %s floor range %.0f cm vs 8x8 %.0f cm -- dropped", label, rng, tof)
                stats["tof_disagree"] = stats.get("tof_disagree", 0) + 1
                protect.append(span)
                continue
        r_range, r_bearing, _ = camera_to_robot_observation(rng, bearing, None, pan_deg)
        px, py = tag_position_from_observation(pose[0], pose[1], pose[2], r_range, r_bearing)
        sightings.append({"label": label, "x_cm": px, "y_cm": py, "score": float(d.get("score", 0.0))})
        stats["sightings"] = stats.get("sightings", 0) + 1
    return {
        "mono_ts": float(check["ts"]),
        "view": {
            "x_cm": cam_x, "y_cm": cam_y, "yaw_deg": cam_yaw, "half_fov_deg": CAMERA_HFOV_DEG / 2.0,
            "min_range_cm": float(PERSON_MAP_MIN_RANGE_CM), "max_range_cm": view_max_range_cm(pitch),
        },
        "sightings": sightings,
        "protect": protect,
    }


# ---- aim history -----------------------------------------------------------------------------


class AimHistory:
    """Recent (monotonic ts, x, y, theta, pan, tilt) samples, so a detection can be placed with the aim
    the camera had at its capture instant rather than the aim ~100-200 ms later when it is read."""

    def __init__(self, maxlen: int = 200):
        self._s: deque = deque(maxlen=maxlen)

    def add(self, ts: float, x: float, y: float, theta: float, pan: float, tilt: float) -> None:
        self._s.append((float(ts), float(x), float(y), float(theta), float(pan), float(tilt)))

    def at(self, ts: float, max_gap_sec: float = 0.15) -> Optional[tuple]:
        """Aim at `ts`, linearly interpolated (theta unwrapped). None if no sample lies within
        max_gap_sec of it."""
        s = self._s
        if not s:
            return None
        prev = None
        for cur in s:
            if cur[0] >= ts:
                if prev is None:
                    return cur[1:] if cur[0] - ts <= max_gap_sec else None
                f = (ts - prev[0]) / max(cur[0] - prev[0], 1e-6)
                dth = (cur[3] - prev[3] + 180.0) % 360.0 - 180.0
                return (
                    prev[1] + f * (cur[1] - prev[1]),
                    prev[2] + f * (cur[2] - prev[2]),
                    prev[3] + f * dth,
                    prev[4] + f * (cur[4] - prev[4]),
                    prev[5] + f * (cur[5] - prev[5]),
                )
            prev = cur
        last = s[-1]
        return last[1:] if ts - last[0] <= max_gap_sec else None

    def steady(self, ts: float) -> Optional[str]:
        """None if the aim held still over [ts - PERSON_MAP_MOTION_WINDOW_SEC, ts], else the reason."""
        lo = ts - PERSON_MAP_MOTION_WINDOW_SEC
        win = [x for x in self._s if lo <= x[0] <= ts + 0.05]
        if len(win) < 2:
            return None
        span = max(win[-1][0] - win[0][0], 1e-3)
        dth = abs(sum((q[3] - p[3] + 180.0) % 360.0 - 180.0 for p, q in zip(win, win[1:])))
        if dth / span > PERSON_MAP_MAX_YAW_RATE_DPS and dth > 1.0:
            return "turning"
        pans = [x[4] for x in win]
        tilts = [x[5] for x in win]
        head_change = max(max(pans) - min(pans), max(tilts) - min(tilts))
        if head_change > PERSON_MAP_MAX_HEAD_CHANGE_DEG:
            return "head moving"
        return None


# ---- the watcher -----------------------------------------------------------------------------


class PersonMapWatcher:
    """Polls the vision proxy, sends one observe_people per new checked frame. See module docstring."""

    def __init__(
        self,
        mapper,
        vision_proxy,
        *,
        sensor_hub=None,
        get_pan_tilt: Optional[Callable[[], tuple]] = None,
        poll_hz: float = 20.0,
    ):
        self._mapper = mapper
        self._vision = vision_proxy
        self._sensor_hub = sensor_hub
        self._get_pan_tilt = get_pan_tilt or (lambda: (None, None))
        self._period = 1.0 / max(float(poll_hz), 1.0)
        self._aim = AimHistory()
        self._last_check_ts: Optional[float] = None
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._stats: dict[str, Any] = {}
        self._last_summary = monotonic()
        self._last_landmark_fix = -1e9

    def start(self) -> "PersonMapWatcher":
        self._thread = threading.Thread(target=self._run, name="person-map", daemon=True)
        self._thread.start()
        logger.info("person map watcher started")
        return self

    def stop(self) -> None:
        self._stop.set()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self.tick()
            except Exception:
                logger.warning("person map tick failed", exc_info=True)
            sleep(self._period)

    def _sample_aim(self) -> None:
        p = self._mapper.pose
        pan, tilt = self._get_pan_tilt()
        self._aim.add(
            monotonic(), p.x_cm, p.y_cm, p.theta_deg,
            CAM_HOME_PAN_DEG if pan is None else pan, CAM_HOME_TILT_DEG if tilt is None else tilt,
        )

    def _count(self, key: str) -> None:
        self._stats[key] = self._stats.get(key, 0) + 1

    def tick(self) -> None:
        if not head_powered():
            return
        self._sample_aim()
        self._maybe_log_summary()
        check = self._vision.latest_person_check()
        if not check or check.get("ts") is None:
            return
        ts = float(check["ts"])
        if self._last_check_ts is not None and ts <= self._last_check_ts:
            return
        self._last_check_ts = ts
        self._count("frames")
        if monotonic() - ts > PERSON_MAP_MAX_AGE_SEC:
            self._count("stale")
            return
        reason = self._aim.steady(ts)
        if reason is not None:
            self._count(reason.replace(" ", "_"))
            return
        aim = self._aim.at(ts)
        if aim is None:
            self._count("no_aim")
            return
        x, y, theta, pan, tilt = aim
        obs = build_observation(
            check, (x, y, theta), pan, tilt, distance_array=self._fresh_distance_array(), stats=self._stats,
        )
        self._mapper.observe_people(obs)
        self._count("sent")
        if OBJECT_MARK_LABELS:
            # Every frame, seen or not: a frame without the object is what clears its mark.
            self._mapper.observe_objects(build_observation(
                check, (x, y, theta), pan, tilt, distance_array=self._fresh_distance_array(),
                labels=tuple(OBJECT_MARK_LABELS), key="objects",
            ))
        if LANDMARK_LABELS and check.get("objects"):
            self._landmarks(check, (x, y, theta), pan, tilt)

    def _landmarks(self, check: dict, pose: tuple, pan: float, tilt: float) -> None:
        """Object landmarks (mapping/landmarks.py): on a trusted pose the sightings are mapped; on a less certain
        one, with LANDMARK_FIX_ENABLE, one that matches a single mapped landmark gives a position fix instead."""
        obs = build_observation(
            check, pose, pan, tilt, distance_array=self._fresh_distance_array(), labels=tuple(LANDMARK_LABELS),
            key="objects",
        )
        if not obs["sightings"]:
            return
        sigma_cm = self._mapper.pose_sigma[0]
        if sigma_cm <= LANDMARK_MAP_MAX_SIGMA_CM:
            self._mapper.observe_landmarks(obs)
            self._count("landmark_sightings")
            return
        now = monotonic()
        if not LANDMARK_FIX_ENABLE or now - self._last_landmark_fix < LANDMARK_FIX_MIN_INTERVAL_SEC:
            return
        known = read_landmarks()
        for s in obs["sightings"]:
            hit = landmark_fix((pose[0], pose[1]), s, known, sigma_cm, LANDMARK_FIX_SIGMA_CM)
            if hit is None:
                continue
            fx, fy, mark = hit
            self._last_landmark_fix = now
            self._mapper.apply_pose_fix(
                fx, fy, None, sigma_cm=LANDMARK_FIX_SIGMA_CM, sigma_deg=0.0,
                source="landmark %s %s" % (mark["label"], mark.get("id")),
            )
            self._count("landmark_fixes")
            return

    def _fresh_distance_array(self) -> Optional[dict]:
        hub = self._sensor_hub
        if hub is None:
            return None
        try:
            snap = hub.latest_snapshot() or {}
        except Exception:
            return None
        age = snap.get("distance_array_age_sec")
        if age is None or age > PERSON_MAP_TOF_MAX_AGE_SEC:
            return None
        return snap.get("distance_array")

    def _maybe_log_summary(self) -> None:
        now = monotonic()
        if now - self._last_summary < _SUMMARY_EVERY_SEC:
            return
        self._last_summary = now
        if self._stats:
            logger.info(
                "person map: last %.0fs %s", _SUMMARY_EVERY_SEC,
                " ".join("%s=%s" % kv for kv in sorted(self._stats.items())),
            )
        self._stats = {}
