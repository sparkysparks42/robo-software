# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Passive tag fixes: correct the robot's position from a known AprilTag it happens to be looking at, in every
behavior, without turning or driving (config.py TAG_PASSIVE_FIX_*).

Runs in the PARENT as one thread (`PassiveTagFixer`, started once by robotmain), like the person map watcher
(mapping/person_map.py). The vision child publishes the newest frame its AprilTag detector ran on as
`tag_check`; idle vision runs the detector a few times a second for this (vision/vision_proc.py).

Every fix needs one known tag within RELOC_FIX_MAX_RANGE_CM, the camera centred (pan and tilt within
RELOC_FIX_MAX_PAN_OFFSET_DEG of home), and TAG_PASSIVE_FIX_SAMPLES consecutive frames of it that agree within the
RELOC_FIX sample spreads, the chassis and head still across them. Then:

- **Full fix (heading and position).** The squared-up fix (behaviors/localize.py::try_pose_fix_from_visible_tags)
  turns the robot until the tag is within RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG of dead ahead, then solves the
  heading from the tag's normal and the position from range and bearing. A stop that already meets that -- the tag
  that close to dead ahead, with a stored heading and a normal on every frame -- is the same sighting, so it gets
  the same fix, applied the same way (it replaces the pose, unless POSE_FIX_BLEND_TAGS), whatever the pose's trust.
  TAG_PASSIVE_FIX_SOLVE_HEADING turns this off.
- **Position-only fix,** for a sighting off to the side. It holds the current heading, so it is made only while
  that heading is trusted (sigma at most TAG_PASSIVE_FIX_MAX_HEADING_SIGMA_DEG; the 2026-09-23 rule: no position
  fix on an untrusted heading). Its sigma includes range x heading sigma; it blends and is gated like any other
  (mapping/runtime.py::apply_pose_fix).

After a fix the next waits until the robot has moved, turned or sees another tag, so standing in front of a tag
counts once.
"""

from __future__ import annotations

import math
import os
import threading
from contextlib import contextmanager
from time import monotonic, sleep
from typing import Any, Callable, Optional

from config import (
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    MAP_DIR,
    MARK_TAG_MIN_RANGE_CM,
    POSE_FIX_BLEND_TAGS,
    POSE_FIX_TAG_SIGMA_CM,
    POSE_FIX_TAG_SIGMA_DEG,
    RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG,
    RELOC_FIX_MAX_PAN_OFFSET_DEG,
    RELOC_FIX_MAX_RANGE_CM,
    RELOC_FIX_MAX_TAG_AGE_SEC,
    RELOC_FIX_SAMPLE_MAX_SPREAD_CM,
    RELOC_FIX_SAMPLE_MAX_SPREAD_DEG,
    TAG_PASSIVE_FIX_MAX_HEADING_SIGMA_DEG,
    TAG_PASSIVE_FIX_MAX_MOVE_CM,
    TAG_PASSIVE_FIX_REARM_CM,
    TAG_PASSIVE_FIX_REARM_DEG,
    TAG_PASSIVE_FIX_SAMPLES,
    TAG_PASSIVE_FIX_SOLVE_HEADING,
)
from drivers.servo import head_powered
from mapping.map2d import read_persisted_tag_marks
from mapping.person_map import AimHistory
from mapping.tag_map import (
    camera_to_robot_observation,
    circular_mean_deg,
    robot_pose_from_tag_observation,
    robot_theta_from_tag_heading,
)
from robot_logging import get_logger

logger = get_logger("mapping/tag_passive_fix")

_SUMMARY_EVERY_SEC = 60.0
_held = threading.Event()


@contextmanager
def held():
    """No passive fix while inside: a measurement that compares its own tag fix with the pose before it (`robo
    relocalize --place-check`) must not have the pose moved underneath it."""
    _held.set()
    try:
        yield
    finally:
        _held.clear()


def _wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def fix_from_samples(samples: list[dict], known: dict, theta_deg: float, heading_sigma_deg: float) -> tuple:
    """Consistent samples of one tag -> (x_cm, y_cm, sigma_cm) of the robot, holding `theta_deg`. Each sample is
    {"range_cm", "bearing_deg", "pan"} (camera frame, as vision publishes, and the pan servo command)."""
    n = float(len(samples))
    rng = sum(s["range_cm"] for s in samples) / n
    brg = sum(s["bearing_deg"] for s in samples) / n
    pan = sum(s["pan"] for s in samples) / n
    r_range, r_bearing, _ = camera_to_robot_observation(rng, brg, None, pan)
    x, y = robot_pose_from_tag_observation(known["x_cm"], known["y_cm"], theta_deg, r_range, r_bearing)
    sigma = math.hypot(POSE_FIX_TAG_SIGMA_CM, r_range * math.radians(heading_sigma_deg))
    return x, y, sigma


def full_fix_from_samples(samples: list[dict], known: dict) -> Optional[tuple]:
    """Consistent samples of one tag -> (x_cm, y_cm, theta_deg) of the robot, heading solved from the tag's normal
    as the squared-up fix does, or None when the sighting is not one that fix would trust: the tag off dead ahead,
    no stored heading for it, or a frame without a normal."""
    if known.get("theta_deg") is None or any(s.get("normal_bearing_deg") is None for s in samples):
        return None
    if any(abs(s["bearing_deg"]) > RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG for s in samples):
        return None
    n = float(len(samples))
    rng = sum(s["range_cm"] for s in samples) / n
    brg = sum(s["bearing_deg"] for s in samples) / n
    nrm = circular_mean_deg(s["normal_bearing_deg"] for s in samples)  # near +-180 here: dead ahead
    pan = sum(s["pan"] for s in samples) / n
    r_range, r_bearing, r_normal = camera_to_robot_observation(rng, brg, nrm, pan)
    if r_normal is None:  # nrm is a number here, so it is not; for the type checker
        return None
    theta = robot_theta_from_tag_heading(float(known["theta_deg"]), r_normal)
    x, y = robot_pose_from_tag_observation(known["x_cm"], known["y_cm"], theta, r_range, r_bearing)
    return x, y, theta


class PassiveTagFixer:
    """Polls the vision proxy's tag_check, applies a position fix when the gates above pass."""

    def __init__(
        self,
        mapper,
        vision_proxy,
        *,
        get_pan_tilt: Optional[Callable[[], tuple]] = None,
        poll_hz: float = 20.0,
        map_dir: Optional[str] = None,
    ):
        self._mapper = mapper
        self._vision = vision_proxy
        self._get_pan_tilt = get_pan_tilt or (lambda: (None, None))
        self._period = 1.0 / max(float(poll_hz), 1.0)
        self._map_dir = map_dir or MAP_DIR
        self._aim = AimHistory()
        self._last_check_ts: Optional[float] = None
        self._samples: list[dict] = []
        self._last_fix: Optional[tuple] = None  # (tag_id, x, y, theta) of the robot at the last fix
        self._known: dict[int, dict] = {}
        self._known_mtime: Optional[float] = None
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._stats: dict[str, Any] = {}
        self._last_summary = monotonic()

    def start(self) -> "PassiveTagFixer":
        self._thread = threading.Thread(target=self._run, name="tag-passive-fix", daemon=True)
        self._thread.start()
        logger.info("passive tag fixer started")
        return self

    def stop(self) -> None:
        self._stop.set()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self.tick()
            except Exception:
                logger.warning("passive tag fix tick failed", exc_info=True)
            sleep(self._period)

    def _count(self, key: str) -> None:
        self._stats[key] = self._stats.get(key, 0) + 1

    def _known_tags(self) -> dict[int, dict]:
        """The saved map's tags, re-read only when map.npz changes."""
        try:
            mtime = os.stat(os.path.join(self._map_dir, "map.npz")).st_mtime
        except OSError:
            self._known, self._known_mtime = {}, None
            return self._known
        if mtime != self._known_mtime:
            self._known = read_persisted_tag_marks(self._map_dir)
            self._known_mtime = mtime
        return self._known

    def tick(self) -> None:
        if not head_powered():
            self._samples = []
            return
        p = self._mapper.pose
        pan, tilt = self._get_pan_tilt()
        pan = CAM_HOME_PAN_DEG if pan is None else float(pan)
        tilt = CAM_HOME_TILT_DEG if tilt is None else float(tilt)
        self._aim.add(monotonic(), p.x_cm, p.y_cm, p.theta_deg, pan, tilt)
        self._maybe_log_summary()

        if _held.is_set():
            self._samples = []
            self._count("held")
            return
        check = self._vision.latest_tag_check()
        if not check or check.get("ts") is None:
            return
        ts = float(check["ts"])
        if self._last_check_ts is not None and ts <= self._last_check_ts:
            return
        self._last_check_ts = ts
        sample = self._sample(check, ts)
        if sample is None:
            self._samples = []
            return
        if self._samples and not self._agrees(self._samples[0], sample):
            self._samples = []
        self._samples.append(sample)
        if len(self._samples) >= int(TAG_PASSIVE_FIX_SAMPLES):
            self._try_fix(self._samples)
            self._samples = []

    def _sample(self, check: dict, ts: float) -> Optional[dict]:
        """This frame's sighting of the nearest known tag in range, with the aim at its capture instant, or None
        (counting why)."""
        if monotonic() - ts > float(RELOC_FIX_MAX_TAG_AGE_SEC):
            self._count("stale")
            return None
        known = self._known_tags()
        best = None
        for t in check.get("tags") or ():
            tid, rng, brg = t.get("tag_id"), t.get("range_cm"), t.get("bearing_deg")
            if tid is None or rng is None or brg is None or int(tid) not in known:
                continue
            if not (MARK_TAG_MIN_RANGE_CM <= float(rng) <= RELOC_FIX_MAX_RANGE_CM):
                self._count("out_of_range")
                continue
            if best is None or float(rng) < best["range_cm"]:
                nrm = t.get("normal_bearing_deg")
                best = {
                    "tag_id": int(tid), "range_cm": float(rng), "bearing_deg": float(brg),
                    "normal_bearing_deg": None if nrm is None else float(nrm),
                }
        if best is None:
            return None
        reason = self._aim.steady(ts)
        if reason is not None:
            self._count(reason.replace(" ", "_"))
            return None
        aim = self._aim.at(ts)
        if aim is None:
            self._count("no_aim")
            return None
        x, y, theta, pan, tilt = aim
        limit = float(RELOC_FIX_MAX_PAN_OFFSET_DEG)
        if abs(pan - CAM_HOME_PAN_DEG) > limit or abs(tilt - CAM_HOME_TILT_DEG) > limit:
            self._count("off_centre")
            return None
        best.update(x=x, y=y, theta=theta, pan=pan)
        return best

    @staticmethod
    def _agrees(a: dict, b: dict) -> bool:
        """Same tag, same reading, robot not moved: the frames describe one standstill."""
        na, nb = a.get("normal_bearing_deg"), b.get("normal_bearing_deg")
        if na is not None and nb is not None and abs(_wrap_deg(na - nb)) > RELOC_FIX_SAMPLE_MAX_SPREAD_DEG:
            return False
        return (
            a["tag_id"] == b["tag_id"]
            and abs(a["range_cm"] - b["range_cm"]) <= RELOC_FIX_SAMPLE_MAX_SPREAD_CM
            and abs(a["bearing_deg"] - b["bearing_deg"]) <= RELOC_FIX_SAMPLE_MAX_SPREAD_DEG
            and math.hypot(a["x"] - b["x"], a["y"] - b["y"]) <= TAG_PASSIVE_FIX_MAX_MOVE_CM
            and abs(_wrap_deg(a["theta"] - b["theta"])) <= RELOC_FIX_SAMPLE_MAX_SPREAD_DEG
        )

    def _try_fix(self, samples: list[dict]) -> None:
        tag_id = samples[0]["tag_id"]
        last = samples[-1]
        if self._last_fix is not None:
            ltag, lx, ly, lth = self._last_fix
            if (
                ltag == tag_id
                and math.hypot(last["x"] - lx, last["y"] - ly) < TAG_PASSIVE_FIX_REARM_CM
                and abs(_wrap_deg(last["theta"] - lth)) < TAG_PASSIVE_FIX_REARM_DEG
            ):
                self._count("same_stop")
                return
        known = self._known_tags().get(tag_id)
        if known is None:
            return
        now = self._mapper.pose
        full = full_fix_from_samples(samples, known) if TAG_PASSIVE_FIX_SOLVE_HEADING else None
        if full is not None:
            self._apply_full(tag_id, samples, full, now)
            return
        heading_sigma = float(self._mapper.pose_sigma[1])
        if heading_sigma > TAG_PASSIVE_FIX_MAX_HEADING_SIGMA_DEG:
            self._count("heading_untrusted")
            return
        x, y, sigma = fix_from_samples(samples, known, last["theta"], heading_sigma)
        # The samples place the robot where it stood at their capture; carry the fix over any motion since.
        x += now.x_cm - last["x"]
        y += now.y_cm - last["y"]
        r = self._mapper.apply_pose_fix(x, y, None, sigma_cm=sigma, sigma_deg=0.0, source=f"passive tag {tag_id}")
        self._count("fixes" if r.applied else "refused")
        # Refused or not, this stop has been measured. Re-arm from the pose as it now stands, so the fix's own
        # correction does not count as travel.
        self._last_fix = (tag_id, r.x_cm, r.y_cm, r.theta_deg) if r.applied else (tag_id, now.x_cm, now.y_cm,
                                                                                    now.theta_deg)

    def _apply_full(self, tag_id: int, samples: list[dict], full: tuple, now) -> None:
        """Heading and position, applied as the squared-up fix applies them."""
        last = samples[-1]
        x, y, theta = full
        x += now.x_cm - last["x"]
        y += now.y_cm - last["y"]
        theta = _wrap_deg(theta + _wrap_deg(now.theta_deg - last["theta"]))
        if POSE_FIX_BLEND_TAGS:
            r = self._mapper.apply_pose_fix(
                x, y, theta, sigma_cm=POSE_FIX_TAG_SIGMA_CM, sigma_deg=POSE_FIX_TAG_SIGMA_DEG,
                source=f"passive tag {tag_id}", lost=True,
            )
            x, y, theta = r.x_cm, r.y_cm, r.theta_deg
        else:
            self._mapper.set_pose(x, y, theta)
        logger.info(
            "passive tag fix: tag_id=%s range_cm=%.1f bearing_deg=%.1f heading and position, pose (%.1f, %.1f, %.1f) "
            "-> (%.1f, %.1f, %.1f), moved %.1f cm / %.1f deg",
            tag_id, last["range_cm"], last["bearing_deg"], now.x_cm, now.y_cm, now.theta_deg, x, y, theta,
            math.hypot(x - now.x_cm, y - now.y_cm), _wrap_deg(theta - now.theta_deg),
        )
        self._count("full_fixes")
        self._last_fix = (tag_id, x, y, theta)

    def _maybe_log_summary(self) -> None:
        now = monotonic()
        if now - self._last_summary < _SUMMARY_EVERY_SEC:
            return
        self._last_summary = now
        if self._stats:
            logger.info(
                "passive tag fix: last %.0fs %s", _SUMMARY_EVERY_SEC,
                " ".join("%s=%s" % kv for kv in sorted(self._stats.items())),
            )
        self._stats = {}
