# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Session-only marks for people (and dogs) seen on the map, and the rule that clears them. Temporary household
objects (config.OBJECT_MARK_LABELS: chairs, bags, cats...) get their own PersonMarks(kind="object") on the same rule.

Pure bookkeeping, no numpy or hardware: `SimpleMapper.observe_people` (mapping/map2d.py) owns one
`PersonMarks` in the mapping process and passes it an occlusion test backed by the occupancy grid.
The parent's `PersonMapWatcher` (mapping/person_map.py) builds the observations.

One observation is one camera frame the detector ran on:
    {
      "mono_ts": capture instant (monotonic), the clock the clear timing runs on,
      "view": {"x_cm", "y_cm", "yaw_deg", "half_fov_deg", "min_range_cm", "max_range_cm"} or None,
      "sightings": [{"label", "x_cm", "y_cm", "score"}],      # ranged detections, map frame
      "protect": [{"label", "yaw_min_deg", "yaw_max_deg"}],   # unranged detections, world yaw span
    }
`view` is the camera lens position and optical-axis yaw (map frame, CCW degrees), present only when
the frame's aim is trusted. Without it the frame can still add marks but never clears one.

Clearing: a mark the frame should have seen (inside the view, inside the range band, not behind an
occupied cell) and did not counts a miss; PERSON_MAP_CLEAR_MISSES consecutive misses spanning at least
PERSON_MAP_CLEAR_MIN_SEC remove it. Looking away neither counts nor resets; a sighting resets.
"""

from __future__ import annotations

import math
import time
from typing import Callable, Optional

from config import (
    PERSON_MAP_ASSOC_CM,
    PERSON_MAP_CLEAR_FOV_MARGIN_DEG,
    PERSON_MAP_CLEAR_MIN_SEC,
    PERSON_MAP_CLEAR_MISSES,
    PERSON_MAP_PROTECT_MARGIN_DEG,
    PERSON_MAP_SMOOTH_ALPHA,
)
from robot_logging import get_logger

logger = get_logger("mapping/person_marks")

# (x0, y0, x1, y1) map cm -> True if something on the map blocks the line of sight.
OcclusionTest = Callable[[float, float, float, float], bool]


def _wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


class PersonMarks:
    def __init__(self, kind: str = "person"):
        self.kind = kind  # names the journal events: "event person-mark add", "event object-mark add"
        self.marks: dict[int, dict] = {}
        self._next_id = 1

    def clear(self) -> bool:
        had = bool(self.marks)
        self.marks = {}
        return had

    def to_list(self) -> list[dict]:
        return [
            {k: v for k, v in m.items() if not k.startswith("_")}
            for m in sorted(self.marks.values(), key=lambda m: m["id"])
        ]

    def update(self, obs: dict, is_occluded: Optional[OcclusionTest] = None) -> bool:
        """Apply one observation. Returns True if any mark was added, moved or removed."""
        mono_ts = float(obs.get("mono_ts", time.monotonic()))
        now = time.time()
        changed = False
        matched: set[int] = set()

        for s in obs.get("sightings") or ():
            label = str(s["label"])
            x, y = float(s["x_cm"]), float(s["y_cm"])
            best_id, best_d = None, float(PERSON_MAP_ASSOC_CM)
            for mid, m in self.marks.items():
                if mid in matched or m["label"] != label:
                    continue
                d = math.hypot(m["x_cm"] - x, m["y_cm"] - y)
                if d <= best_d:
                    best_id, best_d = mid, d
            if best_id is None:
                mid = self._next_id
                self._next_id += 1
                self.marks[mid] = {
                    "id": mid, "label": label, "x_cm": x, "y_cm": y,
                    "score": float(s.get("score", 0.0)), "first_seen": now, "last_seen": now, "hits": 1,
                    "_misses": 0, "_first_miss": None,
                }
                logger.info("event %s-mark add id=%s label=%s pos_cm=(%.0f,%.0f) score=%.2f", self.kind, mid, label,
                            x, y, float(s.get("score", 0.0)))
            else:
                mid = best_id
                m = self.marks[mid]
                a = float(PERSON_MAP_SMOOTH_ALPHA)
                m["x_cm"] = a * x + (1.0 - a) * m["x_cm"]
                m["y_cm"] = a * y + (1.0 - a) * m["y_cm"]
                m["score"] = float(s.get("score", m["score"]))
                m["last_seen"] = now
                m["hits"] += 1
                m["_misses"], m["_first_miss"] = 0, None
            matched.add(mid)
            changed = True

        view = obs.get("view")
        if view is None:
            return changed

        vx, vy = float(view["x_cm"]), float(view["y_cm"])
        yaw = float(view["yaw_deg"])
        half = float(view["half_fov_deg"]) - float(PERSON_MAP_CLEAR_FOV_MARGIN_DEG)
        rmin, rmax = float(view["min_range_cm"]), float(view["max_range_cm"])
        protect = obs.get("protect") or ()

        for mid in list(self.marks):
            if mid in matched:
                continue
            m = self.marks[mid]
            dx, dy = m["x_cm"] - vx, m["y_cm"] - vy
            dist = math.hypot(dx, dy)
            ang = math.degrees(math.atan2(dy, dx))
            if abs(_wrap_deg(ang - yaw)) > half or not (rmin <= dist <= rmax):
                continue  # not looked at this frame
            if any(
                p["label"] == m["label"] and self._in_span(ang, p["yaw_min_deg"], p["yaw_max_deg"])
                for p in protect
            ):
                # Something of this label is in that direction but could not be ranged (feet out of
                # frame, 8x8 disagreed): not evidence of absence.
                m["_misses"], m["_first_miss"] = 0, None
                continue
            if is_occluded is not None and is_occluded(vx, vy, m["x_cm"], m["y_cm"]):
                continue
            m["_misses"] += 1
            if m["_first_miss"] is None:
                m["_first_miss"] = mono_ts
            missed_for = mono_ts - m["_first_miss"]
            if m["_misses"] >= int(PERSON_MAP_CLEAR_MISSES) and missed_for >= float(PERSON_MAP_CLEAR_MIN_SEC):
                del self.marks[mid]
                changed = True
                logger.info(
                    "event %s-mark clear id=%s label=%s pos_cm=(%.0f,%.0f) misses=%s dist_cm=%.0f",
                    self.kind, mid, m["label"], m["x_cm"], m["y_cm"], m["_misses"], dist,
                )
        return changed

    @staticmethod
    def _in_span(ang: float, lo: float, hi: float) -> bool:
        """Is world yaw `ang` within [lo, hi] widened by the protect margin (wrap-safe, lo->hi CCW)?"""
        margin = float(PERSON_MAP_PROTECT_MARGIN_DEG)
        width = (hi - lo) % 360.0
        return (_wrap_deg(ang - lo) + margin) % 360.0 <= width + 2.0 * margin
