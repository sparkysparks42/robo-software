# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Object landmarks: furniture placed on the map from detector sightings, used as coarse location cues (REQUIREMENTS
PER-1, Documentation/LOCALIZATION_PLAN.md §3).

A landmark is a label and a running mean position, with a sighting count and spread. A sighting merges into the
nearest landmark of its label within LANDMARK_ASSOC_CM, else starts a new one. Landmarks with at least
LANDMARK_MIN_SIGHTINGS sightings are confirmed: only those are drawn and used for fixes. The set lives in the mapping
process with the map and is written to MAP_DIR/LANDMARK_FILE on save.

`landmark_fix` is the cue: a sighting that matches exactly one confirmed landmark of its label inside the pose gate
says where the robot is, give or take LANDMARK_FIX_SIGMA_CM (position only, never the heading).
"""

from __future__ import annotations

import json
import math
import os
import time
from typing import Optional

from config import LANDMARK_ASSOC_CM, LANDMARK_FILE, LANDMARK_MIN_SIGHTINGS, MAP_DIR, POSE_FIX_GATE_SIGMAS


class LandmarkMap:
    def __init__(self):
        self._marks: list[dict] = []
        self._next_id = 1

    def __len__(self) -> int:
        return len(self._marks)

    def clear(self) -> bool:
        had = bool(self._marks)
        self._marks, self._next_id = [], 1
        return had

    def to_list(self, confirmed_only: bool = False) -> list[dict]:
        return [dict(m) for m in self._marks if not confirmed_only or m["n"] >= LANDMARK_MIN_SIGHTINGS]

    def from_list(self, marks: list[dict]) -> None:
        self._marks = [dict(m) for m in marks]
        self._next_id = 1 + max((int(m.get("id", 0)) for m in self._marks), default=0)

    def add_sighting(self, label: str, x_cm: float, y_cm: float, score: float = 0.0) -> dict:
        """Merge one sighting; returns the landmark it went into."""
        now = time.time()
        best, best_d = None, LANDMARK_ASSOC_CM
        for m in self._marks:
            if m["label"] != label:
                continue
            d = math.hypot(m["x_cm"] - x_cm, m["y_cm"] - y_cm)
            if d <= best_d:
                best, best_d = m, d
        if best is None:
            best = {"id": self._next_id, "label": label, "x_cm": float(x_cm), "y_cm": float(y_cm), "n": 1,
                    "m2": 0.0, "first_seen": now, "last_seen": now, "score": float(score)}
            self._next_id += 1
            self._marks.append(best)
            return best
        n = best["n"] + 1
        dx, dy = x_cm - best["x_cm"], y_cm - best["y_cm"]
        best["x_cm"] += dx / n
        best["y_cm"] += dy / n
        best["m2"] += (dx * (x_cm - best["x_cm"]) + dy * (y_cm - best["y_cm"]))  # Welford, both axes
        best.update(n=n, last_seen=now, score=max(best["score"], float(score)))
        return best

    def update(self, obs: dict) -> int:
        """One observation (mapping/person_map.build_observation shape); returns how many sightings merged."""
        n = 0
        for s in obs.get("sightings") or ():
            self.add_sighting(str(s["label"]), float(s["x_cm"]), float(s["y_cm"]), float(s.get("score", 0.0)))
            n += 1
        return n


def spread_cm(mark: dict) -> float:
    """RMS distance of a landmark's sightings from its mean."""
    return math.sqrt(mark["m2"] / mark["n"]) if mark.get("n", 0) > 1 else 0.0


def landmark_path(map_dir: str = MAP_DIR) -> str:
    return os.path.join(map_dir, LANDMARK_FILE)


def write_landmarks(marks: list[dict], path: Optional[str] = None) -> None:
    path = path or landmark_path()
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump({"ts": time.time(), "landmarks": marks}, f)
    os.replace(tmp, path)


def read_landmarks(path: Optional[str] = None) -> list[dict]:
    try:
        with open(path or landmark_path(), encoding="utf-8") as f:
            return list(json.load(f).get("landmarks") or [])
    except (FileNotFoundError, ValueError, OSError):
        return []


def landmark_fix(
    robot_xy: tuple, sighting: dict, landmarks: list[dict], sigma_cm: float, fix_sigma_cm: float,
) -> Optional[tuple[float, float, dict]]:
    """Robot (x, y) implied by `sighting` (a build_observation sighting placed from the current pose) if exactly one
    confirmed landmark of its label is inside the pose gate, else None. The fix shifts the robot by however far the
    sighting landed from that landmark."""
    gate = POSE_FIX_GATE_SIGMAS * math.hypot(sigma_cm, fix_sigma_cm)
    hits = [
        m for m in landmarks
        if m["label"] == sighting["label"] and m.get("n", 0) >= LANDMARK_MIN_SIGHTINGS
        and math.hypot(m["x_cm"] - sighting["x_cm"], m["y_cm"] - sighting["y_cm"]) <= gate
    ]
    if len(hits) != 1:
        return None
    m = hits[0]
    return robot_xy[0] + m["x_cm"] - sighting["x_cm"], robot_xy[1] + m["y_cm"] - sighting["y_cm"], m
