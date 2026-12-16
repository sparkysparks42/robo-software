# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Security: see a person in every detector frame, including the ones taken while the patrol is busy.

The patrol's backup + turn and other blocking moves keep the main loop away for seconds at a time, and
the vision child only keeps its newest frame, so a person in view only mid-turn used to be missed.
`PersonWatch` runs in the parent as one read-only thread while security is active: it picks up each new
`person_check` frame from the vision child and records the newest person in it, with the robot's IMU
heading at that frame's capture instant. behaviors/security.py turns toward that sighting once the move
is over. Same polling shape as mapping/person_map.py's watcher.

Bearings use the robo spin sign (+ = CW = right); the IMU heading is the math sign (+ = CCW), so a
sighting at camera bearing b, seen at heading h0, is a spin of b + (h_now - h0) from heading h_now.
"""

from __future__ import annotations

import threading
from collections import deque
from time import monotonic, sleep
from typing import Any, Optional

from behaviors.person_chase import imu_heading_deg, person_bearing_deg
from behaviors.person_search import wrap_deg
from config import (
    SECURITY_FACE_TOLERANCE_DEG,
    SECURITY_HOLD_LOST_SEC,
    SECURITY_HOLD_MAX_SEC,
    SECURITY_HOLD_REST_SEC,
    SECURITY_WATCH_POLL_SEC,
)
from robot_logging import get_logger

logger = get_logger("behaviors/security_watch")

_HEADING_HISTORY_SEC = 5.0


class PersonWatch:
    def __init__(self, vision_proxy, sensorHub, poll_sec: float = SECURITY_WATCH_POLL_SEC):
        self._vision = vision_proxy
        self._hub = sensorHub
        self._poll_sec = float(poll_sec)
        self._lock = threading.Lock()
        self._headings: deque = deque()
        self._last_check_ts: Optional[float] = None
        self._sighting: Optional[dict[str, Any]] = None
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="security-watch", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread = None

    def latest(self) -> Optional[dict[str, Any]]:
        """The newest person sighting: {"ts" (frame capture, monotonic), "bearing_deg" (camera, + = CW),
        "heading_deg" (IMU at ts, or None), "score", "box"}, or None."""
        with self._lock:
            return None if self._sighting is None else dict(self._sighting)

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self.poll(monotonic())
            except Exception:
                logger.warning("security watch poll failed", exc_info=True)
            sleep(self._poll_sec)

    def poll(self, now: float) -> None:
        heading = imu_heading_deg(self._hub)
        if heading is not None:
            self._headings.append((now, heading))
            while self._headings and now - self._headings[0][0] > _HEADING_HISTORY_SEC:
                self._headings.popleft()
        check = self._vision.latest_person_check()
        if not check or check.get("ts") is None:
            return
        ts = float(check["ts"])
        if self._last_check_ts is not None and ts <= self._last_check_ts:
            return
        self._last_check_ts = ts
        people = [d for d in check.get("detections") or [] if d.get("label") == "person"]
        if not people:
            return
        best = max(people, key=lambda d: (d.get("score", 0.0), d["box"][3] - d["box"][1]))
        sighting = {
            "ts": ts,
            "bearing_deg": person_bearing_deg(best["box"]),
            "heading_deg": self.heading_at(ts),
            "score": float(best.get("score", 0.0)),
            "box": list(best["box"]),
        }
        with self._lock:
            self._sighting = sighting

    def heading_at(self, ts: float) -> Optional[float]:
        """IMU heading at `ts`, interpolated between the samples around it (the nearest end outside them)."""
        samples = self._headings
        if not samples:
            return None
        if ts <= samples[0][0]:
            return samples[0][1]
        prev = samples[0]
        for sample in samples:
            if sample[0] >= ts:
                span = sample[0] - prev[0]
                frac = 0.0 if span <= 0.0 else (ts - prev[0]) / span
                return prev[1] + frac * (sample[1] - prev[1])
            prev = sample
        return samples[-1][1]


def new_security_state() -> dict:
    """Per-session state; robotmain builds one on every `robo security` entry. `watch`: the PersonWatch
    (vision process only), started on the first tick; `handled_ts`: capture ts of the newest sighting acted
    on (frames from before the session are never news); `holding_since` / `last_seen_ts`: facing a person,
    and when they were last in a frame; `rest_until`: after a hold timed out, sightings are ignored until then."""
    return {"watch": None, "handled_ts": None, "holding_since": None, "last_seen_ts": None, "rest_until": 0.0}


def stop_security_watch(security_state: dict) -> None:
    watch = security_state.get("watch")
    if watch is not None:
        watch.stop()
        security_state["watch"] = None


def plan_reaction(state: dict, sighting: Optional[dict[str, Any]], heading_now: Optional[float], now: float):
    """(action, spin deg) for this tick. A new sighting: "turn" to face it (or "hold" if already within
    SECURITY_FACE_TOLERANCE_DEG). Facing someone: "hold" until nobody has been seen for SECURITY_HOLD_LOST_SEC,
    then "lost" once. A hold ends after SECURITY_HOLD_MAX_SEC ("timeout" once) and sightings are ignored for
    SECURITY_HOLD_REST_SEC, so furniture the detector keeps scoring as a person cannot stop the patrol for
    good. Otherwise "patrol"."""
    if state["holding_since"] is not None and now - state["holding_since"] > SECURITY_HOLD_MAX_SEC:
        state["holding_since"] = None
        state["rest_until"] = now + SECURITY_HOLD_REST_SEC
        return "timeout", 0.0
    if (
        sighting is not None
        and (state["handled_ts"] is None or sighting["ts"] > state["handled_ts"])
        and now - sighting["ts"] <= SECURITY_HOLD_LOST_SEC
        and now >= state["rest_until"]
    ):
        state["handled_ts"] = sighting["ts"]
        state["last_seen_ts"] = sighting["ts"]
        if state["holding_since"] is None:
            state["holding_since"] = now
        turn = turn_to_sighting(sighting, heading_now)
        return ("turn", turn) if abs(turn) >= SECURITY_FACE_TOLERANCE_DEG else ("hold", 0.0)
    if state["holding_since"] is not None:
        if now - state["last_seen_ts"] <= SECURITY_HOLD_LOST_SEC:
            return "hold", 0.0
        state["holding_since"] = None
        return "lost", 0.0
    return "patrol", 0.0


def turn_to_sighting(sighting: dict[str, Any], heading_now: Optional[float]) -> float:
    """Spin command (+ = CW) that faces `sighting` from the robot's heading now. Without both headings it is
    the camera bearing, right only if the robot has not turned since the frame."""
    bearing = float(sighting["bearing_deg"])
    then = sighting.get("heading_deg")
    if then is None or heading_now is None:
        return bearing
    return wrap_deg(bearing + (heading_now - float(then)))
