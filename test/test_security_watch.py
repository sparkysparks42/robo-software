# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Security's person watch: sightings from every frame (mid-turn ones included), facing them, holding."""

from __future__ import annotations

import unittest
from typing import Any, Optional
from unittest.mock import patch

from behaviors.person_chase import person_bearing_deg
from behaviors.security_watch import PersonWatch, new_security_state, plan_reaction, turn_to_sighting
from config import (
    SECURITY_FACE_TOLERANCE_DEG,
    SECURITY_HOLD_LOST_SEC,
    SECURITY_HOLD_MAX_SEC,
    SECURITY_HOLD_REST_SEC,
)

BOX_RIGHT = [500, 100, 600, 380]
BOX_AHEAD = [270, 100, 370, 380]


class _Vision:
    def __init__(self):
        self.check: Optional[dict[str, Any]] = None

    def latest_person_check(self):
        return self.check


class _Hub:
    def __init__(self):
        self.heading: Optional[float] = 0.0

    def latest_imu(self):
        return None if self.heading is None else {"heading_deg_total": self.heading}


def _frame(ts, *dets):
    return {"ts": ts, "w": 640, "h": 400, "detections": list(dets)}


def _det(label, box, score=0.66):
    return {"label": label, "box": box, "score": score}


class PersonWatchTest(unittest.TestCase):
    def setUp(self):
        self.vision = _Vision()
        self.hub = _Hub()
        self.watch = PersonWatch(self.vision, self.hub)

    def _latest(self) -> dict[str, Any]:
        sighting = self.watch.latest()
        assert sighting is not None
        return sighting

    def test_keeps_sighting_after_newer_empty_frames(self):
        self.vision.check = _frame(10.0, _det("person", BOX_RIGHT))
        self.watch.poll(10.1)
        self.vision.check = _frame(10.2)
        self.watch.poll(10.3)
        sighting = self._latest()
        self.assertEqual(sighting["ts"], 10.0)
        self.assertAlmostEqual(sighting["bearing_deg"], person_bearing_deg(BOX_RIGHT))

    def test_ignores_dogs_and_repeated_frames(self):
        self.vision.check = _frame(10.0, _det("dog", BOX_RIGHT))
        self.watch.poll(10.1)
        self.assertIsNone(self.watch.latest())
        self.vision.check = _frame(11.0, _det("person", BOX_RIGHT))
        self.watch.poll(11.1)
        first = self.watch.latest()
        self.watch.poll(11.2)
        self.assertEqual(self.watch.latest(), first)

    def test_heading_interpolated_at_capture_instant(self):
        # Turning CCW at 100 deg/s; the frame was captured between two polls.
        for t, h in ((10.0, 0.0), (10.1, 10.0), (10.2, 20.0)):
            self.hub.heading = h
            self.watch.poll(t)
        self.vision.check = _frame(10.15, _det("person", BOX_AHEAD))
        self.hub.heading = 30.0
        self.watch.poll(10.3)
        self.assertAlmostEqual(self._latest()["heading_deg"], 15.0)

    def test_no_imu(self):
        self.hub.heading = None
        self.vision.check = _frame(10.0, _det("person", BOX_AHEAD))
        self.watch.poll(10.1)
        self.assertIsNone(self._latest()["heading_deg"])


class TurnToSightingTest(unittest.TestCase):
    def test_no_turn_since_frame(self):
        self.assertAlmostEqual(turn_to_sighting({"bearing_deg": 20.0, "heading_deg": 5.0}, 5.0), 20.0)

    def test_robot_turned_after_frame(self):
        # Seen 20 deg right; the robot then turned 90 deg CCW (left): the person is 110 deg right.
        self.assertAlmostEqual(turn_to_sighting({"bearing_deg": 20.0, "heading_deg": 0.0}, 90.0), 110.0)
        # ...or 90 deg CW (right): now 70 deg left.
        self.assertAlmostEqual(turn_to_sighting({"bearing_deg": 20.0, "heading_deg": 0.0}, -90.0), -70.0)

    def test_wraps(self):
        self.assertAlmostEqual(turn_to_sighting({"bearing_deg": 30.0, "heading_deg": 0.0}, 170.0), -160.0)

    def test_without_heading_uses_camera_bearing(self):
        self.assertAlmostEqual(turn_to_sighting({"bearing_deg": 20.0, "heading_deg": None}, 90.0), 20.0)


def _sighting(ts, bearing=30.0, heading=0.0):
    return {"ts": ts, "bearing_deg": bearing, "heading_deg": heading, "score": 0.66, "box": BOX_RIGHT}


class PlanReactionTest(unittest.TestCase):
    def setUp(self):
        self.state = new_security_state()
        self.state["handled_ts"] = 100.0  # session start

    def test_patrol_without_sightings(self):
        self.assertEqual(plan_reaction(self.state, None, 0.0, 101.0), ("patrol", 0.0))

    def test_sighting_from_before_the_session_ignored(self):
        self.assertEqual(plan_reaction(self.state, _sighting(99.0), 0.0, 101.0)[0], "patrol")

    def test_turn_then_hold_then_lost(self):
        action, turn = plan_reaction(self.state, _sighting(101.0, bearing=30.0, heading=0.0), 60.0, 101.5)
        self.assertEqual(action, "turn")
        self.assertAlmostEqual(turn, 90.0)
        # The same sighting again is not news, but the robot holds.
        self.assertEqual(plan_reaction(self.state, _sighting(101.0), 0.0, 102.0), ("hold", 0.0))
        # A new sighting nearly straight ahead: hold, no turn.
        small = SECURITY_FACE_TOLERANCE_DEG / 2.0
        self.assertEqual(plan_reaction(self.state, _sighting(103.0, bearing=small), 0.0, 103.2), ("hold", 0.0))
        gone = 103.0 + SECURITY_HOLD_LOST_SEC + 0.1
        self.assertEqual(plan_reaction(self.state, _sighting(103.0), 0.0, gone), ("lost", 0.0))
        self.assertEqual(plan_reaction(self.state, None, 0.0, gone + 0.1), ("patrol", 0.0))

    def test_stale_sighting_ignored(self):
        late = 101.0 + SECURITY_HOLD_LOST_SEC + 1.0
        self.assertEqual(plan_reaction(self.state, _sighting(101.0), 0.0, late)[0], "patrol")

    def test_hold_times_out_then_rests(self):
        now = 101.0
        plan_reaction(self.state, _sighting(now), 0.0, now)
        ts = now
        while ts + 1.0 <= now + SECURITY_HOLD_MAX_SEC:
            ts += 1.0
            self.assertEqual(plan_reaction(self.state, _sighting(ts, bearing=0.0), 0.0, ts)[0], "hold")
        ts += 1.0
        self.assertEqual(plan_reaction(self.state, _sighting(ts), 0.0, ts)[0], "timeout")
        ts += 1.0
        self.assertEqual(plan_reaction(self.state, _sighting(ts), 0.0, ts)[0], "patrol")
        ts += SECURITY_HOLD_REST_SEC
        self.assertEqual(plan_reaction(self.state, _sighting(ts), 0.0, ts)[0], "turn")


class StopWatchTest(unittest.TestCase):
    def test_stop_clears(self):
        from behaviors.security_watch import stop_security_watch

        state = new_security_state()
        with patch.object(PersonWatch, "stop") as stop:
            state["watch"] = PersonWatch(_Vision(), _Hub())
            stop_security_watch(state)
            stop.assert_called_once()
        self.assertIsNone(state["watch"])
        stop_security_watch(state)  # no watch: no-op


if __name__ == "__main__":
    unittest.main()
