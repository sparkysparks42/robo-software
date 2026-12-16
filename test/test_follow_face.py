# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import unittest
from unittest.mock import patch

import numpy as np

from behaviors.face_follow import face_bearing_deg, face_box_xyxy, face_range_cm
from config import CAMERA_CX, CAMERA_FX, FACE_BOX_WIDTH_CM

FACE = (140, 219, 267, 76)  # (top, right, bottom, left), left of centre


def _emb(*xyz):
    v = np.zeros(512, np.float32)
    v[: len(xyz)] = xyz
    return v / np.linalg.norm(v)


class FaceGeometryTests(unittest.TestCase):
    def test_box_conversion(self):
        self.assertEqual(face_box_xyxy(FACE), (76.0, 140.0, 219.0, 267.0))

    def test_bearing_sign(self):
        self.assertLess(face_bearing_deg(FACE), 0.0, "left of centre is a left (negative) turn")
        cx = int(CAMERA_CX)
        self.assertAlmostEqual(face_bearing_deg((100, cx + 20, 200, cx - 20)), 0.0, delta=0.5)

    def test_range_from_width_without_8x8(self):
        rng, source = face_range_cm(FACE, None, 50.0, 90.0)
        self.assertEqual(source, "width")
        lens_cm = CAMERA_FX * FACE_BOX_WIDTH_CM / (FACE[1] - FACE[3])
        self.assertAlmostEqual(rng, lens_cm, delta=15.0)

    def test_empty_box_has_no_range(self):
        self.assertEqual(face_range_cm((10, 50, 20, 50), None, 50.0, 90.0), (None, "none"))


class FaceFollowLoopTests(unittest.TestCase):
    """behaviors/tracking.py: follow-me's closed-loop steering after the locked face."""

    class _Vision:
        def __init__(self):
            self.ts = 100.0
            self.faces = ([FACE], ["Unknown"], [_emb(1, 0, 0)], True)

        def set_mode(self, mode):
            pass

        def latest_meta_ts(self):
            return self.ts

        def latest_faces_age_sec(self):
            return 0.1

        def latest_faces_embedded(self):
            return self.faces

    def setUp(self):
        from behaviors import tracking

        self.tracking = tracking
        self.clock = [200.0]
        self.steers, self.turns, self.stops = [], [], []
        self.plans = 0

        def plan(drive, **kwargs):
            self.plans += 1
            return (0.8, 0.5)

        nav = type("Nav", (), {
            "steerDrive": staticmethod(lambda left, right, ttl_sec: self.steers.append((left, right))),
            "allStop": staticmethod(lambda: self.stops.append(self.clock[0])),
        })
        for name, value in {
            "navigation": nav,
            "require_mode_hardware": lambda *a, **k: True,
            "sleep": lambda s: None,
            "monotonic": lambda: self.clock[0],
            "_close_ahead": lambda hub: (False, {}),
            "_turn_toward": lambda deg, **k: self.turns.append(deg),
            "plan_drive": plan,
            "stalled": lambda *a, **k: False,
            "face_range_cm": lambda box, arr, tilt, pan: (150.0, "width"),
        }.items():
            p = patch.object(tracking, name, value)
            p.start()
            self.addCleanup(p.stop)
        tracking.reset_face_follow()
        self.vision = self._Vision()

    def _tick(self, **overrides):
        kwargs = dict(picam=None, sensorHub=None, mapper=None, imuReader=None, servokit=None, verbalCommand=None,
                      headless_test=True, follow_face_fn=None, vision_proxy=self.vision)
        kwargs.update(overrides)
        return self.tracking.run_face_follow_mode(**kwargs)

    def test_locks_and_steers_without_any_enrollment(self):
        self.assertEqual(self._tick(), self.tracking.STATE_FOLLOW_FACE)
        self.assertEqual(self.steers, [(0.8, 0.5)])
        self.assertEqual(self.plans, 1)

    def test_plans_once_per_result_and_resends_between(self):
        for _ in range(3):
            self._tick()
        self.assertEqual(self.plans, 1, "re-plan on a new face result only")
        self.assertEqual(len(self.steers), 3, "the command is re-sent every tick (TTL deadman)")
        self.vision.ts = 100.2
        self._tick()
        self.assertEqual(self.plans, 2)

    def test_lost_face_stops_then_searches_toward_where_it_was(self):
        self._tick()  # locked, face left of centre
        self.vision.faces = ([], [], [], True)
        self.vision.ts = 100.2
        self.clock[0] += 1.0  # past FOLLOW_LOST_SEC
        self._tick()
        self.assertTrue(self.stops)
        self.assertEqual(self.tracking._face_state["phase"], "search")
        self.clock[0] += 1.0  # past FOLLOW_SEARCH_DWELL_SEC
        self._tick()
        self.assertEqual(len(self.turns), 1)
        self.assertLess(self.turns[0], 0.0, "turns left, where the face was")

    def test_a_stranger_is_not_followed(self):
        self._tick()
        self.vision.faces = ([FACE], ["Unknown"], [_emb(0, 1, 0)], True)
        self.vision.ts = 100.2
        self.clock[0] += 3.0  # past FACE_LOCK_TRACK_SEC: no continuity
        self._tick()
        self.assertEqual(self.plans, 1, "no plan for someone else")

    def test_stale_vision_reads_as_no_face(self):
        self.vision.latest_faces_age_sec = lambda: 5.0
        self._tick()
        self.assertEqual(self.plans, 0)
        self.assertEqual(self.steers, [])

    def test_stop_exits_to_idle(self):
        self.assertEqual(self._tick(verbalCommand=self.tracking.OWW_COMMAND_STOP), self.tracking.STATE_IDLE)
        self.assertTrue(self.stops)


if __name__ == "__main__":
    unittest.main()
