# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Object landmarks (mapping/landmarks.py; REQUIREMENTS PER-1): merging sightings, persistence with the map, the
cue, and the watcher's choice between mapping a sighting and fixing from it."""

import math
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from config import LANDMARK_ASSOC_CM, LANDMARK_FIX_SIGMA_CM, LANDMARK_MAP_MAX_SIGMA_CM, LANDMARK_MIN_SIGHTINGS
from mapping import landmarks, person_map
from mapping.map2d import Pose, SimpleMapper


def _couch(lm, x=100.0, y=0.0, n=LANDMARK_MIN_SIGHTINGS):
    for _ in range(n):
        lm.add_sighting("couch", x, y, 0.8)


class LandmarkMapTest(unittest.TestCase):
    def test_sightings_merge_into_a_running_mean(self):
        lm = landmarks.LandmarkMap()
        lm.add_sighting("couch", 100.0, 0.0)
        lm.add_sighting("couch", 120.0, 0.0)
        (m,) = lm.to_list()
        self.assertEqual((m["n"], m["x_cm"]), (2, 110.0))
        self.assertAlmostEqual(landmarks.spread_cm(m), 10.0)

    def test_far_or_other_label_starts_a_new_one(self):
        lm = landmarks.LandmarkMap()
        lm.add_sighting("couch", 0.0, 0.0)
        lm.add_sighting("couch", LANDMARK_ASSOC_CM + 1.0, 0.0)
        lm.add_sighting("chair", 0.0, 0.0)
        self.assertEqual(len(lm), 3)

    def test_only_confirmed_ones_are_listed_for_use(self):
        lm = landmarks.LandmarkMap()
        lm.add_sighting("couch", 0.0, 0.0)
        self.assertEqual(lm.to_list(confirmed_only=True), [])
        _couch(lm, 0.0, 0.0, LANDMARK_MIN_SIGHTINGS - 1)
        self.assertEqual(len(lm.to_list(confirmed_only=True)), 1)


class LandmarkFixTest(unittest.TestCase):
    def test_one_match_shifts_the_robot_by_the_miss(self):
        lm = landmarks.LandmarkMap()
        _couch(lm, 300.0, 0.0)
        hit = landmarks.landmark_fix((0.0, 0.0), {"label": "couch", "x_cm": 260.0, "y_cm": 10.0},
                                     lm.to_list(), 50.0, LANDMARK_FIX_SIGMA_CM)
        self.assertIsNotNone(hit)
        self.assertAlmostEqual(hit[0], 40.0)
        self.assertAlmostEqual(hit[1], -10.0)

    def test_two_candidates_is_no_fix(self):
        lm = landmarks.LandmarkMap()
        _couch(lm, 300.0, 0.0)
        _couch(lm, 300.0, 150.0)
        self.assertIsNone(landmarks.landmark_fix((0.0, 0.0), {"label": "couch", "x_cm": 300.0, "y_cm": 75.0},
                                                 lm.to_list(), 100.0, LANDMARK_FIX_SIGMA_CM))

    def test_outside_the_gate_is_no_fix(self):
        lm = landmarks.LandmarkMap()
        _couch(lm, 2000.0, 0.0)
        self.assertIsNone(landmarks.landmark_fix((0.0, 0.0), {"label": "couch", "x_cm": 0.0, "y_cm": 0.0},
                                                 lm.to_list(), 20.0, LANDMARK_FIX_SIGMA_CM))


class MapperPersistenceTest(unittest.TestCase):
    def test_saved_loaded_and_reset_with_the_map(self):
        d = tempfile.mkdtemp()
        m = SimpleMapper()
        m.observe_landmarks({"sightings": [{"label": "couch", "x_cm": 50.0, "y_cm": 20.0, "score": 0.9}]})
        m.save(out_png=d + "/map.png", out_dir=d)
        m2 = SimpleMapper()
        self.assertTrue(m2.load(in_dir=d))
        self.assertEqual([x["label"] for x in m2.landmarks.to_list()], ["couch"])
        m2.reset_map()
        self.assertEqual(len(m2.landmarks), 0)


class WatcherTest(unittest.TestCase):
    def _watcher(self, sigma):
        mapper = Mock()
        mapper.pose = Pose(0.0, 0.0, 0.0)
        mapper.pose_sigma = (sigma, 2.0)
        w = person_map.PersonMapWatcher(mapper, Mock())
        return w, mapper

    def _obs(self):
        return {"sightings": [{"label": "couch", "x_cm": 260.0, "y_cm": 0.0, "score": 0.8}]}

    def test_trusted_pose_maps_the_sighting(self):
        w, mapper = self._watcher(LANDMARK_MAP_MAX_SIGMA_CM)
        with patch.object(person_map, "build_observation", return_value=self._obs()):
            w._landmarks({"objects": [{}]}, (0.0, 0.0, 0.0), 93.0, 90.0)
        mapper.observe_landmarks.assert_called_once()
        mapper.apply_pose_fix.assert_not_called()

    def test_uncertain_pose_fixes_from_a_mapped_landmark_once_per_interval(self):
        w, mapper = self._watcher(80.0)
        lm = landmarks.LandmarkMap()
        _couch(lm, 300.0, 0.0)
        with patch.object(person_map, "build_observation", return_value=self._obs()), \
                patch.object(person_map, "LANDMARK_FIX_ENABLE", True), \
                patch.object(person_map, "read_landmarks", return_value=lm.to_list()):
            w._landmarks({"objects": [{}]}, (0.0, 0.0, 0.0), 93.0, 90.0)
            w._landmarks({"objects": [{}]}, (0.0, 0.0, 0.0), 93.0, 90.0)
        mapper.observe_landmarks.assert_not_called()
        mapper.apply_pose_fix.assert_called_once()
        args, kw = mapper.apply_pose_fix.call_args
        self.assertAlmostEqual(args[0], 40.0)
        self.assertIsNone(args[2])  # position only
        self.assertEqual(kw["sigma_cm"], LANDMARK_FIX_SIGMA_CM)

    def test_fix_is_off_by_default(self):
        w, mapper = self._watcher(80.0)
        with patch.object(person_map, "build_observation", return_value=self._obs()):
            w._landmarks({"objects": [{}]}, (0.0, 0.0, 0.0), 93.0, 90.0)
        mapper.apply_pose_fix.assert_not_called()
        mapper.observe_landmarks.assert_not_called()


class ObservationLabelsTest(unittest.TestCase):
    def test_objects_key_and_labels_select_the_landmarks(self):
        from config import CAMERA_CAPTURE_SIZE, CAMERA_CY
        w, h = CAMERA_CAPTURE_SIZE
        row = int(CAMERA_CY + 0.35 * h)  # well below the horizon: rangeable
        check = {"ts": 1.0, "w": w, "h": h, "detections": [],
                 "objects": [{"label": "couch", "score": 0.9, "box": [w // 2 - 40, row - 80, w // 2 + 40, row]}]}
        obs = person_map.build_observation(check, (0.0, 0.0, 0.0), 93.0, 90.0, labels=("couch",), key="objects")
        self.assertEqual(len(obs["sightings"]), 1)
        s = obs["sightings"][0]
        self.assertGreater(s["x_cm"], 0.0)
        self.assertLess(abs(math.degrees(math.atan2(s["y_cm"], s["x_cm"]))), 10.0)
        none = person_map.build_observation(check, (0.0, 0.0, 0.0), 93.0, 90.0)
        self.assertEqual(none["sightings"], [])


if __name__ == "__main__":
    unittest.main()
