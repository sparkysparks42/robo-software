# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Place recognition (mapping/visual_place.py; REQUIREMENTS LOC-3): the geometric check, its yaw sign, and the
keyframe file following the map directory."""

import math
import os
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from config import (
    PLACE_DEPTH_FAR_CM,
    PLACE_FIX_SIGMA_CM,
    PLACE_FIX_SIGMA_MAX_CM,
    PLACE_FIX_SIGMA_PER_DEPTH,
    PLACE_KEYFRAME_MAX_SIGMA_CM,
)
from mapping import visual_place

K = np.array([[1151.6, 0.0, 693.56], [0.0, 1151.6, 393.1], [0.0, 0.0, 1.0]])


def _turned_left(deg):
    """Rotation x2 = R x1 for a second camera turned LEFT (CCW from above) by `deg`; y is down."""
    t = math.radians(deg)
    return np.array([[math.cos(t), 0.0, math.sin(t)], [0.0, 1.0, 0.0], [-math.sin(t), 0.0, math.cos(t)]])


def _project(P, R=np.eye(3), t=np.zeros(3)):
    X = (R @ P.T).T + t
    uv = (K @ (X / X[:, 2:3]).T).T[:, :2]
    return uv.astype(np.float32), X[:, 2]


def _scene(n=300, seed=1):
    rng = np.random.default_rng(seed)
    return np.column_stack([rng.uniform(-3, 3, n), rng.uniform(-1.0, 0.5, n), rng.uniform(2.0, 6.0, n)])


class VerifyPairTest(unittest.TestCase):
    def test_left_turn_with_a_step_reads_positive_yaw(self):
        P = _scene()
        R = _turned_left(12.0)
        a, _ = _project(P)
        b, z = _project(P, R, -R @ np.array([0.3, 0.0, 0.2]))  # second camera 30 cm right, 20 cm ahead
        keep = z > 0.5
        n, yaw, tilt, _ = visual_place.verify_pair(a[keep], b[keep], K)
        self.assertGreater(n, 200)
        self.assertAlmostEqual(yaw, 12.0, delta=0.5)
        self.assertLess(tilt, 1.0)

    def test_turn_in_place_uses_the_rotation_homography(self):
        P = _scene(seed=2)
        a, _ = _project(P)
        b, _ = _project(P, _turned_left(-20.0))
        n, yaw, tilt, parallax = visual_place.verify_pair(a, b, K)
        self.assertGreater(n, 250)
        self.assertAlmostEqual(yaw, -20.0, delta=0.3)
        self.assertLess(parallax, 1.0)

    def test_pitched_view_reads_as_tilt(self):
        P = _scene(seed=3)
        t = math.radians(15.0)
        pitch = np.array([[1.0, 0.0, 0.0], [0.0, math.cos(t), -math.sin(t)], [0.0, math.sin(t), math.cos(t)]])
        a, _ = _project(P)
        b, _ = _project(P, pitch)
        _, _, tilt, _ = visual_place.verify_pair(a, b, K)
        self.assertGreater(tilt, 10.0)

    def test_stepping_back_along_the_view_shows_as_parallax(self):
        """A keyframe 1 m further along the same line of sight still verifies; the parallax tells it apart."""
        P = _scene(seed=5)
        a, _ = _project(P)
        near, _ = _project(P, _turned_left(5.0), -_turned_left(5.0) @ np.array([0.05, 0.0, -0.1]))
        far, z = _project(P, np.eye(3), -np.array([0.0, 0.0, -1.0]))  # query 1 m behind
        n_far, _, _, p_far = visual_place.verify_pair(a[z > 0.5], far[z > 0.5], K)
        _, _, _, p_near = visual_place.verify_pair(a, near, K)
        self.assertGreater(n_far, 200)  # it verifies...
        self.assertGreater(p_far, 5 * p_near)  # ...but stood far from the keyframe

    def test_random_matches_do_not_verify(self):
        rng = np.random.default_rng(4)
        a = rng.uniform(0, 1280, (200, 2)).astype(np.float32)
        b = rng.uniform(0, 1280, (200, 2)).astype(np.float32)
        r = visual_place.verify_pair(a, b, K)
        self.assertTrue(r is None or r[0] < 60)


class KeyframeOffsetTest(unittest.TestCase):
    """The query camera's offset from the keyframe camera: direction from the essential matrix, scale from the
    keyframe's scene depth (robot2 place checks: a match verified 122 cm off its keyframe and reported its position)."""

    def setUp(self):
        p = patch.object(visual_place, "PLACE_OFFSET_ENABLE", True)
        p.start()
        self.addCleanup(p.stop)

    def _offset(self, cam_xyz_m, yaw_deg, seed=6):
        P = _scene(seed=seed)
        R = _turned_left(yaw_deg)
        a, _ = _project(P)
        b, z = _project(P, R, -R @ np.array(cam_xyz_m))
        keep = z > 0.5
        v = visual_place.verify_pair_full(a[keep], b[keep], K)
        depth_cm = float(np.median(P[keep][:, 2])) * 100.0  # what the 8x8 would read: the scene's median depth
        return v, visual_place.keyframe_offset_cm(v, depth_cm)

    def test_stepped_back_and_right(self):
        v, off = self._offset([0.3, 0.0, -0.4], 10.0)  # 30 cm right, 40 cm back, turned 10 deg left
        self.assertIsNotNone(off)
        self.assertAlmostEqual(off[0], 30.0, delta=6.0)
        self.assertAlmostEqual(off[1], -40.0, delta=8.0)
        self.assertAlmostEqual(v.yaw_deg, 10.0, delta=0.5)

    def test_stepped_forward_and_left(self):
        _, off = self._offset([-0.5, 0.0, 0.6], -15.0, seed=7)
        self.assertAlmostEqual(off[0], -50.0, delta=10.0)
        self.assertAlmostEqual(off[1], 60.0, delta=12.0)

    def test_no_offset_without_a_scene_depth_or_after_a_pure_turn(self):
        v, _ = self._offset([0.3, 0.0, -0.4], 10.0)
        self.assertIsNone(visual_place.keyframe_offset_cm(v, None))
        self.assertIsNone(visual_place.keyframe_offset_cm(v, PLACE_DEPTH_FAR_CM))  # no 8x8 return: no scale
        P = _scene(seed=2)
        turned = visual_place.verify_pair_full(_project(P)[0], _project(P, _turned_left(-20.0))[0], K)
        self.assertIsNone(turned.baseline_dir)
        self.assertIsNone(visual_place.keyframe_offset_cm(turned, 150.0))


def _texture(seed, w=1280, h=800):
    rng = np.random.default_rng(seed)
    img = np.full((h, w), 128, np.uint8)
    for _ in range(600):
        x, y = int(rng.integers(0, w)), int(rng.integers(0, h))
        cv2.rectangle(img, (x, y), (x + int(rng.integers(8, 60)), y + int(rng.integers(8, 60))),
                      int(rng.integers(0, 255)), -1)
    return img


class DepthTest(unittest.TestCase):
    @staticmethod
    def _array(upper_mm, upper_status=5):
        return {"distance_mm": [900] * 16 + [upper_mm] * 48, "target_status": [5] * 16 + [upper_status] * 48}

    def test_scene_depth_is_the_upper_rows_median(self):
        self.assertEqual(visual_place.scene_depth_cm(self._array(1500)), 150.0)
        self.assertEqual(visual_place.scene_depth_cm(self._array(1500, upper_status=255)), PLACE_DEPTH_FAR_CM)
        self.assertIsNone(visual_place.scene_depth_cm(None))

    def test_sigma_grows_with_depth_between_its_bounds(self):
        self.assertEqual(visual_place.place_sigma_cm(50.0), PLACE_FIX_SIGMA_CM)
        self.assertAlmostEqual(visual_place.place_sigma_cm(300.0), 300.0 * PLACE_FIX_SIGMA_PER_DEPTH)
        self.assertEqual(visual_place.place_sigma_cm(None), PLACE_FIX_SIGMA_MAX_CM)
        self.assertLessEqual(visual_place.place_sigma_cm(PLACE_DEPTH_FAR_CM), PLACE_FIX_SIGMA_MAX_CM)

    def test_match_sigma_adds_the_keyframes_own_pose_sigma(self):
        self.assertAlmostEqual(visual_place.match_sigma_cm(300.0, 40.0),
                               math.hypot(300.0 * PLACE_FIX_SIGMA_PER_DEPTH, 40.0))
        # unrecorded: the most a keyframe is taken at
        self.assertAlmostEqual(visual_place.match_sigma_cm(50.0, None),
                               math.hypot(PLACE_FIX_SIGMA_CM, PLACE_KEYFRAME_MAX_SIGMA_CM))
        self.assertAlmostEqual(visual_place.match_sigma_cm(50.0, math.nan), visual_place.match_sigma_cm(50.0, None))


class PlaceDatabaseTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.path = os.path.join(self.dir, "places.npz")

    def test_same_view_matches_and_a_new_scene_does_not(self):
        db = visual_place.PlaceDatabase(self.path)
        img = _texture(5)
        self.assertGreater(db.add(img, (100.0, 50.0, 30.0), 93.0), 0)
        db.add(_texture(6), (400.0, 0.0, 0.0), 93.0)
        m, info = db.query(img, K)
        self.assertIsNotNone(m, info)
        self.assertEqual(m.pose, (100.0, 50.0, 30.0))
        self.assertAlmostEqual(m.rel_yaw_deg, 0.0, delta=1.0)
        none, info = db.query(_texture(7), K)
        self.assertIsNone(none, info)

    def test_gate_radius_skips_far_keyframes(self):
        db = visual_place.PlaceDatabase(self.path)
        img = _texture(8)
        db.add(img, (1000.0, 0.0, 0.0), 93.0)
        m, info = db.query(img, K, near_xy=(0.0, 0.0), radius_cm=200.0)
        self.assertIsNone(m)
        self.assertEqual(info["searched"], 0)

    def test_the_nearer_scene_wins_when_two_keyframes_verify(self):
        """robot2, 1st floor: one spot verified against two hallway keyframes 1.1 m apart."""
        db = visual_place.PlaceDatabase(self.path)
        img = _texture(10)
        db.add(img, (0.0, 0.0, 0.0), 93.0, depth_cm=400.0)
        db.add(img, (110.0, 0.0, 0.0), 93.0, depth_cm=120.0)
        m, _ = db.query(img, K)
        self.assertEqual(m.pose, (110.0, 0.0, 0.0))
        self.assertEqual(m.sigma_cm, visual_place.match_sigma_cm(120.0, None))

    def test_depth_round_trips_and_old_files_read_as_unknown(self):
        db = visual_place.PlaceDatabase(self.path)
        db.add(_texture(11), (1.0, 2.0, 3.0), 90.0, depth_cm=180.0)
        again = visual_place.PlaceDatabase(self.path)
        self.assertEqual(again._frames[0].depth_cm, 180.0)
        data = dict(np.load(self.path))
        del data["depths"]
        np.savez(self.path, **data)
        old = visual_place.PlaceDatabase(self.path)
        self.assertTrue(math.isnan(old._frames[0].depth_cm))
        m, _ = old.query(_texture(11), K)
        self.assertEqual(m.sigma_cm, visual_place.match_sigma_cm(None, None))

    def test_pose_sigma_round_trips_and_old_files_read_as_unknown(self):
        db = visual_place.PlaceDatabase(self.path)
        db.add(_texture(11), (1.0, 2.0, 3.0), 90.0, depth_cm=100.0, pose_sigma_cm=12.0)
        again = visual_place.PlaceDatabase(self.path)
        self.assertEqual(again._frames[0].pose_sigma_cm, 12.0)
        m, _ = again.query(_texture(11), K)
        self.assertAlmostEqual(m.sigma_cm, visual_place.match_sigma_cm(100.0, 12.0))
        self.assertEqual(m.keyframe_sigma_cm, 12.0)
        data = dict(np.load(self.path))
        del data["pose_sigmas"]
        np.savez(self.path, **data)
        old = visual_place.PlaceDatabase(self.path)
        self.assertTrue(math.isnan(old._frames[0].pose_sigma_cm))
        m, _ = old.query(_texture(11), K)
        self.assertEqual(m.keyframe_sigma_cm, PLACE_KEYFRAME_MAX_SIGMA_CM)

    def test_file_round_trip_and_clearing_the_map_empties_it(self):
        db = visual_place.PlaceDatabase(self.path)
        db.add(_texture(9), (1.0, 2.0, 3.0), 90.0)
        again = visual_place.PlaceDatabase(self.path)
        self.assertEqual(again.poses(), [((1.0, 2.0, 3.0), 90.0)])
        os.remove(self.path)  # `robo map --clear` moves the map directory away
        db.sync()
        self.assertEqual(len(db), 0)


if __name__ == "__main__":
    unittest.main()
