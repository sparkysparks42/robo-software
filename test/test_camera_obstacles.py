# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Camera obstacles (vision/floor_obstacles.py, navigation/camera_obstacles.py; REQUIREMENTS PER-3): bases found on a
learned floor, ranged and remembered, and a hazard that only ever adds to the 8x8's. No hardware."""

import types
import unittest
from unittest.mock import Mock, patch

import numpy as np

from config import (
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    CAMERA_CAPTURE_SIZE,
    CAMERA_OBSTACLE_CLEAR_MISSES,
    CAMERA_OBSTACLE_STOP_DISTANCE_CM,
    CAMERA_OBSTACLE_WARMUP_FRAMES,
)
from mapping.head_geometry import sensor_elevation_deg
from mapping.map2d import Pose
from mapping.person_map import floor_range_cm
from navigation import camera_obstacles
from navigation.controller import NavigationController
from vision.floor_obstacles import FloorObstacleDetector

W, H = 640, 400


def _floor(seed):
    rng = np.random.default_rng(seed)
    return np.clip(rng.normal(140, 12, (H, W)), 0, 255).astype(np.uint8)


def _warm(det):
    for i in range(CAMERA_OBSTACLE_WARMUP_FRAMES + 2):
        det.detect(_floor(i))


class DetectorTest(unittest.TestCase):
    def test_clear_floor_has_no_bases(self):
        det = FloorObstacleDetector(block_px=8)
        _warm(det)
        out = det.detect(_floor(999))
        self.assertTrue(out["warm"])
        self.assertEqual(out["bases"], [])

    def test_dark_pole_base_is_found_at_its_bottom(self):
        det = FloorObstacleDetector(block_px=8)
        _warm(det)
        img = _floor(1000)
        img[200:330, 300:324] = 25  # a matte-black pole standing on the floor at row 329
        out = det.detect(img)
        cols = {u for u, _, _ in out["bases"]}
        self.assertTrue({308, 316} <= cols, out["bases"])  # the two blocks wholly on the pole
        for u, v, at_bottom in out["bases"]:
            self.assertAlmostEqual(v, 335, delta=8)
            self.assertFalse(at_bottom)
        self.assertTrue(all(296 <= u <= 328 for u in cols))

    def test_obstacle_reaching_the_bottom_edge_is_flagged(self):
        det = FloorObstacleDetector(block_px=8)
        _warm(det)
        img = _floor(1001)
        img[250:, 100:140] = 20
        out = det.detect(img)
        self.assertTrue(out["bases"])
        self.assertTrue(all(b[2] for b in out["bases"]))

    def test_nothing_is_reported_before_warm_up(self):
        det = FloorObstacleDetector(block_px=8)
        img = _floor(5)
        img[200:330, 300:324] = 25
        self.assertEqual(det.detect(img)["bases"], [])


def _floor_depth_mm(row, col):
    from mapping.sweep import zone_to_robot_xyz
    for mm in range(100, 4001, 2):
        xyz = zone_to_robot_xyz(row, col, float(mm), CAM_HOME_PAN_DEG)
        if xyz is not None and xyz[2] <= 0.0:
            return mm
    return 4000


class FloorVisibleTest(unittest.TestCase):
    def test_open_floor_is_visible(self):
        from vision.floor_obstacles import floor_visible
        dist = [2000] * 64
        for row in (0, 1):
            for col in range(8):
                dist[row * 8 + col] = _floor_depth_mm(row, col)
        self.assertTrue(floor_visible({"distance_mm": dist, "target_status": [5] * 64}))

    def test_a_wall_70_cm_ahead_is_not_floor(self):
        """robot2 facing the pen wall: row 0 met the wall's foot 3-6 cm up, row 1 ~12 cm up."""
        from vision.floor_obstacles import floor_visible
        dist = [704, 699, 696, 689, 678, 682, 684, 685, 712, 701, 706, 704, 695, 690, 689, 679] + [700] * 48
        self.assertFalse(floor_visible({"distance_mm": dist, "target_status": [5] * 64}))
        self.assertFalse(floor_visible(None))


class _Mapper:
    def __init__(self):
        self.pose = Pose(0.0, 0.0, 0.0)


def _row_for_range(target_cm):
    """Image row (capture pixels) whose floor point straight ahead is ~target_cm from the lens, at home tilt."""
    pitch = sensor_elevation_deg(CAM_HOME_TILT_DEG)
    best = None
    for v in range(CAMERA_CAPTURE_SIZE[1]):
        r = floor_range_cm(float(v), 0.0, pitch)
        if r is not None and (best is None or abs(r - target_cm) < abs(best[1] - target_cm)):
            best = (v, r)
    return best


class MemoryTest(unittest.TestCase):
    def setUp(self):
        self.mapper = _Mapper()
        self.mem = camera_obstacles.CameraObstacleMemory(self.mapper, Mock())
        self.v, self.r = _row_for_range(150.0)
        from config import CAMERA_CX
        self.u = CAMERA_CX
        self.meta = {"ts": 1.0, "w": CAMERA_CAPTURE_SIZE[0], "h": CAMERA_CAPTURE_SIZE[1], "warm": True,
                     "bases": [(self.u, self.v, False)]}
        self.aim = (0.0, 0.0, 0.0, CAM_HOME_PAN_DEG, CAM_HOME_TILT_DEG)

    def test_ranged_ahead_counted_after_two_frames_and_stops_when_close(self):
        self.mem.observe(self.meta, self.aim, 1.0)
        self.mem.observe(self.meta, self.aim, 1.1)
        (pt,) = self.mem.points()
        self.assertEqual(pt["hits"], 2)
        self.assertAlmostEqual(pt["x"], self.r, delta=25.0)  # lens offset and head geometry, within a block
        self.assertLess(abs(pt["y"]), 15.0)
        self.assertIsNone(self.mem.hazard())  # still ~1.5 m away
        self.mapper.pose = Pose(pt["x"] - CAMERA_OBSTACLE_STOP_DISTANCE_CM + 5.0, 0.0, 0.0)
        hz = self.mem.hazard()
        self.assertIsNotNone(hz)
        self.assertEqual((hz["reason"], hz["source"]), ("overhead", "camera"))

    def test_one_sighting_is_not_enough(self):
        self.mem.observe(self.meta, self.aim, 1.0)
        self.mapper.pose = Pose(self.mem.points()[0]["x"] - 10.0, 0.0, 0.0)
        self.assertIsNone(self.mem.hazard())

    def test_off_corridor_is_not_a_hazard(self):
        self.mem.observe(self.meta, self.aim, 1.0)
        self.mem.observe(self.meta, self.aim, 1.1)
        pt = self.mem.points()[0]
        self.mapper.pose = Pose(pt["x"] - 10.0, pt["y"] + 40.0, 0.0)
        self.assertIsNone(self.mem.hazard())

    def test_in_view_without_a_base_is_forgotten(self):
        self.mem.observe(self.meta, self.aim, 1.0)
        empty = dict(self.meta, bases=[])
        for i in range(CAMERA_OBSTACLE_CLEAR_MISSES):
            self.mem.observe(empty, self.aim, 2.0 + i)
        self.assertEqual(self.mem.points(), [])

    def test_out_of_view_under_the_camera_is_kept(self):
        self.mem.observe(self.meta, self.aim, 1.0)
        pt = self.mem.points()[0]
        near_aim = (pt["x"] - 40.0, 0.0, 0.0, CAM_HOME_PAN_DEG, CAM_HOME_TILT_DEG)  # too close to see now
        empty = dict(self.meta, bases=[])
        for i in range(CAMERA_OBSTACLE_CLEAR_MISSES + 2):
            self.mem.observe(empty, near_aim, 2.0 + i)
        self.assertEqual(len(self.mem.points()), 1)


class ControllerAddsOnlyTest(unittest.TestCase):
    def _fake(self, tof_hazard, camera_hazard):
        memory = Mock()
        memory.hazard.return_value = camera_hazard
        fake = types.SimpleNamespace(_camera_obstacles=memory)
        fake._detect_tof_overhead_hazard = lambda tof, stop_distance_cm=None: tof_hazard
        fake._detect_camera_hazard = types.MethodType(NavigationController._detect_camera_hazard, fake)
        return fake

    def test_tof_hazard_wins_and_camera_fills_in_only_when_armed(self):
        cam = {"reason": "overhead", "source": "camera", "distance_cm": 20.0}
        tof = {"reason": "overhead", "distance_cm": 15.0}
        detect = NavigationController._detect_overhead_hazard
        with patch("navigation.controller.CAMERA_OBSTACLE_STOP_ENABLE", True):
            self.assertIs(detect(self._fake(tof, cam), None), tof)
            self.assertIs(detect(self._fake(None, cam), None), cam)
        with patch("navigation.controller.CAMERA_OBSTACLE_STOP_ENABLE", False):
            self.assertIsNone(detect(self._fake(None, cam), None))


if __name__ == "__main__":
    unittest.main()
