# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Pose belief and the pose-fix funnel (mapping/pose_belief.py, MappingWorker.apply_pose_fix; REQUIREMENTS LOC-2)."""

import math
import unittest
from unittest.mock import Mock

from config import (
    POSE_FIX_GATE_SIGMAS,
    POSE_FIX_TAG_SIGMA_CM,
    POSE_FIX_TAG_SIGMA_DEG,
    POSE_SIGMA_GROWTH_CM_PER_CM,
    POSE_SIGMA_GROWTH_DEG_PER_DEG,
    POSE_SIGMA_UNKNOWN_CM,
)
from mapping.map2d import Pose
from mapping.pose_belief import PoseBelief
from mapping.runtime import MappingWorker


def _worker(pose=None):
    mapper = Mock()
    return MappingWorker(
        mapper,
        proximity_edge_distance_cm=10.0,
        proximity_stop_distance_cm=10.0,
        proximity_left_forward_cm=0.0,
        proximity_left_lateral_cm=0.0,
        proximity_right_forward_cm=0.0,
        proximity_right_lateral_cm=0.0,
        proximity_sensor_pitch_down_deg=0.0,
        initial_pose=pose,
    ), mapper


class PoseBeliefTest(unittest.TestCase):
    def test_straight_travel_grows_position_by_the_rate(self):
        b = PoseBelief(5.0, 0.0)
        b.grow(100.0, 0.0)
        self.assertAlmostEqual(b.sigma_cm, 5.0 + POSE_SIGMA_GROWTH_CM_PER_CM * 100.0)

    def test_turning_grows_heading_by_the_rate(self):
        b = PoseBelief(5.0, 2.0)
        b.grow(0.0, 360.0)
        self.assertAlmostEqual(b.sigma_deg, 2.0 + POSE_SIGMA_GROWTH_DEG_PER_DEG * 360.0)
        self.assertEqual(b.sigma_cm, 5.0)

    def test_equal_sigmas_meet_halfway(self):
        b = PoseBelief(30.0, 10.0)
        r = b.fuse(0.0, 0.0, 0.0, 100.0, 0.0, 20.0, 30.0, 10.0, gate=False)
        self.assertAlmostEqual(r.x_cm, 50.0)
        self.assertAlmostEqual(r.theta_deg, 10.0)
        self.assertAlmostEqual(b.sigma_cm, 30.0 / math.sqrt(2))

    def test_heading_blends_across_the_wrap(self):
        b = PoseBelief(30.0, 10.0)
        r = b.fuse(0.0, 0.0, 170.0, 0.0, 0.0, -170.0, 30.0, 10.0, gate=False)
        self.assertAlmostEqual(abs(r.theta_deg), 180.0)

    def test_position_only_fix_leaves_heading(self):
        b = PoseBelief(30.0, 10.0)
        r = b.fuse(0.0, 0.0, 45.0, 10.0, 0.0, None, 30.0, 10.0, gate=False)
        self.assertEqual(r.theta_deg, 45.0)
        self.assertEqual(b.sigma_deg, 10.0)

    def test_gate_refuses_a_far_fix_and_changes_nothing(self):
        b = PoseBelief(10.0, 5.0)
        far = POSE_FIX_GATE_SIGMAS * math.hypot(10.0, 10.0) + 1.0
        r = b.fuse(0.0, 0.0, 0.0, far, 0.0, 0.0, 10.0, 5.0)
        self.assertFalse(r.applied)
        self.assertEqual((r.x_cm, b.sigma_cm), (0.0, 10.0))

    def test_no_blend_replaces(self):
        b = PoseBelief(100.0, 30.0)
        r = b.fuse(0.0, 0.0, 0.0, 80.0, 5.0, 12.0, 4.0, 2.0, blend=False)
        self.assertEqual((r.x_cm, r.y_cm, r.theta_deg), (80.0, 5.0, 12.0))
        self.assertEqual((b.sigma_cm, b.sigma_deg), (4.0, 2.0))


class PoseFixFunnelTest(unittest.TestCase):
    def test_startup_is_unknown_and_a_tag_set_pose_is_trusted(self):
        w, _ = _worker(Pose(10.0, 0.0, 0.0))
        self.assertEqual(w.pose_sigma[0], POSE_SIGMA_UNKNOWN_CM)
        w.set_pose(1.0, 2.0, 3.0)
        self.assertEqual(w.pose_sigma[0], POSE_FIX_TAG_SIGMA_CM)

    def test_travel_grows_the_sigma(self):
        w, _ = _worker()
        w.set_pose(0.0, 0.0, 0.0)
        w.apply_odometry_delta_inches(100.0 / 2.54, 0.0)
        self.assertAlmostEqual(w.pose_sigma[0], POSE_FIX_TAG_SIGMA_CM + POSE_SIGMA_GROWTH_CM_PER_CM * 100.0)

    def test_blended_fix_moves_both_poses(self):
        w, mapper = _worker()
        w.set_pose(0.0, 0.0, 0.0)
        w.apply_odometry_delta_inches(400.0 / 2.54, 0.0)
        s = w.pose_sigma[0]
        r = w.apply_pose_fix(420.0, 0.0, None, sigma_cm=s, sigma_deg=10.0, source="test")  # equal sigmas: halfway
        self.assertTrue(r.applied)
        self.assertAlmostEqual(w.pose.x_cm, 410.0)
        mapper.set_pose.assert_called_with(410.0, 0.0, 0.0)

    def test_refused_fix_touches_nothing(self):
        w, mapper = _worker()
        w.set_pose(0.0, 0.0, 0.0)
        mapper.set_pose.reset_mock()
        r = w.apply_pose_fix(500.0, 0.0, None, sigma_cm=20.0, sigma_deg=10.0, source="test")
        self.assertFalse(r.applied)
        self.assertEqual(w.pose.x_cm, 0.0)
        mapper.set_pose.assert_not_called()

    def test_lost_skips_the_gate(self):
        w, _ = _worker()
        w.set_pose(0.0, 0.0, 0.0)
        r = w.apply_pose_fix(500.0, 0.0, 90.0, sigma_cm=20.0, sigma_deg=10.0, source="test", lost=True)
        self.assertTrue(r.applied)


if __name__ == "__main__":
    unittest.main()
