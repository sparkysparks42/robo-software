# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Shared navigation geometry and sweep contracts; no hardware calls."""

import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from mapping.planner import segment_to_waypoint
from mapping.sweep import run_hazard_sweep


class TestWaypointGeometry(unittest.TestCase):
    def test_world_bearings_convert_to_clockwise_spin_and_inches(self):
        pose = SimpleNamespace(x_cm=10.0, y_cm=20.0, theta_deg=0.0)
        for x, y, expected in [(12.54, 20.0, 0.0), (10.0, 22.54, -90.0),
                               (10.0, 17.46, 90.0), (7.46, 20.0, -180.0)]:
            with self.subTest(target=(x, y)):
                spin, distance = segment_to_waypoint(pose, x, y)
                self.assertAlmostEqual(spin, expected)
                self.assertAlmostEqual(distance, 1.0)

    def test_turn_crosses_wrap_boundary_by_shortest_route(self):
        pose = SimpleNamespace(x_cm=0.0, y_cm=0.0, theta_deg=179.0)
        spin, _ = segment_to_waypoint(pose, -1.0, 0.0)
        self.assertAlmostEqual(spin, -1.0)
        pose.theta_deg = -179.0
        spin, _ = segment_to_waypoint(pose, -1.0, 0.0)
        self.assertAlmostEqual(spin, 1.0)


class TestHazardSweep(unittest.TestCase):
    def test_maps_points_with_configured_forward_arc(self):
        mapper, servo, hub = Mock(), Mock(), Mock()
        points = [(1.0, 2.0, 3.0)]
        with patch("mapping.sweep.run_live_sweep", return_value=points) as sweep, \
             patch("mapping.sweep.CAM_HOME_PAN_DEG", 93.0), \
             patch("mapping.sweep.MAP_HAZARD_SWEEP_ARC_DEG", 60.0), \
             patch("mapping.sweep.MAP_HAZARD_SWEEP_STEP_DEG", 15.0):
            self.assertEqual(run_hazard_sweep(mapper, servo, hub, 0), 1)
        sweep.assert_called_once_with(servo, hub, 0, pan_start=63.0, pan_end=123.0, pan_step=15.0, on_step=None)
        mapper.update_from_point_cloud.assert_called_once_with(points)

    def test_empty_sweep_does_not_update_map(self):
        mapper = Mock()
        with patch("mapping.sweep.run_live_sweep", return_value=[]):
            self.assertEqual(run_hazard_sweep(mapper, Mock(), Mock(), 0), 0)
        mapper.update_from_point_cloud.assert_not_called()
