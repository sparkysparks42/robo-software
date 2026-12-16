# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Documentation/plan-archive/GOTO_PATH_PLAN.md: mapping/path_smoothing.py geometry + mapping/planner.py's route-costmap
additions. Pure functions, no hardware -- locks the sign conventions the executor depends on."""

import math
import unittest

import numpy as np

from mapping.path_smoothing import (
    Arc,
    Line,
    SmoothingParams,
    Spin,
    arc_drive_command,
    arc_through_point,
    smooth_route,
)
from mapping.planner import build_route_costmap, free_standoff_goal_cell, plan_route

_P = SmoothingParams(min_radius_cm=20.0, max_radius_cm=80.0, max_corner_turn_deg=120.0,
                     start_arc_max_turn_deg=60.0)


def _free(_x, _y):
    return True


class TestSmoothRoute(unittest.TestCase):
    def test_corner_gets_a_tangent_fillet(self):
        prims = smooth_route((0.0, 0.0, 0.0), [(200.0, 0.0), (200.0, 200.0)], _P, _free)
        self.assertIsInstance(prims[0], Line)
        arc = prims[1]
        assert isinstance(arc, Arc)
        self.assertAlmostEqual(arc.sweep_ccw_deg, 90.0, places=6)
        self.assertTrue(arc.pops_waypoint)
        # Tangent in and out: starts on the x axis, ends on the x=200 line.
        self.assertAlmostEqual(arc.start[1], 0.0, places=6)
        self.assertAlmostEqual(arc.end[0], 200.0, places=6)

    def test_blocked_fillet_falls_back_to_a_spin(self):
        prims = smooth_route((0.0, 0.0, 0.0), [(200.0, 0.0), (200.0, 200.0)], _P,
                             lambda x, y: not (x > 150 and y < 50 and y > 1))
        self.assertTrue(any(isinstance(p, Spin) for p in prims))

    def test_small_start_error_is_driven_straight(self):
        # Below the spin deadband: no no-op spin, no few-cm creep arc (both looped in simulation).
        prims = smooth_route((0.0, 0.0, 3.0), [(300.0, 0.0)], _P, _free)
        self.assertEqual([type(p) for p in prims], [Line])

    def test_moderate_start_error_uses_a_cs_arc_ending_on_target(self):
        prims = smooth_route((0.0, 0.0, 0.0), [(300.0, 150.0)], _P, _free)
        arc, line = prims[0], prims[1]
        assert isinstance(arc, Arc)
        end_heading = arc.start_heading_deg + arc.sweep_ccw_deg
        bearing = math.degrees(math.atan2(150.0 - arc.end[1], 300.0 - arc.end[0]))
        self.assertAlmostEqual(end_heading, bearing, places=4)
        self.assertIsInstance(line, Line)

    def test_large_start_error_and_pivot_start_spin_in_place(self):
        self.assertIsInstance(smooth_route((0.0, 0.0, 0.0), [(-100.0, 50.0)], _P, _free)[0], Spin)
        prims = smooth_route((0.0, 0.0, 0.0), [(300.0, 150.0)], _P, _free, pivot_start=True)
        self.assertIsInstance(prims[0], Spin)

    def test_arcs_disabled_is_spin_then_line(self):
        prims = smooth_route((0.0, 0.0, 0.0), [(100.0, 0.0), (100.0, 100.0)], _P, _free, arcs_enabled=False)
        self.assertEqual([type(p) for p in prims], [Line, Spin, Line])


class TestArcCommands(unittest.TestCase):
    def test_turn_bias_sign_matches_controller_convention(self):
        # controller: turn_bias > 0 = right track inner = CW. Left (CCW) arc -> negative bias.
        left = Arc((0.0, 50.0), 50.0, (0.0, 0.0), (50.0, 50.0), 0.0, 90.0)
        right = Arc((0.0, -50.0), 50.0, (0.0, 0.0), (50.0, -50.0), 0.0, -90.0)
        outer_l, bias_l = arc_drive_command(left, 20.0)
        outer_r, bias_r = arc_drive_command(right, 20.0)
        self.assertLess(bias_l, 0.0)
        self.assertGreater(bias_r, 0.0)
        self.assertAlmostEqual(abs(bias_l), 40.0 / 60.0, places=6)
        self.assertAlmostEqual(outer_l, math.pi / 2 * 60.0 / 2.54, places=6)
        self.assertAlmostEqual(outer_l, outer_r, places=9)

    def test_arc_through_point(self):
        geom = arc_through_point(100.0, 30.0)
        assert geom is not None
        radius, sweep = geom
        self.assertAlmostEqual(radius, (100.0 ** 2 + 30.0 ** 2) / 60.0, places=6)
        self.assertGreater(sweep, 0.0)          # target to the left -> CCW
        self.assertIsNone(arc_through_point(-10.0, 5.0))


class TestRouteCostmap(unittest.TestCase):
    def _room(self):
        g = np.full((60, 60), -2.0, dtype=np.float32)     # free
        g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = 3.0     # walls
        g[:, 30] = 3.0                                    # dividing wall...
        g[25:35, 30] = -2.0                               # ...with a 50cm doorway
        return g

    def test_stray_speckle_in_doorway_is_soft_not_blocking(self):
        g = self._room()
        g[28, 30] = 3.0   # two stray (unconnected) occupied cells: inflated, they seal the doorway
        g[31, 30] = 3.0
        route = build_route_costmap(g, 5.0, speckle_min_cells=10, speckle_cost=8.0,
                                    clearance_cm=0.0, clearance_cost=0.0, inflation_cm=10.0)
        self.assertIsNotNone(plan_route(route, (10, 30), (50, 30), repair_start_max_cells=3).path_cells)
        strict = build_route_costmap(g, 5.0, speckle_min_cells=1, speckle_cost=8.0,
                                     clearance_cm=0.0, clearance_cost=0.0, inflation_cm=10.0)
        self.assertIsNone(plan_route(strict, (10, 30), (50, 30), repair_start_max_cells=3).path_cells)

    def test_goal_walks_out_along_the_tag_normal(self):
        g = self._room()
        route = build_route_costmap(g, 5.0, speckle_min_cells=10, speckle_cost=8.0,
                                    clearance_cm=0.0, clearance_cost=0.0, inflation_cm=17.4)
        # Tag on the left wall facing +x. origin (col 0, row 59): world x = col*5, y = (59-row)*5.
        cell = free_standoff_goal_cell(route.blocked, 0.0, 150.0, 0.0, 10.0, 100.0, 5.0, 0, 59)
        assert cell is not None
        cx, cy = cell
        self.assertFalse(route.blocked[cy, cx])
        self.assertEqual(cy, 59 - 30)   # stayed on the normal line
        self.assertGreater(cx, 2)       # pushed out past the inflated wall


if __name__ == "__main__":
    unittest.main()
