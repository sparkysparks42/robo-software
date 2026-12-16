# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Workstream C: mapping/planner.py's costmap + A* planner. Entirely synthetic -- no hardware, no
mocking, matching test_mark_tag.py's TestTagPositionFromObservation-style pure-function tests.
"""

import math
import time
import unittest

import numpy as np

from config import (
    MAP_CELL_CM,
    MAP_MAX_HEIGHT_CM,
    MAP_MAX_WIDTH_CM,
    PLAN_FREE_PROB,
    PLAN_OCCUPIED_PROB,
)
from mapping.planner import (
    _has_line_of_sight,
    astar,
    build_costmap,
    cell_to_world,
    plan_path,
    reachable_mask,
    repair_start_cell,
    simplify_path,
    standoff_goal_cell,
    world_to_cell,
)


def _logodds(p: float) -> float:
    return math.log(p / (1.0 - p))


class TestWorldCellConversion(unittest.TestCase):
    def test_round_trips_for_cell_valued_inputs(self):
        for cx, cy in [(0, 0), (10, 10), (-5, 20), (37, -12)]:
            x_cm, y_cm = cell_to_world(cx, cy, 5.0, 30, 30)
            self.assertEqual(world_to_cell(x_cm, y_cm, 5.0, 30, 30), (cx, cy))


class TestBuildCostmap(unittest.TestCase):
    def test_single_occupied_vote_blocks(self):
        grid = np.zeros((10, 10), dtype=np.float32)
        grid[5, 5] = _logodds(PLAN_OCCUPIED_PROB)
        costmap = build_costmap(grid, cell_cm=5.0, inflation_cm=0.0)
        self.assertTrue(costmap[5, 5])

    def test_single_free_vote_is_not_blocked(self):
        grid = np.zeros((10, 10), dtype=np.float32)
        grid[5, 5] = _logodds(PLAN_FREE_PROB)
        costmap = build_costmap(grid, cell_cm=5.0, inflation_cm=0.0)
        self.assertFalse(costmap[5, 5])

    def test_unknown_blocked_by_default(self):
        grid = np.zeros((10, 10), dtype=np.float32)  # untouched cells are 0.0 log-odds = unknown
        costmap = build_costmap(grid, cell_cm=5.0, inflation_cm=0.0)
        self.assertTrue(costmap[5, 5])

    def test_unknown_not_blocked_when_overridden(self):
        grid = np.zeros((10, 10), dtype=np.float32)
        costmap = build_costmap(grid, cell_cm=5.0, inflation_cm=0.0, unknown_is_blocked=False)
        self.assertFalse(costmap[5, 5])

    def test_inflation_grows_a_square_around_one_occupied_cell(self):
        grid = np.full((21, 21), _logodds(PLAN_FREE_PROB), dtype=np.float32)
        grid[10, 10] = _logodds(PLAN_OCCUPIED_PROB)
        costmap = build_costmap(grid, cell_cm=5.0, inflation_cm=10.0)  # 2 cells
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                self.assertTrue(costmap[10 + dy, 10 + dx], f"({dx},{dy}) should be blocked")
        self.assertFalse(costmap[10 - 3, 10])
        self.assertFalse(costmap[10, 10 - 3])


class TestAstar(unittest.TestCase):
    def test_empty_room_finds_a_path(self):
        costmap = np.zeros((20, 20), dtype=bool)
        result = astar(costmap, (0, 0), (19, 19))
        self.assertIsNone(result.reason)
        self.assertEqual(result.path_cells[0], (0, 0))
        self.assertEqual(result.path_cells[-1], (19, 19))

    def test_routes_around_a_central_obstacle(self):
        costmap = np.zeros((20, 20), dtype=bool)
        costmap[5:15, 8:12] = True
        result = astar(costmap, (0, 10), (19, 10))
        self.assertIsNone(result.reason)
        for cx, cy in result.path_cells:
            self.assertFalse(costmap[cy, cx])

    def test_plans_through_a_doorway(self):
        costmap = np.zeros((20, 20), dtype=bool)
        costmap[9, :] = True
        costmap[9, 9:11] = False  # a 2-cell gap
        result = astar(costmap, (2, 2), (2, 17))
        self.assertIsNone(result.reason)

    def test_goal_in_obstacle(self):
        costmap = np.zeros((10, 10), dtype=bool)
        costmap[5, 5] = True
        result = astar(costmap, (0, 0), (5, 5))
        self.assertEqual(result.reason, "goal_in_obstacle")
        self.assertIsNone(result.path_cells)

    def test_start_in_obstacle(self):
        costmap = np.zeros((10, 10), dtype=bool)
        costmap[0, 0] = True
        result = astar(costmap, (0, 0), (5, 5))
        self.assertEqual(result.reason, "start_in_obstacle")

    def test_start_out_of_bounds(self):
        costmap = np.zeros((10, 10), dtype=bool)
        result = astar(costmap, (-1, 0), (5, 5))
        self.assertEqual(result.reason, "start_out_of_bounds")

    def test_goal_out_of_bounds(self):
        costmap = np.zeros((10, 10), dtype=bool)
        result = astar(costmap, (0, 0), (100, 100))
        self.assertEqual(result.reason, "goal_out_of_bounds")

    def test_fully_walled_off_goal_reports_no_route(self):
        costmap = np.zeros((10, 10), dtype=bool)
        costmap[:, 5] = True  # a complete wall with no gap
        result = astar(costmap, (0, 0), (9, 0))
        self.assertEqual(result.reason, "no_route")

    def test_corner_cutting_between_two_blocked_orthogonal_cells_is_forbidden(self):
        costmap = np.zeros((5, 5), dtype=bool)
        costmap[1, 2] = True  # (cx=2, cy=1)
        costmap[2, 1] = True  # (cx=1, cy=2)
        result = astar(costmap, (1, 1), (2, 2))
        self.assertIsNone(result.reason)
        pairs = list(zip(result.path_cells, result.path_cells[1:]))
        self.assertNotIn(((1, 1), (2, 2)), pairs)


class TestReachableMask(unittest.TestCase):
    def test_matches_astar_on_random_grids(self):
        # reachable_mask stands in for "astar finds a route", so it must agree on every goal cell,
        # including diagonal gaps between blocked cells (astar refuses to cut those corners).
        rng = np.random.default_rng(7)
        for density in (0.2, 0.35, 0.45):
            costmap = rng.random((14, 14)) < density
            costmap[0, 0] = False
            mask = reachable_mask(costmap, (0, 0))
            self.assertIsNotNone(mask)
            for gy in range(14):
                for gx in range(14):
                    found = astar(costmap, (0, 0), (gx, gy)).path_cells is not None
                    self.assertEqual(bool(mask[gy, gx]), found, (density, gx, gy))

    def test_blocked_or_outside_start_is_none(self):
        costmap = np.zeros((5, 5), dtype=bool)
        costmap[2, 2] = True
        self.assertIsNone(reachable_mask(costmap, (2, 2)))
        self.assertIsNone(reachable_mask(costmap, (9, 0)))


class TestRepairStartCell(unittest.TestCase):
    def test_returns_start_unchanged_if_already_free(self):
        costmap = np.zeros((10, 10), dtype=bool)
        self.assertEqual(repair_start_cell(costmap, (3, 3), 5), (3, 3))

    def test_finds_the_nearest_free_cell(self):
        costmap = np.ones((10, 10), dtype=bool)
        costmap[3, 5] = False  # (cx=5, cy=3), 2 cells right of the start
        self.assertEqual(repair_start_cell(costmap, (3, 3), max_radius_cells=5), (5, 3))

    def test_returns_none_when_nothing_free_within_radius(self):
        costmap = np.ones((10, 10), dtype=bool)
        self.assertIsNone(repair_start_cell(costmap, (5, 5), max_radius_cells=2))

    def test_returns_none_for_out_of_bounds_start(self):
        costmap = np.zeros((10, 10), dtype=bool)
        self.assertIsNone(repair_start_cell(costmap, (-1, -1), 5))


class TestSimplifyPath(unittest.TestCase):
    def test_straight_corridor_collapses_to_two_points(self):
        costmap = np.zeros((5, 20), dtype=bool)
        path = [(x, 2) for x in range(20)]
        self.assertEqual(simplify_path(costmap, path), [(0, 2), (19, 2)])

    def test_keeps_a_necessary_corner_and_is_shorter_than_the_staircase(self):
        costmap = np.zeros((10, 10), dtype=bool)
        costmap[3:7, 5] = True
        result = astar(costmap, (0, 5), (9, 5))
        self.assertIsNone(result.reason)
        simplified = simplify_path(costmap, result.path_cells)
        self.assertGreater(len(simplified), 2)
        self.assertLess(len(simplified), len(result.path_cells))

    def test_never_introduces_a_line_of_sight_violation(self):
        costmap = np.zeros((10, 10), dtype=bool)
        costmap[3:7, 5] = True
        result = astar(costmap, (0, 5), (9, 5))
        simplified = simplify_path(costmap, result.path_cells)
        for a, b in zip(simplified, simplified[1:]):
            self.assertTrue(_has_line_of_sight(costmap, a, b), f"{a} -> {b} crosses an obstacle")


class TestStandoffGoalCell(unittest.TestCase):
    def test_heading_zero_projects_along_plus_x(self):
        cell = standoff_goal_cell(0.0, 0.0, 0.0, 50.0, cell_cm=5.0, origin_col=20, origin_row=20)
        self.assertEqual(cell, (30, 20))

    def test_heading_90_projects_along_plus_y(self):
        # +90 bearing convention throughout this codebase means +y (see tag_map.py's own notes on
        # this), which is DECREASING cy in grid rows.
        cell = standoff_goal_cell(0.0, 0.0, 90.0, 50.0, cell_cm=5.0, origin_col=20, origin_row=20)
        self.assertEqual(cell, (20, 10))

    def test_distance_from_tag_matches_standoff_cm(self):
        tag_x, tag_y = 10.0, 20.0
        cell = standoff_goal_cell(tag_x, tag_y, 33.0, 40.0, cell_cm=2.0, origin_col=50, origin_row=50)
        x_cm, y_cm = cell_to_world(cell[0], cell[1], 2.0, 50, 50)
        self.assertAlmostEqual(math.hypot(x_cm - tag_x, y_cm - tag_y), 40.0, delta=2.0)


def _free_grid(rows: int, cols: int) -> np.ndarray:
    return np.full((rows, cols), _logodds(PLAN_FREE_PROB), dtype=np.float32)


class TestPlanPathEndToEnd(unittest.TestCase):
    def test_non_centered_origin_still_plans_correctly(self):
        # Simulates a map that grew mostly in one direction (Workstream A), so origin is nowhere
        # near cols//2/rows//2 -- the case most likely to silently break a grid-center shortcut.
        rows, cols = 40, 40
        grid = _free_grid(rows, cols)
        origin_col, origin_row = 5, 5
        result = plan_path(
            grid, cell_cm=5.0, origin_col=origin_col, origin_row=origin_row,
            start_x_cm=0.0, start_y_cm=0.0, goal_x_cm=100.0, goal_y_cm=-50.0, inflation_cm=0.0,
        )
        self.assertIsNone(result.reason)
        self.assertEqual(result.path_cells[0], world_to_cell(0.0, 0.0, 5.0, origin_col, origin_row))
        self.assertEqual(result.path_cells[-1], world_to_cell(100.0, -50.0, 5.0, origin_col, origin_row))

    def test_doorway_narrower_than_inflated_robot_reports_no_route(self):
        rows, cols = 20, 40
        cell_cm = 10.0  # PLAN_INFLATION_CM=17.4 -> 2 cells at this size
        origin_col, origin_row = 0, 0
        grid = _free_grid(rows, cols)
        wall_row = 10
        grid[wall_row, :] = _logodds(PLAN_OCCUPIED_PROB)
        grid[wall_row, 20] = _logodds(PLAN_FREE_PROB)  # a single-cell gap
        start_x, start_y = cell_to_world(5, 5, cell_cm, origin_col, origin_row)
        goal_x, goal_y = cell_to_world(5, 15, cell_cm, origin_col, origin_row)
        result = plan_path(grid, cell_cm, origin_col, origin_row, start_x, start_y, goal_x, goal_y)
        self.assertEqual(result.reason, "no_route")

    def test_start_standing_on_its_own_raycast_body_gets_repaired(self):
        rows, cols = 20, 20
        cell_cm = 5.0
        origin_col, origin_row = 10, 10
        grid = _free_grid(rows, cols)
        grid[origin_row, origin_col] = _logodds(PLAN_OCCUPIED_PROB)  # robot's own cell, occupied
        goal_x, goal_y = cell_to_world(18, 10, cell_cm, origin_col, origin_row)
        result = plan_path(grid, cell_cm, origin_col, origin_row, 0.0, 0.0, goal_x, goal_y, inflation_cm=0.0)
        self.assertIsNone(result.reason)
        self.assertNotEqual(result.path_cells[0], (origin_col, origin_row))


class TestPlanPathTiming(unittest.TestCase):
    def test_plans_within_a_reasonable_time_at_the_400_cap(self):
        cols = int(MAP_MAX_WIDTH_CM // MAP_CELL_CM)
        rows = int(MAP_MAX_HEIGHT_CM // MAP_CELL_CM)
        rng = np.random.default_rng(42)
        grid = _free_grid(rows, cols)
        # Deliberately sparse (0.2%): each occupied cell inflates to a 9x9 block at
        # PLAN_INFLATION_CM/MAP_CELL_CM=4 cells, so random speckle percolates into a fully
        # blocking network at surprisingly low nominal density (measured: 0.5% already seals the
        # grid). 0.2% still exercises real routing around obstacles without that artifact.
        obstacle_mask = rng.random((rows, cols)) < 0.002
        grid[obstacle_mask] = _logodds(PLAN_OCCUPIED_PROB)
        # Guarantee a genuinely clear pocket around start/goal -- otherwise random density near
        # a corner can inflate over the single start/goal cell AND exhaust the repair radius,
        # which would measure repair-failure instead of pathfinding.
        grid[0:10, 0:10] = _logodds(PLAN_FREE_PROB)
        grid[rows - 10:rows, cols - 10:cols] = _logodds(PLAN_FREE_PROB)
        origin_col, origin_row = cols // 2, rows // 2
        start_x, start_y = cell_to_world(5, 5, MAP_CELL_CM, origin_col, origin_row)
        goal_x, goal_y = cell_to_world(cols - 5, rows - 5, MAP_CELL_CM, origin_col, origin_row)

        t0 = time.monotonic()
        result = plan_path(grid, MAP_CELL_CM, origin_col, origin_row, start_x, start_y, goal_x, goal_y)
        elapsed = time.monotonic() - t0
        print(f"planner timing @ {rows}x{cols}, 0.2% obstacle density: {elapsed * 1000:.1f}ms, reason={result.reason}")
        self.assertIsNone(result.reason)
        # Generous smoke-test bound, not a performance claim -- measured ~550ms on robot1 (a Pi
        # 4) for this exact scenario. Doc: "measure it before reaching for scipy.sparse.csgraph"
        # -- plain heapq A* is nowhere near needing that escalation.
        self.assertLess(elapsed, 10.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
