# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""mapping/patrol.py: scan's patrol-stop selection over a persisted grid."""

import math
import unittest

import numpy as np

from mapping.patrol import select_patrol_stop

_CELL_CM = 5.0


def _house():
    """10 m x 8 m, two rooms on the left joined by a doorway, a doorway into the right room, a table."""
    g = np.full((160, 200), -3.0)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = 3.0
    g[:, 100] = 3.0
    g[60:80, 100] = -3.0
    g[90, :100] = 3.0
    g[90, 40:60] = -3.0
    g[100:110, 140:160] = 3.0
    return g


def _select(grid, start, visited=(), **overrides):
    kwargs = dict(
        visited_cells=list(visited), clearance_cm=30.0, min_travel_cm=100.0, spacing_cm=20.0, spread_cap_cm=300.0,
    )
    kwargs.update(overrides)
    return select_patrol_stop(grid, start, _CELL_CM, **kwargs)


class SelectPatrolStopTest(unittest.TestCase):
    def test_route_starts_at_the_robot_and_ends_at_the_stop(self):
        choice = _select(_house(), (20, 20))
        self.assertIsNotNone(choice)
        self.assertEqual(choice.path_cells[0], (20, 20))
        self.assertEqual(choice.path_cells[-1], choice.target_cell)
        tx, ty = choice.target_cell
        self.assertFalse(choice.blocked[ty, tx])

    def test_stop_is_at_least_the_travel_floor_away(self):
        choice = _select(_house(), (20, 20))
        tx, ty = choice.target_cell
        self.assertGreaterEqual(math.hypot(tx - 20, ty - 20) * _CELL_CM, 100.0)

    def test_stop_keeps_its_clearance_from_walls(self):
        choice = _select(_house(), (20, 20))
        tx, ty = choice.target_cell
        walls = np.argwhere(_house() > 0)
        nearest_cm = float(np.min(np.hypot(walls[:, 1] - tx, walls[:, 0] - ty))) * _CELL_CM
        self.assertGreaterEqual(nearest_cm, 30.0)

    def test_patrol_spreads_over_every_room(self):
        grid = _house()
        visits, pos = [], (20, 20)
        for _ in range(8):
            choice = _select(grid, pos, visits)
            visits = (visits + [choice.target_cell])[-6:]
            pos = choice.target_cell
        rooms = {("right" if x > 100 else "upper" if y > 90 else "lower") for x, y in visits}
        self.assertEqual(rooms, {"right", "upper", "lower"})

    def test_does_not_return_to_the_stop_it_just_left(self):
        grid = _house()
        first = _select(grid, (20, 20))
        second = _select(grid, first.target_cell, [first.target_cell])
        self.assertNotEqual(second.target_cell, first.target_cell)

    def test_blacklisted_cells_are_skipped(self):
        grid = _house()
        first = _select(grid, (20, 20))
        again = _select(grid, (20, 20), blacklist={first.target_cell})
        self.assertNotEqual(again.target_cell, first.target_cell)

    def test_small_space_relaxes_clearance_and_travel(self):
        # 60 x 40 cm of free floor: no cell has 30 cm of clearance, none is 1 m away.
        g = np.full((30, 30), 3.0)
        g[10:18, 10:22] = -3.0
        choice = _select(g, (12, 12), inflation_cm=5.0)
        self.assertIsNotNone(choice)

    def test_nothing_reachable_returns_none(self):
        g = np.full((30, 30), 3.0)
        self.assertIsNone(_select(g, (15, 15)))

    def test_unknown_space_is_not_a_stop(self):
        g = np.zeros((80, 80))   # all unknown
        g[10:70, 10:40] = -3.0   # a known-free strip
        choice = _select(g, (20, 20))
        tx, _ty = choice.target_cell
        self.assertLess(tx, 40)


if __name__ == "__main__":
    unittest.main(verbosity=2)
