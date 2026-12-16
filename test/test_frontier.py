# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Workstream D: mapping/frontier.py's frontier detection + selection. Entirely synthetic -- no
hardware, no mocking, matching test_planner.py's style.
"""

import math
import unittest

import numpy as np

from config import PLAN_OCCUPIED_PROB
from mapping.frontier import detect_frontiers, select_frontier
from mapping.planner import cell_to_world


def _logodds(p: float) -> float:
    return math.log(p / (1.0 - p))


def _free_grid(rows: int, cols: int) -> np.ndarray:
    from config import PLAN_FREE_PROB
    return np.full((rows, cols), _logodds(PLAN_FREE_PROB), dtype=np.float32)


class TestDetectFrontiers(unittest.TestCase):
    def test_finds_frontier_at_unexplored_edge(self):
        rows, cols = 20, 20
        grid = _free_grid(rows, cols)
        grid[:, 15:] = 0.0  # unknown region on the right edge
        frontiers = detect_frontiers(grid)
        self.assertGreaterEqual(len(frontiers), 1)
        for f in frontiers:
            for cx, cy in f.cells:
                self.assertLess(cx, 15)  # every frontier cell is free (left of the unknown region)

    def test_fully_known_closed_room_has_no_frontiers(self):
        rows, cols = 20, 20
        grid = _free_grid(rows, cols)
        grid[0, :] = _logodds(PLAN_OCCUPIED_PROB)
        grid[-1, :] = _logodds(PLAN_OCCUPIED_PROB)
        grid[:, 0] = _logodds(PLAN_OCCUPIED_PROB)
        grid[:, -1] = _logodds(PLAN_OCCUPIED_PROB)
        self.assertEqual(detect_frontiers(grid), [])

    def test_small_speckle_is_discarded_below_the_min_cluster_size(self):
        rows, cols = 20, 20
        grid = _free_grid(rows, cols)
        grid[10, 10] = 0.0  # a single unknown cell -> a small frontier ring around it
        self.assertEqual(detect_frontiers(grid, min_cluster_cells=1000), [])


class TestSelectFrontier(unittest.TestCase):
    def _grid_with_frontier_strip(self, rows=20, cols=20, unknown_from_col=15):
        grid = _free_grid(rows, cols)
        grid[:, unknown_from_col:] = 0.0
        return grid

    def test_picks_a_reachable_frontier(self):
        grid = self._grid_with_frontier_strip()
        frontiers = detect_frontiers(grid)
        origin_col, origin_row = 10, 10
        robot_x, robot_y = cell_to_world(2, 10, 5.0, origin_col, origin_row)
        choice = select_frontier(frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y)
        self.assertIsNotNone(choice)
        self.assertGreater(choice.frontier.size, 0)
        self.assertIsNotNone(choice.path)

    def test_unreachable_frontier_is_skipped_not_scored(self):
        rows, cols = 20, 30
        grid = _free_grid(rows, cols)
        grid[:, 20:] = 0.0                            # unknown region -> a frontier around col 19
        grid[:, 15] = _logodds(PLAN_OCCUPIED_PROB)     # a full solid wall sealing it off
        frontiers = detect_frontiers(grid)
        self.assertGreaterEqual(len(frontiers), 1)
        origin_col, origin_row = 5, 5
        robot_x, robot_y = cell_to_world(2, 10, 5.0, origin_col, origin_row)
        choice = select_frontier(frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y)
        self.assertIsNone(choice)

    def test_hysteresis_keeps_current_target_over_a_marginally_better_alternative(self):
        rows, cols = 20, 40
        grid = _free_grid(rows, cols)
        grid[:, 0:3] = 0.0    # frontier A, near the left edge (closer to the robot below)
        grid[:, 37:40] = 0.0  # frontier B, near the right edge (farther)
        frontiers = detect_frontiers(grid)
        self.assertEqual(len(frontiers), 2)
        origin_col, origin_row = 20, 10
        robot_x, robot_y = cell_to_world(5, 10, 5.0, origin_col, origin_row)  # near the left side

        a_frontier = min(frontiers, key=lambda f: f.centroid_cell[0])
        b_frontier = max(frontiers, key=lambda f: f.centroid_cell[0])

        # No hysteresis: the closer frontier (A) wins.
        choice = select_frontier(
            frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y, hysteresis_bonus=0.0
        )
        self.assertEqual(choice.goal_cell, a_frontier.centroid_cell)

        # B is the current target and the bonus is large: B keeps winning despite being farther.
        choice2 = select_frontier(
            frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y,
            current_target_cell=b_frontier.centroid_cell, hysteresis_bonus=10.0,
        )
        self.assertEqual(choice2.goal_cell, b_frontier.centroid_cell)

    def test_blacklisted_frontier_is_excluded(self):
        # Genuinely exhausted: EVERY cell of every cluster is blacklisted, not just the centroids
        # -- see test_blacklisting_centroid_falls_back_to_another_cell_in_cluster below for why
        # blacklisting only the centroid must NOT exclude the whole frontier anymore.
        grid = self._grid_with_frontier_strip()
        frontiers = detect_frontiers(grid)
        origin_col, origin_row = 10, 10
        robot_x, robot_y = cell_to_world(2, 10, 5.0, origin_col, origin_row)
        choice = select_frontier(frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y)
        self.assertIsNotNone(choice)

        all_cells = {c for f in frontiers for c in f.cells}
        blacklisted_choice = select_frontier(
            frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y,
            blacklist_cells=all_cells,
        )
        self.assertIsNone(blacklisted_choice)

    def test_blacklisting_centroid_falls_back_to_another_cell_in_cluster(self):
        # Real bug, found live 2026-09-10: blacklisting was keyed on centroid_cell alone, and
        # select_frontier always re-offered the SAME centroid for a given cluster -- so one blocked
        # approach angle (a real obstacle on the direct path to the centroid) permanently retired
        # an entire large, mostly-open frontier for the rest of the service's uptime. Blacklisting
        # just the centroid must fall back to a different reachable cell in the SAME cluster, not
        # give up on it.
        grid = self._grid_with_frontier_strip()
        frontiers = detect_frontiers(grid)
        origin_col, origin_row = 10, 10
        robot_x, robot_y = cell_to_world(2, 10, 5.0, origin_col, origin_row)
        choice = select_frontier(frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y)
        self.assertIsNotNone(choice)
        centroid = choice.frontier.centroid_cell

        choice2 = select_frontier(
            frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y,
            blacklist_cells={centroid},
        )
        self.assertIsNotNone(choice2)
        self.assertNotEqual(choice2.goal_cell, centroid)
        self.assertIn(choice2.goal_cell, choice2.frontier.cells)

    def test_no_frontiers_returns_none(self):
        self.assertIsNone(select_frontier([], _free_grid(10, 10), 5.0, 5, 5, 0.0, 0.0))

    def test_prefers_a_frontier_requiring_real_travel_over_one_already_underfoot(self):
        # Found live 2026-09-09: the robot's own standing cell is often itself a valid frontier
        # (free, adjacent to unknown) -- a "degenerate" candidate whose planned path is just the
        # start cell. The raw size/(path_cm + k) formula ranks a zero-distance candidate above a
        # real one of comparable size, since nothing beats a zero denominator term. That let
        # explore sweep-in-place on top of the robot repeatedly instead of ever driving anywhere.
        rows, cols = 20, 40
        grid = _free_grid(rows, cols)
        grid[8:13, 11] = 0.0   # unknown strip just past column 10 -> column 10 is a frontier too
        grid[8:13, 34] = 0.0   # unknown strip far to the right -> a second, farther frontier
        # min_cluster_cells=1: this test is about selection/scoring, not the size threshold --
        # decouple it from EXPLORE_MIN_FRONTIER_CELLS (raised 3->20 2026-09-11) so a real tuning
        # change there doesn't silently break a synthetic 5-cell strip meant to test something else.
        frontiers = detect_frontiers(grid, min_cluster_cells=1)
        self.assertEqual(len(frontiers), 2)

        origin_col, origin_row = 10, 10
        # Stand exactly on the near frontier's centroid cell -- its planned "path" to itself is
        # degenerate (length <= 1), same as `run_explore_mode`'s "already there" case.
        near = min(frontiers, key=lambda f: f.centroid_cell[0])
        far = max(frontiers, key=lambda f: f.centroid_cell[0])
        robot_x, robot_y = cell_to_world(
            near.centroid_cell[0], near.centroid_cell[1], 5.0, origin_col, origin_row
        )

        choice = select_frontier(frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y)
        self.assertIsNotNone(choice)
        # The near/degenerate candidate scores higher under the raw formula (5/(0+100)=0.05 vs.
        # far's 5/(120+100)=0.023) -- confirming this test would catch the old bug, not just
        # exercise the happy path.
        self.assertEqual(choice.goal_cell, far.centroid_cell)
        self.assertGreater(len(choice.path), 1)

    def test_falls_back_to_a_degenerate_frontier_when_it_is_the_only_option(self):
        rows, cols = 20, 20
        grid = _free_grid(rows, cols)
        grid[8:13, 11] = 0.0  # only one frontier, and the robot is standing right on it
        frontiers = detect_frontiers(grid, min_cluster_cells=1)  # see min_cluster_cells note above
        self.assertEqual(len(frontiers), 1)

        origin_col, origin_row = 10, 10
        robot_x, robot_y = cell_to_world(
            frontiers[0].centroid_cell[0], frontiers[0].centroid_cell[1], 5.0, origin_col, origin_row
        )
        choice = select_frontier(frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y)
        self.assertIsNotNone(choice)
        self.assertEqual(choice.goal_cell, frontiers[0].centroid_cell)

    def test_a_narrow_but_real_doorway_blocked_at_goto_inflation_is_reachable_here(self):
        # 2026-09-18 fix (operator directive, live-observed): PLAN_INFLATION_CM (the robot's
        # circumscribed radius, used by robo goto) seals off any gap <= 2x itself -- at
        # MAP_CELL_CM=5 that is an 8-row doorway. A real, walkable 7-row doorway (this grid) is
        # entirely closed by goto's own inflation, but frontier selection uses the smaller,
        # explore-only EXPLORE_FRONTIER_INFLATION_CM specifically so a genuinely-there passage
        # still gets offered as a frontier target instead of the room beyond it staying gray
        # forever. This does not touch robo goto's own margin -- see the direct plan_path check
        # below, which still finds the SAME doorway unreachable at goto's inflation.
        from config import PLAN_INFLATION_CM
        from mapping.planner import plan_path

        rows, cols = 30, 30
        grid = _free_grid(rows, cols)
        grid[:, 16:] = 0.0                             # unknown beyond the doorway -> a frontier
        grid[0:10, 15] = _logodds(PLAN_OCCUPIED_PROB)  # wall above the doorway
        grid[17:, 15] = _logodds(PLAN_OCCUPIED_PROB)   # wall below the doorway
        # rows 10-16 at col 15 (7 rows) are the doorway itself -- left free.

        origin_col, origin_row = 10, 10
        robot_x, robot_y = cell_to_world(2, 13, 5.0, origin_col, origin_row)  # row 13: doorway center

        # Confirm the premise directly: robo goto's own margin genuinely cannot fit through this
        # doorway (not a strawman) -- same call frontier.py's _plan_choice makes, but at
        # PLAN_INFLATION_CM instead of the explore-only override. Column 15, not 16: that is the
        # actual frontier cell (free, adjacent to the unknown region starting at column 16) --
        # the same cell select_frontier's own centroid pick will target below.
        goal_x, goal_y = cell_to_world(15, 13, 5.0, origin_col, origin_row)
        goto_result = plan_path(
            grid, 5.0, origin_col, origin_row, robot_x, robot_y, goal_x, goal_y,
            unknown_is_blocked=False, inflation_cm=PLAN_INFLATION_CM,
        )
        self.assertIsNone(goto_result.path_cells)

        frontiers = detect_frontiers(grid)
        self.assertGreaterEqual(len(frontiers), 1)
        choice = select_frontier(frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y)
        self.assertIsNotNone(choice)

    def test_tight_inflation_opens_a_lane_the_default_frontier_inflation_seals(self):
        # 2026-10-14 (hardware): a real lane between chair legs and a wall was sealed by
        # EXPLORE_FRONTIER_INFLATION_CM (rounds up to 3 cells) and explore declared "complete".
        # A 6-row gap closes at 3 cells per side but stays open at EXPLORE_TIGHT_INFLATION_CM's 2.
        from config import EXPLORE_TIGHT_INFLATION_CM

        grid = _free_grid(30, 30)
        grid[:, 16:] = 0.0
        grid[0:10, 15] = _logodds(PLAN_OCCUPIED_PROB)
        grid[16:, 15] = _logodds(PLAN_OCCUPIED_PROB)  # rows 10-15 (6 rows) left open
        origin_col, origin_row = 10, 10
        robot_x, robot_y = cell_to_world(2, 12, 5.0, origin_col, origin_row)
        frontiers = detect_frontiers(grid)

        self.assertIsNone(select_frontier(frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y))
        choice = select_frontier(
            frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y,
            inflation_cm=EXPLORE_TIGHT_INFLATION_CM,
        )
        self.assertIsNotNone(choice)


    def test_pruned_search_picks_what_planning_every_frontier_picks(self):
        # select_frontier stops planning once no frontier's straight-line best case can beat the
        # best found. A big unknown region just behind a wall has the best straight-line case but a
        # long real path around the wall; a small pocket on the robot's side must still win, as when
        # every frontier is planned and scored (bounds 0.35 vs 0.26, real scores 0.16 vs 0.21).
        from config import EXPLORE_FRONTIER_INFLATION_CM, EXPLORE_FRONTIER_SCORE_K_CM
        from mapping.frontier import _plan_choice
        grid = _free_grid(60, 60)
        occupied = _logodds(PLAN_OCCUPIED_PROB + 0.05)
        grid[0:45, 20] = occupied            # wall, open below row 45
        grid[:, 30:] = 0.0                   # big unknown region behind the wall
        grid[23:29, 4:10] = 0.0              # small pocket on the robot's side
        frontiers = detect_frontiers(grid)
        origin_col, origin_row = 30, 30
        robot_x, robot_y = cell_to_world(12, 20, 5.0, origin_col, origin_row)
        choices = [
            _plan_choice(f, f.centroid_cell, grid, 5.0, origin_col, origin_row, robot_x, robot_y, None,
                         EXPLORE_FRONTIER_SCORE_K_CM, 0.0, EXPLORE_FRONTIER_INFLATION_CM)
            for f in frontiers
        ]
        best = max((c for c in choices if c is not None and len(c.path) > 1), key=lambda c: c.score)
        biggest = max(frontiers, key=lambda f: f.size)
        self.assertIsNot(best.frontier, biggest)   # the layout really puts the bound-first pick second
        choice = select_frontier(frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y,
                                 hysteresis_bonus=0.0)
        self.assertIsNotNone(choice)
        self.assertEqual(choice.goal_cell, best.goal_cell)
        self.assertAlmostEqual(choice.score, best.score)

    def test_walled_off_frontiers_are_not_planned(self):
        # robot1, 2026-10-22: almost every frontier sat behind walls or inside inflation, and one
        # A* flood per frontier kept the main loop busy for minutes. Only goals the robot can
        # actually reach may get as far as plan_path.
        from unittest.mock import patch

        import mapping.frontier as frontier_mod

        grid = _free_grid(60, 60)
        occupied = _logodds(PLAN_OCCUPIED_PROB + 0.05)
        grid[:, 20] = occupied               # full-height wall: nothing right of it is reachable
        for row in range(2, 58, 6):
            grid[row:row + 3, 23:26] = 0.0   # ten pockets just behind the wall: the best straight-line cases
        grid[52:55, 2:5] = 0.0               # one pocket on the robot's side, farther away
        frontiers = detect_frontiers(grid)
        self.assertGreaterEqual(len(frontiers), 11)
        origin_col, origin_row = 30, 30
        robot_x, robot_y = cell_to_world(12, 20, 5.0, origin_col, origin_row)
        real_plan_path = frontier_mod.plan_path
        with patch.object(frontier_mod, "plan_path", side_effect=real_plan_path) as planned:
            choice = select_frontier(frontiers, grid, 5.0, origin_col, origin_row, robot_x, robot_y)
        self.assertIsNotNone(choice)
        self.assertLess(choice.goal_cell[0], 20)
        self.assertEqual(planned.call_count, 1)

if __name__ == "__main__":
    unittest.main(verbosity=2)
