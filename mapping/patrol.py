# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Pick scan's next patrol stop on the persisted map (behaviors/scan.py).

A stop is a reachable free cell with room around it (SCAN_STOP_CLEARANCE_CM to the nearest wall or
unknown space, so the robot stops in the open, not against furniture), at least `min_travel_cm`
away. Its score is its distance from the nearest recent stop, capped at `spread_cap_cm`, plus its
clearance: farthest-point sampling over the visit memory spreads the patrol across the whole
reachable map and comes back to each part in turn, and among spots far enough from every recent
stop the most open one (a room's middle, not its corner) wins. A* over the
same costmap is the final reachability check; the route is string-pulled into straight legs
(simplify_path) for navigation/route_follow.py to join with arcs.

Pure module, same stance as mapping/planner.py: grids and cells in, a choice out, no hardware.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt

from mapping.planner import astar, build_costmap, classify_grid, reachable_mask, repair_start_cell, simplify_path

# Cap on A* attempts per selection, best-scored first -- keeps planning cost bounded on large maps.
_MAX_ASTAR_ATTEMPTS = 24


@dataclass(frozen=True)
class PatrolChoice:
    target_cell: tuple[int, int]
    path_cells: list[tuple[int, int]]  # simplified, start cell first
    blocked: np.ndarray                # the costmap the route was planned on


def select_patrol_stop(
    grid: np.ndarray,
    start_cell: tuple[int, int],
    cell_cm: float,
    *,
    visited_cells: list[tuple[int, int]],
    clearance_cm: float,
    min_travel_cm: float,
    spacing_cm: float,
    spread_cap_cm: float,
    blacklist: set[tuple[int, int]] | None = None,
    inflation_cm: float | None = None,
) -> PatrolChoice | None:
    """The next stop and its route, or None when nothing reachable qualifies.

    `visited_cells`: recent stops, newest last; the robot's own cell always counts as one.
    `spacing_cm`: candidate grid stride. `inflation_cm=None` keeps build_costmap's PLAN_INFLATION_CM.
    Falls back to stops without the clearance when a small space has none, and then without the
    travel floor, so a small room still gets patrolled rather than nothing."""
    grid = np.asarray(grid)
    if grid.ndim != 2:
        return None
    blocked = build_costmap(grid, cell_cm, unknown_is_blocked=True, inflation_cm=inflation_cm)
    start = repair_start_cell(blocked, start_cell, max_radius_cells=max(1, int(math.ceil(30.0 / float(cell_cm)))))
    if start is None:
        return None
    reachable = reachable_mask(blocked, start)
    if reachable is None:
        return None
    roomy = ~build_costmap(grid, cell_cm, unknown_is_blocked=True, inflation_cm=clearance_cm)
    occupied, _free, unknown = classify_grid(grid)
    clearance = np.asarray(distance_transform_edt(~(occupied | unknown)))  # cells to the nearest wall or unknown
    spread_cap = float(spread_cap_cm) / float(cell_cm)
    stride = max(1, int(round(float(spacing_cm) / float(cell_cm))))
    sampled = np.zeros_like(reachable)
    sampled[::stride, ::stride] = True
    avoid = blacklist or set()
    anchors = list(visited_cells) + [start]
    min_cells = float(min_travel_cm) / float(cell_cm)

    def _pick(mask: np.ndarray, floor_cells: float) -> PatrolChoice | None:
        rows, cols = np.nonzero(mask & sampled)
        scored: list[tuple[float, tuple[int, int]]] = []
        for row, col in zip(rows, cols):
            cell = (int(col), int(row))
            if cell in avoid or math.hypot(cell[0] - start[0], cell[1] - start[1]) < floor_cells:
                continue
            spread = min(math.hypot(cell[0] - ax, cell[1] - ay) for ax, ay in anchors)
            scored.append((min(spread, spread_cap) + float(clearance[row, col]), cell))
        scored.sort(key=lambda item: (-item[0], item[1]))  # best first; ties by cell
        for _spread, cell in scored[:_MAX_ASTAR_ATTEMPTS]:
            plan = astar(blocked, start, cell)
            if plan.path_cells:
                return PatrolChoice(cell, simplify_path(blocked, plan.path_cells), blocked)
        return None

    return (
        _pick(reachable & roomy, min_cells)
        or _pick(reachable, min_cells)
        or _pick(reachable, 1.0)
    )
