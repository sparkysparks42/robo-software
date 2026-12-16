# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Frontier detection + selection. NAV_MAP_UPGRADE_PLAN.md Workstream D.

Pure module, same design constraints as `mapping/planner.py`: grid in, plain data out, no
hardware imports, no `SimpleMapper` dependency -- fully unit-testable without a robot.

Cell coordinates are (col, row) i.e. (cx, cy) throughout, matching `mapping/planner.py`/
`mapping/map2d.py`'s convention.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import binary_dilation
from scipy.ndimage import label as ndi_label

from config import (
    EXPLORE_FALLBACK_MAX_CANDIDATES,
    EXPLORE_FRONTIER_INFLATION_CM,
    EXPLORE_FRONTIER_SCORE_K_CM,
    EXPLORE_HYSTERESIS_BONUS,
    EXPLORE_MIN_FRONTIER_CELLS,
    PLAN_START_REPAIR_MAX_CM,
)
from mapping.planner import (
    build_costmap,
    cell_to_world,
    classify_grid,
    plan_path,
    plan_start_cell,
    reachable_mask,
    world_to_cell,
)


@dataclass
class Frontier:
    cells: list[tuple[int, int]]      # 8-connected cluster members, (col, row)
    centroid_cell: tuple[int, int]    # actual member cell nearest the cluster's mean position
    size: int


@dataclass
class FrontierChoice:
    frontier: Frontier
    goal_cell: tuple[int, int]
    path: list[tuple[int, int]]       # simplified path from mapping.planner.plan_path
    score: float


def detect_frontiers(grid: np.ndarray, *, min_cluster_cells: int | None = None) -> list[Frontier]:
    """Free cells 8-adjacent to at least one unknown cell, clustered.

    Uses `mapping/planner.py::classify_grid` -- the SAME occupied/free/unknown classification
    `build_costmap` uses -- so a cell is never classified differently for pathing vs. frontier
    detection. "Unknown" here is genuinely "neither free nor occupied," not a costmap-specific
    blocked/unblocked collapse (build_costmap's boolean output deliberately throws that
    distinction away, which is exactly why frontier detection can't just call build_costmap).
    """
    if min_cluster_cells is None:
        min_cluster_cells = EXPLORE_MIN_FRONTIER_CELLS

    _occupied, free, unknown = classify_grid(grid)

    unknown_dilated = binary_dilation(unknown, structure=np.ones((3, 3), dtype=bool))
    frontier_mask = free & unknown_dilated

    structure = np.ones((3, 3), dtype=bool)  # 8-connected clustering
    labeled, n_clusters = ndi_label(frontier_mask, structure=structure)

    frontiers: list[Frontier] = []
    for cluster_id in range(1, n_clusters + 1):
        ys, xs = np.nonzero(labeled == cluster_id)
        if len(xs) < min_cluster_cells:
            continue  # sensor speckle
        cells = list(zip(xs.tolist(), ys.tolist()))
        mean_x, mean_y = float(np.mean(xs)), float(np.mean(ys))
        centroid = min(cells, key=lambda c: (c[0] - mean_x) ** 2 + (c[1] - mean_y) ** 2)
        frontiers.append(Frontier(cells=cells, centroid_cell=centroid, size=len(cells)))
    return frontiers


def _path_length_cm(path_cells: list[tuple[int, int]], cell_cm: float) -> float:
    if len(path_cells) < 2:
        return 0.0
    total = 0.0
    for (x0, y0), (x1, y1) in zip(path_cells, path_cells[1:]):
        total += math.hypot(x1 - x0, y1 - y0) * cell_cm
    return total


def _pick_goal_cell(
    frontier: Frontier, blacklist_cells: set[tuple[int, int]], robot_col: int, robot_row: int,
) -> tuple[int, int] | None:
    """The centroid if it survives the blacklist (preserves prior behavior in the common case --
    nothing blacklisted yet); otherwise the cluster's OWN nearest-to-robot non-blacklisted member,
    so one blocked approach angle retires only that specific point, not the whole frontier.

    Real bug, found live 2026-09-10: blacklisting was previously keyed on `centroid_cell` alone,
    and every call always re-offered the SAME centroid for a given cluster -- so a single real
    obstacle on the approach to a large frontier's centroid (a couch, confirmed by the operator
    physically checking) permanently retired the ENTIRE cluster (1000+ cells here) for the rest of
    the service's uptime after just `EXPLORE_TARGET_MAX_FAILURES` segment failures, even though the
    cluster spans a large area almost certainly reachable from a different direction. Returns None
    only when literally every cell in the cluster has been blacklisted -- a genuinely exhausted
    frontier, not just one blocked entry point.
    """
    if frontier.centroid_cell not in blacklist_cells:
        return frontier.centroid_cell
    candidates = [c for c in frontier.cells if c not in blacklist_cells]
    if not candidates:
        return None
    return min(candidates, key=lambda c: (c[0] - robot_col) ** 2 + (c[1] - robot_row) ** 2)


def _candidate_cells(
    frontier: Frontier,
    blacklist_cells: set[tuple[int, int]],
    robot_col: int,
    robot_row: int,
    *,
    max_candidates: int,
) -> list[tuple[int, int]]:
    """Up to `max_candidates` cells to try planning to for this frontier, in the order worth
    trying: `_pick_goal_cell`'s usual pick first (cheap, no sort needed -- the centroid in the
    common case), then the cluster's OWN remaining non-blacklisted members nearest the robot.

    `max_candidates=1` (the normal per-tick cost) reproduces the exact single-candidate behavior
    this module had before EXPLORE_FALLBACK_MAX_CANDIDATES existed -- no perf regression on the
    common path. Only `select_frontier`'s fallback pass asks for more."""
    primary = _pick_goal_cell(frontier, blacklist_cells, robot_col, robot_row)
    if primary is None or max_candidates <= 1:
        return [] if primary is None else [primary]
    rest = sorted(
        (c for c in frontier.cells if c not in blacklist_cells and c != primary),
        key=lambda c: (c[0] - robot_col) ** 2 + (c[1] - robot_row) ** 2,
    )
    return [primary] + rest[: max_candidates - 1]


def _plan_choice(
    frontier: Frontier,
    goal_cell: tuple[int, int],
    grid: np.ndarray,
    cell_cm: float,
    origin_col: int,
    origin_row: int,
    robot_x_cm: float,
    robot_y_cm: float,
    current_target_cell: tuple[int, int] | None,
    score_k_cm: float,
    hysteresis_bonus: float,
    inflation_cm: float,
    costmap: np.ndarray | None = None,
    reachable: np.ndarray | None = None,
) -> FrontierChoice | None:
    """Plan to one specific candidate cell and score it, or None if unreachable right now.

    `costmap`/`reachable` (from select_frontier, built once per call): the frontier costmap and
    planner.reachable_mask of the start. A goal outside `reachable` is skipped without running A*;
    `reachable` is only meaningful together with the costmap it came from."""
    goal_x_cm, goal_y_cm = cell_to_world(goal_cell[0], goal_cell[1], cell_cm, origin_col, origin_row)
    if costmap is not None and reachable is not None:
        gx, gy = world_to_cell(goal_x_cm, goal_y_cm, cell_cm, origin_col, origin_row)
        if not (0 <= gy < reachable.shape[0] and 0 <= gx < reachable.shape[1] and reachable[gy, gx]):
            return None  # blocked, or walled off from the robot: A* would say so after flooding
    # unknown_is_blocked=False -- this is D-16's "frontier exploration uses its own costmap
    # variant." A frontier cell is BY DEFINITION adjacent to unknown, and build_costmap inflates
    # the blocked mask by the robot's ~4-cell radius -- with the goto default (unknown blocked),
    # that inflation would spread from the adjacent unknown territory back onto the frontier cell
    # itself, making every frontier structurally unreachable no matter how open the room actually
    # is. Unknown must NOT count as an obstacle when the thing being planned to is the boundary of
    # unknown space.
    #
    # inflation_cm is EXPLORE_FRONTIER_INFLATION_CM (or EXPLORE_TIGHT_INFLATION_CM on explore's
    # retry), not the goto default PLAN_INFLATION_CM -- see those constants' own config.py comments.
    # This ONLY affects whether A* is willing to consider a narrow-but-real corridor when picking a
    # frontier target; it does not touch robo goto (which never passes this override) or the live
    # proximity/ToF safety gates that still run during the actual drive.
    result = plan_path(
        grid, cell_cm, origin_col, origin_row, robot_x_cm, robot_y_cm, goal_x_cm, goal_y_cm,
        unknown_is_blocked=False, inflation_cm=inflation_cm, costmap=costmap,
    )
    if result.path_cells is None:
        return None  # unreachable right now (e.g. sealed off by an obstacle, inflated or real)

    path_cost_cm = _path_length_cm(result.path_cells, cell_cm)
    score = frontier.size / (path_cost_cm + score_k_cm)
    if goal_cell == current_target_cell:
        score += hysteresis_bonus
    return FrontierChoice(frontier=frontier, goal_cell=goal_cell, path=result.path_cells, score=score)


def select_frontier(
    frontiers: list[Frontier],
    grid: np.ndarray,
    cell_cm: float,
    origin_col: int,
    origin_row: int,
    robot_x_cm: float,
    robot_y_cm: float,
    *,
    blacklist_cells: set[tuple[int, int]] | None = None,
    current_target_cell: tuple[int, int] | None = None,
    score_k_cm: float | None = None,
    hysteresis_bonus: float | None = None,
    inflation_cm: float | None = None,
) -> FrontierChoice | None:
    """Plan to each frontier's best available cell (its centroid, or the nearest non-blacklisted
    member if the centroid itself is blacklisted -- see `_pick_goal_cell`), skip unreachable
    candidates, score by
    `cluster_size / (real_path_length_cm + score_k_cm)`, add `hysteresis_bonus` to whichever
    candidate matches `current_target_cell` so it isn't abandoned for a marginally-better
    alternative every tick, and return the best -- or None if nothing is viable, which is the
    caller's signal that exploration is complete (no frontier left worth pursuing).

    A candidate whose planned path is degenerate (length <= 1, i.e. the robot's own current cell
    already qualifies as that frontier's centroid) is ALWAYS ranked below every candidate that
    requires real travel, regardless of score. Found live 2026-09-09: early in a session the
    robot's standing cell is frequently itself free-and-adjacent-to-unknown, so it IS a frontier --
    and the raw size/(path_cm + k) formula ranks a zero-distance candidate above any real one of
    comparable size, since the denominator can't get any smaller. That let `run_explore_mode`
    pick, sweep-in-place, and blacklist a string of literally-underfoot frontiers three times in a
    row without the chassis ever translating, then report "no more frontiers" -- true only of the
    tiny disc the initial pan/hazard sweeps had already covered, not of the room. A degenerate pick
    is still returned as a fallback when it's the only reachable option, since `run_explore_mode`'s
    degenerate branch is a real, useful "survey the one blind spot" step -- it just must never win
    over a frontier that would actually grow the map."""
    if score_k_cm is None:
        score_k_cm = EXPLORE_FRONTIER_SCORE_K_CM
    if hysteresis_bonus is None:
        hysteresis_bonus = EXPLORE_HYSTERESIS_BONUS
    if inflation_cm is None:
        inflation_cm = EXPLORE_FRONTIER_INFLATION_CM
    blacklist_cells = blacklist_cells or set()
    robot_col, robot_row = world_to_cell(robot_x_cm, robot_y_cm, cell_cm, origin_col, origin_row)
    # One costmap and one reachability pass for every frontier. On 2026-10-22 robot1 stopped in a
    # spot where 143 of 144 frontier goals were inside inflation or walled off; each one cost a full
    # costmap rebuild, and each walled-off one an A* flood, so a replan ran for minutes and the
    # main loop could not even act on STOP. Unreachable goals are now rejected by lookup.
    costmap = build_costmap(grid, cell_cm, unknown_is_blocked=False, inflation_cm=inflation_cm)
    start_cell = plan_start_cell(costmap, robot_x_cm, robot_y_cm, cell_cm, origin_col, origin_row)
    reachable = reachable_mask(costmap, start_cell)
    if reachable is None:
        return None  # start out of bounds or boxed in: plan_path would fail for every goal

    def score_bound(frontier: Frontier, candidates: list[tuple[int, int]]) -> float:
        """Best score any of these candidates could reach: a simplified path is never shorter than
        the straight line from its start cell, and plan_path may repair the start by up to
        PLAN_START_REPAIR_MAX_CM."""
        nearest_cm = min(math.hypot(c[0] - robot_col, c[1] - robot_row) for c in candidates) * cell_cm
        bound = frontier.size / (max(0.0, nearest_cm - float(PLAN_START_REPAIR_MAX_CM)) + score_k_cm)
        if current_target_cell in candidates:
            bound += hysteresis_bonus
        return bound

    def better(choice: FrontierChoice, index: int, best: tuple[FrontierChoice, int] | None) -> bool:
        # Same winner as scanning `frontiers` in order with a strict '>': ties go to the lower index.
        return best is None or choice.score > best[0].score or (choice.score == best[0].score and index < best[1])

    def try_pass(max_candidates: int) -> tuple[FrontierChoice | None, FrontierChoice | None]:
        # One A* per frontier was ~9 s per replan on robot1 with ~120 frontiers (2026-10-21). Plan in
        # order of best possible score and stop once no remaining frontier could beat the best
        # travel choice found; the result is identical to planning every frontier.
        best_travel: tuple[FrontierChoice, int] | None = None
        best_degenerate: tuple[FrontierChoice, int] | None = None
        ranked = []
        for index, frontier in enumerate(frontiers):
            candidates = _candidate_cells(
                frontier, blacklist_cells, robot_col, robot_row, max_candidates=max_candidates,
            )
            if candidates:
                ranked.append((score_bound(frontier, candidates), index, frontier, candidates))
        ranked.sort(key=lambda r: (-r[0], r[1]))
        for bound, index, frontier, candidates in ranked:
            if best_travel is not None and bound < best_travel[0].score:
                break
            choice = None
            for goal_cell in candidates:
                choice = _plan_choice(
                    frontier, goal_cell, grid, cell_cm, origin_col, origin_row,
                    robot_x_cm, robot_y_cm, current_target_cell, score_k_cm, hysteresis_bonus,
                    inflation_cm, costmap=costmap, reachable=reachable,
                )
                if choice is not None:
                    break  # first candidate this cluster can actually reach
            if choice is None:
                continue
            if len(choice.path) <= 1:
                if better(choice, index, best_degenerate):
                    best_degenerate = (choice, index)
            elif better(choice, index, best_travel):
                best_travel = (choice, index)
        return (best_travel[0] if best_travel else None), (best_degenerate[0] if best_degenerate else None)

    # Fast pass: exactly one A* call per frontier (the centroid, or its blacklist-fallback), same
    # cost as before this fix existed. Only when THAT finds nothing at all -- the rare "about to
    # declare exploration complete" moment -- pay for a second, more thorough pass trying up to
    # EXPLORE_FALLBACK_MAX_CANDIDATES more of each cluster's own cells. Real bug this rescues,
    # found live 2026-09-10 with an EMPTY blacklist (nothing even attempted-and-failed yet): a
    # frontier's centroid sits wherever `detect_frontiers` computed the cluster's mean position,
    # which is frequently right at the boundary where nearby clutter's own costmap obstacle
    # inflation overlaps it (`plan_path` reason=`goal_in_obstacle`) -- structurally unplannable
    # regardless of blacklist state, even though the cluster spans a large, mostly open, genuinely
    # reachable area from a different point.
    best_travel, best_degenerate = try_pass(max_candidates=1)
    if best_travel is None and best_degenerate is None:
        best_travel, best_degenerate = try_pass(max_candidates=EXPLORE_FALLBACK_MAX_CANDIDATES)
    return best_travel if best_travel is not None else best_degenerate
