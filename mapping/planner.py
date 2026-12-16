# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Costmap + A* path planner. NAV_MAP_UPGRADE_PLAN.md Workstream C.

Pure module: grid in, path out. No I/O, no globals, no hardware imports (deliberately does NOT
import `mapping.map2d` or `SimpleMapper` either -- everything here takes plain arrays/scalars, so
it can be built and fully tested without a robot, and so Workstreams D (frontier exploration) and
E (`robo goto`) can share one planner instead of each writing their own).

Cell coordinates are (col, row) i.e. (cx, cy) throughout, matching `mapping/map2d.py`'s
convention -- grid/costmap indexing is `array[cy, cx]` (row, col), same as `SimpleMapper.grid`.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from typing import Any

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt, label

from config import (
    PLAN_FREE_PROB,
    PLAN_INFLATION_CM,
    PLAN_OCCUPIED_PROB,
    PLAN_START_REPAIR_MAX_CM,
    PLAN_UNKNOWN_IS_BLOCKED,
)

_SQRT2 = math.sqrt(2.0)
_NEIGHBORS_8 = (
    (-1, -1, _SQRT2), (0, -1, 1.0), (1, -1, _SQRT2),
    (-1, 0, 1.0),                   (1, 0, 1.0),
    (-1, 1, _SQRT2),  (0, 1, 1.0),  (1, 1, _SQRT2),
)


@dataclass
class PlanResult:
    path_cells: list[tuple[int, int]] | None   # None on failure; else (col, row) waypoints
    reason: str | None   # None on success; else one of the strings documented on astar()


def world_to_cell(x_cm: float, y_cm: float, cell_cm: float, origin_col: int, origin_row: int) -> tuple[int, int]:
    """Same formula as SimpleMapper._world_to_cell -- duplicated, not imported, per this module's
    pure-module design (see the module docstring)."""
    cx = int(round(origin_col + x_cm / cell_cm))
    cy = int(round(origin_row - y_cm / cell_cm))
    return cx, cy


def cell_to_world(cx: int, cy: int, cell_cm: float, origin_col: int, origin_row: int) -> tuple[float, float]:
    """Exact inverse of world_to_cell (for cell-valued inputs; world_to_cell itself rounds)."""
    x_cm = (cx - origin_col) * cell_cm
    y_cm = (origin_row - cy) * cell_cm
    return x_cm, y_cm


def normalize_deg(deg: float) -> float:
    """Wrap a standard-math angle to (-180, 180]."""
    while deg > 180.0:
        deg -= 360.0
    while deg <= -180.0:
        deg += 360.0
    return deg


def segment_to_waypoint(pose, target_x_cm: float, target_y_cm: float) -> tuple[float, float]:
    """Return (CW-positive spin degrees, drive inches) for a world-frame waypoint.

    Pose theta and world bearings are CCW-positive. Negate the shortest turn for
    navigation.robotSpin's CW-positive convention; preserve the (-180, 180] tie rule.
    Shared by explore and goto; this function performs no motion or hardware access.
    """
    dx = target_x_cm - pose.x_cm
    dy = target_y_cm - pose.y_cm
    distance_cm = math.hypot(dx, dy)
    target_bearing_deg = math.degrees(math.atan2(dy, dx))
    turn_ccw_deg = normalize_deg(target_bearing_deg - pose.theta_deg)
    spin_deg = -turn_ccw_deg
    return spin_deg, distance_cm / 2.54


# float32 log-odds<->probability round-trips lose a little precision right at the exact
# single-vote thresholds -- measured: logodds(0.85) stored as float32 and run back through the
# sigmoid comes back as prob=0.84999996, just under a bare `>= 0.85`. This absorbs that without
# blurring genuinely different probabilities (float32 has ~7 decimal digits of precision; this
# margin is ~1000x that round-trip noise).
_PROB_EPSILON = 1e-4


def classify_grid(grid: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """log-odds grid -> (occupied, free, unknown) boolean arrays, using PLAN_OCCUPIED_PROB/
    PLAN_FREE_PROB with the epsilon margin above. Shared by build_costmap and
    mapping/frontier.py::detect_frontiers so the two never classify a cell differently."""
    prob = 1.0 / (1.0 + np.exp(-grid))
    occupied = prob >= (PLAN_OCCUPIED_PROB - _PROB_EPSILON)
    free = prob <= (PLAN_FREE_PROB + _PROB_EPSILON)
    unknown = ~occupied & ~free
    return occupied, free, unknown


def build_costmap(
    grid: np.ndarray,
    cell_cm: float,
    *,
    unknown_is_blocked: bool | None = None,
    inflation_cm: float | None = None,
) -> np.ndarray:
    """Convert a log-odds grid (SimpleMapper.grid convention: 0=unknown, +=occupied, -=free) to a
    boolean blocked-cell array, inflated by the robot's circumscribed radius.

    `unknown_is_blocked`/`inflation_cm` default to the PLAN_* config constants but are
    per-call-overridable -- Workstream D's frontier variant needs unknown treated as the thing
    being sought, not an obstacle (D-16 is a `goto`-specific decision, not a universal one).
    """
    if unknown_is_blocked is None:
        unknown_is_blocked = PLAN_UNKNOWN_IS_BLOCKED
    if inflation_cm is None:
        inflation_cm = PLAN_INFLATION_CM

    occupied, _free, unknown = classify_grid(grid)

    blocked = occupied.copy()
    if unknown_is_blocked:
        blocked = blocked | unknown

    inflation_cells = max(0, math.ceil(float(inflation_cm) / float(cell_cm)))
    if inflation_cells > 0:
        # Full 8-connected structuring element -- iterations=N then grows a square (Chebyshev
        # disk) of half-width N, which circumscribes the true circular robot radius rather than
        # under-inflating the corners the way the default 4-connected cross would.
        blocked = binary_dilation(blocked, structure=np.ones((3, 3), dtype=bool), iterations=inflation_cells)
    return blocked


def _in_bounds(costmap: np.ndarray, cx: int, cy: int) -> bool:
    rows, cols = costmap.shape
    return 0 <= cx < cols and 0 <= cy < rows


def _octile(dx: int, dy: int) -> float:
    dx, dy = abs(dx), abs(dy)
    return max(dx, dy) + (_SQRT2 - 1.0) * min(dx, dy)


def _reconstruct(came_from: dict, current: tuple[int, int]) -> list[tuple[int, int]]:
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path


def astar(
    costmap: np.ndarray,
    start_cell: tuple[int, int],
    goal_cell: tuple[int, int],
    cell_cost: np.ndarray | None = None,
) -> PlanResult:
    """8-connected A*, heapq, octile-distance heuristic.

    `cell_cost` (optional, same shape as costmap, >= 0) adds a soft per-cell penalty: entering a
    cell costs `step * (1 + cell_cost[cell])`. None (the default, and every caller before
    Documentation/plan-archive/GOTO_PATH_PLAN.md) is exactly the old unweighted search. The octile heuristic stays
    admissible either way, since the weighted step is never cheaper than the unweighted one.

    Validates start/goal bounds and occupancy FIRST, returning the specific reason without
    searching if either is bad -- "start_out_of_bounds", "start_in_obstacle",
    "goal_out_of_bounds", "goal_in_obstacle". An exhausted search returns "no_route". Assumes the
    caller already repaired the start cell if that was wanted (see repair_start_cell) -- this
    function itself never guesses at a substitute start/goal.

    Diagonal moves are blocked if BOTH orthogonal cells they'd cut across are blocked, so a path
    can't clip through a corner between two obstacles.
    """
    sx, sy = start_cell
    gx, gy = goal_cell
    if not _in_bounds(costmap, sx, sy):
        return PlanResult(None, "start_out_of_bounds")
    if not _in_bounds(costmap, gx, gy):
        return PlanResult(None, "goal_out_of_bounds")
    if costmap[sy, sx]:
        return PlanResult(None, "start_in_obstacle")
    if costmap[gy, gx]:
        return PlanResult(None, "goal_in_obstacle")
    if start_cell == goal_cell:
        return PlanResult([start_cell], None)

    open_heap: list[tuple[float, tuple[int, int]]] = [(0.0, start_cell)]
    g_score = {start_cell: 0.0}
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    visited: set[tuple[int, int]] = set()

    while open_heap:
        _, current = heapq.heappop(open_heap)
        if current in visited:
            continue
        visited.add(current)
        if current == goal_cell:
            return PlanResult(_reconstruct(came_from, current), None)

        cx, cy = current
        for dx, dy, step_cost in _NEIGHBORS_8:
            nx, ny = cx + dx, cy + dy
            neighbor = (nx, ny)
            if neighbor in visited or not _in_bounds(costmap, nx, ny) or costmap[ny, nx]:
                continue
            if dx != 0 and dy != 0 and (costmap[cy, cx + dx] or costmap[cy + dy, cx]):
                continue  # would cut the corner between two blocked orthogonal cells
            if cell_cost is not None:
                step_cost = step_cost * (1.0 + float(cell_cost[ny, nx]))
            tentative = g_score[current] + step_cost
            if tentative < g_score.get(neighbor, math.inf):
                g_score[neighbor] = tentative
                came_from[neighbor] = current
                f_score = tentative + _octile(gx - nx, gy - ny)
                heapq.heappush(open_heap, (f_score, neighbor))

    return PlanResult(None, "no_route")


def reachable_mask(costmap: np.ndarray, start_cell: tuple[int, int]) -> np.ndarray | None:
    """Every cell `astar` can reach from start_cell, or None if the start is out of bounds or blocked.

    That is the start's 4-connected component of free cells: astar only takes a diagonal step when
    both orthogonal cells beside it are free, so a diagonal never joins cells that two orthogonal
    steps would not. One label pass answers "is there a route" for every goal at once, where an
    unreachable goal costs astar a flood of the whole component.
    """
    sx, sy = start_cell
    if not _in_bounds(costmap, sx, sy) or costmap[sy, sx]:
        return None
    labeled: Any = label(~costmap)   # default structure: 4-connected
    labels = np.asarray(labeled[0])
    return labels == labels[sy, sx]


def plan_start_cell(
    costmap: np.ndarray,
    start_x_cm: float,
    start_y_cm: float,
    cell_cm: float,
    origin_col: int,
    origin_row: int,
    repair_start_max_cm: float | None = None,
) -> tuple[int, int]:
    """The start cell plan_path searches from: the robot's cell, moved to the nearest free cell within
    PLAN_START_REPAIR_MAX_CM if it reads blocked (and left as is if nothing is free that close)."""
    start_cell = world_to_cell(start_x_cm, start_y_cm, cell_cm, origin_col, origin_row)
    sx, sy = start_cell
    if _in_bounds(costmap, sx, sy) and costmap[sy, sx]:
        max_radius_cm = repair_start_max_cm if repair_start_max_cm is not None else PLAN_START_REPAIR_MAX_CM
        max_radius_cells = max(1, math.ceil(float(max_radius_cm) / float(cell_cm)))
        repaired = repair_start_cell(costmap, start_cell, max_radius_cells)
        if repaired is not None:
            start_cell = repaired
    return start_cell


def repair_start_cell(
    costmap: np.ndarray, start_cell: tuple[int, int], max_radius_cells: int
) -> tuple[int, int] | None:
    """Nearest free cell to start_cell (by Euclidean distance within the first non-empty
    Chebyshev ring), bounded by max_radius_cells. None if nothing free is found within the
    radius, or start_cell is out of bounds. Returns start_cell unchanged if it's already free.

    For the common case: the robot's own cell often reads occupied, because it's standing there
    and its body has been raycast into the map.
    """
    sx, sy = start_cell
    if not _in_bounds(costmap, sx, sy):
        return None
    if not costmap[sy, sx]:
        return start_cell

    rows, cols = costmap.shape
    for r in range(1, max_radius_cells + 1):
        candidates: list[tuple[int, tuple[int, int]]] = []
        for dx in range(-r, r + 1):
            for dy in range(-r, r + 1):
                if max(abs(dx), abs(dy)) != r:
                    continue
                nx, ny = sx + dx, sy + dy
                if 0 <= nx < cols and 0 <= ny < rows and not costmap[ny, nx]:
                    candidates.append((dx * dx + dy * dy, (nx, ny)))
        if candidates:
            candidates.sort(key=lambda c: c[0])
            return candidates[0][1]
    return None


def _line_cells(x0: int, y0: int, x1: int, y1: int) -> list[tuple[int, int]]:
    """Every integer cell on the straight line from (x0,y0) to (x1,y1), INCLUSIVE of both
    endpoints. Independent local implementation of the same interpolate-and-round approach
    mapping/map2d.py's vectorized raycast uses -- not imported from there (see module docstring:
    this module deliberately has zero dependency on map2d.py), and this needs both endpoints
    included (a line-of-sight check) where map2d.py's version deliberately excludes them (it
    marks the endpoint separately, with a different vote)."""
    dx, dy = x1 - x0, y1 - y0
    n = max(abs(dx), abs(dy))
    if n == 0:
        return [(x0, y0)]
    cells = []
    prev = None
    for i in range(n + 1):
        t = i / n
        cx = round(x0 + t * dx)
        cy = round(y0 + t * dy)
        if (cx, cy) != prev:
            cells.append((cx, cy))
            prev = (cx, cy)
    return cells


def _has_line_of_sight(costmap: np.ndarray, a: tuple[int, int], b: tuple[int, int]) -> bool:
    return not any(costmap[cy, cx] for cx, cy in _line_cells(a[0], a[1], b[0], b[1]))


def simplify_path(costmap: np.ndarray, path_cells: list[tuple[int, int]]) -> list[tuple[int, int]]:
    """String-pull a raw A* staircase into straight segments: greedily extend each segment as far
    as a straight line between its endpoints stays entirely off blocked cells. This is what makes
    a plan executable by this robot's spin-then-drive primitives, and it cuts the number of spins
    -- which matters, since spins are the largest odometry error source (doc §5.2)."""
    if len(path_cells) <= 2:
        return list(path_cells)
    simplified = [path_cells[0]]
    anchor_idx = 0
    i = 2
    while i < len(path_cells):
        if not _has_line_of_sight(costmap, path_cells[anchor_idx], path_cells[i]):
            simplified.append(path_cells[i - 1])
            anchor_idx = i - 1
        i += 1
    simplified.append(path_cells[-1])
    return simplified


def standoff_goal_cell(
    tag_x_cm: float,
    tag_y_cm: float,
    tag_heading_deg: float,
    standoff_cm: float,
    cell_cm: float,
    origin_col: int,
    origin_row: int,
) -> tuple[int, int]:
    """A tag's position IS a wall -- project a goal `standoff_cm` out along the tag's own outward
    heading (its face normal, in map frame) instead of planning a path into the wall it's mounted
    on. `tag_heading_deg` is a plain argument; nothing wires a real (hardware-measured) one in
    yet -- tag-orientation extraction (doc step B.1) is deferred pending confirming
    dt_apriltags' pose_R sign convention on hardware. Ready the moment that lands."""
    ang = math.radians(tag_heading_deg)
    x_cm = tag_x_cm + standoff_cm * math.cos(ang)
    y_cm = tag_y_cm + standoff_cm * math.sin(ang)
    return world_to_cell(x_cm, y_cm, cell_cm, origin_col, origin_row)


def plan_path(
    grid: np.ndarray,
    cell_cm: float,
    origin_col: int,
    origin_row: int,
    start_x_cm: float,
    start_y_cm: float,
    goal_x_cm: float,
    goal_y_cm: float,
    *,
    unknown_is_blocked: bool | None = None,
    inflation_cm: float | None = None,
    repair_start_max_cm: float | None = None,
    costmap: np.ndarray | None = None,
) -> PlanResult:
    """Orchestrator: build_costmap -> world_to_cell both ends -> repair_start_cell if the start
    reads blocked -> astar -> simplify_path. Returns a cell-space path; callers convert to world
    coordinates with cell_to_world as needed (e.g. to drive it).

    `costmap`: one already built by build_costmap with these same unknown_is_blocked/inflation_cm
    settings, for a caller planning many goals over one grid (frontier selection)."""
    if costmap is None:
        costmap = build_costmap(grid, cell_cm, unknown_is_blocked=unknown_is_blocked, inflation_cm=inflation_cm)
    start_cell = plan_start_cell(costmap, start_x_cm, start_y_cm, cell_cm, origin_col, origin_row, repair_start_max_cm)
    goal_cell = world_to_cell(goal_x_cm, goal_y_cm, cell_cm, origin_col, origin_row)

    result = astar(costmap, start_cell, goal_cell)
    if result.path_cells is None:
        return result
    return PlanResult(simplify_path(costmap, result.path_cells), None)


# --- Documentation/plan-archive/GOTO_PATH_PLAN.md §3.1: robo goto's route costmap -------------------------------------
# Additive: plan_path/build_costmap above are unchanged (explore depends on them as-is).

# |log-odds| below this = never observed. Any single vote moves a cell by >= ~0.2 (logodds(0.45)),
# so this only has to be comfortably above float32 noise.
_NEVER_SEEN_LOG_ODDS = 1e-3


@dataclass
class RouteCostmap:
    """Everything plan_route and goto's path smoothing need from one grid, built once.

    - `obstacles`: occupied cells in 8-connected clusters of >= speckle_min_cells, UNinflated --
      the "real" walls/furniture. Used for the direct-approach line-of-sight gate.
    - `blocked`: hard constraint -- obstacles (plus unknown when unknown_is_blocked) inflated by
      the robot radius. Same meaning as build_costmap's output, minus the speckle.
    - `cost`: soft per-cell penalty for astar's `cell_cost` (speckle footprint + low clearance).
    - `soft`: the inflated speckle/ambiguous/hole footprint alone (its penalty is already in
      `cost`; kept for debugging and visualisation).
    - `margin_cm`: clearance beyond the inflation edge, for simplify_path_clearance.
    """

    blocked: np.ndarray
    cost: np.ndarray
    soft: np.ndarray
    obstacles: np.ndarray
    margin_cm: np.ndarray   # clearance beyond the inflation edge, cm (large where nothing is near)
    comfort_cm: float       # the clearance_cm this was built with


def _clusters_at_least(mask: np.ndarray, min_cells: int, structure: np.ndarray) -> np.ndarray:
    """Cells of `mask` belonging to a connected cluster (per `structure`) of >= min_cells cells."""
    labeled: Any = label(mask, structure=structure)   # scipy's stubs type this loosely
    labels = np.asarray(labeled[0], dtype=np.int64)
    keep = np.bincount(labels.ravel()) >= max(1, min_cells)
    keep[0] = False
    return np.asarray(keep[labels], dtype=bool)


def _inflate(mask: np.ndarray, cells: int, structure: np.ndarray) -> np.ndarray:
    if cells <= 0:
        return mask.copy()
    return np.asarray(binary_dilation(mask, structure=structure, iterations=cells), dtype=bool)


def build_route_costmap(
    grid: np.ndarray,
    cell_cm: float,
    *,
    speckle_min_cells: int,
    speckle_cost: float,
    clearance_cm: float,
    clearance_cost: float,
    unknown_hole_max_cells: int = 0,
    unknown_inflation_cm: float | None = None,
    unknown_is_blocked: bool | None = None,
    inflation_cm: float | None = None,
) -> RouteCostmap:
    """Speckle-tolerant, clearance-weighted costmap for robo goto (Documentation/plan-archive/GOTO_PATH_PLAN.md
    §1/§3.1).

    Occupied clusters smaller than `speckle_min_cells` (8-connected) do not hard-block: their
    inflated footprint becomes a `speckle_cost` soft penalty instead. Found on the 2026-09-22
    robot1 map: a scatter of isolated single-vote occupied cells sealed the only doorway between
    two rooms that the robot had physically driven through minutes earlier, so A* reported
    no_route and goto fell back to a straight line through the wall. `speckle_min_cells=1`
    restores strict "every occupied cell blocks" behavior.

    Clearance cost ramps linearly from 0 (clearance beyond the inflation margin >= clearance_cm)
    up to `clearance_cost` (right at the inflation edge), centering routes in corridors/doorways
    and leaving room for corner arcs.
    """
    if unknown_is_blocked is None:
        unknown_is_blocked = PLAN_UNKNOWN_IS_BLOCKED
    if inflation_cm is None:
        inflation_cm = PLAN_INFLATION_CM
    if unknown_inflation_cm is None:
        unknown_inflation_cm = inflation_cm

    occupied, _free, unknown = classify_grid(grid)
    eight = np.ones((3, 3), dtype=bool)

    obstacles = _clusters_at_least(occupied, int(speckle_min_cells), eight)
    # "Unknown" for D-16 purposes means NEVER OBSERVED (log-odds exactly 0 -- SimpleMapper starts
    # every cell at 0.0 and any vote moves it). A cell with mixed free/occupied votes (0.45 < p <
    # 0.85) has been seen; on the 2026-09-22 map ~500 such cells sat in and around the doorway
    # the robot had just driven through, and blocking them sealed it just as surely as the
    # speckle did. Mixed-evidence cells get the speckle treatment instead: soft, not hard.
    never_seen = unknown & (np.abs(grid) < _NEVER_SEEN_LOG_ODDS)
    ambiguous = unknown & ~never_seen
    # Same size test for never-observed space: a small cluster of unseen cells inside observed
    # territory is a raycast hole (the doorway on the 2026-09-22 map is peppered with them), not
    # unexplored space. Large unknown regions (outside the house, unmapped rooms) stay hard.
    unknown = _clusters_at_least(never_seen, int(unknown_hole_max_cells) + 1, eight)
    speckle = (occupied & ~obstacles) | ambiguous | (never_seen & ~unknown)

    hard_seed = obstacles | unknown if unknown_is_blocked else obstacles
    inflation_cells = max(0, math.ceil(float(inflation_cm) / float(cell_cm)))
    blocked = _inflate(obstacles, inflation_cells, eight)
    if unknown_is_blocked:
        # Unknown has its OWN inflation knob (GOTO_PLAN_UNKNOWN_INFLATION_CM, default = the full
        # robot radius, same as walls). A thinner margin reopened the 2026-09-22 doorway, whose
        # floor is peppered with unobserved gaps connected to the exterior unknown region -- but
        # the operator's call was to fix that with a better map, not a laxer planner.
        unknown_cells = max(0, math.ceil(float(unknown_inflation_cm) / float(cell_cm)))
        blocked = blocked | _inflate(unknown, unknown_cells, eight)
    soft = _inflate(speckle, inflation_cells, eight) & ~blocked

    cost = np.zeros(grid.shape, dtype=np.float32)
    cost[soft] += float(speckle_cost)
    if hard_seed.any():
        dist_cells = np.asarray(distance_transform_edt(~hard_seed), dtype=np.float64)
        margin_cm = dist_cells * float(cell_cm) - float(inflation_cm)
    else:
        margin_cm = np.full(grid.shape, 1e6)
    if clearance_cm > 0 and clearance_cost > 0:
        ramp = np.clip((float(clearance_cm) - margin_cm) / float(clearance_cm), 0.0, 1.0)
        cost += (float(clearance_cost) * ramp).astype(np.float32)
    cost[blocked] = 0.0  # never entered anyway; keep the array tidy for debugging dumps
    return RouteCostmap(
        blocked=blocked, cost=cost, soft=soft, obstacles=obstacles,
        margin_cm=margin_cm, comfort_cm=float(clearance_cm),
    )


def free_standoff_goal_cell(
    blocked: np.ndarray,
    tag_x_cm: float,
    tag_y_cm: float,
    tag_heading_deg: float,
    min_standoff_cm: float,
    max_standoff_cm: float,
    cell_cm: float,
    origin_col: int,
    origin_row: int,
) -> tuple[int, int] | None:
    """First unblocked cell walking out along the tag's face normal from min to max standoff,
    else the nearest free cell around the nominal (min) standoff within the same radius budget.
    None if neither finds anything.

    Documentation/plan-archive/GOTO_PATH_PLAN.md §1 root cause #1: the nominal PLAN_GOAL_STANDOFF_CM point sits inside
    the inflated wall for most wall-mounted tags (the wall's measured thickness + PLAN_INFLATION_CM
    exceed 30cm), and astar never repairs a blocked goal -- so goto used to report
    goal_in_obstacle for tags 12/14/15 every single time. Walking along the normal keeps the goal
    squarely in front of the tag, which is what the visual final approach wants to start from.
    """
    step_cm = max(1.0, float(cell_cm))
    s = float(min_standoff_cm)
    while s <= float(max_standoff_cm) + 1e-6:
        cx, cy = standoff_goal_cell(tag_x_cm, tag_y_cm, tag_heading_deg, s, cell_cm, origin_col, origin_row)
        if _in_bounds(blocked, cx, cy) and not blocked[cy, cx]:
            return cx, cy
        s += step_cm
    nominal = standoff_goal_cell(
        tag_x_cm, tag_y_cm, tag_heading_deg, min_standoff_cm, cell_cm, origin_col, origin_row,
    )
    radius_cells = max(1, math.ceil((float(max_standoff_cm) - float(min_standoff_cm)) / float(cell_cm)))
    return repair_start_cell(blocked, nominal, radius_cells)


def plan_route(
    route: RouteCostmap,
    start_cell: tuple[int, int],
    goal_cell: tuple[int, int],
    *,
    repair_start_max_cells: int,
) -> PlanResult:
    """robo goto's planner: start repair -> weighted A* -> clearance-aware simplify, all on one
    RouteCostmap (see build_route_costmap). Same PlanResult contract as plan_path; path_cells[0]
    is the (possibly repaired) start cell."""
    sx, sy = start_cell
    if _in_bounds(route.blocked, sx, sy) and route.blocked[sy, sx]:
        repaired = repair_start_cell(route.blocked, start_cell, max(1, int(repair_start_max_cells)))
        if repaired is not None:
            start_cell = repaired
    result = astar(route.blocked, start_cell, goal_cell, cell_cost=route.cost)
    if result.path_cells is None:
        return result
    return PlanResult(
        simplify_path_clearance(route.blocked, route.margin_cm, result.path_cells, comfort_cm=route.comfort_cm),
        None,
    )


def simplify_path_clearance(
    costmap: np.ndarray,
    margin_cm: np.ndarray,
    path_cells: list[tuple[int, int]],
    *,
    comfort_cm: float,
    slack_cm: float = 2.5,
) -> list[tuple[int, int]]:
    """Clearance-aware string pulling for plan_route. A shortcut anchor->i is accepted while it
    is hard-free (line of sight on `costmap`) AND the tightest clearance along it is no worse than
    the tightest clearance along the raw A* stretch it replaces (capped at `comfort_cm`, minus
    `slack_cm`). In open space that just means "stay comfort_cm off the walls"; through a doorway
    it means "no tighter than A* already had to go".

    Why not plain simplify_path: it only checks hard cells, so it pulls a clearance-weighted route
    straight back against the wall. Why not "never cross a soft cell": that forces a staircase
    through any speckled doorway (replaying the 2026-09-22 map: 12 waypoints, several of them
    10cm zig-zags)."""
    if len(path_cells) <= 2:
        return list(path_cells)

    def line_min(a, b):
        return min(float(margin_cm[cy, cx]) for cx, cy in _line_cells(a[0], a[1], b[0], b[1]))

    simplified = [path_cells[0]]
    anchor_idx = 0
    raw_min = float(margin_cm[path_cells[0][1], path_cells[0][0]])
    i = 1
    while i < len(path_cells):
        cx, cy = path_cells[i]
        raw_min = min(raw_min, float(margin_cm[cy, cx]))
        if i - anchor_idx >= 2:
            a, b = path_cells[anchor_idx], path_cells[i]
            need = min(raw_min, float(comfort_cm)) - float(slack_cm)
            if not (_has_line_of_sight(costmap, a, b) and line_min(a, b) >= need):
                simplified.append(path_cells[i - 1])
                anchor_idx = i - 1
                pcx, pcy = path_cells[i - 1]
                raw_min = min(float(margin_cm[pcy, pcx]), float(margin_cm[cy, cx]))
        i += 1
    simplified.append(path_cells[-1])
    return simplified


def line_crosses_obstacle(obstacles: np.ndarray, a: tuple[int, int], b: tuple[int, int]) -> bool:
    """True if the straight cell line a->b touches any `obstacles` cell (out-of-bounds cells are
    ignored). Used to refuse a blind straight-line drive through a known wall."""
    for cx, cy in _line_cells(a[0], a[1], b[0], b[1]):
        if _in_bounds(obstacles, cx, cy) and obstacles[cy, cx]:
            return True
    return False
