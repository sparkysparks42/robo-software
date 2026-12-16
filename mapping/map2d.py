# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations
import json
import math
import os
import time
from dataclasses import dataclass, asdict
from typing import List
from config import (
    MAP_PAN_SIGN,
    MAP_LOG_ODDS_OCCUPIED, MAP_LOG_ODDS_FREE,
    MAP_LOG_ODDS_CLAMP_MAX, MAP_LOG_ODDS_CLAMP_MIN,
    MAP_GROW_CHUNK_CM, MAP_MAX_WIDTH_CM, MAP_MAX_HEIGHT_CM, MAP_RAYCAST_MAX_CM,
    MAP_DIR, MAP_FORMAT_VERSION, MAP_RENDER_EVERY_SEC,
    VL53L5CX_FORWARD_OFFSET_CM, VL53L5CX_LATERAL_OFFSET_CM,
    SWEEP_FREESPACE_CAP_BUFFER_CM, SWEEP_FREESPACE_CAP_SECTOR_DEG,
    LOG_MAPPING_ODOM_EVERY_SEC,
    LOG_MAP_BARRIER_EVENT_EVERY_SEC,
    PERSON_MAP_FILE, PERSON_MAP_OCCLUDER_IGNORE_CM, PERSON_MAP_OCCLUDER_PROB,
    ROBOT_WIDTH_CM,
)

import cv2
import numpy as np

from mapping.evidence import evidence_from_npz
from mapping.mapper_evidence import new_evidence_for_grid, pad_evidence_with_grid
from mapping.landmarks import LandmarkMap, landmark_path, read_landmarks, write_landmarks
from mapping.person_marks import PersonMarks
from mapping.render_map import render_grid_to_image
from robot_logging import get_logger

logger = get_logger("mapping/map2d")


def _p2l(p: float) -> float:
    return math.log(p / (1.0 - p))

_L_OCC = _p2l(MAP_LOG_ODDS_OCCUPIED)   # +1.735 — added on ray hit
_L_FREE = _p2l(MAP_LOG_ODDS_FREE)      # −0.201 — added on ray pass-through
_L_MAX = _p2l(MAP_LOG_ODDS_CLAMP_MAX)  # +3.476 — upper clamp
_L_MIN = _p2l(MAP_LOG_ODDS_CLAMP_MIN)  # −3.476 — lower clamp


@dataclass
class Pose:
    x_cm: float = 0.0
    y_cm: float = 0.0
    theta_deg: float = 0.0  # 0 means facing home tag center direction convention


def integrate_pose(pose: Pose, inches: float, heading_delta_deg: float = 0.0, lateral_inches: float = 0.0) -> Pose:
    """Advance a pose by one odometry delta. Pure -- returns a NEW Pose, mutates nothing.

    Same midpoint-heading integration as SimpleMapper.apply_odometry_delta_inches below, extracted
    so the PARENT process can mirror the pose. Under PROC_MAPPING_PROCESS the real SimpleMapper
    lives in the mapping child and `RemoteMapper` is fire-and-forget (it returns None from
    everything), so the parent has no pose of its own -- and navigation.runtime needs one to tell a
    repeat escape from a new wedge. See MappingWorker.pose.

    ⚠️ This and SimpleMapper.apply_odometry_delta_inches must stay in agreement;
    test_pose_mirror_matches_the_real_mapper pins it. SimpleMapper is deliberately NOT refactored to
    call this -- it also marks the traversed path as free space, and rewriting live motion-adjacent
    code to remove a duplicate would have been the riskier change.
    """
    cm = float(inches) * 2.54
    lat_cm = float(lateral_inches) * 2.54  # toward the robot's left
    heading_delta_deg = float(heading_delta_deg)
    ang = math.radians(pose.theta_deg + (heading_delta_deg / 2.0))
    return Pose(
        pose.x_cm + cm * math.cos(ang) - lat_cm * math.sin(ang),
        pose.y_cm + cm * math.sin(ang) + lat_cm * math.cos(ang),
        pose.theta_deg + heading_delta_deg,
    )


class SimpleMapper:
    def __init__(self, width_cm: int = 600, height_cm: int = 600, cell_cm: int = 10, obstacle_threshold_cm: float = 20.0, robot_diameter_cm: float = 19.05):
        self.width_cm = width_cm
        self.height_cm = height_cm
        self.cell_cm = cell_cm
        self.cols = width_cm // cell_cm
        self.rows = height_cm // cell_cm
        # Remembered so reset_map() can reallocate back to the size this mapper was CONSTRUCTED at
        # (MAP_INITIAL_WIDTH_CM/_HEIGHT_CM in practice), not whatever size ensure_capacity() grew it
        # to before the reset.
        self._initial_cols = self.cols
        self._initial_rows = self.rows
        self.grid = np.zeros((self.rows, self.cols), dtype=np.float32)  # log-odds; 0=unknown, +=occupied, -=free
        # Observation-quality state kept parallel to self.grid -- same shape, grown/reset in lockstep.
        # Separate from occupancy log-odds: see mapping/evidence.py module docstring.
        self.evidence = new_evidence_for_grid(self.grid)
        # Cell coordinates of world (0, 0). Growable-grid origin offset (NAV_MAP_UPGRADE_PLAN.md §4)
        # -- every place that used to assume the origin sits at cols//2/rows//2 now reads this
        # instead, so the grid can grow in any direction without moving anything already on it.
        self.origin_col = self.cols // 2
        self.origin_row = self.rows // 2
        self.pose = Pose()
        self.home_tag_id = 1
        self.home_tag_family = "tag36h11"
        self.last_save_ts = 0.0
        self.obstacle_threshold_cm = obstacle_threshold_cm
        self.robot_diameter_cm = robot_diameter_cm
        self.event_barrier_idx = 0
        self.segment_travel_cm = 0.0
        self.segment_turn_deg = 0.0
        # Floor-sensor hits (cliff/obstacle), drawn as magenta dots and saved in map.npz. One point per
        # map cell (_barrier_cells): a robot parked at a cliff adds two hits per poll, all in one cell.
        self.barrier_points_cm = []
        self._barrier_cells = set()
        # The floor-edge (cliff) subset of those hits, also saved in map.npz. The planner reads treat
        # these cells as blocked (_stamp_floor_hits): the head ToF looks over a drop-off and votes the
        # cells past it free, so the log-odds grid alone forgets a cliff.
        self.edge_points_cm = []
        self._edge_cells = set()
        # The floor-obstacle subset, also saved in map.npz and blocked for planning the same way: the
        # floor sensors see low things (shoes) the head ToF passes over. Keyed by cell so a floor
        # reading that later lands on that cell and sees plain floor removes it (the object moved).
        self.floor_obstacles_cm: dict[tuple[int, int], tuple[float, float]] = {}
        # AprilTag landmarks marked via `robo mark-tag`, keyed by tag_id so a re-mark overwrites
        # rather than accumulating duplicate dots for the same physical tag.
        self.tag_marks: dict[int, dict] = {}
        # goto/explore's current planned-route overlay for the web map (world-frame cm waypoints),
        # set via set_current_path(). Render-only -- never persisted to npz, so it deliberately
        # never marks _dirty_save.
        self.current_path_cm: list[tuple[float, float]] = []
        # People/dogs seen this session (mapping/person_marks.py). Render-only like current_path_cm:
        # never persisted to npz, so changes mark _dirty_render but not _dirty_save.
        self.person_marks = PersonMarks()
        # Temporary household objects seen this session (config.OBJECT_MARK_LABELS), the same rules as people.
        self.object_marks = PersonMarks(kind="object")
        # Object landmarks (mapping/landmarks.py): persisted with the map in MAP_DIR/LANDMARK_FILE.
        self.landmarks = LandmarkMap()
        # Per-label throttle state for the "event floor-*" journal lines. Deliberately NOT cleared by
        # reset_home_pose: it is logging bookkeeping, not map state, and wiping it on every reset
        # would let a burst through each time.
        self._barrier_event_log_ts: dict[str, float] = {}
        self._barrier_event_suppressed: dict[str, int] = {}
        # Dirty-flag skipping (doc §4.1 fix 4): a robot parked/wedged/spinning-in-place used to
        # re-serialize and re-encode an identical map every second. Both start True so the very
        # first save() call after construction still does real work, matching the old
        # always-write behaviour on that first call.
        self._dirty_save = True
        self._dirty_render = True
        self._last_render_ts = 0.0

    def _mark_dirty(self) -> None:
        self._dirty_save = True
        self._dirty_render = True

    def reset_home_pose(self):
        self.pose = Pose(0.0, 0.0, 0.0)
        self.event_barrier_idx = 0
        self.segment_travel_cm = 0.0
        self.segment_turn_deg = 0.0
        self.barrier_points_cm = []
        self._barrier_cells = set()
        self.edge_points_cm = []
        self._edge_cells = set()
        self.floor_obstacles_cm = {}
        self._mark_dirty()

    def set_pose(self, x_cm: float, y_cm: float, theta_deg: float) -> None:
        """Explicitly set the pose to an arbitrary value -- used by relocalization to apply a
        tag-based fix. Unlike reset_home_pose() (which hardcodes the origin), the caller computes
        the pose from a known tag sighting (see mapping/tag_map.py::robot_pose_from_tag_observation)
        and this just applies it. Logs the resulting pose -- the drift instrument
        NAV_MAP_UPGRADE_PLAN.md §5.2 asks for ("log every correction's delta"); the caller logs the
        delta itself, since only it knows the pose this is replacing."""
        self.pose = Pose(float(x_cm), float(y_cm), float(theta_deg))
        self._mark_dirty()
        logger.info("event pose-fix pose_cm=(%.1f,%.1f) theta_deg=%.1f", x_cm, y_cm, theta_deg)

    def reset_map(self):
        # Reallocate back to the size this mapper was constructed at -- NOT just zero the current
        # (possibly grown) grid, or a `--clear` after exploring most of a house would leave a huge
        # empty grid instead of a fresh small one.
        self.cols, self.rows = self._initial_cols, self._initial_rows
        self.grid = np.zeros((self.rows, self.cols), dtype=np.float32)
        self.evidence = new_evidence_for_grid(self.grid)
        self.origin_col = self.cols // 2
        self.origin_row = self.rows // 2
        self.width_cm = self.cols * self.cell_cm
        self.height_cm = self.rows * self.cell_cm
        self.reset_home_pose()
        self.tag_marks = {}
        self.clear_people()
        self.landmarks.clear()
        self._mark_dirty()
        logger.info("map reset to initial size %sx%s cells", self.cols, self.rows)
        logger.info("map reset")

    def ensure_capacity(self, x_cm: float, y_cm: float, margin_cm: float = 0.0) -> None:
        """Grow the grid so the cell range covering (x_cm, y_cm) +/- margin_cm is in bounds.

        Called once per write, from the point about to be written -- never mid-raster (doc §4:
        "grow from the pose, not per-write"). Grows by MAP_GROW_CHUNK_CM at a time in whichever
        direction(s) are short, clamped at MAP_MAX_WIDTH_CM/_HEIGHT_CM with a loud log on clip --
        this also fixes the previous silent out-of-bounds drop (_in_bounds used to just return
        False with nothing logged at all).
        """
        margin_cm = max(0.0, float(margin_cm))
        lo_x, hi_x = x_cm - margin_cm, x_cm + margin_cm
        lo_y, hi_y = y_cm - margin_cm, y_cm + margin_cm

        min_col = self.origin_col + math.floor(lo_x / self.cell_cm)
        max_col = self.origin_col + math.ceil(hi_x / self.cell_cm)
        # y is inverted (row increases as world y decreases) -- same convention as _world_to_cell.
        min_row = self.origin_row - math.ceil(hi_y / self.cell_cm)
        max_row = self.origin_row - math.floor(lo_y / self.cell_cm)

        chunk = max(1, int(round(MAP_GROW_CHUNK_CM / self.cell_cm)))

        def chunks_for(overshoot: float) -> int:
            overshoot = int(overshoot)
            return 0 if overshoot <= 0 else chunk * -(-overshoot // chunk)  # ceil division

        pad_left = chunks_for(-min_col)
        pad_right = chunks_for(max_col - self.cols + 1)
        pad_top = chunks_for(-min_row)
        pad_bottom = chunks_for(max_row - self.rows + 1)

        if not (pad_left or pad_right or pad_top or pad_bottom):
            return

        max_cols = max(1, int(MAP_MAX_WIDTH_CM // self.cell_cm))
        max_rows = max(1, int(MAP_MAX_HEIGHT_CM // self.cell_cm))
        wanted_cols = self.cols + pad_left + pad_right
        wanted_rows = self.rows + pad_top + pad_bottom

        if wanted_cols > max_cols:
            over = wanted_cols - max_cols
            cut_right = min(pad_right, over)
            pad_right -= cut_right
            over -= cut_right
            pad_left = max(0, pad_left - over)
            logger.warning(
                "map growth clipped: wanted cols=%s, capped at MAP_MAX_WIDTH_CM=%s (%s cells)",
                wanted_cols, MAP_MAX_WIDTH_CM, max_cols,
            )
        if wanted_rows > max_rows:
            over = wanted_rows - max_rows
            cut_bottom = min(pad_bottom, over)
            pad_bottom -= cut_bottom
            over -= cut_bottom
            pad_top = max(0, pad_top - over)
            logger.warning(
                "map growth clipped: wanted rows=%s, capped at MAP_MAX_HEIGHT_CM=%s (%s cells)",
                wanted_rows, MAP_MAX_HEIGHT_CM, max_rows,
            )

        if not (pad_left or pad_right or pad_top or pad_bottom):
            return

        self.grid = np.pad(self.grid, ((pad_top, pad_bottom), (pad_left, pad_right)), mode="constant", constant_values=0.0)
        pad_evidence_with_grid(
            self.evidence,
            pad_top=pad_top, pad_bottom=pad_bottom, pad_left=pad_left, pad_right=pad_right,
            expected_shape=self.grid.shape,
        )
        self.origin_col += pad_left
        self.origin_row += pad_top
        self.cols += pad_left + pad_right
        self.rows += pad_top + pad_bottom
        self.width_cm = self.cols * self.cell_cm
        self.height_cm = self.rows * self.cell_cm
        logger.info(
            "map grew to %sx%s cells (%scm x %scm) pad=(l=%s r=%s t=%s b=%s)",
            self.cols, self.rows, self.width_cm, self.height_cm, pad_left, pad_right, pad_top, pad_bottom,
        )
        self._mark_dirty()

    def _world_to_cell(self, x_cm: float, y_cm: float):
        cx = int(round(self.origin_col + x_cm / self.cell_cm))
        cy = int(round(self.origin_row - y_cm / self.cell_cm))
        return cx, cy

    def _in_bounds(self, cx: int, cy: int):
        return 0 <= cx < self.cols and 0 <= cy < self.rows

    def mark_point(self, x_cm: float, y_cm: float, obstacle: bool, record_evidence: bool = False):
        """`record_evidence` defaults False because apply_odometry_delta_inches() is this method's
        highest-frequency caller and only marks the traversed path for rendering -- not a sensor
        observation. mark_ahead_obstacle() (a real proximity-sensor hit) opts in explicitly."""
        self.ensure_capacity(x_cm, y_cm, margin_cm=0.0)
        cx, cy = self._world_to_cell(x_cm, y_cm)
        if not self._in_bounds(cx, cy):
            return
        self.grid[cy, cx] = float(np.clip(self.grid[cy, cx] + (_L_OCC if obstacle else _L_FREE), _L_MIN, _L_MAX))
        self._mark_dirty()
        if record_evidence:
            self.evidence.observe_cell(cy, cx)

    @staticmethod
    def _free_ray_cells(sx_grid: float, sy_grid: float, fx_grid: float, fy_grid: float):
        """Cells a free-space ray passes through, as (rows, cols) arrays -- EXCLUDING the start and
        end cell, matching the old Python DDA's `range(1, n)` exclusion exactly (the caller marks
        the endpoint separately, with its own occupied/free vote).

        This is the SAME interpolate-and-round algorithm the old per-cell Python loop ran (same
        `n = max(abs(dx), abs(dy))` step count, same `t = i/n` samples, same round-to-nearest, same
        skip-a-repeated-cell dedup) -- just computed as one batch of numpy array ops instead of a
        Python loop, which is where the actual CPU cost was (doc §4.1 B3 measured that loop at
        761ms for a single hazard sweep, the single largest CPU item in the whole mapping
        pipeline). A first pass tried cv2.line's Bresenham raster instead -- faster still, but its
        pixel choices don't always agree with this algorithm's at shallow angles (confirmed by the
        equivalence test below), which would have silently reweighted the log-odds free-space vote
        at those cells. Keeping the exact same math, just vectorized, avoids that risk entirely.
        """
        dx, dy = fx_grid - sx_grid, fy_grid - sy_grid
        n = int(max(abs(dx), abs(dy)))
        if n <= 1:
            return np.empty(0, dtype=np.int64), np.empty(0, dtype=np.int64)
        t = np.arange(1, n, dtype=np.float64) / n
        cx = np.round(sx_grid + t * dx).astype(np.int64)
        cy = np.round(sy_grid + t * dy).astype(np.int64)
        keep = np.ones(cx.shape, dtype=bool)
        keep[1:] = (cx[1:] != cx[:-1]) | (cy[1:] != cy[:-1])
        return cy[keep], cx[keep]

    def raycast_mark(
        self, distance_cm: float, global_angle_deg: float, hit_obstacle: bool = False,
        start_x_cm: float | None = None, start_y_cm: float | None = None, max_free_cm: float | None = None,
        evidence_sink: list[tuple[np.ndarray, np.ndarray]] | None = None,
    ):
        """Free-ray cells and the obstacle/free endpoint are both legitimate sensor observations
        (Documentation/plan-archive/EXPLORE_MAP_REFRESH_PLAN.md "Observation evidence"). By default this ray records its own evidence immediately.

        Pass `evidence_sink` (a list this method appends (rows, cols) tuples to) when the caller is
        about to make several raycast_mark() calls that belong to ONE sensor update -- e.g. the 8x8
        point cloud's 64 rays, which commonly cross the same map cells. Recording each ray's
        evidence independently would let overlapping rays inflate a cell's confidence just because
        the sensor has many pixels; the caller instead flushes the accumulated cells through a
        single evidence.observe_cells() call so cross-ray overlap is de-duplicated once, not per ray.
        """
        if distance_cm <= 0:
            return
        max_cm = min(distance_cm, MAP_RAYCAST_MAX_CM)
        ang = math.radians(global_angle_deg)
        x0 = self.pose.x_cm if start_x_cm is None else float(start_x_cm)
        y0 = self.pose.y_cm if start_y_cm is None else float(start_y_cm)

        # Obstacle vote always lands at the actual endpoint.
        xh = x0 + max_cm * math.cos(ang)
        yh = y0 + max_cm * math.sin(ang)

        # Free-space DDA endpoint: capped at max_free_cm when provided.
        # Cells between the cap and the obstacle remain unknown rather than being
        # incorrectly voted free when a closer obstacle was detected at this pan step.
        free_cm = max_cm if max_free_cm is None else min(max_cm, max(0.0, float(max_free_cm)))
        xf = x0 + free_cm * math.cos(ang)
        yf = y0 + free_cm * math.sin(ang)

        # Grow once, from the ray's start point with a margin covering its full reach -- never
        # mid-raster. MAP_RAYCAST_MAX_CM already bounds how far xh/yh can be from x0/y0.
        self.ensure_capacity(x0, y0, margin_cm=MAP_RAYCAST_MAX_CM)

        # Grid-space traversal — visit every cell the free-space ray passes through.
        sx_grid = self.origin_col + x0 / self.cell_cm
        sy_grid = self.origin_row - y0 / self.cell_cm
        fx_grid = self.origin_col + xf / self.cell_cm
        fy_grid = self.origin_row - yf / self.cell_cm
        ex_grid = self.origin_col + xh / self.cell_cm
        ey_grid = self.origin_row - yh / self.cell_cm

        ys, xs = self._free_ray_cells(sx_grid, sy_grid, fx_grid, fy_grid)
        if ys.size:
            in_bounds = (xs >= 0) & (xs < self.cols) & (ys >= 0) & (ys < self.rows)
            ys, xs = ys[in_bounds], xs[in_bounds]
            if ys.size:
                self.grid[ys, xs] = np.clip(self.grid[ys, xs] + _L_FREE, _L_MIN, _L_MAX)
                self._mark_dirty()
                if evidence_sink is not None:
                    evidence_sink.append((ys, xs))
                else:
                    self.evidence.observe_cells(ys, xs)

        exc = int(round(ex_grid))
        eyc = int(round(ey_grid))
        if self._in_bounds(exc, eyc):
            delta = _L_OCC if hit_obstacle else _L_FREE
            self.grid[eyc, exc] = float(np.clip(self.grid[eyc, exc] + delta, _L_MIN, _L_MAX))
            if evidence_sink is not None:
                evidence_sink.append((np.array([eyc], dtype=np.int64), np.array([exc], dtype=np.int64)))
            else:
                self.evidence.observe_cell(eyc, exc)
            self._mark_dirty()

    def update_from_scan(self, distance_cm: float, pan_deg: float, pan_center_deg: float = 90.0):
        rel = pan_deg - pan_center_deg
        global_angle = self.pose.theta_deg + (MAP_PAN_SIGN * rel)

        # Use same near-boundary rule as motion logic (OBJECT_NEAR style):
        # only treat readings <= obstacle_threshold_cm as obstacles.
        hit = (distance_cm > 0) and (distance_cm <= self.obstacle_threshold_cm)
        # For non-hit readings (e.g., floor baseline ~25cm), mark free ray only.
        self.raycast_mark(distance_cm, global_angle, hit_obstacle=hit)

    def get_occupancy_grid(self) -> np.ndarray:
        """Return a float32 array of occupancy probabilities in [0, 1]. 0.5 = unknown."""
        return (1.0 / (1.0 + np.exp(-self.grid))).astype(np.float32)

    def update_from_point_cloud(self, points: list[dict], robot_pose: Pose | None = None) -> None:
        """
        Raycast each sweep point into the map using log-odds updates.
        Points are dicts with x_cm/y_cm in robot frame (from mapping/sweep.py).
        Marks cells free along each ray and occupied at the endpoint.

        Per-bearing-sector free-space capping: rays are bucketed by their
        map-frame bearing into SWEEP_FREESPACE_CAP_SECTOR_DEG-wide sectors.
        Each ray's free-space votes are capped at (nearest_hit_in_sector -
        SWEEP_FREESPACE_CAP_BUFFER_CM). This prevents a ray that clears a
        nearby object from voting free behind it, while allowing rays aimed
        at genuinely open space in other directions to vote free freely.

        Points tagged `"floor": True` (SWEEP_FLOOR_RAYS_FREE) are free-only
        rays: free all the way to the floor hit, no occupied endpoint, and
        they never set a sector's cap (the floor is not an obstacle).
        """
        pose = robot_pose if robot_pose is not None else self.pose
        theta = math.radians(pose.theta_deg)
        cos_t = math.cos(theta)
        sin_t = math.sin(theta)

        # Sensor origin in map frame (sensor is offset from robot center).
        sensor_x = pose.x_cm + VL53L5CX_FORWARD_OFFSET_CM * cos_t - VL53L5CX_LATERAL_OFFSET_CM * sin_t
        sensor_y = pose.y_cm + VL53L5CX_FORWARD_OFFSET_CM * sin_t + VL53L5CX_LATERAL_OFFSET_CM * cos_t

        # Pre-compute map-frame ray data and build per-bearing-sector min range.
        # Bucket key = round(angle_deg / sector_deg) — each bucket covers ±(sector/2)°.
        # Cap for each ray uses the minimum of its own bucket and immediate neighbors,
        # giving an effective ±sector_deg angular neighborhood.
        sector = SWEEP_FREESPACE_CAP_SECTOR_DEG
        ray_data: list[tuple[int, float, float, bool]] = []
        sector_min: dict[int, float] = {}

        for pt in points:
            px, py = pt["x_cm"], pt["y_cm"]
            ex = pose.x_cm + px * cos_t - py * sin_t
            ey = pose.y_cm + px * sin_t + py * cos_t
            dx, dy = ex - sensor_x, ey - sensor_y
            dist = math.sqrt(dx * dx + dy * dy)
            if dist <= 0:
                continue
            angle_deg = math.degrees(math.atan2(dy, dx))
            bucket = int(round(angle_deg / sector))
            is_floor = bool(pt.get("floor"))
            ray_data.append((bucket, dist, angle_deg, is_floor))
            if not is_floor and (bucket not in sector_min or dist < sector_min[bucket]):
                sector_min[bucket] = dist

        # One 8x8 update is many rays that commonly cross the same cells -- accumulate them and
        # flush through a single evidence.observe_cells() call so overlap is de-duplicated across
        # the WHOLE update, not just within one ray (see raycast_mark()'s evidence_sink docstring).
        evidence_sink: list[tuple[np.ndarray, np.ndarray]] = []
        for bucket, dist, angle_deg, is_floor in ray_data:
            near_min = min(
                sector_min.get(bucket - 1, float("inf")),
                sector_min.get(bucket,     float("inf")),
                sector_min.get(bucket + 1, float("inf")),
            )
            if near_min < float("inf"):
                max_free_cm: float | None = max(0.0, near_min - SWEEP_FREESPACE_CAP_BUFFER_CM)
            else:
                max_free_cm = None
            if is_floor and max_free_cm is not None and max_free_cm < dist:
                # A real hit sits nearer in this sector: stop short of it, and do not let the
                # free-vote endpoint (raycast_mark always votes its endpoint) land past the cap.
                dist = max_free_cm
            self.raycast_mark(
                dist, angle_deg, hit_obstacle=not is_floor, start_x_cm=sensor_x, start_y_cm=sensor_y,
                max_free_cm=max_free_cm, evidence_sink=evidence_sink,
            )

        if evidence_sink:
            rows = np.concatenate([r for r, _c in evidence_sink])
            cols = np.concatenate([c for _r, c in evidence_sink])
            self.evidence.observe_cells(rows, cols)

    def sensor_world_pose(self, forward_cm: float, lateral_cm: float, pose: Pose | None = None):
        pose = pose if pose is not None else self.pose
        theta = math.radians(pose.theta_deg)
        x = pose.x_cm + (float(forward_cm) * math.cos(theta)) - (float(lateral_cm) * math.sin(theta))
        y = pose.y_cm + (float(forward_cm) * math.sin(theta)) + (float(lateral_cm) * math.cos(theta))
        return x, y

    def update_from_floor_sensor(self, distance_cm: float, sensor_forward_cm: float, sensor_lateral_cm: float, pitch_down_deg: float = 45.0, sensor_yaw_deg: float = 0.0, hit_edge: bool = False, hit_obstacle: bool = False, max_distance_cm: float | None = None, sensor_name: str | None = None, robot_pose: Pose | None = None):
        pose = robot_pose if robot_pose is not None else self.pose
        measured_cm = float(distance_cm)
        if max_distance_cm is not None and max_distance_cm > 0.0:
            measured_cm = min(measured_cm, float(max_distance_cm))
        if measured_cm <= 0.0:
            return
        horizontal_cm = measured_cm * math.cos(math.radians(float(pitch_down_deg)))
        if horizontal_cm <= 0.0:
            return
        start_x_cm, start_y_cm = self.sensor_world_pose(sensor_forward_cm, sensor_lateral_cm, pose=pose)
        global_angle_deg = pose.theta_deg + float(sensor_yaw_deg)
        hit_any = bool(hit_edge or hit_obstacle)
        self.raycast_mark(horizontal_cm, global_angle_deg, hit_obstacle=hit_any, start_x_cm=start_x_cm, start_y_cm=start_y_cm)
        end_x_cm = start_x_cm + horizontal_cm * math.cos(math.radians(global_angle_deg))
        end_y_cm = start_y_cm + horizontal_cm * math.sin(math.radians(global_angle_deg))
        if not hit_any:
            key = self._point_key(end_x_cm, end_y_cm)
            if self.floor_obstacles_cm.pop(key, None) is not None:
                self._barrier_cells.discard(key)
                self.barrier_points_cm = [p for p in self.barrier_points_cm if self._point_key(*p) != key]
                self._mark_dirty()
        if hit_any:
            self._add_barrier_point(end_x_cm, end_y_cm)
            if hit_edge:
                self._add_edge_point(end_x_cm, end_y_cm)
            else:
                self.floor_obstacles_cm.setdefault(self._point_key(end_x_cm, end_y_cm), (end_x_cm, end_y_cm))
            self.event_barrier_idx += 1
            self._mark_dirty()
            label = 'floor-edge' if hit_edge else 'floor-obstacle'
            if self._should_log_barrier_event(label):
                logger.info(
                    "event %s idx=%s sensor=%s sensor_pose_cm=(%.1f,%.1f) hit_cm=%.1f pose_cm=(%.1f,%.1f) theta_deg=%.1f suppressed=%s",
                    label,
                    self.event_barrier_idx,
                    sensor_name or 'floor',
                    start_x_cm,
                    start_y_cm,
                    horizontal_cm,
                    pose.x_cm,
                    pose.y_cm,
                    pose.theta_deg,
                    self._barrier_event_suppressed.pop(label, 0),
                )

    def _point_key(self, x_cm: float, y_cm: float) -> tuple[int, int]:
        """The per-cell key the floor-sensor point lists dedupe on."""
        return (int(math.floor(x_cm / self.cell_cm)), int(math.floor(y_cm / self.cell_cm)))

    def _add_barrier_point(self, x_cm: float, y_cm: float) -> None:
        """Record a floor-sensor hit for the map's magenta dots, once per cell."""
        cell = self._point_key(x_cm, y_cm)
        if cell in self._barrier_cells:
            return
        self._barrier_cells.add(cell)
        self.barrier_points_cm.append((float(x_cm), float(y_cm)))

    def _add_edge_point(self, x_cm: float, y_cm: float) -> None:
        """Record a floor-edge hit for planning (_stamp_floor_hits), once per cell."""
        cell = self._point_key(x_cm, y_cm)
        if cell in self._edge_cells:
            return
        self._edge_cells.add(cell)
        self.edge_points_cm.append((float(x_cm), float(y_cm)))

    def _should_log_barrier_event(self, label: str) -> bool:
        """Rate-limit the "event floor-*" journal lines, per label, counting what it drops.

        These fire once per floor sensor per mapping poll, so robo parked facing a wall emits them
        at ~2x the proximity rate indefinitely. Only the PRINT is throttled -- the barrier point and
        event_barrier_idx are unaffected, so the map and the sequence numbering are unchanged and
        the gap in idx= plus the suppressed= field say exactly how much was dropped. Per label
        because floor-edge is the less recoverable hazard and must never queue behind floor-obstacle
        spam. Keeps AGENTS.md's rule that noisy logs get throttled, not deleted.
        """
        every_sec = float(LOG_MAP_BARRIER_EVENT_EVERY_SEC)
        if every_sec <= 0.0:
            return True
        now = time.monotonic()
        last = self._barrier_event_log_ts.get(label)
        if last is not None and (now - last) < every_sec:
            self._barrier_event_suppressed[label] = self._barrier_event_suppressed.get(label, 0) + 1
            return False
        self._barrier_event_log_ts[label] = now
        return True

    def apply_travel_inches(self, inches: float):
        self.apply_odometry_delta_inches(inches=inches, heading_delta_deg=0.0)

    def mark_traversed_path(self, x0_cm: float, y0_cm: float, theta_mid_deg: float, inches: float) -> None:
        """Mark the chassis footprint along the straight path from (x0, y0) along theta_mid for `inches`
        as free: the tracks drove over it. The band is the robot's width less half a cell each side, so a
        cell the track edge only clips is left alone. Each cell gets one ordinary free vote per call --
        not forced free -- because odometry from tracks spinning against a wall would otherwise carve the
        wall out."""
        cm = inches * 2.54
        ang = math.radians(theta_mid_deg)
        dist = abs(cm)
        direction = 1.0 if cm >= 0 else -1.0
        step = max(1.0, float(self.cell_cm)) / 2.0
        half_width = max(0.0, float(ROBOT_WIDTH_CM) / 2.0 - float(self.cell_cm) / 2.0)
        lateral = np.arange(-half_width, half_width + 1e-6, step) if half_width > 0.0 else np.zeros(1)
        cos_a, sin_a = math.cos(ang), math.sin(ang)
        points = []
        for d in np.arange(step, dist + step, step):
            dd = min(d, dist) * direction
            for lat in lateral:
                points.append((x0_cm + dd * cos_a - lat * sin_a, y0_cm + dd * sin_a + lat * cos_a))
        # Grow first: growing moves the origin, so cells must be computed after every growth.
        for x, y in points:
            self.ensure_capacity(x, y, margin_cm=0.0)
        cells = {self._world_to_cell(x, y) for x, y in points}
        for cx, cy in cells:
            if self._in_bounds(cx, cy):
                self.grid[cy, cx] = float(np.clip(self.grid[cy, cx] + _L_FREE, _L_MIN, _L_MAX))
        if cells:
            self._mark_dirty()

    def apply_odometry_delta_inches(
        self, inches: float, heading_delta_deg: float = 0.0, mark_path: bool = True, lateral_inches: float = 0.0,
    ):
        """Move the pose `inches` along the midpoint heading and `lateral_inches` to its left (sideways slip that
        optical flow measures; 0 from the encoders), then turn it by `heading_delta_deg`."""
        cm = inches * 2.54
        lat_cm = float(lateral_inches) * 2.54
        heading_delta_deg = float(heading_delta_deg)

        # Move using midpoint heading so small turns during travel do not smear the map as badly.
        x0, y0 = self.pose.x_cm, self.pose.y_cm
        theta0_deg = self.pose.theta_deg
        theta_mid_deg = theta0_deg + (heading_delta_deg / 2.0)
        ang = math.radians(theta_mid_deg)

        if mark_path:
            self.mark_traversed_path(x0, y0, theta_mid_deg, inches)

        self.pose.x_cm = x0 + cm * math.cos(ang) - lat_cm * math.sin(ang)
        self.pose.y_cm = y0 + cm * math.sin(ang) + lat_cm * math.cos(ang)
        self.pose.theta_deg = theta0_deg + heading_delta_deg
        self.segment_travel_cm += math.hypot(cm, lat_cm)
        if abs(heading_delta_deg) > 0.0:
            self.segment_turn_deg += abs(heading_delta_deg)
        self._mark_dirty()
        _odom_log_now = time.monotonic()
        if _odom_log_now - getattr(self, "_last_odom_log_ts", 0.0) >= LOG_MAPPING_ODOM_EVERY_SEC:
            self._last_odom_log_ts = _odom_log_now
            logger.info(
                "event odom travel_cm=%.2f heading_delta_deg=%.2f pose_cm=(%.1f,%.1f) theta_deg=%.1f segment_travel_cm=%.2f segment_turn_deg=%.1f",
                cm, heading_delta_deg, self.pose.x_cm, self.pose.y_cm, self.pose.theta_deg, self.segment_travel_cm, self.segment_turn_deg
            )

    def apply_spin_deg(self, degrees: float):
        self.pose.theta_deg += degrees
        self.segment_turn_deg += abs(degrees)
        self._mark_dirty()
        logger.info("event turn delta_deg=%.1f segment_turn_deg=%.1f theta_deg=%.1f", degrees, self.segment_turn_deg, self.pose.theta_deg)


    def mark_ahead_obstacle(self, distance_cm: float):
        if distance_cm <= 0:
            return
        ang = math.radians(self.pose.theta_deg)
        xh = self.pose.x_cm + distance_cm * math.cos(ang)
        yh = self.pose.y_cm + distance_cm * math.sin(ang)
        self.mark_point(xh, yh, obstacle=True, record_evidence=True)
        self._add_barrier_point(xh, yh)
        self.event_barrier_idx += 1
        self._mark_dirty()
        logger.info(
            "event barrier idx=%s distance_cm=%.1f segment_travel_cm=%.1f segment_turn_deg=%.1f pose_cm=(%.1f,%.1f) theta_deg=%.1f",
            self.event_barrier_idx, distance_cm, self.segment_travel_cm, self.segment_turn_deg, self.pose.x_cm, self.pose.y_cm, self.pose.theta_deg
        )
        self.segment_travel_cm = 0.0
        self.segment_turn_deg = 0.0

    def set_current_path(self, path_cm) -> None:
        """Set (or clear, with an empty/None list) the planned-route overlay drawn on the web
        map -- `robo goto`'s remaining A*/direct-approach waypoints, world-frame cm. Purely a
        render concern (mapping.render_map.render_grid_to_image already draws whatever is passed
        as path_world_cm -- this is the first caller to actually populate it), so this never marks
        _dirty_save.

        Renders IMMEDIATELY rather than just marking _dirty_render and leaving it to save()'s
        usual throttle (2026-09-17, operator finding: a goto trip shorter than
        MAP_RENDER_EVERY_SEC -- common; most trips are a handful of short segments -- never
        produced a single render with the path visible, since save()'s throttle is tuned for a
        map that "changes slowly" while scanning, not for an overlay that needs to be visible for
        the whole, often brief, drive it depicts. Updates the same _dirty_render/_last_render_ts
        bookkeeping save() itself uses, so this doesn't ALSO force a redundant immediate render on
        the next unrelated save() call."""
        self.current_path_cm = list(path_cm) if path_cm else []
        self.render()
        self._dirty_render = False
        self._last_render_ts = time.monotonic()

    def add_tag_mark(
        self, tag_id: int, x_cm: float, y_cm: float, theta_deg: float, quality: float | None = None,
    ):
        """Record/update an AprilTag's map-frame position, keyed by tag_id.

        `quality` (2026-09-14, mapping.tag_map.tag_observation_quality -- higher is better) makes
        this "replace if BETTER" rather than always-overwrite: called with `quality=None` (the
        manual `robo mark-tag` path, robotmain.py's OWW_COMMAND_MARK_TAG handler), a mark always
        wins -- an operator standing in front of the tag is a deliberate, trusted correction. Called with
        a real `quality` (the auto-mark path, behaviors/localize.py::auto_mark_visible_tags,
        called every tick a tag is in view -- not first-sighting-only any more), a mark only wins
        if `tag_id` has no stored mark yet, or the stored one also came with a quality and this
        one beats it. A quality-less existing mark (e.g. from a manual mark, or a map saved before
        this field existed) is treated as unbeatable by an auto-mark -- consistent with manual
        marks being a trusted, deliberate override that auto-marking should never silently undo.

        2026-09-14 field finding this replaces (AGENTS.md's AprilTag map-marking section): a tag
        glimpsed once at a steep angle used to lock in its position for the rest of the session,
        including any later, better-conditioned sighting of the same tag.
        """
        tag_id = int(tag_id)
        if quality is not None:
            existing = self.tag_marks.get(tag_id)
            if existing is not None:
                existing_quality = existing.get("quality")
                if existing_quality is None or quality <= existing_quality:
                    return
        self.tag_marks[tag_id] = {
            "tag_id": tag_id,
            "x_cm": float(x_cm),
            "y_cm": float(y_cm),
            "theta_deg": float(theta_deg),
            "quality": None if quality is None else float(quality),
            "ts": time.time(),
        }
        self._mark_dirty()
        logger.info(
            "event tag-mark tag_id=%s pose_cm=(%.1f,%.1f) theta_deg=%.1f quality=%s",
            tag_id, x_cm, y_cm, theta_deg, quality
        )

    def observe_people(self, obs: dict) -> None:
        """One person-detector frame from the parent's PersonMapWatcher (mapping/person_map.py): add,
        move or clear person/dog marks. See mapping/person_marks.py for the observation shape."""
        if self.person_marks.update(obs, self._view_blocked):
            self._dirty_render = True
            self._write_people_file()

    def observe_objects(self, obs: dict) -> None:
        """One detector frame's temporary-object sightings (mapping/person_map.py): add, move or clear object marks,
        like observe_people."""
        if self.object_marks.update(obs, self._view_blocked):
            self._dirty_render = True
            self._write_people_file()

    def observe_landmarks(self, obs: dict) -> None:
        """Landmark sightings from the parent's watcher (mapping/person_map.py), made on a trusted pose."""
        if self.landmarks.update(obs):
            self._mark_dirty()

    def clear_people(self) -> None:
        """Drop every person/dog mark and temporary-object mark (`robo people --clear`, map reset/load)."""
        if self.person_marks.clear():
            logger.info("event person-mark clear-all")
            self._dirty_render = True
        if self.object_marks.clear():
            logger.info("event object-mark clear-all")
            self._dirty_render = True
        self._write_people_file()

    def _view_blocked(self, x0_cm: float, y0_cm: float, x1_cm: float, y1_cm: float) -> bool:
        """Does an occupied cell sit on the line of sight from (x0, y0) to a mark at (x1, y1)? Cells
        within PERSON_MAP_OCCLUDER_IGNORE_CM of the mark don't count: the 8x8 and floor sensors map a
        person standing still as an obstacle, which would otherwise hide every mark from itself."""
        dist = math.hypot(x1_cm - x0_cm, y1_cm - y0_cm)
        reach = dist - float(PERSON_MAP_OCCLUDER_IGNORE_CM)
        if reach <= 0.0:
            return False
        f = reach / dist
        sx = self.origin_col + x0_cm / self.cell_cm
        sy = self.origin_row - y0_cm / self.cell_cm
        ex = self.origin_col + (x0_cm + f * (x1_cm - x0_cm)) / self.cell_cm
        ey = self.origin_row - (y0_cm + f * (y1_cm - y0_cm)) / self.cell_cm
        rows, cols = self._free_ray_cells(sx, sy, ex, ey)
        inside = (rows >= 0) & (rows < self.rows) & (cols >= 0) & (cols < self.cols)
        if not inside.any():
            return False
        return bool((self.grid[rows[inside], cols[inside]] > _p2l(PERSON_MAP_OCCLUDER_PROB)).any())

    def _write_people_file(self) -> None:
        """maps/people.json for `robo people` (the parent cannot read this process's state back).
        Atomic, like the PNG: the CLI may read it at any moment."""
        try:
            out_dir = os.path.dirname(PERSON_MAP_FILE)
            if out_dir:
                os.makedirs(out_dir, exist_ok=True)
            tmp = PERSON_MAP_FILE + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump({"ts": time.time(), "marks": self.person_marks.to_list(),
                           "objects": self.object_marks.to_list()}, f)
            os.replace(tmp, PERSON_MAP_FILE)
        except OSError:
            logger.warning("could not write %s", PERSON_MAP_FILE, exc_info=True)

    def to_json(self):
        return {
            "meta": {
                "width_cm": self.width_cm,
                "height_cm": self.height_cm,
                "cell_cm": self.cell_cm,
                "origin_col": self.origin_col,
                "origin_row": self.origin_row,
                "home_tag_id": self.home_tag_id,
                "home_tag_family": self.home_tag_family,
                "timestamp": int(time.time()),
                "grid_format": "log_odds",
                "format_version": MAP_FORMAT_VERSION,
            },
            "pose": asdict(self.pose),
            "barriers": [{"x_cm": x, "y_cm": y} for (x, y) in self.barrier_points_cm],
            "tags": list(self.tag_marks.values()),
            "grid": np.round(self.grid, 3).tolist(),
        }

    def export_json(self, out_path: str = "maps/latest_map.json") -> None:
        """Write today's single-file JSON shape, for tools/ compatibility. Explicit call only --
        never on the hot save() path. This is the 204.6ms-at-cap json.dump doc §4.1 measured and
        moved off the hot path (see save_npz/save below)."""
        out_dir = os.path.dirname(out_path)
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
        with open(out_path, "w") as f:
            json.dump(self.to_json(), f)

    def save_npz(self, out_dir: str | None = None) -> None:
        """Persist the grid, origin, pose, tags and floor-sensor hits to <out_dir>/map.npz, atomically.

        Uncompressed np.savez, deliberately NOT savez_compressed -- doc §4.1 measured
        savez_compressed at 106ms vs 4.5ms for this size, a 24x penalty to shrink a 640KB file that
        is not worth the trade. Writes to a .tmp file then os.replace()s it into place, so a reader
        can never observe a partially-written file. Also writes a sibling meta.json, explicitly
        NON-AUTHORITATIVE (human debugging only -- map.npz is the real state).
        """
        out_dir = out_dir or MAP_DIR
        os.makedirs(out_dir, exist_ok=True)
        tag_ids = list(self.tag_marks.keys())
        tag_x = [self.tag_marks[i]["x_cm"] for i in tag_ids]
        tag_y = [self.tag_marks[i]["y_cm"] for i in tag_ids]
        tag_theta = [self.tag_marks[i]["theta_deg"] for i in tag_ids]
        tag_ts = [self.tag_marks[i]["ts"] for i in tag_ids]
        # NaN stands in for "no quality" (a manual `robo mark-tag`, or a mark made before this
        # field existed) -- np.savez has no native None, and NaN round-trips through float64
        # cleanly and is easy to test for on load (see `load()`/`read_persisted_tag_marks` below).
        tag_quality = [
            self.tag_marks[i].get("quality") if self.tag_marks[i].get("quality") is not None else float("nan")
            for i in tag_ids
        ]

        npz_path = os.path.join(out_dir, "map.npz")
        tmp_path = npz_path + ".tmp"
        # Pass an open file handle rather than a path string -- np.savez appends ".npz" to a bare
        # path that doesn't already end with it, which a ".tmp" path does not, and that would land
        # the write at "map.npz.tmp.npz" instead of the intended tmp file.
        with open(tmp_path, "wb") as f:
            np.savez(
                f,
                format_version=np.int64(MAP_FORMAT_VERSION),
                grid=self.grid,
                evidence_count=self.evidence.count,
                evidence_last_seen_s=self.evidence.last_seen_s,
                origin_col=np.int64(self.origin_col),
                origin_row=np.int64(self.origin_row),
                cell_cm=np.float64(self.cell_cm),
                pose_x_cm=np.float64(self.pose.x_cm),
                pose_y_cm=np.float64(self.pose.y_cm),
                pose_theta_deg=np.float64(self.pose.theta_deg),
                tag_ids=np.array(tag_ids, dtype=np.int64),
                tag_x_cm=np.array(tag_x, dtype=np.float64),
                tag_y_cm=np.array(tag_y, dtype=np.float64),
                tag_theta_deg=np.array(tag_theta, dtype=np.float64),
                tag_ts=np.array(tag_ts, dtype=np.float64),
                tag_quality=np.array(tag_quality, dtype=np.float64),
                barrier_x_cm=np.array([p[0] for p in self.barrier_points_cm], dtype=np.float64),
                barrier_y_cm=np.array([p[1] for p in self.barrier_points_cm], dtype=np.float64),
                edge_x_cm=np.array([p[0] for p in self.edge_points_cm], dtype=np.float64),
                edge_y_cm=np.array([p[1] for p in self.edge_points_cm], dtype=np.float64),
                floor_obstacle_x_cm=np.array([p[0] for p in self.floor_obstacles_cm.values()], dtype=np.float64),
                floor_obstacle_y_cm=np.array([p[1] for p in self.floor_obstacles_cm.values()], dtype=np.float64),
            )
        os.replace(tmp_path, npz_path)

        meta_path = os.path.join(out_dir, "meta.json")
        with open(meta_path, "w") as f:
            json.dump({
                "format_version": MAP_FORMAT_VERSION,
                "width_cm": self.width_cm,
                "height_cm": self.height_cm,
                "cell_cm": self.cell_cm,
                "cols": self.cols,
                "rows": self.rows,
                "origin_col": self.origin_col,
                "origin_row": self.origin_row,
                "tag_count": len(self.tag_marks),
                "pose": asdict(self.pose),
                "timestamp": int(time.time()),
                "note": "non-authoritative -- for humans; map.npz is the real state",
            }, f, indent=2)

    def load(self, in_dir: str | None = None) -> bool:
        """Load a persisted map.npz, replacing the current grid/origin/pose/tags on success.

        Refuses loudly on any format/shape mismatch and leaves the current (fresh, empty) map
        completely untouched -- never partially applies a bad load. Log-odds updates are cumulative
        and clamped with no undo (doc §5.1), so a mis-loaded map is worse than no map at all.
        """
        in_dir = in_dir or MAP_DIR
        npz_path = os.path.join(in_dir, "map.npz")
        if not os.path.exists(npz_path):
            logger.info("no saved map at %s", npz_path)
            return False
        try:
            with np.load(npz_path) as data:
                version = int(data["format_version"])
                if version != MAP_FORMAT_VERSION:
                    logger.warning(
                        "map at %s is format_version=%s, this build expects %s -- refusing to "
                        "load (run `robo map --clear` to start fresh)",
                        npz_path, version, MAP_FORMAT_VERSION,
                    )
                    return False
                grid = np.asarray(data["grid"], dtype=np.float32)
                if grid.ndim != 2 or grid.shape[0] <= 0 or grid.shape[1] <= 0:
                    logger.warning("map at %s has an invalid grid shape %s -- refusing to load", npz_path, grid.shape)
                    return False
                cell_cm = float(data["cell_cm"])
                if cell_cm != float(self.cell_cm):
                    logger.warning(
                        "map at %s was saved with cell_cm=%s, this build uses cell_cm=%s -- "
                        "refusing to load (run `robo map --clear` to start fresh)",
                        npz_path, cell_cm, self.cell_cm,
                    )
                    return False
                rows, cols = grid.shape
                origin_col = int(data["origin_col"])
                origin_row = int(data["origin_row"])
                if not (0 <= origin_col < cols and 0 <= origin_row < rows):
                    logger.warning(
                        "map at %s has origin (%s,%s) outside its own %sx%s grid -- refusing to load",
                        npz_path, origin_col, origin_row, cols, rows,
                    )
                    return False
                tag_ids = np.asarray(data["tag_ids"], dtype=np.int64)
                tag_x = np.asarray(data["tag_x_cm"], dtype=np.float64)
                tag_y = np.asarray(data["tag_y_cm"], dtype=np.float64)
                tag_theta = np.asarray(data["tag_theta_deg"], dtype=np.float64)
                tag_ts = np.asarray(data["tag_ts"], dtype=np.float64)
                # 2026-09-14: optional -- absent on any map saved before this field existed. Not a
                # format_version bump (deliberately additive/backward-compatible): a missing
                # per-tag quality just means "treat as unbeatable by an auto-mark" (see
                # add_tag_mark's docstring), same as a manual robo mark-tag's quality=None.
                tag_quality = (
                    np.asarray(data["tag_quality"], dtype=np.float64)
                    if "tag_quality" in data.files
                    else np.full(len(tag_ids), np.nan, dtype=np.float64)
                )
                pose = Pose(float(data["pose_x_cm"]), float(data["pose_y_cm"]), float(data["pose_theta_deg"]))
                # Additive/backward-compatible like tag_quality above: absent on any map saved
                # before this field existed -- evidence_from_npz treats that as legitimate zero
                # evidence, not a malformed file. A malformed/partial evidence array (present but
                # wrong shape/dtype/values) raises, which the broad except below turns into the
                # same "refuse the whole load" behavior as any other corrupt field -- never
                # silently drops just the evidence and keeps a mismatched grid.
                evidence = evidence_from_npz(data, expected_shape=(rows, cols))
                # Additive/backward-compatible like tag_quality: maps saved before the floor-sensor
                # hits were persisted have none (they were lost on every restart).
                barriers = (
                    list(zip(
                        np.asarray(data["barrier_x_cm"], dtype=np.float64).tolist(),
                        np.asarray(data["barrier_y_cm"], dtype=np.float64).tolist(),
                    ))
                    if "barrier_x_cm" in data.files and "barrier_y_cm" in data.files
                    else []
                )
                edges = _persisted_points(data, "edge")
                floor_obstacles = _persisted_points(data, "floor_obstacle")
        except Exception:
            logger.warning("failed to load map at %s -- refusing, starting fresh", npz_path, exc_info=True)
            return False

        self.grid = grid
        self.evidence = evidence
        self.rows, self.cols = rows, cols
        self.origin_col, self.origin_row = origin_col, origin_row
        self.width_cm = self.cols * self.cell_cm
        self.height_cm = self.rows * self.cell_cm
        self.pose = pose
        self.tag_marks = {
            int(tid): {
                "tag_id": int(tid),
                "x_cm": float(x),
                "y_cm": float(y),
                "theta_deg": float(th),
                "quality": None if math.isnan(q) else float(q),
                "ts": float(ts),
            }
            for tid, x, y, th, ts, q in zip(tag_ids, tag_x, tag_y, tag_theta, tag_ts, tag_quality)
        }
        self.barrier_points_cm = []
        self._barrier_cells = set()
        for bx, by in barriers:
            self._add_barrier_point(bx, by)
        self.edge_points_cm = []
        self._edge_cells = set()
        for ex, ey in edges:
            self._add_edge_point(ex, ey)
        self.floor_obstacles_cm = {}
        for ox, oy in floor_obstacles:
            self.floor_obstacles_cm.setdefault(self._point_key(ox, oy), (ox, oy))
        self.clear_people()  # marks belong to the map they were seen on
        self.landmarks.from_list(read_landmarks(landmark_path(in_dir)))
        self._dirty_save = False    # in-memory state now matches what's on disk
        self._dirty_render = True   # but any PNG on disk is stale until re-rendered
        logger.info(
            "map loaded from %s: %sx%s cells, origin=(%s,%s), tags=%s, pose=(%.1f,%.1f,%.1f)",
            npz_path, self.cols, self.rows, self.origin_col, self.origin_row,
            len(self.tag_marks), self.pose.x_cm, self.pose.y_cm, self.pose.theta_deg,
        )
        return True

    def render(self, out_png: str = "maps/latest_map.png") -> None:
        """Draw the grid + overlays to out_png (+ a *_cropped.png sibling, same image -- kept for
        backward compatibility with anything that expects that path to exist; the crop+pixel-budget
        approach in render_grid_to_image makes the old "full vs cropped" distinction moot). Extracted
        from save() so it can be throttled independently (doc §4.1 fix 3: the map changes slowly;
        regenerating a PNG at 1Hz is far more often than anyone can look at it) -- see save().

        Drawing/scaling logic lives in mapping.render_map.render_grid_to_image (Workstream F),
        shared with the offline render_from_json path -- see that function's docstring for why."""
        out_dir = os.path.dirname(out_png)
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)

        img = render_grid_to_image(
            self.grid, self.cell_cm, self.origin_col, self.origin_row,
            pose=(self.pose.x_cm, self.pose.y_cm, self.pose.theta_deg),
            tags=list(self.tag_marks.values()),
            barrier_points_cm=self.barrier_points_cm,
            path_world_cm=self.current_path_cm,
            people=self.person_marks.to_list(),
            objects=self.object_marks.to_list(),
            landmarks=self.landmarks.to_list(confirmed_only=True),
            robot_diameter_cm=self.robot_diameter_cm,
        )
        cropped_path = out_png.replace(".png", "_cropped.png")
        for path in (out_png, cropped_path):
            # Atomic: the web server re-reads this file every second (web/server.py /map)
            # and renders now land at any moment during a drive, so never let it see a half-written
            # PNG. The temp name keeps the .png extension cv2.imwrite needs to pick the encoder.
            tmp = path[: -len(".png")] + ".tmp.png"
            cv2.imwrite(tmp, img)
            os.replace(tmp, path)

        cx, cy = self._world_to_cell(self.pose.x_cm, self.pose.y_cm)
        logger.info(
            "map rendered png=%s cropped_png=%s pose_cm=(%.1f,%.1f) theta_deg=%.1f pose_cell=(%s, %s)",
            out_png, cropped_path, self.pose.x_cm, self.pose.y_cm, self.pose.theta_deg, cx, cy
        )

    def maybe_save(self, every_sec: float, out_png: str = "maps/latest_map.png", out_dir: str | None = None):
        now = time.monotonic()
        if self.last_save_ts > 0.0 and (now - self.last_save_ts) < float(every_sec):
            return False
        self.save(out_png=out_png, out_dir=out_dir)
        return True

    def save(self, out_png: str = "maps/latest_map.png", out_dir: str | None = None):
        """Persist the grid (npz, cheap) every call, and regenerate the PNGs only if the render
        interval has elapsed and something render-relevant changed (doc §4.1 fixes 3+4: decouple
        render from save, and skip both when nothing changed). This is now the single call every
        behavior/handler already makes -- no call site needs to change (out_dir defaults to
        MAP_DIR, so production callers never pass it; it exists so tests can isolate)."""
        self.last_save_ts = time.monotonic()
        if self._dirty_save:
            self.save_npz(out_dir=out_dir)
            if len(self.landmarks):
                write_landmarks(self.landmarks.to_list(), landmark_path(out_dir or MAP_DIR))
            self._dirty_save = False

        self.render_if_due(out_png)

    def render_if_due(self, out_png: str = "maps/latest_map.png") -> bool:
        """Re-render the web map if anything drawn on it changed (grid, pose, tags...) and at least
        MAP_RENDER_EVERY_SEC has passed since the last render. Returns True if it rendered.

        Called by save() AND on the mapping process's own clock (mapping/proc.py::mapping_main,
        mapping/runtime.py's worker loop): renders used to happen only when a behavior happened to
        call save(), so the web map froze through every blocking step -- a drive segment, a spin, a
        viewpoint sweep -- and moved in jumps (operator finding 2026-09-25). Nothing changed = no
        render, so idle costs nothing."""
        now = time.monotonic()
        if not self._dirty_render or (now - self._last_render_ts) < MAP_RENDER_EVERY_SEC:
            return False
        self.render(out_png)
        self._dirty_render = False
        self._last_render_ts = now
        return True


def read_persisted_tag_marks(in_dir: str | None = None) -> dict[int, dict]:
    """Read just the tag marks out of a persisted map.npz, without loading the (potentially large)
    grid array.

    Exists for the PARENT process to answer "is this tag already known" under
    PROC_MAPPING_PROCESS, where the real SimpleMapper -- and its in-memory tag_marks -- lives in
    the mapping CHILD, and RemoteMapper is deliberately fire-and-forget with no read-back path
    (see mapping/proc.py's docstring). Per NAV_MAP_UPGRADE_PLAN.md D-14(a): read the persisted
    file from disk rather than add IPC for this. Same known staleness D-14(a) accepts for the
    grid: a tag marked moments ago in the child and not yet flushed to disk won't show up here
    yet -- fine for a one-shot admin command (relocalize), not for anything in the hot motion path.

    Returns {} (never raises) if no map is saved yet or the file can't be read.
    """
    in_dir = in_dir or MAP_DIR
    npz_path = os.path.join(in_dir, "map.npz")
    if not os.path.exists(npz_path):
        return {}
    try:
        with np.load(npz_path) as data:
            tag_ids = np.asarray(data["tag_ids"], dtype=np.int64)
            tag_x = np.asarray(data["tag_x_cm"], dtype=np.float64)
            tag_y = np.asarray(data["tag_y_cm"], dtype=np.float64)
            tag_theta = np.asarray(data["tag_theta_deg"], dtype=np.float64)
            tag_ts = np.asarray(data["tag_ts"], dtype=np.float64)
            # Optional -- see SimpleMapper.load()'s identical fallback for why (2026-09-14 field,
            # additive/backward-compatible, no format_version bump).
            tag_quality = (
                np.asarray(data["tag_quality"], dtype=np.float64)
                if "tag_quality" in data.files
                else np.full(len(tag_ids), np.nan, dtype=np.float64)
            )
    except Exception:
        logger.warning("failed to read tag marks from %s", npz_path, exc_info=True)
        return {}
    return {
        int(tid): {
            "tag_id": int(tid),
            "x_cm": float(x),
            "y_cm": float(y),
            "theta_deg": float(th),
            "quality": None if math.isnan(q) else float(q),
            "ts": float(ts),
        }
        for tid, x, y, th, ts, q in zip(tag_ids, tag_x, tag_y, tag_theta, tag_ts, tag_quality)
    }


def _persisted_points(data, name: str) -> list[tuple[float, float]]:
    """The `name`_x_cm/`name`_y_cm points in an open map.npz. Additive like barrier_x_cm: older maps
    have none."""
    x_key, y_key = f"{name}_x_cm", f"{name}_y_cm"
    if x_key not in data.files or y_key not in data.files:
        return []
    return list(zip(
        np.asarray(data[x_key], dtype=np.float64).tolist(),
        np.asarray(data[y_key], dtype=np.float64).tolist(),
    ))


def _stamp_floor_hits(grid: np.ndarray, data, cell_cm: float, origin_col: int, origin_row: int) -> None:
    """Set each floor-edge and floor-obstacle cell to the occupied clamp in a grid read for planning.

    Cliffs and low obstacles are seen only by the floor sensors. The head ToF ranges over them and
    votes those cells free, so a floor hit fades from the log-odds grid and the planner routes back
    into it. The planner reads apply this on top of the saved grid; the grid itself is left unchanged.
    """
    rows, cols = grid.shape
    for x_cm, y_cm in _persisted_points(data, "edge") + _persisted_points(data, "floor_obstacle"):
        cx = int(round(origin_col + x_cm / cell_cm))
        cy = int(round(origin_row - y_cm / cell_cm))
        if 0 <= cx < cols and 0 <= cy < rows:
            grid[cy, cx] = _L_MAX


def read_persisted_grid(in_dir: str | None = None) -> tuple[np.ndarray, float, int, int] | None:
    """Read just the grid + its geometry out of a persisted map.npz -- (grid, cell_cm, origin_col,
    origin_row) -- without constructing a full SimpleMapper.

    Third application of D-14(a) ("read the persisted file, don't add IPC") in this project, after
    `read_persisted_tag_marks` above. Workstream D's frontier-exploration loop needs to read the
    grid from the PARENT process, which under PROC_MAPPING_PROCESS cannot read `mapper.grid` back
    from the mapping child (RemoteMapper is fire-and-forget, no read path). Same staleness caveat
    as `read_persisted_tag_marks`: fine for a periodic navigation decision, not the hot raycast
    path.

    Floor-edge and floor-obstacle cells come back at the occupied clamp (_stamp_floor_hits).

    Returns None (never raises) if no map is saved yet or the file can't be read.
    """
    in_dir = in_dir or MAP_DIR
    npz_path = os.path.join(in_dir, "map.npz")
    if not os.path.exists(npz_path):
        return None
    try:
        with np.load(npz_path) as data:
            grid = np.asarray(data["grid"], dtype=np.float32)
            cell_cm = float(data["cell_cm"])
            origin_col = int(data["origin_col"])
            origin_row = int(data["origin_row"])
            _stamp_floor_hits(grid, data, cell_cm, origin_col, origin_row)
    except Exception:
        logger.warning("failed to read grid from %s", npz_path, exc_info=True)
        return None
    return grid, cell_cm, origin_col, origin_row


@dataclass
class PersistedPlanningState:
    grid: np.ndarray
    evidence_count: np.ndarray
    evidence_last_seen_s: np.ndarray
    cell_cm: float
    origin_col: int
    origin_row: int


def read_persisted_planning_state(in_dir: str | None = None) -> PersistedPlanningState | None:
    """Read occupancy grid + evidence/freshness state from one consistent map.npz snapshot, for
    callers that need grid, evidence_count and last_seen_s together, at the same map revision (explore's
    frontier planning reads the grid through it).

    Fourth application of D-14(a) ("read the persisted file, don't add IPC") in this project, after
    `read_persisted_grid` above. Deliberately a SEPARATE function rather than adding evidence output
    to `read_persisted_grid` -- that function's tuple return and 3 existing callers predate this
    feature and EXPLORE_MAP_REFRESH_PLAN.md asks to preserve them unchanged.

    A map saved before this feature existed has no evidence arrays at all; per
    mapping/evidence.py::evidence_from_npz that is legitimate zero evidence, not a malformed file.
    A map with a present-but-malformed evidence array (wrong shape/dtype/values) fails the whole
    read, same as any other corrupt field below -- never returns a grid paired with mismatched or
    partially-defaulted evidence.

    Floor-edge and floor-obstacle cells come back at the occupied clamp (_stamp_floor_hits).

    Returns None (never raises) if no map is saved yet, the file can't be read, or its evidence
    state doesn't validate against the grid.
    """
    in_dir = in_dir or MAP_DIR
    npz_path = os.path.join(in_dir, "map.npz")
    if not os.path.exists(npz_path):
        return None
    try:
        with np.load(npz_path) as data:
            grid = np.asarray(data["grid"], dtype=np.float32)
            cell_cm = float(data["cell_cm"])
            origin_col = int(data["origin_col"])
            origin_row = int(data["origin_row"])
            evidence = evidence_from_npz(data, expected_shape=grid.shape)
            _stamp_floor_hits(grid, data, cell_cm, origin_col, origin_row)
    except Exception:
        logger.warning("failed to read planning state from %s", npz_path, exc_info=True)
        return None
    return PersistedPlanningState(
        grid=grid,
        evidence_count=evidence.count,
        evidence_last_seen_s=evidence.last_seen_s,
        cell_cm=cell_cm,
        origin_col=origin_col,
        origin_row=origin_row,
    )


def read_persisted_pose(in_dir: str | None = None) -> Pose | None:
    """Read just the saved pose out of a persisted map.npz, without loading the grid or tags.

    Fourth application of D-14(a) ("read the persisted file, don't add IPC") in this project.
    Exists so `robotmain.py` can seed `MappingWorker`'s own parent-side pose mirror (see
    `MappingWorker.pose`'s docstring) at startup under PROC_MAPPING_PROCESS -- the mapping CHILD
    loads its real pose from this same file independently (mapping/proc.py::mapping_main), but
    nothing previously told the PARENT's mirror about it, so it always started fresh at (0,0,0)
    even when resuming a persisted map with a real prior pose. That silently fed a wrong theta_deg
    into `robo relocalize`/`localize_before_roaming` (both read `mapper.pose` for heading) on
    every restart until enough post-restart motion happened to (partially) paper over it -- found
    2026-09-09 chasing an unrelated bearing-sign bug.

    Returns None (never raises) if no map is saved yet or the file can't be read -- callers should
    fall back to a fresh Pose(), same as a first-ever run.
    """
    in_dir = in_dir or MAP_DIR
    npz_path = os.path.join(in_dir, "map.npz")
    if not os.path.exists(npz_path):
        return None
    try:
        with np.load(npz_path) as data:
            return Pose(
                float(data["pose_x_cm"]), float(data["pose_y_cm"]), float(data["pose_theta_deg"])
            )
    except Exception:
        logger.warning("failed to read pose from %s", npz_path, exc_info=True)
        return None


def load_mapper_from_json(json_path) -> "SimpleMapper":
    """Build a fresh SimpleMapper from an export_json() file, sized to the FILE's own grid shape
    rather than fixed config dims -- the grid is growable now, so a fresh SimpleMapper built at
    today's config constants will not generally match what an older/larger saved map's shape is.
    For tools/ offline analysis scripts that just want to read a saved map, not accrete into an
    already-running one (see apply_saved_grid for that case, e.g. tools/map_sweep.py --load)."""
    with open(json_path) as f:
        data = json.load(f)
    meta = data.get("meta", {})
    grid = np.array(data["grid"], dtype=np.float32)
    rows, cols = grid.shape
    cell_cm = int(meta.get("cell_cm", 5))
    mapper = SimpleMapper(width_cm=cols * cell_cm, height_cm=rows * cell_cm, cell_cm=cell_cm)
    mapper.grid = grid
    mapper.origin_col = int(meta.get("origin_col", cols // 2))
    mapper.origin_row = int(meta.get("origin_row", rows // 2))
    pose = data.get("pose", {})
    mapper.pose = Pose(
        float(pose.get("x_cm", 0.0)),
        float(pose.get("y_cm", 0.0)),
        float(pose.get("theta_deg", 0.0)),
    )
    mapper.tag_marks = {int(t["tag_id"]): t for t in data.get("tags", [])}
    return mapper


def apply_saved_grid(mapper: "SimpleMapper", json_path) -> None:
    """Copy a saved JSON export's grid + origin onto an ALREADY-CONSTRUCTED mapper, for tools that
    accrete new data into an existing map (e.g. tools/map_sweep.py --load) rather than reading one
    standalone. Requires the saved cell_cm to match the mapper's own -- logs a warning and skips
    the copy rather than silently mixing scales if it doesn't."""
    with open(json_path) as f:
        data = json.load(f)
    meta = data.get("meta", {})
    saved_cell_cm = meta.get("cell_cm")
    if saved_cell_cm is not None and int(saved_cell_cm) != int(mapper.cell_cm):
        logger.warning(
            "saved map at %s used cell_cm=%s, this mapper uses cell_cm=%s -- not loading",
            json_path, saved_cell_cm, mapper.cell_cm,
        )
        return
    grid = np.array(data["grid"], dtype=np.float32)
    rows, cols = grid.shape
    mapper.grid = grid
    mapper.rows, mapper.cols = rows, cols
    mapper.origin_col = int(meta.get("origin_col", cols // 2))
    mapper.origin_row = int(meta.get("origin_row", rows // 2))
    mapper.width_cm = cols * mapper.cell_cm
    mapper.height_cm = rows * mapper.cell_cm
