# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Workstream A (NAV_MAP_UPGRADE_PLAN.md): the growable grid, its persistence, and the vectorized
raycast that replaced the old per-cell Python DDA loop.

Pattern follows test_mark_tag.py's `_make_worker()`-style direct SimpleMapper construction and
test_escape_trigger.py's real-mapper comparison style -- no hardware, no mocking needed, since
SimpleMapper is pure numpy/opencv.
"""

import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

from config import MAP_GROW_CHUNK_CM, MAP_MAX_HEIGHT_CM, MAP_MAX_WIDTH_CM, MAP_RAYCAST_MAX_CM
from mapping.map2d import (
    _L_FREE,
    _L_MAX,
    _L_OCC,
    SimpleMapper,
    read_persisted_grid,
    read_persisted_planning_state,
    read_persisted_pose,
    read_persisted_tag_marks,
)


class TestEnsureCapacity(unittest.TestCase):
    """Growth arithmetic, and that a point marked before a growth event lands at the same world
    coordinate afterward (the property everything else in Workstream A depends on)."""

    def _assert_world_point_preserved(self, mapper, x_cm, y_cm, grow_x_cm, grow_y_cm):
        mapper.mark_point(x_cm, y_cm, obstacle=True)
        cx0, cy0 = mapper._world_to_cell(x_cm, y_cm)
        value_before = float(mapper.grid[cy0, cx0])
        self.assertNotEqual(value_before, 0.0)
        mapper.ensure_capacity(grow_x_cm, grow_y_cm, margin_cm=0.0)
        cx1, cy1 = mapper._world_to_cell(x_cm, y_cm)
        self.assertEqual(float(mapper.grid[cy1, cx1]), value_before)

    def test_grows_east_without_disturbing_an_existing_mark(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        cols0 = mapper.cols
        self._assert_world_point_preserved(mapper, 0.0, 0.0, grow_x_cm=1000.0, grow_y_cm=0.0)
        self.assertGreater(mapper.cols, cols0)

    def test_grows_west_and_shifts_origin(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        origin_col0 = mapper.origin_col
        self._assert_world_point_preserved(mapper, 0.0, 0.0, grow_x_cm=-1000.0, grow_y_cm=0.0)
        self.assertGreater(mapper.origin_col, origin_col0)

    def test_grows_north_and_south(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        rows0 = mapper.rows
        self._assert_world_point_preserved(mapper, 0.0, 0.0, grow_x_cm=0.0, grow_y_cm=1000.0)
        self._assert_world_point_preserved(mapper, 0.0, 0.0, grow_x_cm=0.0, grow_y_cm=-1000.0)
        self.assertGreater(mapper.rows, rows0)

    def test_grows_in_all_directions_combined(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        cols0, rows0 = mapper.cols, mapper.rows
        mapper.mark_point(0.0, 0.0, obstacle=True)
        mapper.ensure_capacity(1000.0, 1000.0, margin_cm=0.0)
        mapper.ensure_capacity(-1000.0, -1000.0, margin_cm=0.0)
        self.assertGreater(mapper.cols, cols0)
        self.assertGreater(mapper.rows, rows0)
        cx, cy = mapper._world_to_cell(0.0, 0.0)
        self.assertNotEqual(float(mapper.grid[cy, cx]), 0.0)

    def test_no_growth_when_point_already_in_bounds(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        cols0, rows0 = mapper.cols, mapper.rows
        mapper.ensure_capacity(0.0, 0.0, margin_cm=10.0)
        self.assertEqual((mapper.cols, mapper.rows), (cols0, rows0))

    def test_growth_clips_at_the_cap_and_logs(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        with self.assertLogs("robo.mapping/map2d", level="WARNING") as cm:
            mapper.ensure_capacity(1_000_000.0, 0.0, margin_cm=0.0)
        self.assertTrue(any("clipped" in line for line in cm.output))
        self.assertLessEqual(mapper.width_cm, MAP_MAX_WIDTH_CM)

    def test_growth_clips_height_at_the_cap_and_logs(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        with self.assertLogs("robo.mapping/map2d", level="WARNING") as cm:
            mapper.ensure_capacity(0.0, 1_000_000.0, margin_cm=0.0)
        self.assertTrue(any("clipped" in line for line in cm.output))
        self.assertLessEqual(mapper.height_cm, MAP_MAX_HEIGHT_CM)

    def test_growth_chunk_size_matches_config(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        cols0 = mapper.cols
        mapper.ensure_capacity(mapper.width_cm / 2.0 + 1.0, 0.0, margin_cm=0.0)
        chunk_cells = MAP_GROW_CHUNK_CM // mapper.cell_cm
        self.assertEqual((mapper.cols - cols0) % chunk_cells, 0)
        self.assertGreater(mapper.cols, cols0)


class TestEvidenceLifecycle(unittest.TestCase):
    """mapper.evidence must stay cell-for-cell aligned with mapper.grid through construction,
    growth, and reset -- see Documentation/plan-archive/EXPLORE_MAP_REFRESH_PLAN.md's "Exact next step" handoff."""

    def test_evidence_starts_aligned_with_grid(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        self.assertEqual(mapper.evidence.shape, mapper.grid.shape)
        self.assertEqual(np.count_nonzero(mapper.evidence.count), 0)

    def test_evidence_padding_matches_grid_growth(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        cx, cy = mapper._world_to_cell(0.0, 0.0)
        mapper.evidence.count[cy, cx] = 5
        mapper.ensure_capacity(1000.0, 0.0, margin_cm=0.0)
        self.assertEqual(mapper.evidence.shape, mapper.grid.shape)
        cx1, cy1 = mapper._world_to_cell(0.0, 0.0)
        self.assertEqual(mapper.evidence.count[cy1, cx1], 5)

    def test_evidence_resets_with_grid(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        cx, cy = mapper._world_to_cell(0.0, 0.0)
        mapper.evidence.count[cy, cx] = 5
        mapper.ensure_capacity(1000.0, 0.0, margin_cm=0.0)
        mapper.reset_map()
        self.assertEqual(mapper.evidence.shape, mapper.grid.shape)
        self.assertEqual(np.count_nonzero(mapper.evidence.count), 0)


class TestRaycastFreeCellsEquivalence(unittest.TestCase):
    """Pins SimpleMapper._free_ray_cells (cv2.line-vectorized) against a reference copy of the
    OLD pure-Python DDA loop it replaced -- doc §4.1 calls this the change most likely to
    silently alter map semantics, so it gets its own dedicated equivalence test rather than trust
    by inspection."""

    @staticmethod
    def _reference_free_cells(sx_grid, sy_grid, fx_grid, fy_grid):
        """The exact loop mapping/map2d.py::raycast_mark used to run in Python, before the
        cv2.line replacement -- kept ONLY to pin that replacement's output, not maintained as
        production code."""
        dx, dy = fx_grid - sx_grid, fy_grid - sy_grid
        n = int(max(abs(dx), abs(dy)))
        cells = set()
        prev = (-1, -1)
        for i in range(1, n):
            t = i / n
            cx = int(round(sx_grid + t * dx))
            cy = int(round(sy_grid + t * dy))
            if (cx, cy) == prev:
                continue
            prev = (cx, cy)
            cells.add((cy, cx))
        return cells

    def _assert_matches_reference(self, sx, sy, fx, fy):
        expected = self._reference_free_cells(sx, sy, fx, fy)
        ys, xs = SimpleMapper._free_ray_cells(sx, sy, fx, fy)
        got = set(zip(ys.tolist(), xs.tolist()))
        self.assertEqual(got, expected, f"ray ({sx},{sy})->({fx},{fy}) diverged")

    def test_axis_aligned_ray(self):
        self._assert_matches_reference(50.0, 50.0, 50.0, 10.0)

    def test_diagonal_ray(self):
        self._assert_matches_reference(50.0, 50.0, 90.0, 10.0)

    def test_shallow_angle_ray(self):
        # The aliasing-prone case the old comment specifically called out ("fixed-step sampling
        # skips cells at diagonal angles").
        self._assert_matches_reference(0.0, 0.0, 120.0, 4.0)

    def test_fan_of_overlapping_rays_from_one_origin(self):
        # The mask-vs-counts trap case: several rays sharing a start point and passing near each
        # other. Each ray is still checked independently -- raycast_mark applies each ray's own
        # additive update separately, so there is no shared accumulator to get wrong here, but the
        # per-ray cell SET must still match exactly for every ray in the fan.
        origin = (60.0, 60.0)
        for angle_deg in range(0, 360, 15):
            fx = origin[0] + 40.0 * math.cos(math.radians(angle_deg))
            fy = origin[1] + 40.0 * math.sin(math.radians(angle_deg))
            self._assert_matches_reference(origin[0], origin[1], fx, fy)

    def test_short_ray_collapsing_to_one_cell(self):
        self._assert_matches_reference(50.0, 50.0, 50.3, 50.1)

    def test_zero_length_ray_marks_nothing(self):
        ys, xs = SimpleMapper._free_ray_cells(50.0, 50.0, 50.0, 50.0)
        self.assertEqual(ys.size, 0)
        self.assertEqual(xs.size, 0)


class TestSensorEvidenceRecording(unittest.TestCase):
    """EXPLORE_MAP_REFRESH_PLAN.md "Sensor evidence": free-ray cells and obstacle endpoints are legitimate observations;
    overlapping rays in one 8x8 update must not inflate confidence; path-visualization marks from
    odometry must not count as observations at all."""

    def test_raycast_mark_records_free_and_endpoint_evidence(self):
        mapper = SimpleMapper(width_cm=200, height_cm=200, cell_cm=5)
        mapper.raycast_mark(distance_cm=100.0, global_angle_deg=0.0, hit_obstacle=True)
        ex, ey = mapper._world_to_cell(100.0, 0.0)
        self.assertEqual(mapper.evidence.count[ey, ex], 1)
        mx, my = mapper._world_to_cell(50.0, 0.0)
        self.assertEqual(mapper.evidence.count[my, mx], 1)

    def test_point_cloud_dedupes_overlapping_ray_evidence_across_the_whole_update(self):
        mapper = SimpleMapper(width_cm=200, height_cm=200, cell_cm=5)
        # Two identical points -> two rays that cross exactly the same cells. A naive per-ray
        # observe_cells() would double-count every cell; the whole-update batch must not.
        points = [{"x_cm": 50.0, "y_cm": 0.0}, {"x_cm": 50.0, "y_cm": 0.0}]
        mapper.update_from_point_cloud(points)
        ex, ey = mapper._world_to_cell(50.0, 0.0)
        self.assertEqual(mapper.evidence.count[ey, ex], 1)
        mx, my = mapper._world_to_cell(25.0, 0.0)
        self.assertEqual(mapper.evidence.count[my, mx], 1)

    def test_odometry_path_marks_do_not_count_as_evidence(self):
        mapper = SimpleMapper(width_cm=200, height_cm=200, cell_cm=5)
        mapper.apply_odometry_delta_inches(inches=20.0)
        self.assertEqual(np.count_nonzero(mapper.evidence.count), 0)

    def test_mark_ahead_obstacle_counts_as_evidence(self):
        mapper = SimpleMapper(width_cm=200, height_cm=200, cell_cm=5)
        mapper.mark_ahead_obstacle(distance_cm=30.0)
        ex, ey = mapper._world_to_cell(30.0, 0.0)
        self.assertEqual(mapper.evidence.count[ey, ex], 1)


class TestRaycastMarkEndToEnd(unittest.TestCase):
    """Sanity that raycast_mark still produces a sensible grid (free trail + occupied endpoint),
    now going through the vectorized path and through ensure_capacity."""

    def test_ray_marks_free_along_path_and_occupied_at_hit(self):
        mapper = SimpleMapper(width_cm=200, height_cm=200, cell_cm=5)
        mapper.raycast_mark(distance_cm=100.0, global_angle_deg=0.0, hit_obstacle=True)
        # endpoint (100, 0) should read occupied (positive log-odds)
        ex, ey = mapper._world_to_cell(100.0, 0.0)
        self.assertGreater(float(mapper.grid[ey, ex]), 0.0)
        # a cell partway along the ray should read free (negative log-odds)
        mx, my = mapper._world_to_cell(50.0, 0.0)
        self.assertLess(float(mapper.grid[my, mx]), 0.0)

    def test_raycast_beyond_initial_grid_grows_it(self):
        # raycast_mark caps at MAP_RAYCAST_MAX_CM regardless of the requested distance, so the
        # actual endpoint (not the requested 900cm) is what must land in bounds after growth.
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        cols0 = mapper.cols
        mapper.raycast_mark(distance_cm=900.0, global_angle_deg=0.0, hit_obstacle=True)
        self.assertGreater(mapper.cols, cols0)
        ex, ey = mapper._world_to_cell(MAP_RAYCAST_MAX_CM, 0.0)
        self.assertTrue(mapper._in_bounds(ex, ey))
        self.assertGreater(float(mapper.grid[ey, ex]), 0.0)


class TestResetMap(unittest.TestCase):
    def test_reset_after_growth_reallocates_to_initial_size(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        cols0, rows0 = mapper.cols, mapper.rows
        mapper.raycast_mark(distance_cm=900.0, global_angle_deg=0.0, hit_obstacle=True)
        self.assertGreater(mapper.cols, cols0)
        mapper.reset_map()
        self.assertEqual((mapper.cols, mapper.rows), (cols0, rows0))
        self.assertEqual(mapper.origin_col, cols0 // 2)
        self.assertEqual(mapper.origin_row, rows0 // 2)
        self.assertTrue(np.all(mapper.grid == 0.0))
        self.assertEqual(mapper.tag_marks, {})


class TestPersistenceRoundTrip(unittest.TestCase):
    def test_save_npz_and_load_round_trip(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.raycast_mark(distance_cm=900.0, global_angle_deg=45.0, hit_obstacle=True)  # forces growth
        mapper.add_tag_mark(3, 12.5, -7.25, 90.0, quality=0.0123)
        mapper.pose.x_cm, mapper.pose.y_cm, mapper.pose.theta_deg = 11.0, -22.0, 33.0

        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)

            loaded = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
            ok = loaded.load(in_dir=tmp)
            self.assertTrue(ok)

        self.assertTrue(np.array_equal(loaded.grid, mapper.grid))
        self.assertEqual(loaded.origin_col, mapper.origin_col)
        self.assertEqual(loaded.origin_row, mapper.origin_row)
        self.assertEqual((loaded.cols, loaded.rows), (mapper.cols, mapper.rows))
        self.assertAlmostEqual(loaded.pose.x_cm, 11.0)
        self.assertAlmostEqual(loaded.pose.y_cm, -22.0)
        self.assertAlmostEqual(loaded.pose.theta_deg, 33.0)
        self.assertEqual(set(loaded.tag_marks.keys()), {3})
        self.assertAlmostEqual(loaded.tag_marks[3]["x_cm"], 12.5)
        self.assertAlmostEqual(loaded.tag_marks[3]["quality"], 0.0123)

    def test_quality_less_mark_round_trips_as_none_not_nan(self):
        # 2026-09-14: NaN is the npz on-disk stand-in for "no quality" (np.savez has no native
        # None) -- confirms it comes back as a real None, not a stray float("nan") that would
        # compare unequal to itself and break add_tag_mark's `is None` check on the next load.
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.add_tag_mark(3, 12.5, -7.25, 90.0)  # quality=None
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            loaded = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
            self.assertTrue(loaded.load(in_dir=tmp))
        self.assertIsNone(loaded.tag_marks[3]["quality"])

    def test_loads_an_older_map_missing_the_tag_quality_array_entirely(self):
        # Backward compatibility: a map saved before this field existed has no "tag_quality" key
        # at all (not even NaN-filled) -- must still load, treating every tag as quality-less.
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.add_tag_mark(3, 12.5, -7.25, 90.0, quality=0.5)
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            npz_path = Path(tmp) / "map.npz"
            with np.load(npz_path) as npz:
                data = {k: npz[k] for k in npz.files if k != "tag_quality"}
            with open(npz_path, "wb") as f:
                np.savez(f, **data)

            loaded = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
            ok = loaded.load(in_dir=tmp)
        self.assertTrue(ok)
        self.assertIsNone(loaded.tag_marks[3]["quality"])

    def test_floor_sensor_hits_survive_save_and_load(self):
        """The magenta cliff/obstacle dots used to live only in memory and vanished on every restart."""
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.update_from_floor_sensor(24.0, 10.0, 5.0, pitch_down_deg=45.0, hit_edge=True, sensor_name="left")
        mapper.update_from_floor_sensor(12.0, 10.0, -5.0, pitch_down_deg=45.0, hit_obstacle=True, sensor_name="right")
        self.assertEqual(len(mapper.barrier_points_cm), 2)
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            loaded = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
            self.assertTrue(loaded.load(in_dir=tmp))
        self.assertEqual(loaded.barrier_points_cm, mapper.barrier_points_cm)

    def test_floor_edges_survive_save_and_load(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.update_from_floor_sensor(24.0, 10.0, 5.0, pitch_down_deg=45.0, hit_edge=True, sensor_name="left")
        mapper.update_from_floor_sensor(12.0, 10.0, -5.0, pitch_down_deg=45.0, hit_obstacle=True, sensor_name="right")
        self.assertEqual(len(mapper.edge_points_cm), 1)
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            loaded = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
            self.assertTrue(loaded.load(in_dir=tmp))
        self.assertEqual(loaded.edge_points_cm, mapper.edge_points_cm)

    def test_floor_sensor_hits_are_kept_once_per_cell(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        for _ in range(50):  # parked at a cliff: the same hit every poll
            mapper.update_from_floor_sensor(24.0, 10.0, 5.0, pitch_down_deg=45.0, hit_edge=True)
        self.assertEqual(len(mapper.barrier_points_cm), 1)
        self.assertEqual(mapper.event_barrier_idx, 50)

    def test_loads_an_older_map_without_floor_sensor_hits(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.update_from_floor_sensor(24.0, 10.0, 5.0, pitch_down_deg=45.0, hit_edge=True)
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            npz_path = Path(tmp) / "map.npz"
            with np.load(npz_path) as npz:
                data = {k: npz[k] for k in npz.files if not k.startswith("barrier_")}
            with open(npz_path, "wb") as f:
                np.savez(f, **data)
            loaded = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
            self.assertTrue(loaded.load(in_dir=tmp))
        self.assertEqual(loaded.barrier_points_cm, [])

    def test_load_missing_file_returns_false_and_leaves_map_untouched(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        grid_before = mapper.grid.copy()
        with tempfile.TemporaryDirectory() as tmp:
            ok = mapper.load(in_dir=tmp)
        self.assertFalse(ok)
        self.assertTrue(np.array_equal(mapper.grid, grid_before))

    def test_load_refuses_on_format_version_mismatch(self):
        writer = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        writer.mark_point(0.0, 0.0, obstacle=True)
        with tempfile.TemporaryDirectory() as tmp:
            writer.save_npz(out_dir=tmp)
            # Corrupt the on-disk format_version in place.
            npz_path = Path(tmp) / "map.npz"
            with np.load(npz_path) as npz:
                data = dict(npz)
            data["format_version"] = np.int64(999)
            with open(npz_path, "wb") as f:
                np.savez(f, **data)

            reader = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
            grid_before = reader.grid.copy()
            with self.assertLogs("robo.mapping/map2d", level="WARNING"):
                ok = reader.load(in_dir=tmp)
        self.assertFalse(ok)
        self.assertTrue(np.array_equal(reader.grid, grid_before))

    def test_load_refuses_on_cell_cm_mismatch(self):
        writer = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        with tempfile.TemporaryDirectory() as tmp:
            writer.save_npz(out_dir=tmp)
            reader = SimpleMapper(width_cm=100, height_cm=100, cell_cm=10)
            grid_before = reader.grid.copy()
            with self.assertLogs("robo.mapping/map2d", level="WARNING"):
                ok = reader.load(in_dir=tmp)
        self.assertFalse(ok)
        self.assertTrue(np.array_equal(reader.grid, grid_before))

    def test_evidence_round_trips_with_the_grid(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.raycast_mark(distance_cm=50.0, global_angle_deg=0.0, hit_obstacle=True)
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            loaded = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
            self.assertTrue(loaded.load(in_dir=tmp))
        self.assertTrue(np.array_equal(loaded.evidence.count, mapper.evidence.count))
        self.assertTrue(np.array_equal(loaded.evidence.last_seen_s, mapper.evidence.last_seen_s))
        self.assertGreater(np.count_nonzero(loaded.evidence.count), 0)

    def test_loads_an_older_map_missing_evidence_arrays_entirely(self):
        # Backward compatibility: a map saved before this feature existed has neither
        # "evidence_count" nor "evidence_last_seen_s" -- must still load, with zero evidence.
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.raycast_mark(distance_cm=50.0, global_angle_deg=0.0, hit_obstacle=True)
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            npz_path = Path(tmp) / "map.npz"
            with np.load(npz_path) as npz:
                data = {k: npz[k] for k in npz.files if k not in ("evidence_count", "evidence_last_seen_s")}
            with open(npz_path, "wb") as f:
                np.savez(f, **data)

            loaded = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
            ok = loaded.load(in_dir=tmp)
        self.assertTrue(ok)
        self.assertEqual(loaded.evidence.shape, loaded.grid.shape)
        self.assertEqual(np.count_nonzero(loaded.evidence.count), 0)

    def test_load_refuses_on_incomplete_evidence_fields(self):
        # Present-but-partial evidence (only one of the two arrays) is malformed, not "old map" --
        # must refuse the whole load rather than silently defaulting the missing half.
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.raycast_mark(distance_cm=50.0, global_angle_deg=0.0, hit_obstacle=True)
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            npz_path = Path(tmp) / "map.npz"
            with np.load(npz_path) as npz:
                data = {k: npz[k] for k in npz.files if k != "evidence_last_seen_s"}
            with open(npz_path, "wb") as f:
                np.savez(f, **data)

            reader = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
            grid_before = reader.grid.copy()
            with self.assertLogs("robo.mapping/map2d", level="WARNING"):
                ok = reader.load(in_dir=tmp)
        self.assertFalse(ok)
        self.assertTrue(np.array_equal(reader.grid, grid_before))


class TestDirtyFlagSkipsRedundantWork(unittest.TestCase):
    def test_save_only_writes_npz_when_dirty(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save(out_png=str(Path(tmp) / "map.png"), out_dir=tmp)
            npz_path = Path(tmp) / "map.npz"
            self.assertTrue(npz_path.exists())
            mtime_1 = npz_path.stat().st_mtime_ns

            # No mutation in between -- the second save() should skip the npz write entirely.
            mapper.save(out_png=str(Path(tmp) / "map.png"), out_dir=tmp)
            mtime_2 = npz_path.stat().st_mtime_ns
            self.assertEqual(mtime_1, mtime_2)

            # A real mutation should make the NEXT save() write again.
            mapper.mark_point(5.0, 5.0, obstacle=True)
            mapper.save(out_png=str(Path(tmp) / "map.png"), out_dir=tmp)
            mtime_3 = npz_path.stat().st_mtime_ns
            self.assertNotEqual(mtime_2, mtime_3)


class TestSetPose(unittest.TestCase):
    def test_set_pose_applies_and_marks_dirty(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save(out_png=str(Path(tmp) / "map.png"), out_dir=tmp)  # clear the initial dirty flag
            self.assertFalse(mapper._dirty_save)

            mapper.set_pose(12.5, -7.0, 45.0)
            self.assertAlmostEqual(mapper.pose.x_cm, 12.5)
            self.assertAlmostEqual(mapper.pose.y_cm, -7.0)
            self.assertAlmostEqual(mapper.pose.theta_deg, 45.0)
            self.assertTrue(mapper._dirty_save)


class TestReadPersistedTagMarks(unittest.TestCase):
    def test_round_trips_against_save_npz(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.add_tag_mark(3, 12.5, -7.25, 90.0, quality=0.0123)
        mapper.add_tag_mark(9, 0.0, 30.0, 0.0)  # quality=None
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            marks = read_persisted_tag_marks(in_dir=tmp)
        self.assertEqual(set(marks.keys()), {3, 9})
        self.assertAlmostEqual(marks[3]["x_cm"], 12.5)
        self.assertAlmostEqual(marks[3]["y_cm"], -7.25)
        self.assertAlmostEqual(marks[3]["quality"], 0.0123)
        self.assertIsNone(marks[9]["quality"])

    def test_returns_empty_dict_for_missing_map(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(read_persisted_tag_marks(in_dir=tmp), {})

    def test_returns_empty_dict_on_corrupt_file_without_raising(self):
        with tempfile.TemporaryDirectory() as tmp:
            npz_path = Path(tmp) / "map.npz"
            npz_path.write_bytes(b"not a real npz file")
            self.assertEqual(read_persisted_tag_marks(in_dir=tmp), {})


class TestReadPersistedGrid(unittest.TestCase):
    def test_round_trips_against_save_npz(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.mark_point(10.0, -5.0, obstacle=True)
        mapper.raycast_mark(distance_cm=50.0, global_angle_deg=45.0, hit_obstacle=True)  # forces growth
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            result = read_persisted_grid(in_dir=tmp)
        self.assertIsNotNone(result)
        grid, cell_cm, origin_col, origin_row = result
        self.assertTrue(np.array_equal(grid, mapper.grid))
        self.assertEqual(cell_cm, mapper.cell_cm)
        self.assertEqual(origin_col, mapper.origin_col)
        self.assertEqual(origin_row, mapper.origin_row)

    def test_returns_none_for_missing_map(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIsNone(read_persisted_grid(in_dir=tmp))

    def test_returns_none_on_corrupt_file_without_raising(self):
        with tempfile.TemporaryDirectory() as tmp:
            npz_path = Path(tmp) / "map.npz"
            npz_path.write_bytes(b"not a real npz file")
            self.assertIsNone(read_persisted_grid(in_dir=tmp))


class TestPlannerReadsBlockFloorEdges(unittest.TestCase):
    """The head ToF looks over a drop-off and votes the cells past it free, erasing the cliff from
    the log-odds grid. The planner reads must still see the edge cell as blocked."""

    def _mapper_with_erased_edge(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.update_from_floor_sensor(24.0, 10.0, 0.0, pitch_down_deg=45.0, hit_edge=True)
        x_cm, y_cm = mapper.edge_points_cm[0]
        cx, cy = mapper._world_to_cell(x_cm, y_cm)
        for _ in range(60):
            mapper.raycast_mark(distance_cm=60.0, global_angle_deg=0.0, hit_obstacle=False)
        self.assertLess(mapper.grid[cy, cx], 0.0)
        return mapper, cx, cy

    def test_read_persisted_grid_blocks_edge_cell(self):
        mapper, cx, cy = self._mapper_with_erased_edge()
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            grid, *_ = read_persisted_grid(in_dir=tmp)
        self.assertAlmostEqual(float(grid[cy, cx]), float(_L_MAX), places=5)

    def test_read_persisted_planning_state_blocks_edge_cell(self):
        mapper, cx, cy = self._mapper_with_erased_edge()
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            state = read_persisted_planning_state(in_dir=tmp)
        self.assertAlmostEqual(float(state.grid[cy, cx]), float(_L_MAX), places=5)

    def test_floor_obstacles_stay_blocked_only_in_planning_reads(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.update_from_floor_sensor(12.0, 10.0, 0.0, pitch_down_deg=45.0, hit_obstacle=True)
        self.assertEqual(mapper.edge_points_cm, [])
        x_cm, y_cm = next(iter(mapper.floor_obstacles_cm.values()))
        cx, cy = mapper._world_to_cell(x_cm, y_cm)
        for _ in range(60):
            mapper.raycast_mark(distance_cm=60.0, global_angle_deg=0.0, hit_obstacle=False)
        original = mapper.grid.copy()
        self.assertLess(original[cy, cx], 0.0)
        expected = original.copy()
        expected[cy, cx] = _L_MAX
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            grid, *_ = read_persisted_grid(in_dir=tmp)
            planning_state = read_persisted_planning_state(in_dir=tmp)
            np.testing.assert_array_equal(grid, expected)
            np.testing.assert_array_equal(planning_state.grid, expected)
            with np.load(Path(tmp) / "map.npz") as saved:
                np.testing.assert_array_equal(saved["grid"], original)
        np.testing.assert_array_equal(mapper.grid, original)

    def test_floor_obstacles_survive_save_and_load(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.update_from_floor_sensor(12.0, 10.0, 0.0, pitch_down_deg=45.0, hit_obstacle=True)
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            loaded = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
            self.assertTrue(loaded.load(in_dir=tmp))
        self.assertEqual(loaded.floor_obstacles_cm, mapper.floor_obstacles_cm)

    def test_floor_reading_on_the_cell_clears_a_floor_obstacle(self):
        # The object moved: the floor sensor now reads plain floor where it was.
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.update_from_floor_sensor(12.0, 10.0, 0.0, pitch_down_deg=45.0, hit_obstacle=True)
        mapper.update_from_floor_sensor(12.0, 10.0, 0.0, pitch_down_deg=45.0)
        self.assertEqual(mapper.floor_obstacles_cm, {})
        self.assertEqual(mapper.barrier_points_cm, [])


class TestReadPersistedPlanningState(unittest.TestCase):
    def test_round_trips_against_save_npz(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.raycast_mark(distance_cm=50.0, global_angle_deg=45.0, hit_obstacle=True)  # forces growth
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            state = read_persisted_planning_state(in_dir=tmp)
        self.assertIsNotNone(state)
        self.assertTrue(np.array_equal(state.grid, mapper.grid))
        self.assertTrue(np.array_equal(state.evidence_count, mapper.evidence.count))
        self.assertTrue(np.array_equal(state.evidence_last_seen_s, mapper.evidence.last_seen_s))
        self.assertEqual(state.cell_cm, mapper.cell_cm)
        self.assertEqual(state.origin_col, mapper.origin_col)
        self.assertEqual(state.origin_row, mapper.origin_row)

    def test_older_map_missing_evidence_arrays_reads_as_zero_evidence(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.raycast_mark(distance_cm=50.0, global_angle_deg=0.0, hit_obstacle=True)
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            npz_path = Path(tmp) / "map.npz"
            with np.load(npz_path) as npz:
                data = {k: npz[k] for k in npz.files if k not in ("evidence_count", "evidence_last_seen_s")}
            with open(npz_path, "wb") as f:
                np.savez(f, **data)
            state = read_persisted_planning_state(in_dir=tmp)
        self.assertIsNotNone(state)
        self.assertEqual(state.evidence_count.shape, state.grid.shape)
        self.assertEqual(np.count_nonzero(state.evidence_count), 0)

    def test_returns_none_for_missing_map(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIsNone(read_persisted_planning_state(in_dir=tmp))

    def test_returns_none_on_corrupt_file_without_raising(self):
        with tempfile.TemporaryDirectory() as tmp:
            npz_path = Path(tmp) / "map.npz"
            npz_path.write_bytes(b"not a real npz file")
            self.assertIsNone(read_persisted_planning_state(in_dir=tmp))


class TestReadPersistedPose(unittest.TestCase):
    def test_round_trips_against_save_npz(self):
        mapper = SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)
        mapper.set_pose(12.5, -7.25, 33.0)
        with tempfile.TemporaryDirectory() as tmp:
            mapper.save_npz(out_dir=tmp)
            pose = read_persisted_pose(in_dir=tmp)
        self.assertIsNotNone(pose)
        self.assertAlmostEqual(pose.x_cm, 12.5)
        self.assertAlmostEqual(pose.y_cm, -7.25)
        self.assertAlmostEqual(pose.theta_deg, 33.0)

    def test_returns_none_for_missing_map(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIsNone(read_persisted_pose(in_dir=tmp))

    def test_returns_none_on_corrupt_file_without_raising(self):
        with tempfile.TemporaryDirectory() as tmp:
            npz_path = Path(tmp) / "map.npz"
            npz_path.write_bytes(b"not a real npz file")
            self.assertIsNone(read_persisted_pose(in_dir=tmp))


if __name__ == "__main__":
    unittest.main(verbosity=2)


class TraversedFootprintTest(unittest.TestCase):
    """mark_traversed_path frees the chassis footprint (robot width less half a cell each side), one
    ordinary free vote per cell per call, never forced free."""

    def _drive_east(self, mapper, inches=20.0):
        mapper.mark_traversed_path(0.0, 0.0, 0.0, inches)

    def test_band_is_the_robot_width_inset_by_half_a_cell(self):
        mapper = SimpleMapper(width_cm=200, height_cm=200, cell_cm=5)
        self._drive_east(mapper)
        _, cy0 = mapper._world_to_cell(25.0, 0.0)
        cx, _ = mapper._world_to_cell(25.0, 0.0)
        freed_rows = [cy for cy in range(mapper.rows) if mapper.grid[cy, cx] < 0.0]
        span_cm = (max(freed_rows) - min(freed_rows) + 1) * 5
        self.assertGreaterEqual(span_cm, 10)          # wider than the old one-cell centreline
        self.assertLessEqual(span_cm, 20)             # never wider than the 19 cm chassis
        self.assertIn(cy0, freed_rows)

    def test_one_free_vote_per_cell_per_pass(self):
        mapper = SimpleMapper(width_cm=200, height_cm=200, cell_cm=5)
        self._drive_east(mapper)
        freed = mapper.grid[mapper.grid < 0.0]
        self.assertTrue(np.allclose(freed, _L_FREE))

    def test_a_certain_wall_survives_a_pass_but_a_single_hit_clears_in_nine(self):
        mapper = SimpleMapper(width_cm=200, height_cm=200, cell_cm=5)
        cx, cy = mapper._world_to_cell(25.0, 0.0)
        mapper.grid[cy, cx] = _L_MAX
        self._drive_east(mapper)
        self.assertGreater(mapper.grid[cy, cx], 0.0)
        mapper.grid[cy, cx] = _L_OCC
        for _ in range(8):
            self._drive_east(mapper)
        self.assertGreater(mapper.grid[cy, cx], 0.0)
        self._drive_east(mapper)
        self.assertLess(mapper.grid[cy, cx], 0.0)
