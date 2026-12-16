# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Covers mapping/render_map.py::render_grid_to_image (Workstream F's shared rendering path,
NAV_MAP_UPGRADE_PLAN.md) -- the pixel-budget crop+scale behaviour and that overlays draw without
raising whether in or out of the cropped view. Also covers render_from_json's legacy "binary"
grid-format conversion, since render_grid_to_image itself only understands log-odds."""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from mapping.render_map import render_from_json, render_grid_to_image


def _log_odds_grid(rows=40, cols=40, occupied_cells=(), free_cells=()):
    grid = np.zeros((rows, cols), dtype=np.float32)
    for r, c in occupied_cells:
        grid[r, c] = 5.0
    for r, c in free_cells:
        grid[r, c] = -5.0
    return grid


class TestRenderGridToImage(unittest.TestCase):
    def test_output_respects_pixel_budget(self):
        grid = _log_odds_grid(occupied_cells=[(10, 10), (10, 15)])
        img = render_grid_to_image(grid, cell_cm=10.0, origin_col=20, origin_row=20, max_px=200)
        self.assertLessEqual(max(img.shape[0], img.shape[1]), 200)

    def test_crop_excludes_far_away_untouched_cells(self):
        # A single known cell near one corner of an otherwise-entirely-unknown 500x500 grid. At a
        # pixel budget smaller than the raw grid, an UNCROPPED render can't shrink below 1px/cell
        # (the scale floor is 1, never <1) so it's forced past the budget to the grid's own native
        # size; a CROPPED render, bounded to just the known region, comfortably fits the budget with
        # real detail -- that gap is the proof the far unknown area was excluded, not dragged along.
        grid = _log_odds_grid(rows=500, cols=500, occupied_cells=[(5, 5)])
        cropped = render_grid_to_image(grid, cell_cm=10.0, origin_col=5, origin_row=5, max_px=200, crop=True)
        uncropped = render_grid_to_image(grid, cell_cm=10.0, origin_col=5, origin_row=5, max_px=200, crop=False)
        self.assertLessEqual(max(cropped.shape[0], cropped.shape[1]), 200)
        self.assertEqual(uncropped.shape[0], 500)
        self.assertEqual(uncropped.shape[1], 500)

    def test_no_crop_uses_full_grid(self):
        grid = _log_odds_grid(rows=20, cols=30)
        img = render_grid_to_image(grid, cell_cm=10.0, origin_col=15, origin_row=10, crop=False, max_px=300)
        # scale = max_px // max(cols, rows) = 300 // 30 = 10
        self.assertEqual(img.shape[1], 30 * 10)
        self.assertEqual(img.shape[0], 20 * 10)

    def test_tags_robot_home_and_path_draw_without_raising(self):
        grid = _log_odds_grid(occupied_cells=[(12, 12)])
        img = render_grid_to_image(
            grid, cell_cm=10.0, origin_col=20, origin_row=20,
            pose=(0.0, 0.0, 45.0),
            tags=[{"tag_id": 3, "x_cm": 50.0, "y_cm": -20.0}],
            barrier_points_cm=[(10.0, 10.0)],
            path_world_cm=[(0.0, 0.0), (30.0, 30.0)],
            max_px=400,
        )
        self.assertEqual(img.ndim, 3)
        self.assertEqual(img.shape[2], 3)

    def test_out_of_bounds_tag_and_robot_do_not_raise(self):
        grid = _log_odds_grid(rows=10, cols=10, occupied_cells=[(5, 5)])
        img = render_grid_to_image(
            grid, cell_cm=10.0, origin_col=5, origin_row=5,
            pose=(100000.0, 100000.0, 0.0),
            tags=[{"tag_id": 9, "x_cm": -100000.0, "y_cm": 0.0}],
            max_px=200,
        )
        self.assertIsNotNone(img)

    def test_heading_arrow_points_toward_theta(self):
        # theta_deg=0.0 -- standard math/CCW-from-+x convention used everywhere else in this
        # codebase (mapping.tag_map's bearing formulas) -- so forward is straight along +x, which
        # is rightward in image space (w2c's column is origin_col + x_cm/cell_cm). pose is the
        # world origin here and the crop is symmetric around it (home and robot coincide), so the
        # robot's own column sits at the image's horizontal center -- the arrow's red pixels must
        # extend further right of center than any red pixel extends left of it, not just be a
        # zero-length/degenerate mark on top of the robot dot.
        grid = _log_odds_grid()
        img = render_grid_to_image(
            grid, cell_cm=10.0, origin_col=20, origin_row=20, pose=(0.0, 0.0, 0.0), max_px=400,
        )
        red_mask = (img[:, :, 2] > 200) & (img[:, :, 1] < 50) & (img[:, :, 0] < 50)
        red_cols = np.where(red_mask.any(axis=0))[0]
        self.assertGreater(red_cols.size, 0)
        center_col = img.shape[1] / 2.0
        self.assertGreater(red_cols.max() - center_col, center_col - red_cols.min())

    def test_heading_arrow_absent_without_a_pose(self):
        grid = _log_odds_grid()
        img_no_pose = render_grid_to_image(grid, cell_cm=10.0, origin_col=20, origin_row=20, max_px=400)
        img_with_pose = render_grid_to_image(
            grid, cell_cm=10.0, origin_col=20, origin_row=20, pose=(0.0, 0.0, 0.0), max_px=400,
        )
        self.assertFalse(np.array_equal(img_no_pose, img_with_pose))

    def test_empty_grid_crops_around_home_without_raising(self):
        # No known cells, no pose/tags -- the home marker (world origin) is always a crop point, so
        # this should produce a small image bounded near it rather than raising on an empty
        # min()/max() or blowing up to the full (possibly huge) grid.
        grid = _log_odds_grid(rows=8, cols=12)
        img = render_grid_to_image(grid, cell_cm=10.0, origin_col=6, origin_row=4, max_px=240)
        self.assertLessEqual(max(img.shape[0], img.shape[1]), 240)
        self.assertGreater(min(img.shape[0], img.shape[1]), 0)


class TestRenderFromJsonLegacyFormat(unittest.TestCase):
    def test_binary_grid_format_still_renders(self):
        data = {
            "meta": {"cell_cm": 10, "grid_format": "binary"},
            "pose": {"x_cm": 0.0, "y_cm": 0.0, "theta_deg": 0.0},
            "barriers": [],
            "tags": [],
            "grid": [[0] * 10 for _ in range(10)],
        }
        data["grid"][5][5] = 1
        data["grid"][2][2] = -1
        with tempfile.TemporaryDirectory() as tmp:
            json_path = Path(tmp) / "map.json"
            json_path.write_text(json.dumps(data))
            out_path = Path(tmp) / "rendered.png"
            render_from_json(json_path, out_path)
            self.assertTrue(out_path.exists())

    def test_max_px_kwarg_is_accepted(self):
        data = {
            "meta": {"cell_cm": 10, "grid_format": "log_odds"},
            "pose": {"x_cm": 0.0, "y_cm": 0.0, "theta_deg": 0.0},
            "barriers": [],
            "tags": [],
            "grid": [[0.0] * 10 for _ in range(10)],
        }
        with tempfile.TemporaryDirectory() as tmp:
            json_path = Path(tmp) / "map.json"
            json_path.write_text(json.dumps(data))
            out_path = Path(tmp) / "rendered.png"
            render_from_json(json_path, out_path, max_px=100)
            self.assertTrue(out_path.exists())


if __name__ == "__main__":
    unittest.main()
