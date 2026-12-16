# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Regression for the 2026-10-14 open-room blank map: during an explore pan sweep in wide-open space
the area around the robot never filled in with free space. With the head level, the 8x8's lower
rows land on the floor (z < 5 cm) and were dropped as noise, and the upper rows usually see nothing
in range -- so a sweep produced no rays at all. Floor hits now vote free along their whole ray
(SWEEP_FLOOR_RAYS_FREE), never occupied, and never cap other rays.
"""

from __future__ import annotations

import unittest

import numpy as np

from config import VL53L5CX_TILT_SENSOR_DEG
from mapping.map2d import SimpleMapper
from mapping.sweep import classify_zone, zone_to_robot_xyz

PAN_DEG = 90.0


def _floor_range_mm(row: int, col: int) -> float:
    """Depth at which this zone's ray reaches z ~= 1 cm (a floor return)."""
    lo, hi = 10.0, 6000.0
    for _ in range(60):
        mid = (lo + hi) / 2.0
        xyz = zone_to_robot_xyz(row, col, mid, PAN_DEG, tilt_sensor_deg=VL53L5CX_TILT_SENSOR_DEG)
        assert xyz is not None
        if xyz[2] > 1.0:
            lo = mid
        else:
            hi = mid
    return hi


class TestClassifyZone(unittest.TestCase):
    def test_bottom_row_floor_return_is_floor(self):
        zone = classify_zone(0, 3, _floor_range_mm(0, 3), PAN_DEG, tilt_sensor_deg=VL53L5CX_TILT_SENSOR_DEG)
        self.assertIsNotNone(zone)
        assert zone is not None
        self.assertEqual(zone[0], "floor")
        self.assertGreater(zone[1], 0.0)  # ahead of the robot

    def test_wall_in_height_band_is_hit(self):
        zone = classify_zone(4, 3, 1000.0, PAN_DEG, tilt_sensor_deg=VL53L5CX_TILT_SENSOR_DEG)
        self.assertIsNotNone(zone)
        assert zone is not None
        self.assertEqual(zone[0], "hit")


class TestFloorPointsInPointCloud(unittest.TestCase):
    def _mapper(self):
        return SimpleMapper(width_cm=400, height_cm=400, cell_cm=5)

    def test_floor_point_votes_free_and_never_occupied(self):
        mapper = self._mapper()
        mapper.update_from_point_cloud([{"x_cm": 80.0, "y_cm": 0.0, "floor": True}])
        self.assertGreater(np.count_nonzero(mapper.grid < 0.0), 5)
        self.assertEqual(np.count_nonzero(mapper.grid > 0.0), 0)
        ex, ey = mapper._world_to_cell(80.0, 0.0)
        self.assertLess(mapper.grid[ey, ex], 0.0)

    def test_floor_ray_stops_short_of_a_nearer_real_hit_in_its_sector(self):
        mapper = self._mapper()
        mapper.update_from_point_cloud([
            {"x_cm": 40.0, "y_cm": 0.0},
            {"x_cm": 150.0, "y_cm": 0.0, "floor": True},
        ])
        bx, by = mapper._world_to_cell(100.0, 0.0)  # past the obstacle: stays unknown
        self.assertEqual(mapper.grid[by, bx], 0.0)
        ox, oy = mapper._world_to_cell(40.0, 0.0)
        self.assertGreater(mapper.grid[oy, ox], 0.0)

    def test_floor_point_does_not_cap_obstacle_rays(self):
        mapper = self._mapper()
        mapper.update_from_point_cloud([
            {"x_cm": 30.0, "y_cm": 0.0, "floor": True},
            {"x_cm": 120.0, "y_cm": 0.0},
        ])
        mx, my = mapper._world_to_cell(80.0, 0.0)  # beyond the floor hit, before the wall
        self.assertLess(mapper.grid[my, mx], 0.0)
        wx, wy = mapper._world_to_cell(120.0, 0.0)
        self.assertGreater(mapper.grid[wy, wx], 0.0)


if __name__ == "__main__":
    unittest.main()
