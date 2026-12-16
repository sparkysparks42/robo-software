# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Regression for the 2026-09-30 phantom arcs during `robo explore`: after the 09-24 head calibration
the 8x8's grazing-angle floor zones (which report the nearest return, ~4 deg short) projected to
5-10 cm "obstacles" at 0.7-2 m and slipped past the 5 cm height band. zone_to_robot_xy now rejects
downward-ray hits within SWEEP_FLOOR_GRAZE_TOL_DEG of the floor plane.
"""

from __future__ import annotations

import math
import unittest

from config import SWEEP_FLOOR_GRAZE_TOL_DEG, SWEEP_MAX_HIT_HEIGHT_CM, VL53L5CX_TILT_SENSOR_DEG
from mapping.sweep import sensor_pose_robot, zone_to_robot_xy, zone_to_robot_xyz

PAN_DEG = 90.0


def _candidates():
    _sx, _sy, sz, _yaw = sensor_pose_robot(PAN_DEG, VL53L5CX_TILT_SENSOR_DEG)
    for row in range(8):
        for col in range(8):
            for range_mm in range(300, 4000, 25):
                xyz = zone_to_robot_xyz(row, col, float(range_mm), PAN_DEG, tilt_sensor_deg=VL53L5CX_TILT_SENSOR_DEG)
                if xyz is None:
                    continue
                yield row, col, float(range_mm), xyz, sz


class TestFloorGrazeRejection(unittest.TestCase):
    def test_grazing_floor_hits_inside_the_height_band_are_rejected(self):
        tol = math.sin(math.radians(SWEEP_FLOOR_GRAZE_TOL_DEG))
        sx, sy, _sz, _yaw = sensor_pose_robot(PAN_DEG, VL53L5CX_TILT_SENSOR_DEG)
        checked = 0
        for row, col, range_mm, (x, y, z), sz in _candidates():
            if z < 5.0 or z > SWEEP_MAX_HIT_HEIGHT_CM or z >= sz:
                continue
            reach = math.sqrt((x - sx) ** 2 + (y - sy) ** 2 + (z - sz) ** 2)
            if z < reach * tol:
                checked += 1
                self.assertIsNone(
                    zone_to_robot_xy(row, col, range_mm, PAN_DEG, tilt_sensor_deg=VL53L5CX_TILT_SENSOR_DEG),
                    f"floor graze kept: row={row} col={col} range_mm={range_mm} z={z:.1f}",
                )
        self.assertGreater(checked, 0, "no grazing candidates found -- the test is vacuous")

    def test_hits_at_or_above_sensor_height_are_kept(self):
        kept = 0
        for row, col, range_mm, (x, y, z), sz in _candidates():
            if sz <= z <= SWEEP_MAX_HIT_HEIGHT_CM:
                self.assertEqual(
                    zone_to_robot_xy(row, col, range_mm, PAN_DEG, tilt_sensor_deg=VL53L5CX_TILT_SENSOR_DEG),
                    (x, y),
                )
                kept += 1
        self.assertGreater(kept, 0, "no level/upward candidates found -- the test is vacuous")

    def test_steep_downward_hits_on_a_real_obstacle_are_kept(self):
        tol = math.sin(math.radians(SWEEP_FLOOR_GRAZE_TOL_DEG))
        sx, sy, _sz, _yaw = sensor_pose_robot(PAN_DEG, VL53L5CX_TILT_SENSOR_DEG)
        kept = 0
        for row, col, range_mm, (x, y, z), sz in _candidates():
            if z < 5.0 or z > SWEEP_MAX_HIT_HEIGHT_CM or z >= sz:
                continue
            reach = math.sqrt((x - sx) ** 2 + (y - sy) ** 2 + (z - sz) ** 2)
            if z >= reach * tol:
                self.assertIsNotNone(
                    zone_to_robot_xy(row, col, range_mm, PAN_DEG, tilt_sensor_deg=VL53L5CX_TILT_SENSOR_DEG)
                )
                kept += 1
        self.assertGreater(kept, 0)


if __name__ == "__main__":
    unittest.main()
