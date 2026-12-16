# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""8x8 projection with a LIVE head tilt. Pure geometry -- no hardware, no config mutation.

WHY THIS EXISTS (operator screenshot, 2026-08-04). With the head tilted down to ~140, two low boxes
on the floor scored the same range as the floor around them (42-48 in both cases), so no single
distance threshold could separate them. The code already had the right discriminator -- project each
zone to robot-frame z and keep only the 8-42 cm band that can strike the body -- but every caller
passed the FIXED VL53L5CX_TILT_SENSOR_DEG, valid only while the servo sits at VL53L5CX_TILT_DEG.
Tilted down, the projection was ~40 deg out and the band kept the wrong zones.

`config.py` had already flagged the same defect for the forward overhead guard: "no caller passes it
the live angle."
"""

import math
import unittest

from config import (
    CAM_HOME_TILT_DEG,
    ESCAPE_SECTOR_MAX_HEIGHT_CM,
    ESCAPE_SECTOR_MIN_HEIGHT_CM,
    ESCAPE_SECTOR_TILT_DEG,
    VL53L5CX_HEIGHT_CM,
    VL53L5CX_TILT_DEG,
    VL53L5CX_TILT_ELEVATION_TABLE,
    VL53L5CX_TILT_SENSOR_DEG,
)
from mapping.sweep import sensor_elevation_deg, zone_to_robot_xyz

BORESIGHT_ROW = 4  # rows 0-7; the pair straddling boresight, so zone_v_deg is small
CENTRE_COL = 4


def floor_range_mm(elevation_deg: float) -> float:
    """Slant range at which a ray of this elevation meets the floor, from the sensor's height."""
    return (VL53L5CX_HEIGHT_CM / math.sin(math.radians(abs(elevation_deg)))) * 10.0


class ElevationMappingTest(unittest.TestCase):
    def test_reference_angle_reproduces_the_calibrated_constant(self):
        """The one measured point: at VL53L5CX_TILT_DEG the sensor is VL53L5CX_TILT_SENSOR_DEG."""
        self.assertAlmostEqual(sensor_elevation_deg(VL53L5CX_TILT_DEG), float(VL53L5CX_TILT_SENSOR_DEG))

    def test_higher_servo_angle_points_further_down(self):
        self.assertLess(sensor_elevation_deg(142.0), sensor_elevation_deg(CAM_HOME_TILT_DEG))

    def test_elevation_follows_the_measured_table_not_one_to_one(self):
        """2026-09-24 calibration (tools/tof_cam_edge_cal.py): servo degrees are NOT physical
        degrees. Against a vertical wall the tilt servo moves the 8x8 only ~0.90 deg per degree
        over 54-98 (64-108 in the old numbering); the table points themselves are reproduced exactly."""
        for tilt, elev in VL53L5CX_TILT_ELEVATION_TABLE:
            self.assertAlmostEqual(sensor_elevation_deg(tilt), elev)
        span = sensor_elevation_deg(54.0) - sensor_elevation_deg(98.0)
        self.assertAlmostEqual(span / 44.0, 0.90, delta=0.02)

    def test_none_falls_back_to_the_reference(self):
        """Never commanded -- assume the configured scan position rather than inventing an angle."""
        self.assertAlmostEqual(sensor_elevation_deg(None), float(VL53L5CX_TILT_SENSOR_DEG))

    def test_escape_tilt_matches_the_measured_floor_sweep(self):
        """Sanity-check ESCAPE_SECTOR_TILT_DEG against the 2026-09-24 floor sweep (analyze-floor,
        maps/tofcal_wall/floor), which measured the 8x8 at ~-27 deg at servo 124 -- the boresight
        meets the floor ~70 cm out from the 33 cm sensor height."""
        elev = sensor_elevation_deg(float(ESCAPE_SECTOR_TILT_DEG))
        self.assertAlmostEqual(elev, -27.3, delta=2.0)
        boresight_floor_cm = floor_range_mm(elev) / 10.0
        self.assertGreater(boresight_floor_cm, 60.0)
        self.assertLess(boresight_floor_cm, 85.0)


class FloorVersusLowObstacleTest(unittest.TestCase):
    """The claim the whole fix rests on: with the true elevation, a floor return projects to z~=0
    and a low object projects to its real height -- so the height band separates them even though
    their RANGES are nearly identical, which is exactly what the screenshot showed."""

    def test_floor_return_projects_to_about_zero_height(self):
        elev = sensor_elevation_deg(float(ESCAPE_SECTOR_TILT_DEG))
        xyz = zone_to_robot_xyz(BORESIGHT_ROW, CENTRE_COL, floor_range_mm(elev), 90.0, tilt_sensor_deg=elev)
        self.assertIsNotNone(xyz)
        assert xyz is not None
        self.assertLess(abs(xyz[2]), float(ESCAPE_SECTOR_MIN_HEIGHT_CM), "floor must fall BELOW the band")

    def test_a_low_box_at_similar_range_lands_inside_the_band(self):
        """A box top intercepts the same ray SHORT of the floor, so its range is only slightly less
        -- indistinguishable by range, obvious by height."""
        elev = sensor_elevation_deg(float(ESCAPE_SECTOR_TILT_DEG))
        floor_mm = floor_range_mm(elev)
        box_height_cm = 12.0
        box_mm = ((VL53L5CX_HEIGHT_CM - box_height_cm) / math.sin(math.radians(abs(elev)))) * 10.0
        self.assertLess(abs(box_mm - floor_mm) / floor_mm, 0.4, "ranges are close -- that is the point")

        xyz = zone_to_robot_xyz(BORESIGHT_ROW, CENTRE_COL, box_mm, 90.0, tilt_sensor_deg=elev)
        self.assertIsNotNone(xyz)
        assert xyz is not None
        self.assertGreaterEqual(xyz[2], float(ESCAPE_SECTOR_MIN_HEIGHT_CM))
        self.assertLessEqual(xyz[2], float(ESCAPE_SECTOR_MAX_HEIGHT_CM))

    def test_the_stale_constant_misjudges_a_tilted_frame(self):
        """Regression for the actual bug: score the SAME floor return with the fixed constant while
        the head is tilted down, and it lands inside the obstacle band -- floor reported as a wall."""
        elev = sensor_elevation_deg(float(ESCAPE_SECTOR_TILT_DEG))
        floor_mm = floor_range_mm(elev)

        correct = zone_to_robot_xyz(BORESIGHT_ROW, CENTRE_COL, floor_mm, 90.0, tilt_sensor_deg=elev)
        stale = zone_to_robot_xyz(
            BORESIGHT_ROW, CENTRE_COL, floor_mm, 90.0, tilt_sensor_deg=float(VL53L5CX_TILT_SENSOR_DEG)
        )
        assert correct is not None and stale is not None
        self.assertLess(abs(correct[2]), float(ESCAPE_SECTOR_MIN_HEIGHT_CM))
        self.assertGreater(
            stale[2],
            correct[2] + 20.0,
            "the stale constant should place the floor tens of cm too high -- that is the defect",
        )


if __name__ == "__main__":
    unittest.main()
