# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Pan/tilt head geometry, as calibrated on hardware 2026-09-24 (tools/tof_cam_edge_cal.py).

Pins the measured model rather than re-deriving it: the old assumptions (pan 90 = straight ahead,
1 servo degree = 1 real degree, the sensor turning about its own centre, the 8x8 range measured along
each zone's ray, the camera lens at the spin centre) were each wrong by enough to matter -- a flat
wall re-projected through them scattered by 4.5 cm rms and sat 4 deg rotated; 1.3 cm and 0.2 deg
through this model (tof_cam_edge_cal.py check-wall).
"""

import unittest
from unittest.mock import patch

from config import (
    CAM_HOME_PAN_DEG,
    CAM_STRAIGHT_PAN_DEG,
    CAMERA_FORWARD_OFFSET_CM,
    VL53L5CX_FORWARD_OFFSET_CM,
    VL53L5CX_HEIGHT_CM,
    VL53L5CX_LATERAL_OFFSET_CM,
    VL53L5CX_PAN_GAIN,
    VL53L5CX_PAN_ZERO_DEG,
    VL53L5CX_TILT_SENSOR_DEG,
)
from mapping.camera_overlay import _zone_pixel_rect
from mapping.head_geometry import (
    _tof_table_elevation_deg,
    camera_elevation_deg,
    camera_lens_xy,
    camera_yaw_deg,
    head_yaw_deg,
    pan_for_camera_yaw_deg,
    tilt_for_sensor_elevation_deg,
)
from mapping.sweep import sensor_elevation_deg, sensor_pose_robot, zone_to_robot_xyz
from mapping.tag_map import camera_to_robot_observation, robot_to_camera_observation

# A measured-style camera pan table: uneven but rising steps, like a real servo's.
_PAN_TABLE = ((70.0, -21.0), (80.0, -11.5), (90.0, -1.2), (91.0, -0.2), (92.0, 1.7), (100.0, 9.8), (110.0, 21.0))


class PanTableTest(unittest.TestCase):
    """CAMERA_PAN_YAW_TABLE (config_local.py): the camera's yaw is read off the measured table, the 8x8's
    follows from it, and the inverse returns the servo command."""

    def setUp(self):
        p = patch("mapping.head_geometry.CAMERA_PAN_YAW_TABLE", _PAN_TABLE)
        p.start()
        self.addCleanup(p.stop)

    def test_camera_yaw_is_the_table_at_its_points_and_between_them(self):
        self.assertAlmostEqual(camera_yaw_deg(90.0), -1.2)
        self.assertAlmostEqual(camera_yaw_deg(91.5), 0.75)
        self.assertAlmostEqual(camera_yaw_deg(85.0), (-11.5 - 1.2) / 2)

    def test_8x8_points_its_offset_from_the_camera(self):
        with patch("mapping.head_geometry.VL53L5CX_CAM_YAW_DEG", -0.4):
            self.assertAlmostEqual(head_yaw_deg(90.0), -1.2 + 0.4)

    def test_inverse_returns_the_servo_command(self):
        for pan in (70.0, 84.3, 91.0, 91.7, 103.0, 110.0):
            self.assertAlmostEqual(pan_for_camera_yaw_deg(camera_yaw_deg(pan)), pan, places=9)
        self.assertAlmostEqual(pan_for_camera_yaw_deg(0.0), 91.0 + 0.2 / 1.9)

    def test_past_the_ends_it_extends_along_the_last_10_degrees(self):
        """Not along a single end step, which on a servo can be 0.1 or 2 deg."""
        self.assertAlmostEqual(camera_yaw_deg(120.0), 21.0 + 10.0 * (21.0 - 9.8) / 10.0)
        self.assertAlmostEqual(camera_yaw_deg(60.0), -21.0 - 10.0 * (-11.5 + 21.0) / 10.0)
        self.assertAlmostEqual(pan_for_camera_yaw_deg(camera_yaw_deg(125.0)), 125.0, places=9)


_TILT_TABLE = ((80.0, 8.0), (85.0, 4.1), (90.0, -0.6), (95.0, -5.2), (100.0, -10.0))


class TiltTableTest(unittest.TestCase):
    """CAMERA_TILT_ELEVATION_TABLE: the camera's elevation is read off it, past its ends it follows the 8x8
    table's shape, and the 8x8 looks VL53L5CX_CAM_PITCH_DEG from it; without one, the camera's elevation is the
    8x8's own table."""

    def test_without_a_table_the_camera_is_the_8x8(self):
        with patch("mapping.head_geometry.CAMERA_TILT_ELEVATION_TABLE", None):
            for tilt in (60.0, 90.0, 120.0, None):
                self.assertEqual(camera_elevation_deg(tilt), sensor_elevation_deg(tilt))

    def test_inside_the_table_it_interpolates(self):
        with patch("mapping.head_geometry.CAMERA_TILT_ELEVATION_TABLE", _TILT_TABLE):
            self.assertAlmostEqual(camera_elevation_deg(90.0), -0.6)
            self.assertAlmostEqual(camera_elevation_deg(92.5), (-0.6 - 5.2) / 2)

    def test_with_a_table_the_8x8_looks_its_pitch_offset_from_the_camera(self):
        with patch("mapping.head_geometry.CAMERA_TILT_ELEVATION_TABLE", _TILT_TABLE), \
                patch("mapping.head_geometry.VL53L5CX_CAM_PITCH_DEG", -2.4), \
                patch("mapping.head_geometry.VL53L5CX_TILT_SENSOR_DEG", -3.0):
            self.assertAlmostEqual(sensor_elevation_deg(90.0), -0.6 - 2.4)
            self.assertAlmostEqual(sensor_elevation_deg(120.0), camera_elevation_deg(120.0) - 2.4)
            self.assertEqual(sensor_elevation_deg(None), -3.0)
            for tilt in (60.0, 83.0, 90.0, 99.5, 125.0):
                self.assertAlmostEqual(tilt_for_sensor_elevation_deg(sensor_elevation_deg(tilt)), tilt, places=6)

    def test_past_the_ends_it_follows_the_8x8_shape_from_the_table_end(self):
        with patch("mapping.head_geometry.CAMERA_TILT_ELEVATION_TABLE", _TILT_TABLE):
            self.assertAlmostEqual(camera_elevation_deg(120.0),
                                   -10.0 + _tof_table_elevation_deg(120.0) - _tof_table_elevation_deg(100.0))
            self.assertAlmostEqual(camera_elevation_deg(70.0),
                                   8.0 + _tof_table_elevation_deg(70.0) - _tof_table_elevation_deg(80.0))
            self.assertAlmostEqual(camera_elevation_deg(100.0), -10.0)


class PanModelTest(unittest.TestCase):
    def test_measured_zero_points_straight_ahead(self):
        self.assertAlmostEqual(head_yaw_deg(VL53L5CX_PAN_ZERO_DEG), 0.0)

    def test_higher_pan_is_left_and_over_rotates(self):
        """Higher pan = LEFT (CCW, +) -- the 2026-09-16 hardware sign finding -- and the servo turns
        the head ~12% MORE than commanded."""
        self.assertAlmostEqual(head_yaw_deg(VL53L5CX_PAN_ZERO_DEG + 10.0), 10.0 * VL53L5CX_PAN_GAIN)
        self.assertGreater(VL53L5CX_PAN_GAIN, 1.05)

    def test_pan_90_is_the_8x8_zero(self):
        self.assertAlmostEqual(head_yaw_deg(90.0), 0.0, places=9)

    def test_camera_sits_right_of_the_8x8_so_straight_ahead_is_left_of_home(self):
        """Re-measured against the calibrated camera (2026-12-09) the 8x8's zones look 2.5 deg left of
        the camera's axis, so with the 8x8's zero at home the camera looks 2.5 deg RIGHT at
        CAM_HOME_PAN_DEG (90) and straight ahead at pan 90 + 2.5 / 1.124 = ~92.2."""
        self.assertAlmostEqual(camera_yaw_deg(CAM_STRAIGHT_PAN_DEG), 0.0, places=9)
        self.assertAlmostEqual(CAM_STRAIGHT_PAN_DEG, 92.22, delta=0.05)
        self.assertAlmostEqual(camera_yaw_deg(CAM_HOME_PAN_DEG), -2.5, delta=0.1)


class SensorPoseTest(unittest.TestCase):
    def test_home_pose_is_the_configured_offsets(self):
        x, y, z, yaw = sensor_pose_robot(VL53L5CX_PAN_ZERO_DEG, VL53L5CX_TILT_SENSOR_DEG)
        self.assertAlmostEqual(x, VL53L5CX_FORWARD_OFFSET_CM)
        self.assertAlmostEqual(y, VL53L5CX_LATERAL_OFFSET_CM)
        self.assertAlmostEqual(z, VL53L5CX_HEIGHT_CM)
        self.assertAlmostEqual(yaw, 0.0)

    def test_tilting_down_lowers_and_pulls_back_the_sensor(self):
        """The 8x8 sits ~10.8 cm ahead of the tilt axis, so aiming down swings it down and back."""
        x0, _, z0, _ = sensor_pose_robot(VL53L5CX_PAN_ZERO_DEG, VL53L5CX_TILT_SENSOR_DEG)
        x1, _, z1, _ = sensor_pose_robot(VL53L5CX_PAN_ZERO_DEG, sensor_elevation_deg(140.0))
        self.assertLess(z1, z0 - 3.0)
        self.assertLess(x1, x0 - 1.0)

    def test_camera_lens_is_ahead_of_the_8x8_at_straight_ahead(self):
        lx, ly = camera_lens_xy(VL53L5CX_PAN_ZERO_DEG)
        self.assertAlmostEqual(lx, CAMERA_FORWARD_OFFSET_CM)
        self.assertAlmostEqual(ly, 0.0)
        self.assertGreater(lx, VL53L5CX_FORWARD_OFFSET_CM)


class DepthRangeModelTest(unittest.TestCase):
    """The VL53L5CX reports forward DEPTH per zone, not distance along the zone's ray: facing a
    flat wall squarely, every zone reads the same number. Treated as along-ray range (the old
    model), the outer zones would land ~6% short and the wall would bow toward the robot."""

    def test_equal_depths_straight_at_a_wall_land_on_one_flat_wall(self):
        elev = 0.0
        pan = VL53L5CX_PAN_ZERO_DEG
        xs = []
        for row in range(8):
            for col in range(8):
                xyz = zone_to_robot_xyz(row, col, 700.0, pan, tilt_sensor_deg=elev)
                assert xyz is not None
                xs.append(xyz[0])
        self.assertLess(max(xs) - min(xs), 0.01)
        self.assertAlmostEqual(xs[0], sensor_pose_robot(pan, elev)[0] + 70.0, places=6)

    def test_zone_orientation(self):
        """col 0 = physically right (-y), row 7 = physically top (+z) -- hardware-confirmed 2026-05-14."""
        pan, elev = VL53L5CX_PAN_ZERO_DEG, 0.0
        right = zone_to_robot_xyz(3, 0, 700.0, pan, tilt_sensor_deg=elev)
        left = zone_to_robot_xyz(3, 7, 700.0, pan, tilt_sensor_deg=elev)
        top = zone_to_robot_xyz(7, 3, 700.0, pan, tilt_sensor_deg=elev)
        bottom = zone_to_robot_xyz(0, 3, 700.0, pan, tilt_sensor_deg=elev)
        assert right and left and top and bottom
        self.assertLess(right[1], 0.0)
        self.assertGreater(left[1], 0.0)
        self.assertGreater(top[2], bottom[2])


class InverseModelTest(unittest.TestCase):
    """The inverses dance (behaviors/dance.py) aims the head with: servo position for a wanted physical yaw
    or elevation."""

    def test_pan_and_tilt_inverses_round_trip(self):
        for pan in (75, 90, 105):
            self.assertAlmostEqual(pan_for_camera_yaw_deg(camera_yaw_deg(pan)), pan)
        for tilt in (75, 90, 95):
            self.assertAlmostEqual(tilt_for_sensor_elevation_deg(sensor_elevation_deg(tilt)), tilt)


class TagObservationTest(unittest.TestCase):
    def test_round_trip_is_exact(self):
        for pan in (60.0, CAM_HOME_PAN_DEG, 130.0):
            for rng, brg, nrm in ((40.0, -20.0, 170.0), (150.0, 5.0, -175.0), (300.0, 25.0, 160.0)):
                back = camera_to_robot_observation(*robot_to_camera_observation(rng, brg, nrm, pan), pan)
                self.assertAlmostEqual(back[0], rng, places=9)
                self.assertAlmostEqual(back[1], brg, places=9)
                assert back[2] is not None
                self.assertAlmostEqual(back[2], nrm, places=9)

    def test_tag_dead_ahead_of_centre_seen_from_home(self):
        """What the camera at home reports for a tag 100 cm dead ahead of the spin centre: ~12.7 cm
        shorter (the lens is ahead of centre) and ~1.2 deg to the LEFT (home looks ~1.2 deg right).
        The old arithmetic used those raw numbers as the robot-centre observation."""
        cam_range, cam_bearing, cam_normal = robot_to_camera_observation(100.0, 0.0, 180.0, CAM_HOME_PAN_DEG)
        self.assertAlmostEqual(cam_range, 100.0 - CAMERA_FORWARD_OFFSET_CM, delta=0.2)
        self.assertLess(cam_bearing, -1.0)
        rng, brg, nrm = camera_to_robot_observation(cam_range, cam_bearing, cam_normal, CAM_HOME_PAN_DEG)
        self.assertAlmostEqual(rng, 100.0, places=9)
        self.assertAlmostEqual(brg, 0.0, places=9)
        assert nrm is not None
        self.assertAlmostEqual(abs(nrm), 180.0, places=9)

    def test_same_tag_from_different_pans_resolves_to_the_same_place(self):
        truth = (120.0, -10.0, 175.0)
        for pan in (70.0, CAM_HOME_PAN_DEG, 115.0):
            seen = robot_to_camera_observation(*truth, pan)
            got = camera_to_robot_observation(*seen, pan)
            self.assertAlmostEqual(got[0], truth[0], places=9)
            self.assertAlmostEqual(got[1], truth[1], places=9)
        # and the old 1:1-about-home arithmetic does NOT (the bug this replaces)
        seen = robot_to_camera_observation(*truth, 70.0)
        old_bearing = seen[1] + (CAM_HOME_PAN_DEG - 70.0)
        self.assertGreater(abs(old_bearing - truth[1]), 0.5)


class OverlayAlignmentTest(unittest.TestCase):
    """Zone column centres against the post sweep at 48 in, re-measured 2026-10-01 on UNDISTORTED
    frames (per-column median over the rows that saw the post, maps/tofcal_48in_undist). Outer
    columns are loose because ZONE_FOV_H_DEG (5.85) is a touch under the re-measured ~6.0.
    Measured with robot1's OV9281, so its intrinsics are pinned here (config's default model is
    the OV5647; robot1 selects the OV9281 in its untracked config_local.py)."""

    MEASURED_COLUMN_X = (613.1, 534.1, 470.3, 394.1, 325.0, 257.9, 176.2, 92.0)

    def test_column_centres_match_the_measured_sweep(self):
        # The sweep was taken on robot1's earlier head and undistorted 640x480 frames: pin the pinhole and the
        # 8x8 geometry (yaw -0.1, 5.85 deg zones) it was made with.
        k = {"fx": 680.0, "fy": 680.0, "cx": 359.92, "cy": 228.67}
        with patch.multiple(
            "mapping.camera_overlay", CAMERA_FX=k["fx"], CAMERA_FY=k["fy"], CAMERA_CX=k["cx"], CAMERA_CY=k["cy"],
            VL53L5CX_CAM_YAW_DEG=-0.1, VL53L5CX_ZONE_FOV_H_DEG=5.85,
        ):
            for col, measured in enumerate(self.MEASURED_COLUMN_X):
                x1, _, x2, _ = _zone_pixel_rect(3, col)
                tol = 15.0 if col in (0, 7) else 8.0  # col 0's rect is also clipped at the frame edge
                self.assertLess(abs(0.5 * (x1 + x2) - measured), tol, f"column {col}")


if __name__ == "__main__":
    unittest.main()
