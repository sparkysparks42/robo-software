# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""behaviors/dock.py: line-frame geometry, the move planner's rules, when `robo dock` routes to the dock first, and
the dock/undock/obstacle-stop tokens."""

import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from behaviors import dock
from config import OWW_COMMAND_DOCK, OWW_COMMAND_OBSTACLE_STOP, OWW_COMMAND_UNDOCK, STATE_DOCK, STATE_GOTO
from mapping.head_geometry import camera_lens_xy, camera_yaw_deg, pan_for_camera_yaw_deg
from mapping.tag_map import range_for_tag_size
from test_injector import _parse_fifo_command

# A docked calibration like robot2's: 28.1 cm out, 2.4 cm left of the tag axis, 2.3 deg off square.
_DOCKED = {"DOCK_DOCKED_X_CM": 28.1, "DOCK_DOCKED_Y_CM": -2.4, "DOCK_DOCKED_HEADING_DEG": -2.3}


def _observe(x_d, y_d, heading_d, pan):
    """What the vision process reports for a robot at dock-frame (x_d, y_d, heading_d) with the head at `pan`:
    (range, bearing + = right, normal bearing + = right)."""
    lx, ly = camera_lens_xy(pan)
    t = math.radians(heading_d)
    lens_x = x_d + lx * math.cos(t) - ly * math.sin(t)
    lens_y = y_d + lx * math.sin(t) + ly * math.cos(t)
    cam = math.radians(heading_d + camera_yaw_deg(pan))
    fwd = math.cos(-cam) * -lens_x - math.sin(-cam) * -lens_y
    left = math.sin(-cam) * -lens_x + math.cos(-cam) * -lens_y
    return math.hypot(fwd, left), -math.degrees(math.atan2(left, fwd)), dock.wrap_deg(math.degrees(cam))


class GeometryTests(unittest.TestCase):
    def test_docked_calibration_reads_back_as_the_line_origin(self):
        with patch.multiple(dock, **_DOCKED):
            pan = pan_for_camera_yaw_deg(0.0)
            heading_d = 180.0 + _DOCKED["DOCK_DOCKED_HEADING_DEG"]
            rng, brg, normal = _observe(_DOCKED["DOCK_DOCKED_X_CM"], _DOCKED["DOCK_DOCKED_Y_CM"], heading_d, pan)
            h = dock.heading_d_from_normal(normal, pan)
            x_l, y_l, err = dock.line_pose(*dock.dock_frame_position(*dock.tag_in_robot(rng, brg, pan), h), h)
        self.assertAlmostEqual(x_l, 0.0, places=6)
        self.assertAlmostEqual(y_l, 0.0, places=6)
        self.assertAlmostEqual(err, 0.0, places=6)

    def test_pose_round_trips_through_a_turned_head(self):
        for x_d, y_d, heading_d in ((120.0, 20.0, 170.0), (90.0, -15.0, -165.0), (60.0, 0.0, 180.0)):
            yaw = math.degrees(math.atan2(-y_d, -x_d)) - heading_d
            pan = pan_for_camera_yaw_deg(dock.wrap_deg(yaw))
            rng, brg, normal = _observe(x_d, y_d, heading_d, pan)
            h = dock.heading_d_from_normal(normal, pan)
            got_x, got_y = dock.dock_frame_position(*dock.tag_in_robot(rng, brg, pan), h)
            self.assertAlmostEqual(got_x, x_d, places=6)
            self.assertAlmostEqual(got_y, y_d, places=6)
            self.assertAlmostEqual(dock.wrap_deg(h - heading_d), 0.0, places=6)

    def test_weighted_median_keeps_angles_across_180_together(self):
        median = dock.weighted_circular_median_deg([(179.0, 1.0), (-179.0, 1.0), (178.0, 5.0)])
        self.assertAlmostEqual(median, 178.0)
        self.assertIsNone(dock.weighted_circular_median_deg([]))

    def test_dock_tag_range_scales_to_its_size(self):
        with patch("mapping.tag_map.TAG_SIZES_CM", {5: 6.0}):
            self.assertAlmostEqual(range_for_tag_size(25.0, 5), 15.0)
            self.assertAlmostEqual(range_for_tag_size(25.0, 0), 25.0)


class PlanTests(unittest.TestCase):
    def test_never_reverses(self):
        for x in (5.0, 15.0, 21.0, 30.0, 45.0, 60.0, 80.0, 150.0):
            for y in (-40.0, -6.0, -1.0, 0.0, 2.5, 7.0, 40.0):
                for err in (-30.0, -4.0, 0.0, 4.0, 30.0):
                    move = dock.plan_move(x, y, err)
                    self.assertIn(move[0], ("final", "square", "step", "drive", "go"), move)
                    if move[0] in ("step", "drive", "go"):
                        self.assertGreaterEqual(move[-1], 0.0, (x, y, err, move))

    def test_lined_up_at_the_straight_in_point_goes_straight_on(self):
        self.assertEqual(dock.plan_move(dock.DOCK_STRAIGHT_FROM_CM, 0.5, 1.0), ("final",))

    def test_off_the_line_at_the_straight_in_point_goes_around(self):
        move = dock.plan_move(dock.DOCK_STRAIGHT_FROM_CM, 3.0, 0.0)
        self.assertEqual(move[0], "go")
        # Out and back toward the line: facing away from the dock, toward the miss's other side.
        self.assertLess(abs(move[1]), 90.0)
        self.assertLess(move[1], 0.0)

    def test_steps_turn_a_little_and_aim_at_the_line(self):
        kind, heading, cm = dock.plan_move(45.0, 2.0, 0.0)
        self.assertEqual(kind, "step")
        self.assertGreater(heading, 0.0)  # right of the line: aim left (CCW)
        self.assertLessEqual(abs(heading), dock.DOCK_STEP_MAX_TURN_DEG)
        self.assertEqual(cm, dock.DOCK_STEP_CM)

    def test_aim_tapers_to_nothing_at_the_straight_in_point(self):
        _, near, _ = dock.plan_move(dock.DOCK_STRAIGHT_FROM_CM + 2.0, 1.9, 0.0)
        _, far, _ = dock.plan_move(dock.DOCK_STRAIGHT_FROM_CM + 20.0, 1.9, 0.0)
        self.assertLess(abs(near), abs(far))
        self.assertLessEqual(abs(near), dock.DOCK_STEP_AIM_TAPER_DEG_PER_CM * 2.0 + 1e-9)

    def test_far_and_near_the_line_squares_then_drives(self):
        self.assertEqual(dock.plan_move(100.0, 2.0, 10.0), ("square",))
        kind, cm = dock.plan_move(100.0, 2.0, 1.0)
        self.assertEqual(kind, "drive")
        self.assertAlmostEqual(cm, 100.0 - dock.DOCK_STEP_START_CM)

    def test_far_and_a_few_cm_off_the_line_drives_in_along_it(self):
        kind, cm = dock.plan_move(100.0, dock.DOCK_FAR_MAX_LATERAL_CM - 1.0, 1.0)
        self.assertEqual(kind, "drive")
        self.assertAlmostEqual(cm, 100.0 - dock.DOCK_STEP_START_CM)

    def test_far_and_off_the_line_rejoins_it_at_the_zone(self):
        kind, heading, cm = dock.plan_move(150.0, 30.0, 0.0)
        self.assertEqual(kind, "go")
        self.assertLessEqual(abs(dock.wrap_deg(heading - 180.0)), dock.DOCK_INTERCEPT_MAX_DEG + 1e-9)
        self.assertGreater(cm, 0.0)


class GotoFirstTests(unittest.TestCase):
    # The dock tag on a wall facing -y (the map's tag 5 faces about -86 deg).
    _MARK = {"x_cm": 0.0, "y_cm": 100.0, "theta_deg": -90.0}

    def test_far_from_the_dock_goes_there_first(self):
        self.assertTrue(dock.goto_first((0.0, -150.0), self._MARK))

    def test_close_in_front_of_the_dock_approaches_from_here(self):
        self.assertFalse(dock.goto_first((10.0, 100.0 - dock.DOCK_GOTO_SKIP_CM + 5.0), self._MARK))

    def test_close_but_behind_the_tag_wall_goes_there_first(self):
        self.assertTrue(dock.goto_first((0.0, 150.0), self._MARK))

    def test_no_pose_or_mark_approaches_from_here(self):
        self.assertFalse(dock.goto_first(None, self._MARK))
        self.assertFalse(dock.goto_first((0.0, -150.0), None))


class StartDockTests(unittest.TestCase):
    """`robo dock` and the low-battery return home start the same way (start_dock)."""

    _MARK = {5: {"x_cm": 0.0, "y_cm": 100.0, "theta_deg": -90.0}}

    def _start(self, x, y, *, has_map=True, marks=None, **kw):
        mapper = SimpleNamespace(pose=SimpleNamespace(x_cm=x, y_cm=y, theta_deg=0.0))
        with patch.object(dock, "read_persisted_tag_marks", return_value=self._MARK if marks is None else marks), \
             patch.object(dock.os.path, "exists", return_value=has_map), \
             patch.object(dock, "DOCK_TAG_ID", 5):
            return dock.start_dock(mapper, **kw)

    def test_far_from_the_dock_routes_to_its_standoff(self):
        state, st = self._start(0.0, -150.0, battery_return=True)
        self.assertEqual(state, STATE_GOTO)
        self.assertEqual(st["target_tag_id"], 5)
        self.assertTrue(st["dock"] and st["battery_return"])
        self.assertEqual(st["standoff_cm"], dock.DOCK_GOTO_STANDOFF_CM)

    def test_near_the_dock_or_without_a_map_approaches_from_here(self):
        self.assertEqual(self._start(0.0, 20.0)[0], STATE_DOCK)
        self.assertEqual(self._start(0.0, -150.0, has_map=False)[0], STATE_DOCK)
        self.assertEqual(self._start(0.0, -150.0, marks={})[0], STATE_DOCK)


class TokenTests(unittest.TestCase):
    def test_dock_tokens(self):
        self.assertEqual(_parse_fifo_command("DOCK"), OWW_COMMAND_DOCK)
        self.assertEqual(_parse_fifo_command("dock --check"), (OWW_COMMAND_DOCK, ("check",)))
        self.assertEqual(_parse_fifo_command("DOCK --here"), (OWW_COMMAND_DOCK, ("here",)))
        self.assertEqual(_parse_fifo_command("UNDOCK"), OWW_COMMAND_UNDOCK)

    def test_obstacle_stop_tokens(self):
        self.assertEqual(_parse_fifo_command("OBSTACLE_STOP off"), (OWW_COMMAND_OBSTACLE_STOP, (False,)))
        self.assertEqual(_parse_fifo_command("obstacle_stop ON"), (OWW_COMMAND_OBSTACLE_STOP, (True,)))
        self.assertIsNone(_parse_fifo_command("OBSTACLE_STOP maybe"))


if __name__ == "__main__":
    unittest.main()
