# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""behaviors/scan.py: the map patrol (patrol_tick) and `robo scan`'s tick (run_scan_mode).

Patches behaviors.scan's own bound names (read_persisted_grid, select_patrol_stop, run_live_sweep,
localize_before_roaming, the tag helpers, speak_status) and navigation's module-level primitives."""

import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from behaviors.scan import new_scan_state, patrol_tick, run_scan_mode
from mapping.map2d import SimpleMapper
from mapping.patrol import PatrolChoice
from mapping.runtime import MappingWorker


def _make_worker():
    return MappingWorker(
        SimpleMapper(),
        proximity_edge_distance_cm=10.0,
        proximity_stop_distance_cm=10.0,
        proximity_left_forward_cm=0.0,
        proximity_left_lateral_cm=0.0,
        proximity_right_forward_cm=0.0,
        proximity_right_lateral_cm=0.0,
        proximity_sensor_pitch_down_deg=0.0,
    )


def _result(ok=True, status="completed", reason="ok"):
    return SimpleNamespace(ok=ok, status=status, reason=reason, detail={})


_GRID = (np.full((40, 40), -3.0), 5.0, 10, 10)  # all free; cell (10, 10) is the world origin


def _tick(worker, state, **overrides):
    kwargs = dict(
        mapper=worker, servokit=None, imuReader=None, encoderTracker=None, sensorHub=None,
        servo_pan_channel=1, vision_proxy=None, marked_tag_ids=set(),
    )
    kwargs.update(overrides)
    return patrol_tick("scan", state, **kwargs)


class _QuietLook:
    """Patches the look at a stop down to its observable effects."""

    def __enter__(self):
        self._patches = [
            patch("behaviors.scan.run_live_sweep", return_value=[{"x_cm": 1.0, "y_cm": 0.0}]),
            patch("behaviors.scan.servoMove"),
            patch("behaviors.scan.wait_cancelled", return_value=False),
            patch("behaviors.scan.auto_mark_visible_tags"),
            patch("behaviors.scan.en_route_fix_due", return_value=None),
        ]
        mocks = [p.start() for p in self._patches]
        self.sweep, _servo, _wait, self.mark, _due = mocks
        return self

    def __exit__(self, *exc):
        for p in self._patches:
            p.stop()


class LocalizeGateTest(unittest.TestCase):
    def test_first_tick_localizes_once_and_keeps_going(self):
        state = new_scan_state()
        worker = _make_worker()
        with patch("behaviors.scan.localize_before_roaming", return_value=False) as localize, \
             patch("behaviors.scan.speak_status") as speak, \
             patch("navigation.abort_requested", return_value=False):
            self.assertTrue(_tick(worker, state))
        localize.assert_called_once()
        speak.assert_called_once_with("Continuing without a tag fix")
        self.assertTrue(state["localize_done"])

    def test_handed_off_state_skips_the_search(self):
        state = new_scan_state(localized=True)
        with patch("behaviors.scan.localize_before_roaming") as localize, \
             patch("behaviors.scan.read_persisted_grid", return_value=None), \
             patch("behaviors.scan.speak_status"):
            _tick(_make_worker(), state)
        localize.assert_not_called()


class PlanningTest(unittest.TestCase):
    def test_no_map_ends_the_patrol(self):
        with patch("behaviors.scan.read_persisted_grid", return_value=None), \
             patch("behaviors.scan.speak_status") as speak:
            self.assertFalse(_tick(_make_worker(), new_scan_state(localized=True)))
        speak.assert_called_once_with("No map to patrol yet")

    def test_plans_a_route_to_the_chosen_stop_without_moving(self):
        state = new_scan_state(localized=True)
        choice = PatrolChoice((30, 10), [(10, 10), (30, 10)], np.zeros((40, 40), dtype=bool))
        with patch("behaviors.scan.read_persisted_grid", return_value=_GRID), \
             patch("behaviors.scan.select_patrol_stop", return_value=choice), \
             patch("navigation.robotDriveDistance") as drive:
            self.assertTrue(_tick(_make_worker(), state))
        drive.assert_not_called()
        self.assertEqual(state["target_cell"], (30, 10))
        self.assertEqual(len(state["path"]), 1)
        self.assertAlmostEqual(state["path"][0][0], 100.0)

    def test_recent_stops_are_passed_as_visited_cells(self):
        state = new_scan_state(localized=True)
        state["visits"] = [(50.0, 0.0)]
        with patch("behaviors.scan.read_persisted_grid", return_value=_GRID), \
             patch("behaviors.scan.select_patrol_stop", return_value=None) as select, \
             _QuietLook(), patch("navigation.abort_requested", return_value=False):
            _tick(_make_worker(), state)
        self.assertEqual(select.call_args.kwargs["visited_cells"], [(20, 10)])

    def test_nowhere_to_go_looks_around_then_stops(self):
        from config import SCAN_BOXED_IN_MAX_LOOKS
        state = new_scan_state(localized=True)
        worker = _make_worker()
        with patch("behaviors.scan.read_persisted_grid", return_value=_GRID), \
             patch("behaviors.scan.select_patrol_stop", return_value=None), \
             patch("behaviors.scan.speak_status") as speak, \
             patch("navigation.abort_requested", return_value=False), \
             _QuietLook() as look:
            for _ in range(SCAN_BOXED_IN_MAX_LOOKS):
                self.assertTrue(_tick(worker, state))
            self.assertFalse(_tick(worker, state))
        self.assertEqual(look.sweep.call_count, SCAN_BOXED_IN_MAX_LOOKS)
        speak.assert_called_once_with("I can't reach anywhere to patrol")


class DrivingTest(unittest.TestCase):
    def test_drives_one_line_then_looks_around_at_the_stop(self):
        state = new_scan_state(localized=True)
        state.update(path=[(50.0, 0.0)], target_cell=(20, 10), leg_start=(0.0, 0.0))
        worker = _make_worker()
        with patch("navigation.robotSpin") as spin, \
             patch("navigation.robotDriveDistance", return_value=_result()) as drive, \
             patch("navigation.abort_requested", return_value=False), \
             patch.object(worker, "update_from_point_cloud") as write, \
             _QuietLook() as look:
            self.assertTrue(_tick(worker, state))
        spin.assert_not_called()
        drive.assert_called_once()
        self.assertAlmostEqual(drive.call_args.args[0], 50.0 / 2.54, places=3)
        look.sweep.assert_called_once()
        write.assert_called_once()
        self.assertEqual(state["path"], [])
        self.assertIsNone(state["target_cell"])
        self.assertEqual(len(state["visits"]), 1)

    def test_a_turn_on_the_way_is_an_arc_not_a_spin(self):
        state = new_scan_state(localized=True)
        state.update(path=[(100.0, 0.0), (100.0, 100.0)], target_cell=(30, 30), leg_start=(0.0, 0.0))
        worker = _make_worker()
        with patch("navigation.robotSpin") as spin, \
             patch("navigation.robotDriveDistance", return_value=_result()) as drive, \
             patch("navigation.robotArcDistance", return_value=_result()), \
             patch("navigation.abort_requested", return_value=False):
            self.assertTrue(_tick(worker, state))
        spin.assert_not_called()
        drive.assert_called_once()
        self.assertLess(drive.call_args.args[0], 100.0 / 2.54)  # stops short of the corner for the arc

    def test_security_patrol_leaves_the_map_alone(self):
        state = new_scan_state(localized=True)
        state.update(path=[(50.0, 0.0)], target_cell=(20, 10), leg_start=(0.0, 0.0))
        worker = _make_worker()
        with patch("navigation.robotDriveDistance", return_value=_result()), \
             patch("navigation.abort_requested", return_value=False), \
             patch.object(worker, "update_from_point_cloud") as write, \
             _QuietLook() as look:
            self.assertTrue(_tick(worker, state, map_writes=False))
        write.assert_not_called()
        look.mark.assert_not_called()

    def test_abort_ends_the_patrol(self):
        state = new_scan_state(localized=True)
        state.update(path=[(50.0, 0.0)], target_cell=(20, 10), leg_start=(0.0, 0.0))
        with patch("navigation.robotDriveDistance") as drive, \
             patch("navigation.abort_requested", return_value=True):
            self.assertFalse(_tick(_make_worker(), state))
        drive.assert_not_called()


class RunScanModeTest(unittest.TestCase):
    def test_patrol_end_goes_idle_and_saves(self):
        from config import STATE_IDLE
        worker = _make_worker()
        with patch("behaviors.scan.require_mode_hardware", return_value=True), \
             patch("behaviors.scan.patrol_tick", return_value=False), \
             patch("navigation.abort_requested", return_value=False), \
             patch("navigation.allStop") as stop, \
             patch.object(worker, "save") as save:
            next_state = run_scan_mode(
                sensorHub=None, mapper=worker, servokit=None, imuReader=None, encoderTracker=None,
                verbalCommand=0, servo_pan_channel=1, scan_state=new_scan_state(),
            )
        self.assertEqual(next_state, STATE_IDLE)
        save.assert_called_once()
        stop.assert_called_once()

    def test_keeps_scanning_while_the_patrol_runs(self):
        from config import STATE_SCAN_SPACE
        worker = _make_worker()
        with patch("behaviors.scan.require_mode_hardware", return_value=True), \
             patch("behaviors.scan.patrol_tick", return_value=True), \
             patch("navigation.abort_requested", return_value=False), \
             patch.object(worker, "maybe_save"):
            next_state = run_scan_mode(
                sensorHub=None, mapper=worker, servokit=None, imuReader=None, encoderTracker=None,
                verbalCommand=0, servo_pan_channel=1, scan_state=new_scan_state(),
            )
        self.assertEqual(next_state, STATE_SCAN_SPACE)


if __name__ == "__main__":
    unittest.main(verbosity=2)
