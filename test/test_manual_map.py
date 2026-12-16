# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""behaviors/manual_map.py: the operator-driven mapping state (`robo manual-map`).

Two things matter: the 360 scan reuses explore's sweep without driving toward tags, and tag marking
only happens once the robot is MEASURED still (wheels, gyro, head) for the settle window -- key
release is not stillness, the chassis coasts after the jog deadman cuts the motors.
"""

import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from behaviors import manual_map
from config import (
    CAM_HOME_PAN_DEG,
    MANUAL_MAP_MARK_EVERY_SEC,
    MANUAL_MAP_MARK_MOVE_DEG,
    MANUAL_MAP_MARK_MOVE_IN,
    MANUAL_MAP_MARK_STILL_SEC,
    OWW_COMMAND_SCAN360,
    STATE_IDLE,
    STATE_MANUAL_MAP,
)


class _Hub:
    def __init__(self, left=0.0, right=0.0, heading=0.0, have_data=True, proximity_enable=True):
        self.left, self.right, self.heading = left, right, heading
        self.have_data = have_data
        self.proximity_enable = proximity_enable

    def latest_encoder(self):
        return {"left_inches": self.left, "right_inches": self.right} if self.have_data else None

    def latest_imu(self):
        return {"heading_deg_total": self.heading} if self.have_data else None


def _still_check(state, hub, now, moving=False, head_moved=0.0, pan=CAM_HOME_PAN_DEG):
    with patch("behaviors.manual_map.head_moved_at", return_value=head_moved), \
         patch("behaviors.manual_map.last_requested_angle", return_value=pan):
        return manual_map._stationary_for_marking(state, moving, now, hub)


class TestStationaryForMarking(unittest.TestCase):
    def test_not_still_until_the_settle_window_has_passed(self):
        hub, state = _Hub(), {}
        self.assertFalse(_still_check(state, hub, 100.0))  # first sample seeds the reference
        self.assertFalse(_still_check(state, hub, 100.0 + MANUAL_MAP_MARK_STILL_SEC - 0.1))
        self.assertTrue(_still_check(state, hub, 100.0 + MANUAL_MAP_MARK_STILL_SEC + 0.1))

    def test_wheel_travel_restarts_the_settle_clock(self):
        hub, state = _Hub(), {}
        _still_check(state, hub, 100.0)
        hub.left += MANUAL_MAP_MARK_MOVE_IN + 0.01  # coasting after key release
        self.assertFalse(_still_check(state, hub, 105.0))
        self.assertFalse(_still_check(state, hub, 105.0 + MANUAL_MAP_MARK_STILL_SEC - 0.1))
        self.assertTrue(_still_check(state, hub, 105.0 + MANUAL_MAP_MARK_STILL_SEC + 0.1))

    def test_heading_change_restarts_the_settle_clock(self):
        hub, state = _Hub(), {}
        _still_check(state, hub, 100.0)
        hub.heading += MANUAL_MAP_MARK_MOVE_DEG + 0.1
        self.assertFalse(_still_check(state, hub, 105.0))

    def test_sub_threshold_creep_accumulates_against_the_fixed_reference(self):
        hub, state = _Hub(), {}
        _still_check(state, hub, 100.0)
        step = MANUAL_MAP_MARK_MOVE_IN * 0.4
        results = []
        for i in range(1, 4):
            hub.left += step
            results.append(_still_check(state, hub, 100.0 + i * 10.0))
        # 0.4x and 0.8x of the threshold are still "still"; 1.2x total has crossed it.
        self.assertEqual(results, [True, True, False])

    def test_missing_sensor_data_counts_as_moving(self):
        hub, state = _Hub(have_data=False), {}
        self.assertFalse(_still_check(state, hub, 100.0))
        self.assertFalse(_still_check(state, hub, 500.0))
        self.assertFalse(_still_check({}, None, 500.0))

    def test_jog_active_blocks_marking_even_if_sensors_are_flat(self):
        hub, state = _Hub(), {}
        _still_check(state, hub, 100.0)
        self.assertFalse(_still_check(state, hub, 200.0, moving=True))

    def test_recent_head_motion_blocks_marking(self):
        hub, state = _Hub(), {}
        _still_check(state, hub, 100.0)
        self.assertFalse(_still_check(state, hub, 200.0, head_moved=199.9))
        self.assertTrue(_still_check(state, hub, 200.0, head_moved=100.0))

    def test_off_centre_pan_blocks_marking(self):
        hub, state = _Hub(), {}
        _still_check(state, hub, 100.0)
        self.assertFalse(_still_check(state, hub, 200.0, pan=CAM_HOME_PAN_DEG + 10.0))
        self.assertFalse(_still_check(state, hub, 200.0, pan=None))


def _run(verbal=0, hub=None, mark_state=None, moving=False, now=1000.0, **kw):
    mapper = MagicMock()
    vision = MagicMock()
    marked = set()
    with patch("behaviors.manual_map.monotonic", return_value=now), \
         patch("behaviors.manual_map.head_moved_at", return_value=0.0), \
         patch("behaviors.manual_map.last_requested_angle", return_value=CAM_HOME_PAN_DEG), \
         patch("behaviors.manual_map.speak_status"), \
         patch("behaviors.manual_map.require_motion_ok", return_value=kw.pop("battery_ok", True)), \
         patch("navigation.allStop") as stop, \
         patch("behaviors.manual_map.auto_mark_visible_tags") as mark, \
         patch("behaviors.manual_map._viewpoint_surround_sweep", return_value=kw.pop("sweep_done", True)) as sweep:
        out = manual_map.run_manual_map_mode(
            sensorHub=hub or _Hub(), mapper=mapper, servokit=None, verbalCommand=verbal,
            servo_pan_channel=1, vision_proxy=vision, marked_tag_ids=marked,
            moving_fn=lambda: moving, mark_state=mark_state if mark_state is not None else {},
        )
    return SimpleNamespace(out=out, mapper=mapper, vision=vision, stop=stop, mark=mark, sweep=sweep)


class TestRunManualMapMode(unittest.TestCase):
    def test_plain_tick_stays_in_manual_map_and_saves_periodically(self):
        r = _run()
        self.assertEqual(r.out, STATE_MANUAL_MAP)
        r.mapper.maybe_save.assert_called_once()
        r.sweep.assert_not_called()

    def test_apriltag_mode_is_requested_every_tick(self):
        r = _run()
        r.vision.set_mode.assert_called_once()

    def test_no_marking_on_the_first_tick(self):
        self.assertEqual(_run().mark.call_count, 0)

    def test_marks_once_the_robot_has_settled_and_rate_limits(self):
        state = {}
        _run(mark_state=state, now=1000.0)
        r = _run(mark_state=state, now=1000.0 + MANUAL_MAP_MARK_STILL_SEC + 0.1)
        self.assertEqual(r.mark.call_count, 1)
        r = _run(mark_state=state, now=1000.0 + MANUAL_MAP_MARK_STILL_SEC + 0.2)
        self.assertEqual(r.mark.call_count, 0)  # inside MANUAL_MAP_MARK_EVERY_SEC
        r = _run(mark_state=state, now=1000.0 + MANUAL_MAP_MARK_STILL_SEC + 0.1 + MANUAL_MAP_MARK_EVERY_SEC + 0.1)
        self.assertEqual(r.mark.call_count, 1)

    def test_never_marks_while_jogging(self):
        state = {}
        _run(mark_state=state, now=1000.0, moving=True)
        r = _run(mark_state=state, now=2000.0, moving=True)
        self.assertEqual(r.mark.call_count, 0)

    def test_scan360_runs_explores_sweep_without_approaching_tags(self):
        r = _run(verbal=OWW_COMMAND_SCAN360)
        self.assertEqual(r.out, STATE_MANUAL_MAP)
        r.sweep.assert_called_once()
        self.assertFalse(r.sweep.call_args.kwargs["approach_new_tags"])
        r.mapper.save.assert_called_once()

    def test_scan360_cut_short_stops_and_returns_idle(self):
        r = _run(verbal=OWW_COMMAND_SCAN360, sweep_done=False)
        self.assertEqual(r.out, STATE_IDLE)
        r.stop.assert_called_once()
        r.mapper.save.assert_called_once()

    def test_scan360_refused_on_low_battery_or_missing_hardware(self):
        r = _run(verbal=OWW_COMMAND_SCAN360, battery_ok=False)
        self.assertEqual(r.out, STATE_MANUAL_MAP)
        r.sweep.assert_not_called()
        r = _run(verbal=OWW_COMMAND_SCAN360, hub=_Hub(proximity_enable=False))
        self.assertEqual(r.out, STATE_MANUAL_MAP)
        r.sweep.assert_not_called()


if __name__ == "__main__":
    unittest.main()
