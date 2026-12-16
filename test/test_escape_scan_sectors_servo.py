# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Regression test for navigation/escape.py's scan_sectors() (2026-08-28).

scan_sectors() used to move the tilt/pan servos with servoMove() -- a smooth 1deg/20ms sweep meant
for motion a human might be watching. Nobody watches a corner-escape sector scan; it is an
autonomous diagnostic sweep. Measured live: one scan_sectors() call (tilt down + 3 pans + tilt/pan
restore) issued 200+ individual real I2C bus commands under the smooth sweep, sustained bus
contention that showed up directly as elevated IMU read time during `robo scan`. Switched to
servoJump() (one instant write per move, same fix shape as the `robo cam center` case servoJump's
own docstring documents). Pinned here: every move in scan_sectors() uses servoJump, never
servoMove, and the count matches exactly one write per commanded position (tilt down, 3 pans,
pan restore, tilt restore = 6), not the dozens a smooth sweep would produce.

No hardware needed -- servo.servoJump/servoMove are patched out, sensorHub is a fake returning an
immediately-fresh frame so `_fresh_distance_array` never has to poll-wait.
"""

from __future__ import annotations

import unittest
from time import monotonic
from unittest.mock import Mock, patch

from config import AUTONOMOUS_TILT_MAX_DEG, ESCAPE_SECTOR_PAN_DEG, ESCAPE_SECTOR_TILT_DEG, SERVO_TILT
from navigation.escape import scan_sectors


def _fresh_sensor_hub():
    hub = Mock()
    hub.refresh_distance_array_now.side_effect = lambda: {
        "ts": monotonic(),
        "distance_mm": [1000] * 64,
        "target_status": [5] * 64,
    }
    return hub


class TestScanSectorsUsesServoJumpNotServoMove(unittest.TestCase):
    def test_servo_move_is_never_called(self):
        with patch("navigation.escape.servo.servoMove") as mock_move, \
             patch("navigation.escape.servo.servoJump"):
            scan_sectors("test", servokit=Mock(), sensorHub=_fresh_sensor_hub(), servo_pan_channel=1)
        mock_move.assert_not_called()

    def test_servo_jump_is_called_exactly_once_per_commanded_position(self):
        with patch("navigation.escape.servo.servoMove"), \
             patch("navigation.escape.servo.servoJump") as mock_jump:
            scan_sectors("test", servokit=Mock(), sensorHub=_fresh_sensor_hub(), servo_pan_channel=1)
        # tilt-down + one per ESCAPE_SECTOR_PAN_DEG entry + pan-restore + tilt-restore.
        expected_calls = 1 + len(ESCAPE_SECTOR_PAN_DEG) + 2
        self.assertEqual(mock_jump.call_count, expected_calls)

    def test_pan_and_tilt_are_always_restored_even_if_scoring_raises(self):
        """The tilt-down state is a safety concern (breaks the overhead guard) -- must be undone in
        a finally even when something inside the loop blows up."""
        with patch("navigation.escape.servo.servoJump") as mock_jump, \
             patch("navigation.escape._score_sector", side_effect=RuntimeError("boom")):
            with self.assertRaises(RuntimeError):
                scan_sectors(
                    "test", servokit=Mock(), sensorHub=_fresh_sensor_hub(), servo_pan_channel=1
                )
        # First call is the tilt-down; last two calls are the pan/tilt restore in `finally`.
        self.assertGreaterEqual(mock_jump.call_count, 3)


class TestScanSectorsTiltIsClampedToTheMountLimit(unittest.TestCase):
    """Regression for the 2026-09-10 self-obstruction incident: after the operator rebuilt the
    pan/tilt mount, ESCAPE_SECTOR_TILT_DEG's own 124deg (already once lowered from 142 for the
    same failure class) tilted the 8x8 into the chassis again. Confirmed live via `robo cam set`
    bisection: 105 is the current mount's safe limit. scan_sectors must command the CLAMPED
    value, not the raw (and now unsafe) ESCAPE_SECTOR_TILT_DEG constant, which stays on record
    for when the mount is reworked."""

    def test_commanded_tilt_never_exceeds_the_autonomous_limit(self):
        # This assertion would be meaningless if the two constants swapped which is smaller --
        # pin the precondition the whole test relies on.
        self.assertLess(AUTONOMOUS_TILT_MAX_DEG, ESCAPE_SECTOR_TILT_DEG)
        with patch("navigation.escape.servo.servoJump") as mock_jump:
            scan_sectors("test", servokit=Mock(), sensorHub=_fresh_sensor_hub(), servo_pan_channel=1)
        tilt_down_call = mock_jump.call_args_list[0]
        self.assertEqual(tilt_down_call.args[1], SERVO_TILT)
        self.assertAlmostEqual(tilt_down_call.args[2], AUTONOMOUS_TILT_MAX_DEG)


if __name__ == "__main__":
    unittest.main()
