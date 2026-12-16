# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Regression for the 2026-09-10 pan/tilt mount self-obstruction incident (see
AUTONOMOUS_TILT_MAX_DEG's comment in config.py and navigation/escape.py's matching fix).
VL53L5CX_TILT_DEG (100) is currently under the 105 limit, so this is a no-op today -- these tests
pin the CLAMP RELATIONSHIP itself, so a future change to either constant can't silently exceed
the mount's confirmed-safe tilt without a test failing.
"""

from __future__ import annotations

import unittest
from unittest.mock import Mock, patch

from config import AUTONOMOUS_TILT_MAX_DEG, SERVO_TILT, VL53L5CX_TILT_DEG
from mapping.sweep import _clamped_sweep_tilt_deg, run_live_sweep


class TestClampedSweepTiltDeg(unittest.TestCase):
    def test_returns_the_smaller_of_the_two_constants(self):
        self.assertAlmostEqual(
            _clamped_sweep_tilt_deg(), min(float(VL53L5CX_TILT_DEG), float(AUTONOMOUS_TILT_MAX_DEG))
        )


class TestRunLiveSweepUsesTheClampedTilt(unittest.TestCase):
    def test_first_servo_move_commands_the_clamped_tilt(self):
        with patch("mapping.sweep.servoMove") as mock_move, \
             patch("mapping.sweep._fresh_hub_distance_array", return_value=None):
            run_live_sweep(Mock(), Mock(), 1, pan_start=90.0, pan_end=90.0, pan_step=10.0)
        tilt_call = mock_move.call_args_list[0]
        self.assertEqual(tilt_call.args[1], SERVO_TILT)
        self.assertAlmostEqual(tilt_call.args[2], _clamped_sweep_tilt_deg())


if __name__ == "__main__":
    unittest.main()
