# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Motor over-voltage limit (2026-10-14): motors are rated 12V but the pack reaches 14.0V, so the
final duty magnitude is capped at MOTOR_MAX_V / pack_V, after (and never fighting) the low-battery
compensation, preserving the left:right ratio.
"""

from __future__ import annotations

import unittest
from unittest.mock import patch

from motion_dynamics import apply_duty_cap, motor_voltage_duty_cap
from navigation.controller import NavigationController


class TestDutyCap(unittest.TestCase):
    def test_full_duty_at_or_below_motor_rating(self):
        for v in (9.0, 11.7, 12.0):
            self.assertEqual(motor_voltage_duty_cap(v, 12.0, 14.0), 1.0)

    def test_holds_motor_voltage_at_rating_above_it(self):
        for v in (12.5, 13.6, 14.0):
            self.assertAlmostEqual(motor_voltage_duty_cap(v, 12.0, 14.0) * v, 12.0, places=6)

    def test_unknown_reading_assumes_worst_case_pack(self):
        for v in (None, 0.0, -1.0):
            self.assertAlmostEqual(motor_voltage_duty_cap(v, 12.0, 14.0), 12.0 / 14.0)

    def test_apply_cap_preserves_ratio(self):
        left, right = apply_duty_cap(1.0, 0.5, 0.8)
        self.assertAlmostEqual(left, 0.8)
        self.assertAlmostEqual(right, 0.4)

    def test_apply_cap_leaves_values_within_cap_alone(self):
        self.assertEqual(apply_duty_cap(0.5, -0.6, 0.8), (0.5, -0.6))


class _Motor:
    def __init__(self):
        self.drive_calls = []

    def stop(self, brake=False):
        pass

    def drive(self, left, right):
        self.drive_calls.append((left, right))

    def set_motor(self, motor_id, signed_speed):
        self.drive_calls.append((motor_id, signed_speed))


class _Hub:
    def __init__(self, battery):
        self._battery = battery

    def latest_battery(self):
        return self._battery


def _battery(filtered, raw=None):
    return {"valid": True, "voltage_v": filtered, "voltage_raw_v": filtered if raw is None else raw}


class TestControllerFunnel(unittest.TestCase):
    def _drive(self, battery, left=1.0, right=0.5):
        controller = NavigationController()
        motor = _Motor()
        controller._motor_driver = motor
        controller._sensor_hub = _Hub(battery) if battery is not None else None
        controller._write_drive_state(left, right)
        return motor.drive_calls[-1]

    def test_high_pack_caps_and_keeps_ratio(self):
        left, right = self._drive(_battery(14.0))
        self.assertAlmostEqual(left, 12.0 / 14.0)
        self.assertAlmostEqual(right, 0.5 * 12.0 / 14.0)

    def test_raw_spike_above_filtered_value_wins(self):
        left, _right = self._drive(_battery(12.5, raw=14.0))
        self.assertAlmostEqual(left, 12.0 / 14.0)

    def test_low_battery_compensation_unchanged_at_or_below_rating(self):
        with patch("navigation.controller.MOTOR_VOLTAGE_LIMIT_ENABLE", False):
            expected = self._drive(_battery(11.0))
        self.assertEqual(self._drive(_battery(11.0)), expected)

    def test_no_battery_reading_fails_safe(self):
        left, _right = self._drive(None)
        self.assertAlmostEqual(left, 12.0 / 14.0)

    def test_disable_flag_restores_raw_duty(self):
        with patch("navigation.controller.MOTOR_VOLTAGE_LIMIT_ENABLE", False):
            self.assertEqual(self._drive(_battery(14.0)), (1.0, 0.5))


if __name__ == "__main__":
    unittest.main()
