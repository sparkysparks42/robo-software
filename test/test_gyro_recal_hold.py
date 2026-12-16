# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""navigation/runtime.py::hold_for_gyro_recal (audits/2026-09-20-heading.md option 1, wiring B): the one
gyro-bias hold every driving behavior runs before a move, and its use by the shared route follower."""

import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from mapping.path_smoothing import Line, Spin
from navigation.route_follow import execute_primitive
from navigation.runtime import hold_for_gyro_recal


def _hub(stale):
    return SimpleNamespace(latest_imu=lambda: {"bias_needs_recal": stale})


def _result():
    return SimpleNamespace(ok=True, status="completed", reason="ok", detail={})


class HoldForGyroRecalTest(unittest.TestCase):
    def test_stale_bias_stops_and_holds(self):
        from config import IMU_STATIONARY_RECAL_HOLD_SEC
        with patch("navigation.allStop") as stop, \
             patch("navigation.runtime.wait_cancelled", return_value=False) as wait:
            self.assertTrue(hold_for_gyro_recal("scan", _hub(True)))
        stop.assert_called_once()
        self.assertEqual(wait.call_args.args[0], IMU_STATIONARY_RECAL_HOLD_SEC)

    def test_fresh_bias_drives_on(self):
        with patch("navigation.allStop") as stop:
            self.assertFalse(hold_for_gyro_recal("scan", _hub(False)))
        stop.assert_not_called()

    def test_no_imu_drives_on(self):
        self.assertFalse(hold_for_gyro_recal("scan", None))
        self.assertFalse(hold_for_gyro_recal("scan", SimpleNamespace()))

    def test_gated_behind_its_own_enable_flag(self):
        with patch("navigation.runtime.IMU_STATIONARY_ACTIVE_RECAL_ENABLE", False), \
             patch("navigation.allStop") as stop:
            self.assertFalse(hold_for_gyro_recal("scan", _hub(True)))
        stop.assert_not_called()


class RouteFollowerHoldsTest(unittest.TestCase):
    def test_every_primitive_holds_first_when_the_bias_is_stale(self):
        manager = MagicMock()
        mapper = SimpleNamespace(pose=SimpleNamespace(x_cm=0.0, y_cm=0.0, theta_deg=0.0))
        with patch("navigation.route_follow.hold_for_gyro_recal", manager.hold), \
             patch("navigation.robotDriveDistance", manager.drive), \
             patch("navigation.robotSpin", manager.spin):
            manager.drive.return_value = manager.spin.return_value = _result()
            execute_primitive(Line((0.0, 0.0), (50.0, 0.0)), mapper.pose, mapper, label="scan", sensor_hub="hub")
            execute_primitive(Spin(90.0, (0.0, 0.0)), mapper.pose, mapper, label="scan", sensor_hub="hub")
        names = [c[0] for c in manager.mock_calls]
        self.assertEqual(names, ["hold", "drive", "hold", "spin"])
        self.assertEqual(manager.hold.call_args.args, ("scan", "hub"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
