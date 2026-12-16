# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""The head is home whenever the chassis drives a distance or an arc.

navigation.robotDriveDistance / robotArcDistance home the head before the wheels start, then wait until
HEAD_SETTLE_BEFORE_DRIVE_SEC after the last head move. Spins are exempt (line follow searches with spins while the
camera looks at the floor).

No hardware: navigation's servo module and controller are patched.
"""

import unittest
from time import monotonic
from unittest.mock import Mock, patch

import navigation
from config import CAM_HOME_PAN_DEG, CAM_HOME_TILT_DEG, HEAD_SETTLE_BEFORE_DRIVE_SEC, SERVO_PAN, SERVO_TILT


class HeadHomeForMotionTest(unittest.TestCase):
    def _run(self, call, pan=CAM_HOME_PAN_DEG, tilt=CAM_HOME_TILT_DEG, hat="hat", moved_ago=60.0):
        angles = {SERVO_PAN: pan, SERVO_TILT: tilt}
        with patch("navigation.servo") as servo, \
             patch("navigation._controller") as controller, \
             patch("navigation.monotonic", return_value=1000.0), \
             patch("navigation.sleep") as sleep:
            servo.head_servos.return_value = hat
            servo.last_requested_angle.side_effect = angles.get
            servo.head_moved_at.return_value = 1000.0 - moved_ago
            call()
        self.sleep = sleep
        return servo, controller

    def test_drive_homes_a_parked_pan_first(self):
        servo, controller = self._run(lambda: navigation.robotDriveDistance(10.0), pan=CAM_HOME_PAN_DEG + 3.0)
        servo.servoJump.assert_called_once_with("hat", SERVO_PAN, CAM_HOME_PAN_DEG)
        controller.submit_drive_distance.assert_called_once()

    def test_arc_homes_pan_and_tilt(self):
        servo, controller = self._run(lambda: navigation.robotArcDistance(-8.0, 0.3), pan=60.0, tilt=145.0)
        self.assertEqual(
            [c.args for c in servo.servoJump.call_args_list],
            [("hat", SERVO_PAN, CAM_HOME_PAN_DEG), ("hat", SERVO_TILT, CAM_HOME_TILT_DEG)],
        )
        controller.submit_arc_distance.assert_called_once()

    def test_never_commanded_head_is_homed(self):
        servo, _ = self._run(lambda: navigation.robotDriveDistance(10.0), pan=None, tilt=None)
        self.assertEqual(servo.servoJump.call_count, 2)

    def test_head_at_home_is_left_alone(self):
        servo, controller = self._run(lambda: navigation.robotDriveDistance(10.0))
        servo.servoJump.assert_not_called()
        controller.submit_drive_distance.assert_called_once()

    def test_no_servo_hat_yet_still_drives(self):
        servo, controller = self._run(lambda: navigation.robotDriveDistance(10.0), pan=90.0, hat=None)
        servo.servoJump.assert_not_called()
        controller.submit_drive_distance.assert_called_once()

    def test_drive_waits_for_a_recent_head_move_to_settle(self):
        _, controller = self._run(lambda: navigation.robotDriveDistance(10.0), moved_ago=0.3)
        self.sleep.assert_called_once()
        self.assertAlmostEqual(self.sleep.call_args.args[0], HEAD_SETTLE_BEFORE_DRIVE_SEC - 0.3)
        controller.submit_drive_distance.assert_called_once()

    def test_a_long_still_head_does_not_wait(self):
        self._run(lambda: navigation.robotDriveDistance(10.0), moved_ago=HEAD_SETTLE_BEFORE_DRIVE_SEC + 1.0)
        self.sleep.assert_not_called()

    def test_spin_does_not_touch_the_head(self):
        servo, controller = self._run(lambda: navigation.robotSpin(10.0), tilt=145.0)
        servo.servoJump.assert_not_called()
        controller.submit_spin.assert_called_once()


class ScansParkThePanAtHomeTest(unittest.TestCase):
    """Every scan that moves the pan puts it back at CAM_HOME_PAN_DEG (93), not 90."""

    def test_scan_sectors(self):
        from navigation.escape import scan_sectors

        hub = Mock()
        hub.refresh_distance_array_now.side_effect = lambda: {
            "ts": monotonic(), "distance_mm": [1000] * 64, "target_status": [5] * 64,
        }
        with patch("navigation.escape.servo.servoJump") as jump:
            scan_sectors("test", servokit=Mock(), sensorHub=hub, servo_pan_channel=SERVO_PAN)
        pan_moves = [c.args[2] for c in jump.call_args_list if c.args[1] == SERVO_PAN]
        self.assertEqual(pan_moves[-1], CAM_HOME_PAN_DEG)

    def test_run_live_sweep(self):
        from mapping.sweep import run_live_sweep

        with patch("mapping.sweep.servoMove") as move, \
             patch("mapping.sweep._fresh_hub_distance_array", return_value=None):
            run_live_sweep(Mock(), Mock(), SERVO_PAN, pan_start=60.0, pan_end=120.0, pan_step=30.0, settle_sec=0.0)
        self.assertEqual(move.call_args_list[-1].args[1:], (SERVO_PAN, CAM_HOME_PAN_DEG))


if __name__ == "__main__":
    unittest.main()
