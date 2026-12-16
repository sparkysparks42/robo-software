# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Hardware-free policy and motor-owner regressions; executed in GitHub Actions."""

import unittest
from unittest.mock import Mock, call, patch

from drivers import servo
from navigation.controller import MotionCommand, NavigationController
from robot_power import AwakePowerState


class TestAwakePowerState(unittest.TestCase):
    def make_state(self, **kwargs):
        self.head = Mock()
        self.motors = Mock()
        self.outputs = Mock()
        self.outputs.names.return_value = ["ir1", "laser", "fan"]
        self.ir = Mock()
        return AwakePowerState(
            enabled=kwargs.get("enabled", True), idle_sec=15, now=0,
            set_head_power=self.head, release_motors=self.motors,
            outputs=self.outputs, off_outputs=("ir1", "laser"), ir_lights=self.ir,
        )

    def test_idle_timeout_and_command_wake(self):
        state = self.make_state()
        state.tick(14.99)
        self.assertTrue(state.awake)
        self.head.assert_not_called()
        state.tick(15)
        self.assertFalse(state.awake)
        self.head.assert_called_once_with(False)
        self.motors.assert_called_once_with()
        self.ir.suspend.assert_called_once_with()
        self.assertEqual(self.outputs.set.call_args_list, [call("ir1", False), call("laser", False)])
        state.tick(30, command=True)
        self.assertTrue(state.awake)
        self.head.assert_called_with(True)
        self.ir.resume.assert_called_once_with(30)
        # Laser is never re-enabled automatically; unrelated outputs are untouched.
        self.assertEqual(self.outputs.set.call_count, 2)
        state.tick(44.99)
        self.assertTrue(state.awake)
        state.tick(45)
        self.assertFalse(state.awake)

    def test_behavior_motion_and_conversation_keep_awake(self):
        state = self.make_state()
        for now in (15, 30, 100):
            state.tick(now, busy=True)
            self.assertTrue(state.awake)
        state.tick(114.99)
        self.assertTrue(state.awake)
        state.tick(115)
        self.assertFalse(state.awake)

    def test_disabled_policy_preserves_outputs(self):
        state = self.make_state(enabled=False)
        state.tick(1000)
        self.assertTrue(state.awake)
        self.head.assert_not_called()
        self.motors.assert_not_called()

    def test_failure_does_not_skip_other_outputs_and_retries_are_bounded(self):
        state = self.make_state()
        self.head.side_effect = RuntimeError("daemon unavailable")
        for now in (15, 16, 20, 25, 30, 100):
            state.tick(now)
        self.assertEqual(self.head.call_count, 3)
        self.motors.assert_called_once_with()
        self.ir.suspend.assert_called_once_with()
        self.assertEqual(self.outputs.set.call_count, 2)
        # A command cancels old off retries and starts wake restoration.
        self.head.side_effect = None
        state.tick(101, command=True)
        self.head.assert_called_with(True)


class TestPowerSaveMotorOwnership(unittest.TestCase):
    def make_controller(self):
        controller = NavigationController()
        controller._motor_driver = Mock()
        return controller

    def test_busy_controller_refuses_saving_without_preempting_velocity(self):
        controller = self.make_controller()
        active = MotionCommand(1, "drive_velocity", {}, False)
        controller._active_command = active
        saving = MotionCommand(2, "power_save", {}, True)
        controller._command_queue.put(saving)
        controller._drain_command_queue()
        self.assertIs(controller._active_command, active)
        self.assertFalse(saving.result.ok)
        controller._motor_driver.stop.assert_not_called()

    def test_queued_velocity_is_preserved_when_saving_is_requested(self):
        controller = self.make_controller()
        move = MotionCommand(1, "drive_velocity", {"left": 0.2, "right": 0.2}, False)
        saving = MotionCommand(2, "power_save", {}, True)
        controller._command_queue.put(move)
        controller._command_queue.put(saving)
        controller._drain_command_queue()
        self.assertIs(controller._active_command, move)
        self.assertFalse(saving.result.ok)
        controller._motor_driver.stop.assert_not_called()

    def test_idle_saving_releases_tilt_and_safety_brake_without_clearing_tilt_gate(self):
        controller = self.make_controller()
        controller._safety_braked = True
        controller._tilt_hazard = {"reason": "tilt"}
        saving = MotionCommand(1, "power_save", {}, True)
        controller._activate_command(saving)
        self.assertTrue(saving.result.ok)
        controller._motor_driver.stop.assert_called_once_with(brake=False)
        self.assertFalse(controller._safety_braked)
        self.assertIsNotNone(controller._tilt_hazard)

    def test_safety_brake_survives_ordinary_stop(self):
        controller = self.make_controller()
        with patch("navigation.controller.POWER_SAVE_ENABLE", True):
            controller._force_stop_motors(brake=True, safety=True)
            controller._force_stop_motors()
        controller._motor_driver.stop.assert_called_with(brake=True)

    def test_expired_saving_does_not_release_brake(self):
        controller = self.make_controller()
        saving = MotionCommand(1, "power_save", {"expires_ts": 0}, True)
        controller._activate_command(saving)
        self.assertFalse(saving.result.ok)
        controller._motor_driver.stop.assert_not_called()

    def test_stop_ramp_prevents_power_saving(self):
        controller = self.make_controller()
        controller._stop_ramp_active = True
        saving = MotionCommand(1, "power_save", {}, True)
        controller._activate_command(saving)
        self.assertFalse(saving.result.ok)
        self.assertTrue(controller._stop_ramp_active)
        controller._motor_driver.stop.assert_not_called()


class TestHeadPower(unittest.TestCase):
    def test_restore_rewrites_same_position_and_saving_blocks_idle_writes(self):
        hat = Mock()
        cached = {0: {"angle": 90.0, "at": 0}, 1: {"angle": 45.0, "at": 0}}
        with (patch.object(servo, "_head_powered", True), patch.object(servo, "_last_command", cached),
              patch.object(servo, "_last_requested", {0: 90, 1: 90}),
              patch.object(servo, "_head_moved_at", 0), patch.object(servo, "_head_servos", None)):
            servo.set_head_power(hat, False)
            self.assertFalse(servo.head_powered())
            self.assertEqual(hat.disable_servo.call_count, 2)
            servo.servoJump(hat, 0, 120)
            hat.move_servo_position.assert_not_called()
            servo.set_head_power(hat, True)
            self.assertTrue(servo.head_powered())
            self.assertEqual(hat.move_servo_position.call_count, 2)
            hat.move_servo_position.assert_any_call(0, 90.0)
            hat.move_servo_position.assert_any_call(1, 45.0)
