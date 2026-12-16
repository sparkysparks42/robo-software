# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Documentation/BALANCE_PLAN.md Phase 3, extended 2026-09-17 (operator directive): a COMMANDED stop (explicit
`robo stop`, allStop/jog-release, or a primitive reaching its target) decelerates smoothly instead
of snapping to zero, gated by JERK_LIMITER_ENABLE. Every FAULT and every SAFETY-CRITICAL stop
(hazard, TTL-deadman) still calls `_force_stop_motors()` directly and is untouched by this --
this file only covers `_begin_commanded_stop`/`_service_stop_ramp` themselves.

Uses the same `_StubMotorDriver` pattern as test_abort.py/test_navigation_spin_gyro.py -- no test
may claim real motor GPIO the running service already owns.
"""

import unittest
from unittest.mock import patch

from motion_dynamics import JerkLimiter
from navigation.controller import MotionCommand, NavigationController


class _StubMotorDriver:
    def __init__(self):
        self.stopped = False
        self.stop_brake = None
        self.drive_calls = []

    def stop(self, brake: bool = False):
        self.stopped = True
        self.stop_brake = brake

    def set_motor(self, motor_id, signed_speed):
        pass

    def drive(self, left, right):
        self.drive_calls.append((left, right))


def _make_controller() -> tuple[NavigationController, _StubMotorDriver]:
    controller = NavigationController()
    stub = _StubMotorDriver()
    controller._motor_driver = stub
    return controller, stub


class TestBeginCommandedStopFlagOff(unittest.TestCase):
    def test_flag_off_calls_force_stop_motors_directly(self):
        """Byte-identical to today's behavior when JERK_LIMITER_ENABLE is off -- no ramp state."""
        controller, stub = _make_controller()
        controller._applied_drive["left"] = 0.8
        controller._applied_drive["right"] = 0.8
        with patch("navigation.controller.JERK_LIMITER_ENABLE", False):
            controller._begin_commanded_stop(brake=True)
        self.assertTrue(stub.stopped)
        self.assertTrue(stub.stop_brake)
        self.assertFalse(controller._stop_ramp_active)


class TestBeginCommandedStopFlagOn(unittest.TestCase):
    def test_nonzero_duty_starts_a_ramp_instead_of_stopping_immediately(self):
        controller, stub = _make_controller()
        controller._applied_drive["left"] = 0.8
        controller._applied_drive["right"] = 0.8
        with patch("navigation.controller.JERK_LIMITER_ENABLE", True):
            controller._begin_commanded_stop(brake=True)
        self.assertTrue(controller._stop_ramp_active)
        self.assertFalse(stub.stopped)  # motors not zeroed yet -- the ramp owns that now
        self.assertEqual(controller._stop_ramp_left, 0.8)
        self.assertEqual(controller._stop_ramp_right, 0.8)
        self.assertTrue(controller._stop_ramp_brake)
        # _requested_drive is zeroed immediately -- nothing new is being asked for.
        self.assertEqual(controller._requested_drive["left"], 0.0)
        self.assertEqual(controller._requested_drive["right"], 0.0)

    def test_already_zero_duty_skips_the_ramp(self):
        """Nothing to ramp -- go straight to the ordinary stop."""
        controller, stub = _make_controller()
        controller._applied_drive["left"] = 0.0
        controller._applied_drive["right"] = 0.0
        with patch("navigation.controller.JERK_LIMITER_ENABLE", True):
            controller._begin_commanded_stop(brake=False)
        self.assertTrue(stub.stopped)
        self.assertFalse(controller._stop_ramp_active)


class TestServiceStopRamp(unittest.TestCase):
    def _start_ramp(self, controller, left=1.0, right=1.0, brake=True, decel_per_sec=3.0):
        """Replaces the controller's stop-ramp limiter with one at a KNOWN rate (rather than
        whatever config.JERK_LIMITER_DECEL_PER_SEC happens to be tuned to), so the numeric
        expectations in these tests stay correct regardless of future retuning. The deadline-bound
        patch does the same for _begin_commanded_stop's own use of that constant."""
        controller._stop_ramp_limiter = JerkLimiter(decel_per_sec, decel_per_sec)
        with patch("navigation.controller.JERK_LIMITER_ENABLE", True), \
             patch("navigation.controller.JERK_LIMITER_DECEL_PER_SEC", decel_per_sec):
            controller._applied_drive["left"] = left
            controller._applied_drive["right"] = right
            controller._begin_commanded_stop(brake=brake)

    def test_decays_toward_zero_over_successive_ticks_preserving_ratio(self):
        """An arc's asymmetric left/right ratio must survive the decay, not just its magnitude."""
        controller, stub = _make_controller()
        self._start_ramp(controller, left=1.0, right=0.5, decel_per_sec=2.0)
        t0 = controller._stop_ramp_last_tick_ts
        with patch.object(controller, "_detect_hazard_for_stop_ramp", return_value=None):
            controller._service_stop_ramp(t0 + 0.1, prox=None, tof=None)
        self.assertTrue(controller._stop_ramp_active)  # not finished yet
        self.assertEqual(len(stub.drive_calls), 1)
        applied_left, applied_right = stub.drive_calls[-1]
        # 2.0/sec decel over 0.1s removes 0.2 of MAGNITUDE (1.0 -> 0.8), ratio held at 2:1.
        self.assertAlmostEqual(applied_left, 0.8, places=3)
        self.assertAlmostEqual(applied_right, 0.4, places=3)

    def test_finishes_by_stopping_once_duty_decays_to_zero(self):
        controller, stub = _make_controller()
        self._start_ramp(controller, left=1.0, right=1.0, brake=True, decel_per_sec=3.0)
        t0 = controller._stop_ramp_last_tick_ts
        with patch.object(controller, "_detect_hazard_for_stop_ramp", return_value=None):
            # 1.0 / 3.0/sec = 0.333s to fully decay; give it well past that.
            controller._service_stop_ramp(t0 + 1.0, prox=None, tof=None)
        self.assertFalse(controller._stop_ramp_active)
        self.assertTrue(stub.stopped)
        self.assertTrue(stub.stop_brake)

    def test_deadline_bound_force_stops_even_if_math_never_quite_reaches_zero(self):
        controller, stub = _make_controller()
        self._start_ramp(controller, left=1.0, right=1.0, decel_per_sec=3.0)
        deadline = controller._stop_ramp_deadline_ts
        with patch.object(controller, "_detect_hazard_for_stop_ramp", return_value=None):
            controller._service_stop_ramp(deadline + 0.001, prox=None, tof=None)
        self.assertFalse(controller._stop_ramp_active)
        self.assertTrue(stub.stopped)

    def test_forward_ramp_checks_hazard_and_aborts_immediately_if_one_appears(self):
        controller, stub = _make_controller()
        self._start_ramp(controller, left=0.5, right=0.5)  # forward: both non-negative
        t0 = controller._stop_ramp_last_tick_ts
        with patch.object(controller, "_detect_hazard_for_stop_ramp", return_value={"reason": "obstacle"}) as m:
            controller._service_stop_ramp(t0 + 0.05, prox=None, tof=None)
        m.assert_called_once()
        self.assertFalse(controller._stop_ramp_active)
        self.assertTrue(stub.stopped)
        self.assertTrue(stub.stop_brake)  # hazard abort always brakes, regardless of the ramp's own brake flag
        self.assertEqual(len(stub.drive_calls), 0)  # no partial duty applied on the aborting tick

    def test_reverse_ramp_never_checks_hazard(self):
        """Reverse has no forward sensor coverage -- checking would be meaningless, not just extra."""
        controller, stub = _make_controller()
        self._start_ramp(controller, left=-0.5, right=-0.5)
        t0 = controller._stop_ramp_last_tick_ts
        with patch.object(controller, "_detect_hazard_for_stop_ramp", return_value={"reason": "obstacle"}) as m:
            controller._service_stop_ramp(t0 + 0.05, prox=None, tof=None)
        m.assert_not_called()
        self.assertTrue(controller._stop_ramp_active)  # ramp continues -- no (spurious) hazard abort

    def test_spin_tail_ramp_never_checks_hazard(self):
        """Opposite-signed wheels (a spin's tail end) also have no forward sensor coverage."""
        controller, stub = _make_controller()
        self._start_ramp(controller, left=0.5, right=-0.5)
        t0 = controller._stop_ramp_last_tick_ts
        with patch.object(controller, "_detect_hazard_for_stop_ramp", return_value={"reason": "obstacle"}) as m:
            controller._service_stop_ramp(t0 + 0.05, prox=None, tof=None)
        m.assert_not_called()
        self.assertTrue(controller._stop_ramp_active)


class TestActivateCommandCancelsAnInProgressRamp(unittest.TestCase):
    def test_new_command_activation_clears_the_ramp_flag(self):
        from navigation.controller import MotionCommand

        controller, stub = _make_controller()
        with patch("navigation.controller.JERK_LIMITER_ENABLE", True):
            controller._applied_drive["left"] = 0.8
            controller._applied_drive["right"] = 0.8
            controller._begin_commanded_stop(brake=False)
        self.assertTrue(controller._stop_ramp_active)

        new_command = MotionCommand(command_id=99, kind="spin", params={"deg": 90.0}, blocking=False)
        controller._activate_command(new_command)
        self.assertFalse(controller._stop_ramp_active)


class TestStopSupersedingAnOpenEndedCommand(unittest.TestCase):
    """Regression for the 2026-09-17 bug: a web-UI jog release (which always supersedes an active
    drive_velocity) never visibly slowed down, while a CLI `robo drive` reaching its own target
    correctly did. Root cause: _drain_command_queue's pre-emptive hard-zero for a superseding
    command ran even for "stop" itself, so by the time _activate_command's "stop" branch called
    _begin_commanded_stop, duty was already at 0 and there was nothing left to ramp."""

    def test_stop_arriving_while_drive_velocity_is_active_still_gets_ramped(self):
        controller, stub = _make_controller()
        active = MotionCommand(command_id=1, kind="drive_velocity", params={"left": 1.0, "right": 1.0}, blocking=False)
        controller._active_command = active
        controller._applied_drive["left"] = 1.0
        controller._applied_drive["right"] = 1.0

        stop_command = MotionCommand(command_id=2, kind="stop", params={}, blocking=False)
        controller._command_queue.put(stop_command)

        with patch("navigation.controller.JERK_LIMITER_ENABLE", True):
            controller._drain_command_queue()

        self.assertTrue(controller._stop_ramp_active, "the ramp must actually start")
        self.assertFalse(stub.stopped, "motors must not be hard-zeroed by the pre-check")
        self.assertEqual(controller._stop_ramp_left, 1.0)
        self.assertEqual(controller._stop_ramp_right, 1.0)
        self.assertTrue(active.done.is_set(), "the superseded drive_velocity's own promise still resolves")

    def test_a_new_primitive_superseding_drive_velocity_still_hard_zeros_first(self):
        """Unlike "stop", a genuinely new primitive (spin/drive_distance/...) keeps the existing
        pre-emptive hard-zero -- it's about to track its own distance from a fresh baseline and
        should not inherit leftover jog momentum."""
        controller, stub = _make_controller()
        active = MotionCommand(command_id=1, kind="drive_velocity", params={"left": 1.0, "right": 1.0}, blocking=False)
        controller._active_command = active
        controller._applied_drive["left"] = 1.0
        controller._applied_drive["right"] = 1.0

        spin_command = MotionCommand(command_id=2, kind="spin", params={"deg": 90.0}, blocking=False)
        controller._command_queue.put(spin_command)

        with patch("navigation.controller.JERK_LIMITER_ENABLE", True):
            controller._drain_command_queue()

        self.assertTrue(stub.stopped, "the pre-check's hard-zero still fires for a real new primitive")
        self.assertFalse(controller._stop_ramp_active)


if __name__ == "__main__":
    unittest.main()
