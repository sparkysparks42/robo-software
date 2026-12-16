# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Tests for drivers/servo.py's servoJump and the auto-increment-bit cache (2026-08-26).

Both were added after measuring that a "return home" recenter -- which used to route through
servoMove's smooth 1deg/20ms sweep -- produced 48-83 individual servo commands and a real IMU
sample-rate drop under the shared fair bus lock (see AGENTS.md's IMU section). servoJump is a
single-write, no-sweep mover for exactly that case; the auto-increment cache cuts each remaining
servo transaction from 4 I2C ops to 2 by not re-reading a hardware bit that never changes after
init. No hardware needed: servo writes use fake objects, and every test uses its own fake channel index
so drivers/servo.py's module-level `_last_command`/`_last_requested` state can't leak between
tests (channels 0/1 are real pan/tilt and have their own clamp ranges; anything else falls back to
the default (30, 150) clamp in `_clamp_angle`).
"""

import sys
import types
import unittest

import drivers.servo as servo  # noqa: E402

_next_channel = [100]


def fresh_channel():
    """A channel index no other test has touched, so module-level state starts at None/unset."""
    _next_channel[0] += 1
    return _next_channel[0]


class FakeServos:
    def __init__(self):
        self.calls = []

    def move_servo_position(self, index, angle):
        self.calls.append((index, angle))


class TestServoJump(unittest.TestCase):
    def test_single_write_no_stepping(self):
        ch = fresh_channel()
        servos = FakeServos()
        servo.servoJump(servos, ch, 100.0)
        # First-ever command on a channel: exactly one call, whatever the offset/clamp math lands
        # it at -- the point is "one", not the specific adjusted value.
        self.assertEqual(len(servos.calls), 1)

    def test_no_intermediate_steps_on_a_large_move(self):
        """The property that fixes the measured bug: moving far from the current position must
        not visit every intermediate degree the way servoMove does."""
        ch = fresh_channel()
        servos = FakeServos()
        servo.servoJump(servos, ch, 40.0)
        servos.calls.clear()
        servo.servoJump(servos, ch, 140.0)  # 100 deg away
        self.assertEqual(len(servos.calls), 1, "a jump must be one write regardless of distance")

    def test_dedups_when_already_at_target(self):
        ch = fresh_channel()
        servos = FakeServos()
        servo.servoJump(servos, ch, 90.0)
        first_call_count = len(servos.calls)
        servo.servoJump(servos, ch, 90.0)
        self.assertEqual(len(servos.calls), first_call_count, "repeating the same target is a no-op")

    def test_updates_last_requested_angle(self):
        ch = fresh_channel()
        servos = FakeServos()
        servo.servoJump(servos, ch, 77.0)
        self.assertEqual(servo.last_requested_angle(ch), 77.0)

    def test_survives_a_raising_driver_without_crashing(self):
        ch = fresh_channel()

        class BrokenServos:
            def move_servo_position(self, index, angle):
                raise OSError("simulated bus fault")

        # Must not raise -- servoMove's error path is rate-limited/logged, not propagated, and
        # servoJump follows the same contract.
        servo.servoJump(BrokenServos(), ch, 90.0)


class TestHeadServosAndMoveTime(unittest.TestCase):
    """navigation homes the head before a drive (2026-10-26) through the hat the head was last commanded with, and
    waits on head_moved_at for it to settle."""

    def setUp(self):
        saved = (servo._head_servos, servo._head_moved_at)
        self.addCleanup(lambda: (setattr(servo, "_head_servos", saved[0]), setattr(servo, "_head_moved_at", saved[1])))
        servo._head_servos = None
        servo._head_moved_at = 0.0

    def test_jump_and_move_record_the_hat(self):
        jump_hat, move_hat = FakeServos(), FakeServos()
        servo.servoJump(jump_hat, fresh_channel(), 90.0)
        self.assertIs(servo.head_servos(), jump_hat)
        servo.servoMove(move_hat, fresh_channel(), 90.0)  # first command on a channel: one write, no sweep
        self.assertIs(servo.head_servos(), move_hat)

    def test_a_new_target_marks_the_head_moved(self):
        servo.servoJump(FakeServos(), fresh_channel(), 90.0)
        self.assertGreater(servo.head_moved_at(), 0.0)

    def test_repeating_the_target_does_not(self):
        ch, servos = fresh_channel(), FakeServos()
        servo.servoJump(servos, ch, 90.0)
        servo._head_moved_at = 0.0
        servo.servoJump(servos, ch, 90.0)
        self.assertEqual(servo.head_moved_at(), 0.0)


class TestServoErrorClassification(unittest.TestCase):
    """errno differentiates a NACK/timeout/generic transfer failure/software bug -- see
    drivers/i2c_errors.py. Both servo write paths (servoJump and servoMove) print it
    instead of only the message string (2026-09-02)."""

    def test_servoJump_includes_error_type_and_errno(self):
        ch = fresh_channel()

        class BrokenServos:
            def move_servo_position(self, index, angle):
                raise OSError(121, "Remote I/O error")

        with self.assertLogs("robo.drivers/servo", level="ERROR") as cm:
            servo.servoJump(BrokenServos(), ch, 90.0)

        logged = " ".join(cm.output)
        self.assertIn("err_type=OSError", logged)
        self.assertIn("errno=121", logged)

    def test_servoMove_includes_error_type_and_errno(self):
        ch = fresh_channel()

        class BrokenServos:
            def move_servo_position(self, index, angle):
                raise OSError(110, "Connection timed out")

        with self.assertLogs("robo.drivers/servo", level="ERROR") as cm:
            servo.servoMove(BrokenServos(), ch, 90.0)

        logged = " ".join(cm.output)
        self.assertIn("errno=110", logged)



if __name__ == "__main__":
    unittest.main()
