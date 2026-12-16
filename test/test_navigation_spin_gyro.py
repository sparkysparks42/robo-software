# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""navigation/controller.py::NavigationController._handle_spin's gyro-based completion check
(2026-09-16, operator directive).

Hardware finding the same day: a spin's completion check trusted the AVERAGE of left/right
encoder travel as a proxy for actual chassis rotation -- true only if both wheels contribute
symmetrically. A real spin showed a 1.13in left/right imbalance (encoders disagreeing about how
far each side actually went) while the AVERAGE still landed right on the calibrated target, so
the completion check passed even though the underlying symmetric-contra-rotation assumption was
violated. A gyro measures chassis rotation directly and can't be fooled by that asymmetry.

`_motion_estimator.consume_motion_delta(consumer="nav-spin")` is the real integration point --
see mapping/motion_estimator.py's own docstrings for why this reuses that class (already
IMU-preferred/encoder-fallback, already running continuously for mapping) rather than building a
second IMU integration path. `heading_delta_deg` there is CCW-positive (matches mapper.pose.
theta_deg's convention); `deg` here (this module's own spin parameter) is CW-positive -- every
test below sets up that sign relationship deliberately, not incidentally.

No file previously existed testing NavigationController._handle_spin directly (the codebase's
existing spin coverage all mocks navigation.robotSpin at the module boundary instead) -- this is
also the first direct coverage of that function, scoped tightly to the gyro-completion question.
"""

import unittest
from unittest.mock import patch

from config import SPIN_COAST_COMP_DEG, SPIN_ENCODER_INCHES_PER_DEG_CW
from navigation.controller import MotionCommand, NavigationController

TARGET_90_DEG = 90.0 - SPIN_COAST_COMP_DEG
PAST_90_IN = TARGET_90_DEG * SPIN_ENCODER_INCHES_PER_DEG_CW + 0.05


class _StubMotorDriver:
    """Same minimal stand-in test_abort.py uses -- no test may claim real motor GPIO the running
    service already owns."""

    def __init__(self):
        self.stopped = False

    def stop(self, brake: bool = False):
        self.stopped = True

    def set_motor(self, motor_id, signed_speed):
        pass

    def drive(self, left, right):
        pass


class _FakeMotionEstimator:
    """Returns each queued delta dict in order, one per consume_motion_delta() call (across ANY
    consumer -- these tests only ever use one), then zero-deltas forever once exhausted. The
    first queued entry is always consumed and discarded by _activate_command's own reset read."""

    def __init__(self, deltas):
        self._queue = list(deltas)

    def consume_motion_delta(self, consumer="default"):
        if self._queue:
            return self._queue.pop(0)
        return {"heading_delta_deg": 0.0, "heading_source": "imu"}


def _spin_command(deg: float) -> MotionCommand:
    return MotionCommand(command_id=1, kind="spin", params={"deg": deg}, blocking=False)


def _make_controller(motion_estimator=None) -> NavigationController:
    controller = NavigationController()
    controller._motor_driver = _StubMotorDriver()
    controller._motion_estimator = motion_estimator
    return controller


def _prime_zero_baseline(controller: NavigationController) -> None:
    """_handle_spin's own _maybe_capture_baseline only captures a baseline the FIRST time it's
    called for an active command (self._active_baseline starts None after _activate_command).
    These tests call _handle_spin exactly once per case and want that single enc reading
    interpreted as "progress since spin start," not as the baseline itself (which would make
    every relative delta zero) -- so pre-seed a zero baseline here, matching what a real first
    tick at rest would have captured before any progress."""
    controller._active_baseline = {"left_inches": 0.0, "right_inches": 0.0}


class TestGyroCompletesWhenEncoderAverageAloneWouldNotYet(unittest.TestCase):
    def test_gyro_reaching_target_completes_even_with_small_encoder_progress(self):
        # deg=90 CW -> target_deg = 90 - SPIN_COAST_COMP_DEG. A CW rotation reads NEGATIVE
        # in the gyro's CCW-positive convention, so -TARGET_90_DEG here means "target CW achieved."
        estimator = _FakeMotionEstimator([
            {"heading_delta_deg": 0.0, "heading_source": "imu"},    # consumed by _activate_command
            {"heading_delta_deg": -TARGET_90_DEG, "heading_source": "imu"},  # consumed by _handle_spin
        ])
        controller = _make_controller(estimator)
        command = _spin_command(90.0)
        controller._activate_command(command)
        _prime_zero_baseline(controller)
        # Encoder progress is tiny -- well under the encoder travel this angle would need under the OLD
        # encoder-only check -- proving the gyro reading is what actually completed the spin.
        enc = {"left_inches": 1.0, "right_inches": 1.0, "left_ticks": 100, "right_ticks": 100}
        with patch("navigation.controller.monotonic", return_value=controller._active_started_ts):
            controller._handle_spin(command, enc)
        self.assertIsNotNone(command.result)
        assert command.result is not None
        self.assertTrue(command.result.ok)
        self.assertEqual(command.result.status, "complete")
        self.assertEqual(command.result.reason, "target-reached")
        self.assertAlmostEqual(command.result.detail["gyro_moved_deg"], TARGET_90_DEG, places=6)
        self.assertEqual(command.result.detail["gyro_heading_source"], "imu")


class TestGyroPreventsEarlyCompletionFromAnImbalancedEncoderAverage(unittest.TestCase):
    def test_encoder_average_alone_would_complete_but_gyro_says_not_yet(self):
        # The actual regression this ships to fix: left/right STILL average out to the
        # calibrated target (PAST_90_IN >= the encoder target for a 90deg spin) exactly like the
        # hardware incident did, but the gyro says only 40 of the needed target degrees were achieved.
        # The spin must keep going, not declare victory on the misleading average.
        estimator = _FakeMotionEstimator([
            {"heading_delta_deg": 0.0, "heading_source": "imu"},
            {"heading_delta_deg": -40.0, "heading_source": "imu"},
        ])
        controller = _make_controller(estimator)
        command = _spin_command(90.0)
        controller._activate_command(command)
        _prime_zero_baseline(controller)
        enc = {"left_inches": PAST_90_IN, "right_inches": PAST_90_IN, "left_ticks": 500, "right_ticks": 500}
        # Reaches the still-driving tail of _handle_spin (not returned early like the completed
        # tests above) -- _apply_corrected_drive's own ramp/speed-controller internals aren't
        # this test's concern, so it's stubbed out rather than driven for real.
        with patch("navigation.controller.monotonic", return_value=controller._active_started_ts), \
             patch.object(controller, "_apply_corrected_drive"):
            controller._handle_spin(command, enc)
        # Still in progress: _complete_active was never called for this command.
        self.assertIsNone(command.result)
        self.assertIsNotNone(controller._active_command)


class TestFallsBackToEncoderAverageWithoutAMotionEstimator(unittest.TestCase):
    def test_no_motion_estimator_wired_uses_the_old_encoder_only_check(self):
        # motion_estimator=None (the default when nothing configures one, e.g. some test/startup
        # contexts) -- must reproduce the pre-2026-09-16 behavior exactly, not fault or hang.
        controller = _make_controller(motion_estimator=None)
        command = _spin_command(90.0)
        controller._activate_command(command)
        _prime_zero_baseline(controller)
        # PAST_90_IN clears the encoder-only target for 90deg -- old behavior: done.
        enc = {"left_inches": PAST_90_IN, "right_inches": PAST_90_IN, "left_ticks": 500, "right_ticks": 500}
        with patch("navigation.controller.monotonic", return_value=controller._active_started_ts):
            controller._handle_spin(command, enc)
        self.assertIsNotNone(command.result)
        assert command.result is not None
        self.assertTrue(command.result.ok)
        self.assertEqual(command.result.status, "complete")
        self.assertIsNone(command.result.detail["gyro_moved_deg"])


class TestGyroAccumulatorResetsPerCommand(unittest.TestCase):
    def test_activating_a_new_spin_zeroes_leftover_accumulation(self):
        controller = _make_controller(_FakeMotionEstimator([]))
        controller._active_gyro_cw_deg = 999.0  # leftover from a prior spin, must not leak
        controller._activate_command(_spin_command(45.0))
        self.assertEqual(controller._active_gyro_cw_deg, 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
