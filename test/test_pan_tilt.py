# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Manual camera jog tests. No hardware: servo_move is injected.

The clamp tests matter because drivers/servo.servoMove silently swallows out-of-range requests --
it subtracts offsetPan/offsetTilt and then clamps per-channel (drivers/servo.py _CLAMP_RANGE), so
asking for tilt 60 lands where 73 would. PanTiltJogger must clamp to the real usable range itself,
or its tracked angle drifts away from where the camera actually is.

Pan servo replaced 2026-08-06 (different model): offsetPan 15->45, clamp floor/ceiling now
channel-specific instead of shared. DRIVER_PAN_RANGE below reflects the new servo's calibration.
Tilt servo unchanged but its mount was bumped during that rework; re-centered same day
(offsetTilt 43->18, clamp floor 30->0, ceiling 150->185). DRIVER_TILT_RANGE reflects that
recalibration.
"""

import sys
import types
import unittest

from config import (  # noqa: E402
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    CAM_JOG_STEP_DEG,
    CAM_PAN_MAX_DEG,
    CAM_PAN_MIN_DEG,
    CAM_TILT_MAX_DEG,
    CAM_TILT_MIN_DEG,
    SERVO_PAN,
    SERVO_TILT,
)
from drivers import servo as _servo  # noqa: E402
from drivers.pan_tilt import PanTiltJogger  # noqa: E402

# The driver's own effective range, after offset and clamp. Our bounds must sit inside it.
DRIVER_PAN_RANGE = tuple(v + _servo.offsetPan for v in _servo._CLAMP_RANGE[SERVO_PAN])
DRIVER_TILT_RANGE = tuple(v + _servo.offsetTilt for v in _servo._CLAMP_RANGE[SERVO_TILT])


def make_jogger():
    moves = []
    jumps = []
    jogger = PanTiltJogger(
        None,
        pan_channel=SERVO_PAN,
        tilt_channel=SERVO_TILT,
        step_deg=CAM_JOG_STEP_DEG,
        pan_min_deg=CAM_PAN_MIN_DEG,
        pan_max_deg=CAM_PAN_MAX_DEG,
        tilt_min_deg=CAM_TILT_MIN_DEG,
        tilt_max_deg=CAM_TILT_MAX_DEG,
        home_pan_deg=CAM_HOME_PAN_DEG,
        home_tilt_deg=CAM_HOME_TILT_DEG,
        servo_move=lambda kit, channel, angle: moves.append((channel, angle)),
        servo_jump=lambda kit, channel, angle: jumps.append((channel, angle)),
    )
    return jogger, moves, jumps


class TestConfiguredBounds(unittest.TestCase):
    def test_bounds_sit_inside_the_driver_clamp(self):
        """Same trap already recorded for ESCAPE_SECTOR_PAN_DEG: outside this range servoMove
        silently moves somewhere other than what was asked for."""
        self.assertGreaterEqual(CAM_PAN_MIN_DEG, DRIVER_PAN_RANGE[0])
        self.assertLessEqual(CAM_PAN_MAX_DEG, DRIVER_PAN_RANGE[1])
        self.assertGreaterEqual(CAM_TILT_MIN_DEG, DRIVER_TILT_RANGE[0])
        self.assertLessEqual(CAM_TILT_MAX_DEG, DRIVER_TILT_RANGE[1])

    def test_home_is_within_bounds(self):
        self.assertTrue(CAM_PAN_MIN_DEG <= CAM_HOME_PAN_DEG <= CAM_PAN_MAX_DEG)
        self.assertTrue(CAM_TILT_MIN_DEG <= CAM_HOME_TILT_DEG <= CAM_TILT_MAX_DEG)


class TestJogStepping(unittest.TestCase):
    def test_steps_from_home(self):
        """One press = exactly one CAM_JOG_STEP_DEG from home, in the physically correct sense
        (left raises the pan angle, up lowers the tilt angle -- see the direction tests below)."""
        jogger, _, _jumps = make_jogger()
        jogger.jog("left")
        self.assertAlmostEqual(jogger.state()["pan_deg"], CAM_HOME_PAN_DEG + CAM_JOG_STEP_DEG)
        jogger.jog("up")
        self.assertAlmostEqual(jogger.state()["tilt_deg"], CAM_HOME_TILT_DEG - CAM_JOG_STEP_DEG)

    def test_pan_left_increases_the_servo_angle(self):
        """Both axes are inverted relative to the naive reading; the first version had them
        backwards and it had to be caught by hand on the robot.

        PAN: mapping/head_geometry.py::head_yaw_deg is `MAP_PAN_SIGN * VL53L5CX_PAN_GAIN *
        (pan_deg - VL53L5CX_PAN_ZERO_DEG)` with headings in standard math convention (+deg = CCW),
        so a higher pan angle bears LEFT.
        """
        jogger, _, _jumps = make_jogger()
        jogger.jog("left")
        self.assertGreater(jogger.state()["pan_deg"], CAM_HOME_PAN_DEG)
        jogger.jog("right")
        jogger.jog("right")
        self.assertLess(jogger.state()["pan_deg"], CAM_HOME_PAN_DEG)

    def test_tilt_up_decreases_the_servo_angle(self):
        """TILT: config's measured VL53L5CX_TILT_ELEVATION_TABLE falls as the servo angle rises
        (64 aims ~32 deg up, 140 ~45 deg down), and robotmain aims a high tilt at the floor for
        line-follow vs tilt 60 up at faces. So a higher tilt angle aims DOWN.
        """
        jogger, _, _jumps = make_jogger()
        jogger.jog("up")
        self.assertLess(jogger.state()["tilt_deg"], CAM_HOME_TILT_DEG)
        jogger.jog("down")
        jogger.jog("down")
        self.assertGreater(jogger.state()["tilt_deg"], CAM_HOME_TILT_DEG)

    def test_up_moves_toward_horizontal_from_the_home_pose(self):
        """Sanity check in physical units: home (tilt 100) is 10 deg below horizontal, so pressing
        up must reduce that downward pitch."""
        jogger, _, _jumps = make_jogger()
        home_down_deg = CAM_HOME_TILT_DEG - 90.0   # +10 deg => 10 deg below horizontal
        jogger.jog("up")
        after_down_deg = jogger.state()["tilt_deg"] - 90.0
        self.assertLess(after_down_deg, home_down_deg)

    def test_clamps_at_every_limit(self):
        """Holding a direction must saturate at the configured bound, not run past it into the
        range where servoMove silently clamps for us."""
        jogger, _, _jumps = make_jogger()
        for _ in range(100):
            jogger.jog("left")
        self.assertAlmostEqual(jogger.state()["pan_deg"], CAM_PAN_MAX_DEG)
        for _ in range(100):
            jogger.jog("right")
        self.assertAlmostEqual(jogger.state()["pan_deg"], CAM_PAN_MIN_DEG)
        for _ in range(100):
            jogger.jog("down")
        self.assertAlmostEqual(jogger.state()["tilt_deg"], CAM_TILT_MAX_DEG)
        for _ in range(100):
            jogger.jog("up")
        self.assertAlmostEqual(jogger.state()["tilt_deg"], CAM_TILT_MIN_DEG)

    def test_unknown_direction_returns_false(self):
        jogger, _, _jumps = make_jogger()
        self.assertFalse(jogger.jog("sideways"))
        self.assertFalse(jogger.manual_hold_active())

    def test_stop_is_accepted_and_does_not_move(self):
        jogger, _, _jumps = make_jogger()
        jogger.jog("right")
        before = jogger.state()["pan_deg"]
        self.assertTrue(jogger.jog("stop"))
        self.assertAlmostEqual(jogger.state()["pan_deg"], before)


class TestManualHold(unittest.TestCase):
    def test_hold_starts_clear_and_latches_on_jog(self):
        jogger, _, _jumps = make_jogger()
        self.assertFalse(jogger.manual_hold_active())
        jogger.jog("left")
        self.assertTrue(jogger.manual_hold_active(), "idle re-centre must be suppressed while aiming")

    def test_center_releases_the_hold_and_returns_home(self):
        jogger, _, _jumps = make_jogger()
        jogger.jog("left")
        jogger.center()
        self.assertFalse(jogger.manual_hold_active())
        self.assertAlmostEqual(jogger.state()["pan_deg"], CAM_HOME_PAN_DEG)
        self.assertAlmostEqual(jogger.state()["tilt_deg"], CAM_HOME_TILT_DEG)

    def test_center_via_jog_direction(self):
        jogger, _, _jumps = make_jogger()
        jogger.jog("right")
        jogger.jog("center")
        self.assertFalse(jogger.manual_hold_active())
        self.assertAlmostEqual(jogger.state()["pan_deg"], CAM_HOME_PAN_DEG)

    def test_sync_from_driver_drops_the_hold(self):
        """Called when the robot leaves idle: behaviors command their own angles, so a remembered
        target is stale."""
        jogger, _, _jumps = make_jogger()
        jogger.jog("left")
        jogger.sync_from_driver()
        self.assertFalse(jogger.manual_hold_active())


class TestWorker(unittest.TestCase):
    def test_worker_applies_the_latest_target_once(self):
        """Keepalives coalesce: rapid jogs push the target further, they do not queue up moves."""
        jogger, moves, _jumps = make_jogger()
        jogger.start()
        try:
            for _ in range(5):
                jogger.jog("right")
            deadline = __import__("time").monotonic() + 2.0
            while not moves and __import__("time").monotonic() < deadline:
                __import__("time").sleep(0.02)
            self.assertTrue(moves, "worker should have applied a servo move")
            pan_moves = [angle for channel, angle in moves if channel == SERVO_PAN]
            self.assertTrue(pan_moves)
            # 5x "right" = 5 steps DOWN in servo angle (higher pan angle bears left).
            self.assertAlmostEqual(pan_moves[-1], CAM_HOME_PAN_DEG - 5 * CAM_JOG_STEP_DEG)
            self.assertLess(len(moves), 12, "targets must coalesce, not queue per keepalive")
        finally:
            jogger.stop()

    def test_does_not_reapply_or_relog_a_reached_target(self):
        """Regression 2026-09-09: `_target[axis]` used to never clear after being applied, so the
        worker's periodic 0.25s wake (there to notice stop() promptly, not to re-assert a target)
        kept re-sending -- and re-logging -- the SAME angle forever after any single jog, spamming
        the journal. Once applied, a reached target must go quiet until the next real jog()."""
        jogger, moves, _jumps = make_jogger()
        jogger.start()
        try:
            jogger.jog("left")
            deadline = __import__("time").monotonic() + 2.0
            while not moves and __import__("time").monotonic() < deadline:
                __import__("time").sleep(0.02)
            self.assertTrue(moves, "worker should have applied the jog")
            count_after_first_apply = len(moves)

            # Wait through several of the worker's own 0.25s wake cycles with no new jog input.
            __import__("time").sleep(0.9)
            self.assertEqual(
                len(moves), count_after_first_apply,
                "target must not be re-applied on later wake cycles with no new jog",
            )
        finally:
            jogger.stop()

    def test_center_uses_jump_not_move(self):
        """Return-home must be a single instant write (servoJump), not servoMove's smooth sweep --
        2026-08-26, see servo.servoJump's docstring for the measured IMU-degradation this fixes."""
        jogger, moves, jumps = make_jogger()
        jogger.start()
        try:
            jogger.jog("left")
            deadline = __import__("time").monotonic() + 2.0
            while not moves and __import__("time").monotonic() < deadline:
                __import__("time").sleep(0.02)
            self.assertTrue(moves, "the jog itself should still use the smooth mover")
            moves.clear()

            jogger.center()
            deadline = __import__("time").monotonic() + 2.0
            while len(jumps) < 2 and __import__("time").monotonic() < deadline:
                __import__("time").sleep(0.02)
            jump_channels = {channel for channel, _angle in jumps}
            self.assertEqual(jump_channels, {SERVO_PAN, SERVO_TILT})
            self.assertEqual(moves, [], "center() must not also go through the smooth mover")
        finally:
            jogger.stop()

    def test_a_later_jog_after_center_uses_move_again(self):
        """The jump flag is per-invocation, not sticky -- an ordinary jog step after a center()
        must go back through the smooth mover, not keep jumping."""
        jogger, moves, jumps = make_jogger()
        jogger.start()
        try:
            jogger.center()
            deadline = __import__("time").monotonic() + 2.0
            while len(jumps) < 2 and __import__("time").monotonic() < deadline:
                __import__("time").sleep(0.02)
            jumps.clear()

            jogger.jog("left")
            deadline = __import__("time").monotonic() + 2.0
            while not moves and __import__("time").monotonic() < deadline:
                __import__("time").sleep(0.02)
            self.assertTrue(moves)
            self.assertEqual(jumps, [])
        finally:
            jogger.stop()


class TestJogTo(unittest.TestCase):
    """Exact absolute pan/tilt set -- for hardware iteration where the jog's fixed step is too
    coarse to land on a specific angle (2026-09-10, self-obstruction investigation)."""

    def test_sets_both_axes_and_manual_hold(self):
        jogger, _moves, _jumps = make_jogger()
        self.assertTrue(jogger.jog_to(pan_deg=125.0, tilt_deg=124.0))
        state = jogger.state()
        self.assertAlmostEqual(state["pan_deg"], 125.0)
        self.assertAlmostEqual(state["tilt_deg"], 124.0)
        self.assertTrue(jogger.manual_hold_active())

    def test_single_axis_leaves_the_other_untouched(self):
        jogger, _moves, _jumps = make_jogger()
        jogger.jog_to(pan_deg=120.0, tilt_deg=110.0)
        jogger.jog_to(pan_deg=130.0)
        state = jogger.state()
        self.assertAlmostEqual(state["pan_deg"], 130.0)
        self.assertAlmostEqual(state["tilt_deg"], 110.0)

    def test_clamps_to_configured_bounds(self):
        jogger, _moves, _jumps = make_jogger()
        jogger.jog_to(pan_deg=CAM_PAN_MAX_DEG + 50.0, tilt_deg=CAM_TILT_MIN_DEG - 50.0)
        state = jogger.state()
        self.assertAlmostEqual(state["pan_deg"], CAM_PAN_MAX_DEG)
        self.assertAlmostEqual(state["tilt_deg"], CAM_TILT_MIN_DEG)

    def test_no_axes_given_returns_false_and_does_not_hold(self):
        jogger, _moves, _jumps = make_jogger()
        self.assertFalse(jogger.jog_to())
        self.assertFalse(jogger.manual_hold_active())


if __name__ == "__main__":
    unittest.main(verbosity=2)


class TestServoPulse(unittest.TestCase):
    def test_pulse_follows_offset_clamp_and_hat_line(self):
        from drivers import servo

        position, pulse_us = servo.servo_pulse(None, SERVO_PAN, servo.offsetPan + 45.0)
        self.assertAlmostEqual(position, 45.0)
        self.assertAlmostEqual(pulse_us, 1500.0)
        high = servo._CLAMP_RANGE[SERVO_PAN][1]
        position, pulse_us = servo.servo_pulse(None, SERVO_PAN, servo.offsetPan + high + 100.0)
        self.assertAlmostEqual(position, high)
        self.assertAlmostEqual(pulse_us, 1000.0 + high * 1000.0 / 90.0)
        hat = types.SimpleNamespace(minimum_pulse_width=0.5, maximum_pulse_width=2.5)
        _position, pulse_us = servo.servo_pulse(hat, SERVO_PAN, servo.offsetPan + 90.0)
        self.assertAlmostEqual(pulse_us, 2500.0)
