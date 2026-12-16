# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""The four-step corner escape (rewritten 2026-08-03). Needs the robot's deps.

    reverse -> pan the 8x8 -> ONE forward arc -> if blocked, one arc the other way -> give up

This replaced a five-stage ladder (clearance reverse, sector scan, alternating reverse/forward
near-pivot arcs, rock, give up) that looped up to 3 rounds x 10 cycles with adaptive leg-dropping.
Measured across several scans on 2026-08-03, that machinery never got used: every success landed at
round 1 or 2 within 2-4 cycles.

What is pinned here is the arithmetic and the two invariants that are easy to break by accident and
silent when broken.
"""

import os
import unittest

from config import (
    ESCAPE_ARC_CLEAR_FRACTION,
    ESCAPE_ARC_DEG_PER_IN,
    ESCAPE_ARC_MAX_IN,
    ESCAPE_ARC_MIN_IN,
    ESCAPE_TARGET_TURN_DEG,
)
from navigation.escape import _arc_inches_for_turn, _sector_clear_cm


def sector(pan_deg, clear_cm):
    return {"pan_deg": float(pan_deg), "clear_cm": float(clear_cm), "zones": 20}


ROOMY = [sector(45, 400.0), sector(90, 400.0), sector(135, 400.0)]


class ArcLengthTest(unittest.TestCase):
    """The arc is DERIVED from the turn target, not fixed, so retuning the target cannot silently
    under-drive it."""

    def test_length_comes_from_the_turn_target(self):
        wanted = float(ESCAPE_TARGET_TURN_DEG) / float(ESCAPE_ARC_DEG_PER_IN)
        self.assertAlmostEqual(_arc_inches_for_turn(400.0), wanted, places=6)

    def test_never_shorter_than_the_floor(self):
        self.assertGreaterEqual(_arc_inches_for_turn(0.5), float(ESCAPE_ARC_MIN_IN))

    def test_never_longer_than_the_cap(self):
        self.assertLessEqual(_arc_inches_for_turn(100000.0), float(ESCAPE_ARC_MAX_IN))

    def test_limited_by_measured_clearance(self):
        """A tight sector must shorten the arc -- an arc longer than the room just safety-stops."""
        clear_cm = 30.0
        expected = (clear_cm * float(ESCAPE_ARC_CLEAR_FRACTION)) / 2.54
        self.assertAlmostEqual(_arc_inches_for_turn(clear_cm), expected, places=6)
        self.assertLess(_arc_inches_for_turn(clear_cm), _arc_inches_for_turn(400.0))

    def test_no_clearance_reading_falls_back_to_the_full_length(self):
        """None means the 8x8 had nothing in usable range, i.e. wide open -- not zero room."""
        self.assertAlmostEqual(_arc_inches_for_turn(None), _arc_inches_for_turn(400.0), places=6)


class ForcedDirectionClearanceTest(unittest.TestCase):
    """Pins a bug caught on re-read before it ever ran: the retry forces the opposite direction, and
    sizing its arc from the clearance of the sector the SCAN picked would measure the wrong side."""

    def test_picks_the_clearance_of_the_side_being_driven(self):
        sectors = [sector(45, 20.0), sector(90, 90.0), sector(135, 150.0)]
        self.assertAlmostEqual(_sector_clear_cm(sectors, 1), 20.0)   # +1 = CW/right = pan 45
        self.assertAlmostEqual(_sector_clear_cm(sectors, -1), 150.0)  # -1 = CCW/left = pan 135

    def test_forward_is_never_returned_as_a_turn_sector(self):
        """pan 90 is straight ahead -- robo is wedged, so ahead is the one place it must not go."""
        sectors = [sector(45, 20.0), sector(90, 999.0), sector(135, 150.0)]
        self.assertNotAlmostEqual(_sector_clear_cm(sectors, 1), 999.0)
        self.assertNotAlmostEqual(_sector_clear_cm(sectors, -1), 999.0)

    def test_missing_sectors_report_no_clearance(self):
        self.assertAlmostEqual(_sector_clear_cm([], 1), 0.0)


class InvariantsTest(unittest.TestCase):
    """Read as TEXT: navigation.escape imports gpiozero via navigation, and these are properties of
    the source that are silent when broken rather than caught by a runtime assertion."""

    def _escape_source(self):
        path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "navigation", "escape.py")
        with open(path, "r", encoding="utf-8") as handle:
            return handle.read()

    def test_the_arc_is_scored_on_the_imu_only(self):
        """⚠️ The encoder is the signal that LIES when tracks slip -- it is the entire reason
        spin_bind_check exists. The previous design's aim step fell back to enc_deg when the IMU was
        untrusted and reported success off a STALLED spin's encoder travel (observed on hardware
        2026-08-03, 8 of 8 aim legs). An untrusted IMU means we cannot say robo turned, and the
        honest answer is zero, not the encoder's number.
        """
        body = self._escape_source().split("def _forward_arc", 1)[1].split("\ndef ", 1)[0]
        self.assertIn("gained_deg = abs(imu_deg) if trusted else 0.0", body)
        self.assertNotIn("else enc_deg", body, "no encoder fallback in the arc's success test")

    def test_the_forward_arc_is_safety_gated(self):
        """robotArcDistance defaults to safety=False. The arc is forward motion into a space robo
        was just stuck in, so the proximity and overhead gates must be armed."""
        body = self._escape_source().split("def _forward_arc", 1)[1].split("\ndef ", 1)[0]
        self.assertIn("safety=True", body)

    def test_the_reverse_is_a_single_move(self):
        """One continuous move, not chunks -- and it is the UNGUARDED leg, so ESCAPE_BACKUP_IN is
        the only thing bounding it. A loop here would repeat blind reverse without a bound."""
        body = self._escape_source().split("def _clearance_reverse", 1)[1].split("\ndef ", 1)[0]
        self.assertEqual(body.count("robotDriveDistance"), 1)
        self.assertNotIn("while ", body)


class SpinBindIsTheSimpleImuTestTest(unittest.TestCase):
    """Commanded degrees versus what the IMU saw. Nothing else.

    A travel-fraction guard lived here for one day on 2026-08-04 and was removed: it assumed a wedge
    completes its commanded travel because the tracks slip freely, which is false on carpet. Against
    a wall the tracks are HELD, so a real wedge produces the same tiny encoder travel a torque stall
    does -- and the guard blocked real wedges. One bind is separated from a wedge by the STREAK in
    apply_shared_proximity_safety, not by anything inside this function.
    """

    def bind(self, cmd_deg, imu_deg, moved_in=3.0, target_in=3.0):
        from navigation.escape import spin_bind_check

        class _Imu:
            def consume_motion_delta(self, consumer="escape"):
                return {"imu_heading_delta_deg": imu_deg, "encoder_heading_delta_deg": imu_deg * 1.4}

            def latest_age_sec(self):
                return 0.01

        class _Result:
            status = "fault"
            reason = "stall"
            detail = {"moved_inches": moved_in, "target_inches": target_in}

        return spin_bind_check("test", cmd_deg, _Imu(), spin_result=_Result())

    def test_chassis_did_not_turn_is_a_bind(self):
        self.assertTrue(self.bind(61.0, 1.3))

    def test_chassis_turned_enough_is_not_a_bind(self):
        self.assertFalse(self.bind(60.0, 45.0))

    def test_a_barely_moved_spin_still_reports_a_bind(self):
        """The regression that matters: robo wedged in a real corner logged travel fractions of
        0.13-0.23 seventeen times and the old guard abstained every time, so it never escaped."""
        self.assertTrue(self.bind(-99.6, 2.0, moved_in=0.729, target_in=5.787))

    def test_small_commanded_angles_abstain(self):
        from config import ESCAPE_SPIN_BIND_MIN_CMD_DEG

        self.assertFalse(self.bind(float(ESCAPE_SPIN_BIND_MIN_CMD_DEG) - 1.0, 0.0))


class RunCornerEscapeRetryTest(unittest.TestCase):
    """2026-09-18 fix (operator directive, live-observed false give-up): an arc that completes
    with no safety stop but falls short of ESCAPE_SUCCESS_TURN_FRACTION is evidence that
    direction is OPEN, not a dead end -- retry the SAME direction once before falling back to the
    other side. Only a genuinely BLOCKED arc (completed=False) should skip straight to trying the
    other way. Mocks `_attempt` directly (same precedent as test_localize.py mocking
    pan_sweep_for_fix's own sub-calls) -- this tests run_corner_escape's own retry ORCHESTRATION,
    not `_attempt`'s hardware-facing internals (covered elsewhere in this file)."""

    def _run(self, attempt_results):
        from unittest.mock import patch

        from navigation.escape import run_corner_escape

        with patch("navigation.escape._attempt", side_effect=attempt_results) as attempt, \
             patch("navigation.allStop"), \
             patch("navigation.abort_requested", return_value=False), \
             patch("navigation.escape.speak"):
            result = run_corner_escape(
                "test", servokit=None, mapper=None, imuReader=None, encoderTracker=None,
                sensorHub=None, servo_pan_channel=1, escape_state={}, trigger="spin-bind",
            )
        return result, attempt

    def test_unblocked_but_short_retries_the_same_direction_not_the_other_way(self):
        # First attempt: CCW (-1), completed (no safety stop) but short of the bar. Second
        # attempt (same direction, -1) succeeds -- must never have tried CW (+1).
        result, attempt = self._run([
            (False, -1, 5.0, True),
            (True, -1, 3.0, True),
        ])
        self.assertTrue(result)
        self.assertEqual(attempt.call_count, 2)
        self.assertEqual(attempt.call_args_list[1].args[1], -1)  # same direction, not +1

    def test_blocked_first_attempt_skips_straight_to_the_other_way(self):
        # First attempt: CCW (-1), genuinely BLOCKED (completed=False) -- no same-direction
        # retry; goes straight to CW (+1).
        result, attempt = self._run([
            (False, -1, 0.0, False),
            (True, 1, 4.0, True),
        ])
        self.assertTrue(result)
        self.assertEqual(attempt.call_count, 2)
        self.assertEqual(attempt.call_args_list[1].args[1], 1)  # the OTHER direction

    def test_same_direction_retry_also_short_still_falls_back_to_the_other_way(self):
        # Both CCW attempts fall short (second one blocked this time) -- then CW, which succeeds.
        # Three total attempts, bounded -- this cannot loop.
        result, attempt = self._run([
            (False, -1, 5.0, True),
            (False, -1, 0.0, False),
            (True, 1, 4.0, True),
        ])
        self.assertTrue(result)
        self.assertEqual(attempt.call_count, 3)
        self.assertEqual(attempt.call_args_list[1].args[1], -1)
        self.assertEqual(attempt.call_args_list[2].args[1], 1)

    def test_gives_up_after_same_direction_and_other_way_both_fail(self):
        result, attempt = self._run([
            (False, -1, 5.0, True),
            (False, -1, 0.0, False),
            (False, 1, 0.0, False),
        ])
        self.assertFalse(result)
        self.assertEqual(attempt.call_count, 3)


class FreeSpinTest(unittest.TestCase):
    """2026-10-23, robot on a block: escape arcs read enc 150-166 deg / imu 0.0-0.1 deg, yet the retry's encoder
    travel counted as "relocated 23.5 in" and explore carried on. A full-length, IMU-trusted arc whose tracks turned
    with no gyro rotation marks a free spin, and the escape gives up instead."""

    def _arc(self, imu_deg, enc_deg, trusted=True, ok=True):
        from types import SimpleNamespace
        from unittest.mock import patch

        from navigation.escape import _forward_arc

        observed = {}
        result = SimpleNamespace(ok=ok, status="completed" if ok else "stopped_for_safety", reason="target-reached")
        with patch("navigation.escape.sleep"), \
             patch("navigation.escape._reset_baselines"), \
             patch("navigation.escape._apply_odometry"), \
             patch("navigation.robotArcDistance", return_value=result), \
             patch("navigation.escape.imu_heading_delta", return_value=(imu_deg, enc_deg, trusted)):
            _forward_arc("test", 1, 400.0, None, None, None, None, observed=observed)
        return observed.get("free_spin", False)

    def test_block_arc_is_a_free_spin(self):
        self.assertTrue(self._arc(imu_deg=0.1, enc_deg=160.0))

    def test_real_arc_is_not(self):
        self.assertFalse(self._arc(imu_deg=45.0, enc_deg=160.0))

    def test_short_encoder_turn_is_not(self):
        # wedged against a wall: neither the tracks nor the chassis turned much
        self.assertFalse(self._arc(imu_deg=0.1, enc_deg=5.0))

    def test_untrusted_imu_or_stopped_arc_is_not(self):
        self.assertFalse(self._arc(imu_deg=0.1, enc_deg=160.0, trusted=False))
        self.assertFalse(self._arc(imu_deg=0.1, enc_deg=160.0, ok=False))

    def _escape(self, free_spin):
        from unittest.mock import patch

        from navigation.escape import run_corner_escape

        def attempt(*args, observed=None, **kwargs):
            if free_spin and observed is not None:
                observed["free_spin"] = True
            return False, -1, 23.5, False  # blocked, after driving 23.5 in on the encoders

        escape_state = {}
        with patch("navigation.escape._attempt", side_effect=attempt), \
             patch("navigation.allStop"), \
             patch("navigation.abort_requested", return_value=False), \
             patch("navigation.escape.ESCAPE_GIVE_UP_SPEAK", True), \
             patch("navigation.escape.speak") as speak:
            result = run_corner_escape(
                "test", servokit=None, mapper=None, imuReader=None, encoderTracker=None,
                sensorHub=None, servo_pan_channel=1, escape_state=escape_state, trigger="spin-bind",
            )
        return result, escape_state, speak

    def test_free_spin_gives_up_instead_of_relocating(self):
        result, escape_state, speak = self._escape(free_spin=True)
        self.assertFalse(result)
        self.assertNotIn("relocated", escape_state)
        speak.assert_called_once_with("I am stuck")

    def test_without_a_free_spin_the_retry_travel_still_counts_as_relocation(self):
        result, escape_state, speak = self._escape(free_spin=False)
        self.assertFalse(result)
        self.assertTrue(escape_state.get("relocated"))
        speak.assert_not_called()


class StuckTriggerGuardTest(unittest.TestCase):
    def test_non_stuck_trigger_is_refused(self):
        from unittest.mock import patch

        from navigation.escape import run_corner_escape
        with patch("navigation.escape._attempt") as attempt, patch("navigation.allStop"):
            with self.assertRaises(ValueError):
                run_corner_escape(
                    "test", servokit=None, mapper=None, imuReader=None, encoderTracker=None,
                    sensorHub=None, servo_pan_channel=1, escape_state={}, trigger="explore-target-failures",
                )
        attempt.assert_not_called()


if __name__ == "__main__":
    unittest.main()
