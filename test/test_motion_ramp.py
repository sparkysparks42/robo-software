# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Trapezoid profile + the closed-loop floor that keeps spins alive on carpet.

Runs on a dev box: `motion_ramp.py` is top-level and dependency-free for exactly this reason
(`navigation/controller.py` imports gpiozero and cannot be loaded here -- same constraint as
`test/test_hazard.py` and `test/test_velocity_ramp.py`).

The regression these tests protect is the 2026-08-03 floor run: 4 of 6 spins faulted, two of them
inside the decel leg at 0.85 and 0.60 duty, and a -360 deg spin reached 99.9% of target and could
not finish the last 0.02 in. The two properties that matter and must both hold:

  1. On hardwood the assist is INERT -- the profile is bit-for-bit the open-loop one, so the
     soft-start/soft-stop that stops the tracks slipping is preserved and SPIN_COAST_COMP_DEG
     stays valid.
  2. On carpet the floor rises far enough, fast enough, to beat SPIN_STALL_WINDOW_SEC -- and is
     bounded, so a genuinely stuck robot still faults instead of being held at high duty.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from motion_ramp import SpinRampAssist, trapezoid_speed  # noqa: E402

# Live values from config.py at the time of writing. Mirrored rather than imported so a config
# edit does not silently change what these tests assert.
RAMP_MIN = 0.6
RAMP_UP_IN = 1.5
RAMP_DOWN_IN = 3.0
CRUISE = 1.0
MIN_IPS = 1.2
RELEASE_IPS = 2.0
BOOST_PER_SEC = 1.5
DECAY_PER_SEC = 0.5
MAX_BOOST = 0.4
MAX_ASSIST_SEC = 2.5
WINDOW_SEC = 0.08
EMA_ALPHA = 0.5
TICK = 0.02  # MAIN_LOOP_SLEEP_SEC


def _assist(**overrides):
    kwargs = dict(
        min_ips=MIN_IPS,
        release_ips=RELEASE_IPS,
        boost_per_sec=BOOST_PER_SEC,
        decay_per_sec=DECAY_PER_SEC,
        max_boost=MAX_BOOST,
        max_assist_sec=MAX_ASSIST_SEC,
        min_window_sec=WINDOW_SEC,
        ema_alpha=EMA_ALPHA,
    )
    kwargs.update(overrides)
    return SpinRampAssist(**kwargs)


class _Sim:
    """A fake spin: ticks a clock and an odometer so successive legs are continuous.

    The clock MUST carry across legs -- restarting it made the assist see time run backwards and
    quietly produced a wrong test result the first time these were written.
    """

    def __init__(self, assist):
        self.assist = assist
        self.now = 0.0
        self.moved = 0.0

    def run(self, ips, seconds, demand=RAMP_MIN, cruise=CRUISE, engaged=True):
        """Drive at a constant measured speed for `seconds`. Returns the last applied duty."""
        applied = demand
        for _ in range(int(round(seconds / TICK))):
            self.now += TICK
            self.moved += ips * TICK
            applied = self.assist.update(self.now, self.moved, demand, RAMP_MIN, cruise, engaged=engaged)
        return applied


def _run(assist, ips, seconds, **kwargs):
    return _Sim(assist).run(ips, seconds, **kwargs)


class TestTrapezoid(unittest.TestCase):
    def test_accelerates_from_the_floor_and_decelerates_back_to_it(self):
        self.assertAlmostEqual(trapezoid_speed(0.0, 20.0, CRUISE, RAMP_MIN, RAMP_UP_IN, RAMP_DOWN_IN), 0.6)
        self.assertAlmostEqual(trapezoid_speed(1.5, 20.0, CRUISE, RAMP_MIN, RAMP_UP_IN, RAMP_DOWN_IN), 1.0)
        self.assertAlmostEqual(trapezoid_speed(10.0, 20.0, CRUISE, RAMP_MIN, RAMP_UP_IN, RAMP_DOWN_IN), 1.0)
        self.assertAlmostEqual(trapezoid_speed(20.0, 20.0, CRUISE, RAMP_MIN, RAMP_UP_IN, RAMP_DOWN_IN), 0.6)

    def test_a_90_degree_spin_is_almost_entirely_ramp(self):
        """The geometry behind the carpet failure: 5.17 in of travel vs 4.5 in of ramp legs."""
        target = 5.166  # fixed ramp geometry (formerly (90 - 6) * 0.0615); deliberately not tied to SPIN_COAST_COMP_DEG
        at_full = [
            moved / 100.0
            for moved in range(0, int(target * 100))
            if trapezoid_speed(moved / 100.0, target, CRUISE, RAMP_MIN, RAMP_UP_IN, RAMP_DOWN_IN) >= 0.999
        ]
        self.assertLess(len(at_full) / 100.0, 0.8, "more than 0.8in at full PWM would contradict the 2026-08-03 note")

    def test_slow_moves_run_constant(self):
        self.assertAlmostEqual(trapezoid_speed(0.0, 20.0, 0.5, RAMP_MIN, RAMP_UP_IN, RAMP_DOWN_IN), 0.5)


class TestAssistIsInertOnHardwood(unittest.TestCase):
    """Property 1: if the surface tracks the commanded duty, nothing changes."""

    def test_no_boost_when_the_tracks_keep_up(self):
        assist = _assist()
        applied = _run(assist, ips=3.6, seconds=2.0)  # 0.6 duty * 6.0 in/s nominal full speed
        self.assertEqual(assist.peak_boost, 0.0)
        self.assertEqual(assist.assist_sec, 0.0)
        self.assertAlmostEqual(applied, RAMP_MIN)

    def test_the_open_loop_demand_passes_through_untouched(self):
        assist = _assist()
        now, moved = 0.0, 0.0
        for i in range(100):
            now += TICK
            moved += 3.6 * TICK
            demand = trapezoid_speed(moved, 20.0, CRUISE, RAMP_MIN, RAMP_UP_IN, RAMP_DOWN_IN)
            self.assertAlmostEqual(assist.update(now, moved, demand, RAMP_MIN, CRUISE), demand, msg="tick %d" % i)

    def test_a_marginal_surface_holds_rather_than_chattering(self):
        """Between min_ips and release_ips the floor must neither rise nor fall."""
        sim = _Sim(_assist())
        sim.run(ips=0.0, seconds=0.4)  # get some boost on the board first
        boosted = sim.assist.boost
        self.assertGreater(boosted, 0.0)
        sim.run(ips=1.6, seconds=1.0)  # settle the EMA inside the deadband
        settled = sim.assist.boost
        sim.run(ips=1.6, seconds=1.0)
        self.assertAlmostEqual(sim.assist.boost, settled)


class TestAssistRescuesCarpet(unittest.TestCase):
    """Property 2: the floor rises far enough and fast enough, and then stops."""

    def test_a_stalled_decel_leg_gets_pushed_back_to_full_duty(self):
        assist = _assist()
        applied = _run(assist, ips=0.0, seconds=0.5)
        self.assertAlmostEqual(applied, CRUISE)
        self.assertAlmostEqual(assist.boost, MAX_BOOST)

    def test_it_beats_the_stall_guard(self):
        """SPIN_STALL_WINDOW_SEC is 0.4 s -- the boost must be substantial well inside that."""
        assist = _assist()
        _run(assist, ips=0.0, seconds=0.30)
        self.assertGreaterEqual(assist.boost, 0.3)

    def test_it_never_exceeds_the_commanded_speed(self):
        """`robo spin 90 0.8` must top out at 0.8: the primitive does not overrule its caller."""
        assist = _assist()
        applied = _run(assist, ips=0.0, seconds=2.0, demand=0.7, cruise=0.8)
        self.assertLessEqual(applied, 0.8 + 1e-9)

    def test_the_floor_decays_once_the_chassis_moves_again(self):
        assist = _assist()
        _run(assist, ips=0.0, seconds=0.5)
        self.assertAlmostEqual(assist.boost, MAX_BOOST)
        _run(assist, ips=4.0, seconds=1.5)
        self.assertAlmostEqual(assist.boost, 0.0)

    def test_slipping_tracks_do_not_get_boosted(self):
        """A wedged chassis whose tracks spin freely reports HIGH encoder rate -- do not push."""
        assist = _assist()
        _run(assist, ips=6.0, seconds=1.0)
        self.assertEqual(assist.peak_boost, 0.0)


class TestAssistIsBounded(unittest.TestCase):
    """The bounds README section 9 asked for: an anti-stall ramp must not silence a real stall."""

    def test_the_time_budget_forces_the_floor_back_down(self):
        sim = _Sim(_assist())
        sim.run(ips=0.0, seconds=MAX_ASSIST_SEC + 1.5)
        self.assertAlmostEqual(sim.assist.boost, 0.0, msg="past the budget the existing fault must win")

    def test_the_budget_never_replenishes_within_one_move(self):
        """Otherwise a robot that twitches every second could be held at high duty indefinitely."""
        sim = _Sim(_assist())
        # Budget latches at MAX_ASSIST_SEC, then the floor decays at DECAY_PER_SEC (0.4 / 0.5 = 0.8 s).
        sim.run(ips=0.0, seconds=MAX_ASSIST_SEC + 1.5)
        self.assertAlmostEqual(sim.assist.boost, 0.0)
        sim.run(ips=4.0, seconds=1.0)  # a good patch of surface
        sim.run(ips=0.0, seconds=1.0)  # ...then stuck again
        self.assertAlmostEqual(sim.assist.boost, 0.0, msg="the budget is per-move, not per-stall")

    def test_reset_clears_every_per_move_field(self):
        assist = _assist()
        _run(assist, ips=0.0, seconds=1.0)
        assist.reset()
        self.assertEqual(assist.boost, 0.0)
        self.assertEqual(assist.assist_sec, 0.0)
        self.assertEqual(assist.peak_boost, 0.0)
        self.assertIsNone(assist.measured_ips)


class TestRateEstimator(unittest.TestCase):
    def test_a_single_tick_without_a_fresh_encoder_sample_is_not_a_stall(self):
        """~50 Hz loop against a ~50 Hz encoder: adjacent ticks routinely repeat a sample."""
        assist = _assist()
        now, moved = 0.0, 0.0
        assist.update(now, moved, RAMP_MIN, RAMP_MIN, CRUISE)
        for _ in range(3):  # 3 ticks = 0.06 s, under the 0.08 s window
            now += TICK
            self.assertAlmostEqual(assist.update(now, moved, RAMP_MIN, RAMP_MIN, CRUISE), RAMP_MIN)
        self.assertEqual(assist.boost, 0.0)

    def test_no_boost_before_the_first_full_window(self):
        assist = _assist()
        self.assertIsNone(assist.measured_ips)
        self.assertAlmostEqual(assist.update(0.0, 0.0, RAMP_MIN, RAMP_MIN, CRUISE), RAMP_MIN)
        self.assertEqual(assist.boost, 0.0)

    def test_disengaged_warms_the_estimate_without_touching_the_duty(self):
        """During the launch/breakaway ramp the assist observes but must not fight it."""
        assist = _assist()
        applied = _run(assist, ips=0.0, seconds=0.5, demand=0.95, engaged=False)
        self.assertAlmostEqual(applied, 0.95)
        self.assertEqual(assist.boost, 0.0)
        self.assertIsNotNone(assist.measured_ips)


if __name__ == "__main__":
    unittest.main()
