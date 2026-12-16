# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Documentation/BALANCE_PLAN.md Phases 1-3: StallModel, PitchEstimator, LongitudinalAccelEstimator,
compute_theta_eff, ApproachGovernor, JerkLimiter.

Runs on a dev box: `motion_dynamics.py` is top-level and dependency-free for exactly this reason
(`navigation/controller.py` imports gpiozero and cannot be loaded here -- same constraint as
`test/test_motion_ramp.py` and `test/test_tilt.py`).
"""

import os
import sys
import unittest
from math import isclose

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from motion_dynamics import (  # noqa: E402
    GRAVITY_IN_PER_S2,
    ApproachGovernor,
    JerkLimiter,
    LongitudinalAccelEstimator,
    PitchEstimator,
    StallModel,
    compute_theta_eff,
    voltage_compensation_gain,
)

TICK = 0.02  # MAIN_LOOP_SLEEP_SEC


class TestStallModel(unittest.TestCase):
    def test_unarmed_never_faults_regardless_of_measured_progress(self):
        """Below arm_min_in, even zero measured progress must not fault -- too little commanded yet."""
        model = StallModel(progress_ratio=0.5, arm_min_in=1.0)
        model.update(applied_duty=1.0, full_speed_ips=6.0, dt_sec=0.05)  # expected_in = 0.3
        self.assertIsNone(model.check(measured_in=0.0))

    def test_full_progress_never_faults_once_armed(self):
        model = StallModel(progress_ratio=0.5, arm_min_in=0.1)
        for _ in range(20):
            model.update(applied_duty=1.0, full_speed_ips=6.0, dt_sec=TICK)
            self.assertIsNone(model.check(measured_in=model.expected_inches))

    def test_faults_once_armed_and_ratio_drops_below_threshold(self):
        model = StallModel(progress_ratio=0.5, arm_min_in=0.1)
        for _ in range(20):
            model.update(applied_duty=1.0, full_speed_ips=6.0, dt_sec=TICK)
        # 20 ticks * 0.02s * 1.0 * 6.0 = 2.4in expected; well past arm_min_in.
        self.assertGreater(model.expected_inches, 0.1)
        result = model.check(measured_in=model.expected_inches * 0.1)
        self.assertIsNotNone(result)
        self.assertLess(result["ratio"], 0.5)
        self.assertAlmostEqual(result["expected_in"], model.expected_inches)

    def test_a_slow_ramp_cannot_false_trip_the_ratio(self):
        """The whole point: a gentle launch that commands little duty accumulates little expected_in,
        so a robot moving in lockstep with a soft ramp must never fault -- the failure mode the
        absolute PRIMITIVE_DRIVE_STALL_*/SPIN_STALL_* window-based checks are vulnerable to."""
        model = StallModel(progress_ratio=0.5, arm_min_in=0.1)
        measured_in = 0.0
        for _ in range(100):
            duty = 0.05  # a very soft launch ramp
            model.update(applied_duty=duty, full_speed_ips=6.0, dt_sec=TICK)
            measured_in = model.expected_inches  # perfectly tracking the demand
            self.assertIsNone(model.check(measured_in=measured_in))
        self.assertGreater(measured_in, 0.0)

    def test_recent_window_passes_a_slow_but_moving_chassis(self):
        """Carpet: the chassis moves at ~30% of ideal speed, so the cumulative ratio decays below any
        threshold. With the trailing-window gate it must NOT fault while it is still gaining ground."""
        model = StallModel(progress_ratio=0.35, arm_min_in=1.0, recent_window_sec=0.6, recent_min_in=0.15)
        measured_in = 0.0
        for _ in range(200):
            model.update(applied_duty=1.0, full_speed_ips=6.0, dt_sec=TICK)
            measured_in += 0.3 * 6.0 * TICK
            self.assertIsNone(model.check(measured_in=measured_in))
        self.assertLess(measured_in / model.expected_inches, 0.35)

    def test_recent_window_still_faults_a_chassis_that_stopped(self):
        model = StallModel(progress_ratio=0.35, arm_min_in=1.0, recent_window_sec=0.6, recent_min_in=0.15)
        results = []
        for _ in range(200):
            model.update(applied_duty=1.0, full_speed_ips=6.0, dt_sec=TICK)
            results.append(model.check(measured_in=0.2))
        fault = next((r for r in results if r is not None), None)
        self.assertIsNotNone(fault)
        self.assertLess(fault["ratio"], 0.35)

    def test_recent_window_does_not_fault_before_a_full_window_has_elapsed(self):
        model = StallModel(progress_ratio=0.35, arm_min_in=0.1, recent_window_sec=0.6, recent_min_in=0.15)
        for _ in range(10):  # 0.2s elapsed, well short of the 0.6s window
            model.update(applied_duty=1.0, full_speed_ips=6.0, dt_sec=TICK)
            self.assertIsNone(model.check(measured_in=0.0))

    def test_reset_clears_the_recent_window_history(self):
        model = StallModel(progress_ratio=0.35, arm_min_in=0.1, recent_window_sec=0.6, recent_min_in=0.15)
        for _ in range(100):
            model.update(applied_duty=1.0, full_speed_ips=6.0, dt_sec=TICK)
            model.check(measured_in=0.0)
        model.reset()
        model.update(applied_duty=1.0, full_speed_ips=6.0, dt_sec=TICK)
        self.assertIsNone(model.check(measured_in=0.0))

    def test_reset_clears_expected_progress(self):
        model = StallModel(progress_ratio=0.5, arm_min_in=0.1)
        model.update(applied_duty=1.0, full_speed_ips=6.0, dt_sec=1.0)
        self.assertGreater(model.expected_inches, 0.0)
        model.reset()
        self.assertEqual(model.expected_inches, 0.0)


class TestLongitudinalAccelEstimator(unittest.TestCase):
    def test_first_sample_and_constant_velocity_both_read_zero_accel(self):
        est = LongitudinalAccelEstimator(tau_sec=0.05, gravity_in_per_s2=GRAVITY_IN_PER_S2)
        self.assertEqual(est.update(ts=0.0, avg_position_in=0.0), 0.0)
        # Constant 10 in/s for several ticks: velocity is steady, so acceleration must be ~0.
        pos = 0.0
        ts = 0.0
        last = None
        for _ in range(10):
            ts += TICK
            pos += 10.0 * TICK
            last = est.update(ts=ts, avg_position_in=pos)
        self.assertAlmostEqual(last, 0.0, places=6)

    def test_known_constant_acceleration_reads_the_right_g(self):
        """x(t) = 0.5*a*t^2 under constant acceleration a -- pick a = 1g exactly and check it comes
        back once the smoothing pole's initial transient has settled. Filtering-then-differencing a
        linear ramp (velocity under constant accel) converges to the same slope after settling, just
        delayed -- differencing a constant-delay copy of a straight line reproduces the same slope."""
        a_in_per_s2 = GRAVITY_IN_PER_S2  # exactly 1g
        est = LongitudinalAccelEstimator(tau_sec=0.05, gravity_in_per_s2=GRAVITY_IN_PER_S2)
        dt = 0.001  # fine step so the discrete double-difference approximates the continuous case well
        ts = 0.0
        pos = 0.0
        last = 0.0
        for _ in range(3000):  # 3s: many multiples of tau_sec, well past the settling transient
            ts += dt
            pos = 0.5 * a_in_per_s2 * ts * ts
            last = est.update(ts=ts, avg_position_in=pos)
        self.assertTrue(isclose(last, 1.0, rel_tol=0.05), f"expected ~1.0g, got {last}")

    def test_larger_tau_smooths_a_step_in_speed_more(self):
        """A single-tick speed jump should read as a large SPIKE with a near-zero tau (no smoothing)
        and a smaller one with a larger tau -- proof the smoothing pole is doing something."""
        raw = LongitudinalAccelEstimator(tau_sec=1e-6, gravity_in_per_s2=GRAVITY_IN_PER_S2)
        smoothed = LongitudinalAccelEstimator(tau_sec=0.1, gravity_in_per_s2=GRAVITY_IN_PER_S2)
        raw.update(ts=0.0, avg_position_in=0.0)
        smoothed.update(ts=0.0, avg_position_in=0.0)
        raw.update(ts=TICK, avg_position_in=0.0)  # still stationary
        smoothed.update(ts=TICK, avg_position_in=0.0)
        # Sudden jump to a high speed for one tick.
        raw_spike = raw.update(ts=2 * TICK, avg_position_in=1.0)
        smoothed_spike = smoothed.update(ts=2 * TICK, avg_position_in=1.0)
        self.assertGreater(abs(raw_spike), abs(smoothed_spike))

    def test_reset_clears_state(self):
        est = LongitudinalAccelEstimator(tau_sec=0.05, gravity_in_per_s2=GRAVITY_IN_PER_S2)
        est.update(ts=0.0, avg_position_in=0.0)
        est.update(ts=TICK, avg_position_in=1.0)
        self.assertIsNotNone(est.filtered_ips)
        est.reset()
        self.assertIsNone(est.filtered_ips)
        # First sample after reset must behave like a genuine first sample (returns 0.0, no dt jump).
        self.assertEqual(est.update(ts=100.0, avg_position_in=50.0), 0.0)


class TestPitchEstimator(unittest.TestCase):
    def test_static_upright_reads_zero_pitch(self):
        """drivers/tilt.py's upright pose: accel_forward=0, accel_up=+1g, no rotation, no linear accel."""
        est = PitchEstimator(tau_sec=0.5)
        pitch = None
        ts = 0.0
        for _ in range(10):
            ts += TICK
            pitch = est.update(ts, gyro_pitch_dps=0.0, accel_forward_g=0.0, accel_up_g=1.0, encoder_ax_g=0.0)
        self.assertAlmostEqual(pitch, 0.0, places=3)

    def test_static_nose_down_pose_reads_positive_pitch(self):
        """drivers/tilt.py's calibrated pose table: 'on its front (nose down)' -> fx=-1, fy=0, fz=0.
        This class's positive direction is nose-down (Documentation/BALANCE_PLAN.md's theta), so a sustained -1g
        forward / 0g up reading (no rotation, no linear accel) must settle near +90 degrees."""
        est = PitchEstimator(tau_sec=0.1)  # short tau: converge to the accel angle quickly for the test
        pitch = None
        ts = 0.0
        for _ in range(500):
            ts += TICK
            pitch = est.update(ts, gyro_pitch_dps=0.0, accel_forward_g=-1.0, accel_up_g=0.0, encoder_ax_g=0.0)
        self.assertTrue(isclose(pitch, 90.0, abs_tol=1.0), f"expected ~90deg nose-down, got {pitch}")

    def test_pure_gyro_integration_over_a_short_window_matches_rate_times_time(self):
        """Immediately after a step, before the accel term has had time to pull the filter down
        (long tau), the estimate must track the gyro's own integral -- this is what makes the
        filter usable DURING a fast transient, where the accel term is busy fighting linear accel."""
        est = PitchEstimator(tau_sec=10.0)  # long tau: gyro dominates over a short window
        ts = 0.0
        pitch = est.update(ts, gyro_pitch_dps=90.0, accel_forward_g=0.0, accel_up_g=1.0, encoder_ax_g=0.0)
        self.assertEqual(pitch, 0.0)  # first call: dt=0, no integration yet
        ts += 0.1
        pitch = est.update(ts, gyro_pitch_dps=90.0, accel_forward_g=0.0, accel_up_g=1.0, encoder_ax_g=0.0)
        # 90 deg/s for 0.1s = 9deg of gyro integration, barely pulled by the long-tau accel blend.
        self.assertTrue(isclose(pitch, 9.0, rel_tol=0.2), f"expected ~9deg, got {pitch}")

    def test_encoder_ax_subtraction_cancels_a_launch_from_reading_as_tilt(self):
        """The whole point of section 2.1's correction: on a level, rigid floor, a hard launch's
        own linear acceleration must NOT be misread as chassis pitch once encoder_ax_g matches the
        accelerometer's own forward reading exactly (the idealized case)."""
        est = PitchEstimator(tau_sec=0.5)
        pitch = None
        ts = 0.0
        launch_accel_g = 0.3
        for _ in range(50):
            ts += TICK
            # accel_forward_g reads the launch's own accel (no real tilt); encoder_ax_g reports the
            # same value independently (from wheel speed), so the correction exactly cancels it.
            pitch = est.update(
                ts,
                gyro_pitch_dps=0.0,
                accel_forward_g=launch_accel_g,
                accel_up_g=1.0,
                encoder_ax_g=launch_accel_g,
            )
        self.assertAlmostEqual(pitch, 0.0, places=2)

    def test_uncorrected_launch_would_have_misread_as_tilt(self):
        """Sanity check for the test above: WITHOUT the encoder correction (encoder_ax_g=0), the
        same launch accel reads as a large false pitch -- proving the correction in the test above
        is actually doing something, not just being a no-op on a value that was already ~0."""
        est = PitchEstimator(tau_sec=0.5)
        pitch = None
        ts = 0.0
        for _ in range(50):
            ts += TICK
            pitch = est.update(ts, gyro_pitch_dps=0.0, accel_forward_g=0.3, accel_up_g=1.0, encoder_ax_g=0.0)
        self.assertGreater(abs(pitch), 10.0)

    def test_reset_returns_to_the_given_pitch(self):
        est = PitchEstimator(tau_sec=0.5)
        est.update(1.0, gyro_pitch_dps=45.0, accel_forward_g=-1.0, accel_up_g=0.0, encoder_ax_g=0.0)
        self.assertNotEqual(est.pitch_deg, 5.0)
        est.reset(pitch_deg=5.0)
        self.assertEqual(est.pitch_deg, 5.0)
        self.assertEqual(est.pitch_rate_dps, 0.0)


class TestComputeThetaEff(unittest.TestCase):
    def test_wraps_both_estimators_and_sums_pitch_plus_atan_accel(self):
        """Not a re-derivation of either estimator's math -- just pins that compute_theta_eff wires
        them together correctly: accel_x_g comes from the accel estimator, feeds into the pitch
        estimator's correction term, and theta_eff = atan(a_x/g) + pitch, in degrees."""
        pitch_est = PitchEstimator(tau_sec=0.5)
        accel_est = LongitudinalAccelEstimator(tau_sec=0.05, gravity_in_per_s2=GRAVITY_IN_PER_S2)
        sample = compute_theta_eff(
            pitch_est,
            accel_est,
            ts=0.0,
            gyro_pitch_dps=0.0,
            accel_forward_g=0.0,
            accel_up_g=1.0,
            encoder_avg_position_in=0.0,
        )
        # First sample: both estimators return 0 (no dt yet), so theta_eff must be exactly 0.
        self.assertEqual(sample["accel_x_g"], 0.0)
        self.assertEqual(sample["pitch_deg"], 0.0)
        self.assertEqual(sample["theta_eff_deg"], 0.0)
        self.assertEqual(sample["pitch_rate_dps"], pitch_est.pitch_rate_dps)

    def test_advances_both_estimators_state(self):
        pitch_est = PitchEstimator(tau_sec=0.5)
        accel_est = LongitudinalAccelEstimator(tau_sec=0.05, gravity_in_per_s2=GRAVITY_IN_PER_S2)
        compute_theta_eff(
            pitch_est, accel_est, ts=0.0, gyro_pitch_dps=0.0, accel_forward_g=0.0, accel_up_g=1.0,
            encoder_avg_position_in=0.0,
        )
        compute_theta_eff(
            pitch_est, accel_est, ts=TICK, gyro_pitch_dps=45.0, accel_forward_g=0.0, accel_up_g=1.0,
            encoder_avg_position_in=1.0,
        )
        # Both estimators' internal clocks must have moved past their "first sample" state.
        self.assertNotEqual(accel_est.filtered_ips, None)
        self.assertGreater(pitch_est.pitch_deg, 0.0)  # positive gyro rate, nose-down convention


class TestApproachGovernor(unittest.TestCase):
    def _gov(self, **overrides):
        kwargs = dict(
            taper_far_cm=100.0,
            taper_near_cm=25.0,
            creep_speed=0.6,
            release_per_sec=1.0,
            decay_per_sec=2.0,
            max_age_sec=0.5,
        )
        kwargs.update(overrides)
        return ApproachGovernor(**kwargs)

    def test_far_clearance_gives_full_cap(self):
        gov = self._gov()
        cap = gov.update(1.0, clearance_cm=200.0, frame_age_sec=0.05)
        self.assertEqual(cap, 1.0)

    def test_near_clearance_gives_creep_cap(self):
        gov = self._gov()
        cap = gov.update(1.0, clearance_cm=10.0, frame_age_sec=0.05)
        self.assertEqual(cap, 0.6)

    def test_mid_taper_is_between_creep_and_full(self):
        gov = self._gov()
        cap = gov.update(1.0, clearance_cm=62.5, frame_age_sec=0.05)  # exact midpoint of 25..100
        self.assertTrue(0.6 < cap < 1.0)
        self.assertAlmostEqual(cap, 0.6 + 0.5 * (1.0 - 0.6))

    def test_lowering_in_response_to_fresh_data_is_immediate(self):
        gov = self._gov()
        gov.update(1.0, clearance_cm=200.0, frame_age_sec=0.05)  # cap -> 1.0
        cap = gov.update(1.01, clearance_cm=10.0, frame_age_sec=0.05)  # one tick later, wall ahead
        self.assertEqual(cap, 0.6)  # NOT rate-limited on the way down

    def test_raising_is_rate_limited(self):
        gov = self._gov(release_per_sec=0.5)
        gov.update(1.0, clearance_cm=10.0, frame_age_sec=0.05)  # cap -> creep (0.6)
        cap = gov.update(1.1, clearance_cm=200.0, frame_age_sec=0.05)  # 0.1s later, now clear
        # release_per_sec=0.5 over dt=0.1s can rise at most 0.05, so cap must NOT jump straight to 1.0.
        self.assertLess(cap, 1.0)
        self.assertAlmostEqual(cap, 0.6 + 0.05)

    def test_stale_data_decays_toward_creep_never_holds_or_raises(self):
        gov = self._gov(decay_per_sec=1.0)
        gov.update(1.0, clearance_cm=200.0, frame_age_sec=0.05)  # cap -> 1.0, all clear
        cap = gov.update(1.1, clearance_cm=200.0, frame_age_sec=999.0)  # now genuinely stale
        self.assertLess(cap, 1.0)  # decayed, not held
        self.assertAlmostEqual(cap, 1.0 - 1.0 * 0.1)

    def test_missing_frame_age_is_treated_as_stale(self):
        gov = self._gov(decay_per_sec=1.0)
        gov.update(1.0, clearance_cm=200.0, frame_age_sec=0.05)  # cap -> 1.0
        cap = gov.update(1.1, clearance_cm=None, frame_age_sec=None)
        self.assertLess(cap, 1.0)

    def test_stale_never_rises_even_if_it_was_at_creep(self):
        gov = self._gov()
        gov.update(1.0, clearance_cm=10.0, frame_age_sec=0.05)  # cap -> creep (0.6)
        cap = gov.update(1.1, clearance_cm=None, frame_age_sec=None)  # stale
        self.assertLessEqual(cap, 0.6)

    def test_held_between_frames_calling_every_tick_with_the_same_cached_clearance(self):
        """Same clearance value fed every tick (as if the 8x8 hasn't produced a new frame yet)
        must not drift the cap at all -- this is what makes the cap naturally HOLD."""
        gov = self._gov()
        gov.update(1.0, clearance_cm=62.5, frame_age_sec=0.05)
        first = gov.cap
        for i in range(2, 10):
            gov.update(1.0 + i * 0.02, clearance_cm=62.5, frame_age_sec=0.05)
        self.assertEqual(gov.cap, first)

    def test_reset_returns_to_full_cap(self):
        gov = self._gov()
        gov.update(1.0, clearance_cm=10.0, frame_age_sec=0.05)
        self.assertLess(gov.cap, 1.0)
        gov.reset()
        self.assertEqual(gov.cap, 1.0)


class TestJerkLimiter(unittest.TestCase):
    def test_small_step_within_rate_is_applied_immediately(self):
        limiter = JerkLimiter(accel_per_sec=2.0, decel_per_sec=3.0)
        duty = limiter.update(dt_sec=0.02, demand=0.01)  # well within either rate's per-tick budget
        self.assertEqual(duty, 0.01)

    def test_large_accel_step_is_bounded_by_accel_rate(self):
        limiter = JerkLimiter(accel_per_sec=2.0, decel_per_sec=3.0)
        duty = limiter.update(dt_sec=0.1, demand=1.0)  # a full-speed step from 0
        self.assertAlmostEqual(duty, 2.0 * 0.1)

    def test_large_decel_step_is_bounded_by_decel_rate(self):
        limiter = JerkLimiter(accel_per_sec=2.0, decel_per_sec=3.0)
        limiter.reset(duty=1.0)
        duty = limiter.update(dt_sec=0.1, demand=0.0)
        self.assertAlmostEqual(duty, 1.0 - 3.0 * 0.1)

    def test_reaches_demand_exactly_once_within_budget(self):
        limiter = JerkLimiter(accel_per_sec=2.0, decel_per_sec=3.0)
        duty = 0.0
        for _ in range(1000):
            duty = limiter.update(dt_sec=TICK, demand=0.8)
            if duty >= 0.8:
                break
        self.assertAlmostEqual(duty, 0.8)

    def test_sign_reversal_uses_decel_rate_while_magnitude_is_still_shrinking(self):
        """A demand that flips sign but has SMALLER magnitude than the current duty is still a
        magnitude-decreasing event (the same physical event as a plain stop), so it must use the
        DECEL rate, not the accel rate, even though the sign itself is reversing."""
        limiter = JerkLimiter(accel_per_sec=2.0, decel_per_sec=3.0)
        limiter.reset(duty=0.5)
        duty = limiter.update(dt_sec=0.1, demand=-0.1)  # |demand|=0.1 < |duty|=0.5: decelerating
        self.assertAlmostEqual(duty, 0.5 - 3.0 * 0.1)

    def test_sign_reversal_past_zero_then_uses_accel_rate(self):
        """Once magnitude has grown back past what it was, further movement toward the (now
        opposite-signed) demand is accelerating, and must use the ACCEL rate."""
        limiter = JerkLimiter(accel_per_sec=2.0, decel_per_sec=3.0)
        limiter.reset(duty=-0.05)  # already past zero, small magnitude
        duty = limiter.update(dt_sec=0.1, demand=-0.5)  # |demand|=0.5 > |duty|=0.05: accelerating
        self.assertAlmostEqual(duty, -0.05 - 2.0 * 0.1)

    def test_reset_sets_duty_directly(self):
        limiter = JerkLimiter(accel_per_sec=2.0, decel_per_sec=3.0)
        limiter.reset(duty=0.42)
        self.assertEqual(limiter.duty, 0.42)


class TestVoltageCompensationGain(unittest.TestCase):
    REF_V = 12.5
    MAX_GAIN = 1.15

    def _gain(self, voltage_v):
        return voltage_compensation_gain(voltage_v, self.REF_V, self.MAX_GAIN)

    def test_no_boost_at_or_above_the_reference_voltage(self):
        for v in (12.5, 13.0, 13.6):
            self.assertEqual(self._gain(v), 1.0)

    def test_boost_holds_drive_voltage_constant_below_reference(self):
        for v in (11.0, 11.7, 12.2):
            self.assertAlmostEqual(self._gain(v) * v, self.REF_V, places=6)

    def test_boost_is_capped_at_max_gain(self):
        self.assertEqual(self._gain(9.0), self.MAX_GAIN)
        self.assertEqual(self._gain(0.5), self.MAX_GAIN)

    def test_missing_or_invalid_reading_never_changes_output(self):
        for v in (None, 0.0, -3.0):
            self.assertEqual(self._gain(v), 1.0)
        self.assertEqual(voltage_compensation_gain(11.7, 0.0, self.MAX_GAIN), 1.0)


if __name__ == "__main__":
    unittest.main()
