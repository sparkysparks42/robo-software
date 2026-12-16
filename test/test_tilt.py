# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Tip-over detection tests. No hardware: TiltTracker takes dt as an argument.

The most valuable cases here are the three REAL poses recorded in InfluxDB on 2026-07-30 (upright,
the sustained pre-fall tilt, and the actual fall onto its back). They are regressions in the
strictest sense: an upright cone anywhere near 35 degrees -- which is what a reasonable person
guesses -- classifies that real tip-over as `upright`. test_real_on_back_pose_is_not_upright is what
stops that from being reintroduced.
"""

import inspect
import math
import unittest

from config import (
    IMU_ACCEL_AXIS_FORWARD,
    IMU_ACCEL_AXIS_LEFT,
    IMU_ACCEL_AXIS_UP,
    IMU_ACCEL_LSB_PER_G,
    IMU_TILT_DWELL_SEC,
    IMU_TILT_FILTER_TAU_SEC,
    IMU_TILT_GRAVITY_TOL_G,
    IMU_TILT_HYSTERESIS_DEG,
    IMU_TILT_INVERTED_MIN_DEG,
    IMU_TILT_TIPPED_MIN_DEG,
    IMU_TILT_UNKNOWN_AFTER_SEC,
    IMU_TILT_UPRIGHT_MAX_DEG,
    IMU_TILT_UPRIGHT_REF_RAW,
)
from drivers.tilt import (
    TIP_ABNORMAL,
    TIP_INVERTED,
    TIP_LEFT_SIDE,
    TIP_ON_BACK,
    TIP_ON_FRONT,
    TIP_RIGHT_SIDE,
    TIP_TILTED,
    TIP_UNKNOWN,
    TIP_UPRIGHT,
    TiltTracker,
    apply_axis_map,
    classify_orientation,
)

G = IMU_ACCEL_LSB_PER_G

# Measured on the robot, 2026-07-30 (InfluxDB `imu`).
POSE_UPRIGHT = (800.0, -600.0, 16270.0)
POSE_WEIRD_TILT = (3050.0, 320.0, 15980.0)
POSE_ON_BACK = (9156.0, 400.0, 13435.0)

# SYNTHETIC, not measured: 55 deg off vertical about each axis (~52 deg once the mounting-offset
# reference is removed), i.e. comfortably past the 46 deg TIPPED_MIN. Needed since 2026-08-01
# because no *recorded* pose reaches the new threshold -- POSE_ON_BACK, the real fall, is 31.7 deg.
_SIN55, _COS55 = math.sin(math.radians(55.0)), math.cos(math.radians(55.0))
POSE_HARD_BACK = (G * _SIN55, 0.0, G * _COS55)
POSE_HARD_FRONT = (-G * _SIN55, 0.0, G * _COS55)
POSE_HARD_LEFT = (0.0, -G * _SIN55, G * _COS55)
POSE_HARD_RIGHT = (0.0, G * _SIN55, G * _COS55)


def make_tracker(**overrides):
    kwargs = dict(
        lsb_per_g=IMU_ACCEL_LSB_PER_G,
        axis_forward=IMU_ACCEL_AXIS_FORWARD,
        axis_left=IMU_ACCEL_AXIS_LEFT,
        axis_up=IMU_ACCEL_AXIS_UP,
        upright_ref_raw=IMU_TILT_UPRIGHT_REF_RAW,
        tau_sec=IMU_TILT_FILTER_TAU_SEC,
        gravity_tol_g=IMU_TILT_GRAVITY_TOL_G,
        upright_max_deg=IMU_TILT_UPRIGHT_MAX_DEG,
        tipped_min_deg=IMU_TILT_TIPPED_MIN_DEG,
        hysteresis_deg=IMU_TILT_HYSTERESIS_DEG,
        inverted_min_deg=IMU_TILT_INVERTED_MIN_DEG,
        dwell_sec=IMU_TILT_DWELL_SEC,
        unknown_after_sec=IMU_TILT_UNKNOWN_AFTER_SEC,
    )
    kwargs.update(overrides)
    return TiltTracker(**kwargs)


def settle(tracker, raw, seconds=6.0, dt=0.01):
    """Feed a constant pose for `seconds` and return the transitions it produced."""
    events = []
    for _ in range(int(seconds / dt)):
        event = tracker.update(raw[0], raw[1], raw[2], dt)
        if event is not None:
            events.append(event)
    return events


class TestClassifyOrientation(unittest.TestCase):
    """classify_orientation on canonical unit gravity vectors (chassis frame, in g)."""

    def classify(self, fx, fy, fz):
        return classify_orientation(
            fx, fy, fz, upright_max_deg=5.0, tipped_min_deg=20.0, inverted_min_deg=145.0
        )

    def test_canonical_poses(self):
        self.assertEqual(self.classify(0.0, 0.0, 1.0)[0], TIP_UPRIGHT)
        self.assertEqual(self.classify(-1.0, 0.0, 0.0)[0], TIP_ON_FRONT)
        self.assertEqual(self.classify(1.0, 0.0, 0.0)[0], TIP_ON_BACK)
        self.assertEqual(self.classify(0.0, -1.0, 0.0)[0], TIP_LEFT_SIDE)
        self.assertEqual(self.classify(0.0, 1.0, 0.0)[0], TIP_RIGHT_SIDE)
        self.assertEqual(self.classify(0.0, 0.0, -1.0)[0], TIP_INVERTED)

    def test_tilt_angles(self):
        self.assertAlmostEqual(self.classify(0.0, 0.0, 1.0)[1], 0.0, places=3)
        self.assertAlmostEqual(self.classify(1.0, 0.0, 0.0)[1], 90.0, places=3)
        self.assertAlmostEqual(self.classify(0.0, 0.0, -1.0)[1], 180.0, places=3)

    def test_diagonal_picks_a_label_and_does_not_raise(self):
        label, tilt = self.classify(0.707, 0.0, 0.707)
        self.assertEqual(label, TIP_ON_BACK)
        self.assertAlmostEqual(tilt, 45.0, places=1)

    def test_zero_vector_is_unknown(self):
        self.assertEqual(self.classify(0.0, 0.0, 0.0)[0], TIP_UNKNOWN)

    def test_middle_band_is_tilted_not_a_tip(self):
        # 10 deg off vertical: worth reporting, not a tip-over.
        label, tilt = self.classify(0.174, 0.0, 0.985)
        self.assertEqual(label, TIP_TILTED)
        self.assertTrue(5.0 < tilt < 20.0)

    def test_axis_map_handles_sign_flips_and_reordering(self):
        # up = -Y, forward = +Z, left = +X
        fx, fy, fz = apply_axis_map(0.1, -1.0, 0.2, forward=(2, 1.0), left=(0, 1.0), up=(1, -1.0))
        self.assertAlmostEqual(fx, 0.2)
        self.assertAlmostEqual(fy, 0.1)
        self.assertAlmostEqual(fz, 1.0)


class TestRealMeasuredPoses(unittest.TestCase):
    """Regressions against the three poses actually recorded on the robot."""

    def test_real_upright_pose(self):
        tracker = make_tracker()
        settle(tracker, POSE_UPRIGHT)
        state = tracker.state()
        self.assertEqual(state["tip_state"], TIP_UPRIGHT)
        # The upright reference cancels the ~3.6 deg mounting offset.
        self.assertLess(state["tilt_deg"], 1.0)

    def test_real_pre_fall_tilt_is_reported(self):
        """The sustained 'weird tilt' the robot held for ~3h before falling over."""
        tracker = make_tracker()
        settle(tracker, POSE_WEIRD_TILT)
        state = tracker.state()
        self.assertEqual(state["tip_state"], TIP_TILTED)
        self.assertTrue(7.0 < state["tilt_deg"] < 10.0, state["tilt_deg"])

    def test_real_on_back_pose_is_not_upright(self):
        """THE regression. The real 2026-07-30 tip-over measures only ~32 deg because the chassis
        came to rest propped rather than flat. A 35 deg upright cone calls this `upright` and the
        whole feature silently fails to detect the event that motivated it.

        Since 2026-08-01 TIPPED_MIN is 46 deg, so this pose commits `tilted` rather than `on_back`.
        That is the accepted tradeoff -- but it must still leave `upright` and must still be
        abnormal, which is what actually makes the event visible in the journal."""
        tracker = make_tracker()
        settle(tracker, POSE_ON_BACK)
        state = tracker.state()
        self.assertNotEqual(state["tip_state"], TIP_UPRIGHT)
        self.assertIn(state["tip_state"], TIP_ABNORMAL)
        self.assertTrue(28.0 < state["tilt_deg"] < 35.0, state["tilt_deg"])
        self.assertLess(
            IMU_TILT_UPRIGHT_MAX_DEG + IMU_TILT_HYSTERESIS_DEG,
            state["tilt_deg"],
            "the real tip-over must fall outside the sticky-upright cone",
        )

    def test_tipped_threshold_is_above_45_degrees(self):
        """Operator requirement, 2026-08-01: a face is named only past 45 deg on every side."""
        self.assertGreater(IMU_TILT_TIPPED_MIN_DEG, 45.0)

    def test_upright_cone_cannot_swallow_the_pre_fall_tilt(self):
        """Sticky-upright (UPRIGHT_MAX + HYSTERESIS) must stay under the real 8.6 deg pre-fall
        tilt, or that early-warning case can never leave `upright` once committed."""
        self.assertLess(IMU_TILT_UPRIGHT_MAX_DEG + IMU_TILT_HYSTERESIS_DEG, 8.0)

    def test_real_event_sequence(self):
        """Replay the actual day: upright -> sustained tilt -> fall onto its back.

        With TIPPED_MIN at 46 deg the 31.7 deg fall lands in the same `tilted` band as the pre-fall
        pose, so the journal shows two transitions, not three. POSE_HARD_BACK then carries it past
        46 deg to prove a face still gets named."""
        tracker = make_tracker()
        events = []
        for pose in (POSE_UPRIGHT, POSE_WEIRD_TILT, POSE_ON_BACK, POSE_HARD_BACK):
            events.extend(settle(tracker, pose))
        self.assertEqual(
            [(e["from"], e["to"]) for e in events],
            [
                (TIP_UNKNOWN, TIP_UPRIGHT),
                (TIP_UPRIGHT, TIP_TILTED),
                (TIP_TILTED, TIP_ON_BACK),
            ],
        )

    def test_every_face_is_named_past_the_threshold(self):
        """All four faces, at a tilt comfortably past TIPPED_MIN. The left/right cases are what the
        2026-08-01 hardware check exercised, so they are worth pinning as well as the pitch axes."""
        for pose, expected in (
            (POSE_HARD_BACK, TIP_ON_BACK),
            (POSE_HARD_FRONT, TIP_ON_FRONT),
            (POSE_HARD_LEFT, TIP_LEFT_SIDE),
            (POSE_HARD_RIGHT, TIP_RIGHT_SIDE),
        ):
            tracker = make_tracker()
            settle(tracker, POSE_UPRIGHT, seconds=2.0)
            settle(tracker, pose)
            state = tracker.state()
            self.assertEqual(state["tip_state"], expected, pose)
            self.assertGreater(state["tilt_deg"], IMU_TILT_TIPPED_MIN_DEG)


class TestFilteringAndCommitment(unittest.TestCase):
    def test_vibration_never_leaves_upright(self):
        """1g up plus +-0.4g of 30 Hz vibration on every axis for 5 s."""
        tracker = make_tracker()
        settle(tracker, POSE_UPRIGHT, seconds=2.0)
        dt, phase = 0.01, 0.0
        for _ in range(500):
            phase += 2 * math.pi * 30.0 * dt
            wobble = 0.4 * G * math.sin(phase)
            event = tracker.update(
                POSE_UPRIGHT[0] + wobble, POSE_UPRIGHT[1] + wobble, POSE_UPRIGHT[2] + wobble, dt
            )
            self.assertIsNone(event, "vibration must not produce a state transition")
        self.assertEqual(tracker.state()["tip_state"], TIP_UPRIGHT)

    def test_gravity_gate_rejects_a_braking_transient(self):
        tracker = make_tracker()
        settle(tracker, POSE_UPRIGHT, seconds=2.0)
        # 1.6 g along the drive axis: real acceleration, not a change in orientation.
        for _ in range(100):
            tracker.update(1.6 * G, 0.0, POSE_UPRIGHT[2], 0.01)
        state = tracker.state()
        self.assertFalse(state["tip_ok"])
        self.assertEqual(state["tip_state"], TIP_UPRIGHT, "must hold the last good state, not guess")

    def test_sustained_contamination_becomes_unknown(self):
        tracker = make_tracker()
        settle(tracker, POSE_UPRIGHT, seconds=2.0)
        events = []
        for _ in range(int((IMU_TILT_UNKNOWN_AFTER_SEC + 1.0) / 0.01)):
            event = tracker.update(2.5 * G, 2.5 * G, 2.5 * G, 0.01)
            if event is not None:
                events.append(event)
        self.assertTrue(events, "sustained bad gravity should eventually commit unknown")
        self.assertEqual(events[-1]["to"], TIP_UNKNOWN)

    def test_short_glitch_does_not_commit(self):
        tracker = make_tracker()
        settle(tracker, POSE_UPRIGHT, seconds=2.0)
        # 0.2 s on its side -- shorter than the dwell, so it must not latch.
        for _ in range(20):
            event = tracker.update(0.0, -G, 0.0, 0.01)
            self.assertIsNone(event)
        self.assertEqual(tracker.state()["tip_state"], TIP_UPRIGHT)

    def test_dwell_commits_after_the_threshold(self):
        tracker = make_tracker()
        settle(tracker, POSE_UPRIGHT, seconds=2.0)
        events = settle(tracker, (0.0, -G, 0.0), seconds=IMU_TILT_DWELL_SEC + 3.0)
        self.assertTrue(events)
        self.assertEqual(events[-1]["to"], TIP_LEFT_SIDE)

    def test_hysteresis_holds_upright_inside_the_widened_cone(self):
        """Committed upright must not flip on a tilt between UPRIGHT_MAX and UPRIGHT_MAX+HYST."""
        tracker = make_tracker(upright_max_deg=15.0, hysteresis_deg=8.0, tipped_min_deg=25.0)
        settle(tracker, POSE_UPRIGHT, seconds=2.0)
        # ~18 deg: past the nominal cone, inside the sticky one.
        angle = math.radians(18.0)
        events = settle(tracker, (G * math.sin(angle), 0.0, G * math.cos(angle)), seconds=5.0)
        self.assertEqual(events, [])
        self.assertEqual(tracker.state()["tip_state"], TIP_UPRIGHT)

    def test_state_reports_expected_keys(self):
        tracker = make_tracker()
        settle(tracker, POSE_UPRIGHT, seconds=1.0)
        state = tracker.state()
        for key in ("tip_state", "tip_code", "tilt_deg", "tip_ok", "tip_fx", "tip_fy", "tip_fz"):
            self.assertIn(key, state)


class TestReportOnly(unittest.TestCase):
    def test_module_does_not_import_navigation(self):
        """Tip state must never be able to gate motion; the simplest guarantee is that the module
        has no way to reach the motion stack."""
        import drivers.tilt as tilt_module

        source = inspect.getsource(tilt_module)
        self.assertNotIn("import navigation", source)
        self.assertNotIn("from navigation", source)


if __name__ == "__main__":
    unittest.main(verbosity=2)
