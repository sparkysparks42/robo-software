# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Encoder re-baseline handling in the motion estimator. No hardware.

WHY (hardware, 2026-08-04): a commanded 2 in backup logged `odom fused travel_in=-41.791`, because
robo had driven ~42 in since the previous `reset_encoder_zero()` and the estimator differenced
straight across the reset. That number lands in the map pose, and the map pose is what decides
whether robo has travelled since its last escape.

The estimator only recognised a reset from an EXACT (0, 0) tick reading. The encoder samples at
50 Hz while robo is moving, so the first sample after a reset has almost always picked up a few
ticks already and the test simply did not match.
"""

import unittest

from mapping.motion_estimator import MotionEstimator

LIMIT_IN = 3.0


def sample(left_in, right_in, left_ticks=None, right_ticks=None):
    """Encoder sample. Ticks default to something non-zero and proportional, like real hardware."""
    return {
        "left_inches": float(left_in),
        "right_inches": float(right_in),
        "avg_inches": (float(left_in) + float(right_in)) / 2.0,
        "left_ticks": int(left_in * 100) if left_ticks is None else int(left_ticks),
        "right_ticks": int(right_in * 100) if right_ticks is None else int(right_ticks),
    }


class EncoderResetTest(unittest.TestCase):
    def estimator(self):
        return MotionEstimator(None, encoder_track_width_cm=15.24, max_sample_delta_in=LIMIT_IN)

    def travel_after(self, samples):
        est = self.estimator()
        # A consumer's cursor is created pointing at "now", so the first read is always zero by
        # design. Establish it before feeding samples, or every case measures nothing.
        est.consume_motion_delta(consumer="test")
        for s in samples:
            est._ingest_encoder(s)
        return est.consume_motion_delta(consumer="test")["travel_inches"]

    def test_normal_motion_accumulates(self):
        travel = self.travel_after([sample(0.0, 0.0), sample(1.0, 1.0), sample(2.0, 2.0)])
        self.assertAlmostEqual(travel, 2.0, places=3)

    def test_exact_zero_reset_is_ignored(self):
        """The original detector: cumulative jumps back to exactly (0, 0)."""
        travel = self.travel_after([sample(40.0, 40.0), sample(0.0, 0.0, 0, 0), sample(1.0, 1.0)])
        self.assertAlmostEqual(travel, 1.0, places=3)

    def test_missed_reset_does_not_become_travel(self):
        """The real case: the sample after the reset has already picked up ticks, so it is NOT
        (0, 0) and the old detector missed it entirely -- feeding ~42 in into one delta."""
        travel = self.travel_after([sample(42.0, 40.0), sample(0.05, 0.04), sample(1.05, 1.04)])
        self.assertAlmostEqual(travel, 1.0, places=2)
        self.assertLess(abs(travel), LIMIT_IN, "the re-baseline must not be counted as travel")

    def test_a_plausible_step_is_still_counted(self):
        """Guard against over-correcting: a big-but-possible step (a slow sample window) must still
        accumulate, or real motion silently goes missing."""
        travel = self.travel_after([sample(0.0, 0.0), sample(LIMIT_IN - 0.5, LIMIT_IN - 0.5)])
        self.assertAlmostEqual(travel, LIMIT_IN - 0.5, places=3)

    def test_one_wheel_jumping_is_enough_to_reject(self):
        """A re-baseline can land between samples so the two wheels are not equally affected."""
        travel = self.travel_after([sample(40.0, 40.0), sample(0.02, 39.9)])
        self.assertAlmostEqual(travel, 0.0, places=3)


if __name__ == "__main__":
    unittest.main()
