# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import unittest

from drivers.rate_stats import RateTracker, format_stats


class FakeClock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


class RateTrackerTest(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()

    def _tracker(self, nominal_hz=50.0, windows=("default",)):
        return RateTracker("test", nominal_hz, windows=windows, clock=self.clock)

    def test_empty_tracker_reports_zero_not_a_stale_rate(self):
        tracker = self._tracker()
        self.clock.advance(5.0)
        stats = tracker.stats()
        self.assertEqual(stats["samples"], 0)
        self.assertEqual(stats["hz"], 0.0)
        self.assertEqual(stats["max_dt_ms"], 0.0)

    def test_hz_comes_from_sample_count_over_wall_time(self):
        """A stalled stream must read as slow. Deriving hz from 1/mean_dt would report the last
        healthy cadence forever once samples stopped arriving."""
        tracker = self._tracker()
        for _ in range(50):
            tracker.record(dt=0.020)
        self.clock.advance(2.0)  # only 1s worth of samples arrived in 2s of wall time
        self.assertAlmostEqual(tracker.stats()["hz"], 25.0, places=3)

    def test_mean_and_max_gap(self):
        tracker = self._tracker()
        for dt in (0.020, 0.020, 0.100):
            tracker.record(dt=dt)
        stats = tracker.stats()
        self.assertAlmostEqual(stats["mean_dt_ms"], (20.0 + 20.0 + 100.0) / 3.0, places=6)
        self.assertAlmostEqual(stats["max_dt_ms"], 100.0, places=6)

    def test_late_counts_gaps_at_or_beyond_twice_nominal(self):
        tracker = self._tracker(nominal_hz=50.0)  # 20ms nominal, so late is >= 40ms
        for dt in (0.020, 0.039, 0.040, 0.200):
            tracker.record(dt=dt)
        self.assertEqual(tracker.stats()["late"], 2)

    def test_percentiles_track_the_tail(self):
        """Percentiles are bucket UPPER edges and the top bucket saturates, so the tail percentile
        says "at least this bad" while max_dt is the exact worst gap. Both are reported because a
        single outlier moves max but not p99."""
        tracker = self._tracker(nominal_hz=50.0)  # 20ms nominal
        for _ in range(95):
            tracker.record(dt=0.020)
        for _ in range(5):
            tracker.record(dt=0.500)
        stats = tracker.stats()
        self.assertLessEqual(stats["p50_dt_ms"], 25.0)
        self.assertLessEqual(stats["p95_dt_ms"], 25.0)
        self.assertGreaterEqual(stats["p99_dt_ms"], 100.0)
        self.assertAlmostEqual(stats["max_dt_ms"], 500.0, places=6)

    def test_a_lone_outlier_shows_in_max_even_when_percentiles_miss_it(self):
        tracker = self._tracker(nominal_hz=50.0)
        for _ in range(99):
            tracker.record(dt=0.020)
        tracker.record(dt=0.500)
        stats = tracker.stats()
        self.assertLessEqual(stats["p99_dt_ms"], 25.0)
        self.assertAlmostEqual(stats["max_dt_ms"], 500.0, places=6)
        self.assertEqual(stats["late"], 1)

    def test_read_duration_is_tracked_independently_of_gaps(self):
        """Duration-only records (the 8x8's not-ready polls) must not inflate the sample count, or a
        stream that yielded no samples would look like it was keeping cadence."""
        tracker = self._tracker()
        tracker.record(dur=0.015)
        tracker.record(dur=0.020)
        stats = tracker.stats()
        self.assertEqual(stats["samples"], 0)
        self.assertEqual(stats["reads"], 2)
        self.assertAlmostEqual(stats["mean_dur_ms"], 17.5, places=6)
        self.assertAlmostEqual(stats["max_dur_ms"], 20.0, places=6)

    def test_extra_is_tracked_as_a_third_independent_bucket(self):
        """`extra` is the after-lock hold time alongside `wait`'s before-lock time -- both subsets
        of `dur`, but recorded independently (not derived as dur - wait) since the caller measures
        them directly off drivers/i2c_mutex.py's own wait/call split. (2026-08-26)"""
        tracker = self._tracker()
        tracker.record(dur=0.010, wait=0.003, extra=0.006)
        tracker.record(dur=0.020, wait=0.002, extra=0.015)
        stats = tracker.stats()
        self.assertEqual(stats["extras"], 2)
        self.assertAlmostEqual(stats["mean_extra_ms"], 10.5, places=6)
        self.assertAlmostEqual(stats["max_extra_ms"], 15.0, places=6)
        # wait= must be unaffected by extra= being recorded alongside it.
        self.assertAlmostEqual(stats["mean_wait_ms"], 2.5, places=6)

    def test_reset_starts_a_fresh_window(self):
        tracker = self._tracker()
        tracker.record(dt=0.100, dur=0.010)
        self.clock.advance(1.0)
        tracker.stats(reset=True)
        stats = tracker.stats()
        self.assertEqual(stats["samples"], 0)
        self.assertEqual(stats["max_dt_ms"], 0.0)
        self.assertEqual(stats["max_dur_ms"], 0.0)

    def test_windows_are_independent(self):
        """The 1Hz sensors line resets proximity every second; that must not truncate the window the
        I2C rate line is accumulating over."""
        tracker = self._tracker(windows=("sensors", "i2c"))
        tracker.record(dt=0.100)
        tracker.stats(window="sensors", reset=True)
        tracker.record(dt=0.020)
        self.assertEqual(tracker.stats(window="sensors")["samples"], 1)
        self.assertEqual(tracker.stats(window="i2c")["samples"], 2)
        self.assertAlmostEqual(tracker.stats(window="i2c")["max_dt_ms"], 100.0, places=6)

    def test_unknown_window_is_created_on_demand(self):
        tracker = self._tracker()
        self.assertEqual(tracker.stats(window="brand-new")["samples"], 0)

    def test_format_stats_omits_durations_when_unmeasured(self):
        tracker = self._tracker()
        tracker.record(dt=0.020)
        text = format_stats(tracker.stats())
        self.assertIn("hz=", text)
        self.assertNotIn("rd=", text)
        tracker.record(dur=0.001)
        self.assertIn("rd=", format_stats(tracker.stats()))

    def test_format_stats_omits_cl_when_extra_unmeasured(self):
        """prox/tof never record extra=, so cl= must not appear for them -- its absence is what
        distinguishes "no split available" from "0ms hold"."""
        tracker = self._tracker()
        tracker.record(dur=0.010, wait=0.003)
        self.assertNotIn("cl=", format_stats(tracker.stats()))

    def test_format_stats_renders_cl_after_wt_when_extra_measured(self):
        tracker = self._tracker()
        tracker.record(dur=0.010, wait=0.003, extra=0.006)
        text = format_stats(tracker.stats())
        self.assertIn("wt=3.0/3.0 cl=6.0/6.0", text)

    def test_format_stats_tolerates_a_missing_stream(self):
        self.assertEqual(format_stats(None), "n/a")


if __name__ == "__main__":
    unittest.main()
