# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import unittest
from unittest.mock import patch

from cpu_usage import CpuUsageSampler, read_cpu_counters


def _reads(*snapshots):
    """Each snapshot: (overall(total, idle), [core(total, idle), ...]) or None."""
    return patch("cpu_usage.read_cpu_counters", side_effect=list(snapshots))


class ReadCpuCountersTest(unittest.TestCase):
    def test_missing_file_returns_none(self):
        with patch("cpu_usage.STAT_PATH", "/nonexistent/stat"):
            self.assertIsNone(read_cpu_counters())


class SamplerTest(unittest.TestCase):
    def test_first_sample_is_none(self):
        with _reads(((100, 50), [(25, 10), (25, 10)])):
            self.assertIsNone(CpuUsageSampler().sample())

    def test_instantaneous_per_core_and_average(self):
        with _reads(
            ((0, 0), [(0, 0), (0, 0)]),
            ((200, 100), [(100, 100), (100, 0)]),  # core0 idle, core1 fully busy
        ):
            s = CpuUsageSampler()
            s.sample()
            out = s.sample()
        self.assertEqual(out["cores"], [0.0, 100.0])
        self.assertAlmostEqual(out["avg"], 50.0)

    def test_one_minute_average_spans_window_not_just_last_interval(self):
        snaps = [
            ((0, 0), [(0, 0)]),
            ((100, 0), [(100, 0)]),  # interval 1: fully busy
            ((200, 100), [(200, 100)]),  # intervals 2, 3: idle
            ((300, 200), [(300, 200)]),
        ]
        with _reads(*snaps):
            s = CpuUsageSampler(window_samples=60)
            for _ in range(3):
                s.sample()
            out = s.sample()
        self.assertAlmostEqual(out["avg"], 0.0)
        self.assertAlmostEqual(out["avg_1m"], 100.0 / 3.0)

    def test_window_drops_old_intervals(self):
        snaps = [
            ((0, 0), [(0, 0)]),
            ((100, 0), [(100, 0)]),
            ((200, 100), [(200, 100)]),
            ((300, 200), [(300, 200)]),
        ]
        with _reads(*snaps):
            s = CpuUsageSampler(window_samples=2)
            for _ in range(3):
                s.sample()
            out = s.sample()
        self.assertAlmostEqual(out["avg_1m"], 0.0)  # busy interval aged out

    def test_unreadable_returns_none(self):
        with _reads(None):
            self.assertIsNone(CpuUsageSampler().sample())


if __name__ == "__main__":
    unittest.main()
