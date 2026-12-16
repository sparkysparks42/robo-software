# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""mapping/tag_map circular_mean_deg / circular_spread_deg: a tag facing the camera reads a normal near +-180, so its
samples straddle the wrap and must be averaged and compared round the circle."""

import unittest

from mapping.tag_map import circular_mean_deg, circular_spread_deg


def _mean(angles) -> float:
    m = circular_mean_deg(angles)
    assert m is not None
    return m


class CircularMeanTests(unittest.TestCase):
    def test_straddling_180_averages_to_180(self):
        self.assertAlmostEqual(abs(_mean([179.0, -179.0])), 180.0, places=6)
        self.assertAlmostEqual(_mean([177.4, -178.9, 177.6, 177.3, 177.2]), 178.13, places=1)

    def test_away_from_the_wrap_matches_the_plain_mean(self):
        self.assertAlmostEqual(_mean([10.0, 20.0, 30.0]), 20.0, places=6)
        self.assertAlmostEqual(_mean([-150.0, -130.0]), -140.0, places=6)

    def test_empty_is_none(self):
        self.assertIsNone(circular_mean_deg([]))

    def test_accepts_a_generator(self):
        self.assertAlmostEqual(_mean(a for a in (5.0, 15.0)), 10.0, places=6)


class CircularSpreadTests(unittest.TestCase):
    def test_straddling_180_is_small(self):
        self.assertAlmostEqual(circular_spread_deg([179.0, -179.0, 180.0]), 2.0, places=6)

    def test_away_from_the_wrap_is_max_minus_min(self):
        self.assertAlmostEqual(circular_spread_deg([-170.0, -130.0, -170.0]), 40.0, places=6)

    def test_fewer_than_two_is_zero(self):
        self.assertEqual(circular_spread_deg([]), 0.0)
        self.assertEqual(circular_spread_deg([42.0]), 0.0)


if __name__ == "__main__":
    unittest.main()
