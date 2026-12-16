# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""robot_support.stuck_message: a stall on a weak pack says "Battery too low to move", not "I am stuck"."""

import unittest

from config import BATTERY_TOO_LOW_TO_MOVE_PCT
from robot_support import stuck_message


class _Hub:
    def __init__(self, battery):
        self.battery = battery

    def latest_battery(self):
        return self.battery


LOW = BATTERY_TOO_LOW_TO_MOVE_PCT - 5.0
GOOD = BATTERY_TOO_LOW_TO_MOVE_PCT + 30.0


class StuckMessageTest(unittest.TestCase):
    def test_low_reading_now(self):
        self.assertEqual(stuck_message("t", _Hub({"valid": True, "percent": LOW})), "Battery too low to move")

    def test_at_the_threshold_counts_as_low(self):
        hub = _Hub({"valid": True, "percent": BATTERY_TOO_LOW_TO_MOVE_PCT})
        self.assertEqual(stuck_message("t", hub), "Battery too low to move")

    def test_good_reading_is_stuck(self):
        self.assertEqual(stuck_message("t", _Hub({"valid": True, "percent": GOOD})), "I am stuck")

    def test_lowest_over_the_stalls_wins_over_a_recovered_reading(self):
        hub = _Hub({"valid": True, "percent": GOOD})
        self.assertEqual(stuck_message("t", hub, lowest_pct=LOW), "Battery too low to move")

    def test_no_battery_reading_is_stuck(self):
        self.assertEqual(stuck_message("t", None), "I am stuck")
        self.assertEqual(stuck_message("t", object()), "I am stuck")  # a hub with no battery monitor
        self.assertEqual(stuck_message("t", _Hub({"valid": False, "percent": 0.0})), "I am stuck")
        self.assertEqual(stuck_message("t", _Hub(None)), "I am stuck")


if __name__ == "__main__":
    unittest.main()
