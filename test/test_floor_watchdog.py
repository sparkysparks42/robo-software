# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Floor-sensor watchdog (navigation/floor_watchdog.py). No hardware: a fake hub and an explicit clock.

Glitches under glitch_sec are ignored, a longer fault only pauses (logged), one that lasts recover_sec
calls on_fault once and latches until both sensors read cleanly for clear_sec. require_motion_ok
refuses motion while it is latched.
"""

import unittest
from unittest.mock import patch

from navigation.floor_watchdog import FloorSensorWatchdog
from robot_support import require_motion_ok, set_floor_watchdog


def reading(distance_cm, status=0):
    return {"distance_cm": float(distance_cm), "valid": status == 0, "status": status}


GOOD = {"sensors": {"left": reading(22.0), "right": reading(23.0)}}
LEFT_FAILED = {"sensors": {"left": reading(-1.0, status=-1), "right": reading(23.0)}}


class FakeHub:
    def __init__(self):
        self.prox = GOOD
        self.age = 0.02

    def latest_proximity(self):
        return self.prox

    def latest_proximity_age_sec(self):
        return self.age

    def latest_battery(self):
        return None


class WatchdogTest(unittest.TestCase):
    def setUp(self):
        self.hub = FakeHub()
        self.faults = []
        self.clears = 0
        self.wd = FloorSensorWatchdog(
            self.hub,
            max_age_sec=0.5,
            poll_hz=50.0,
            glitch_sec=0.15,
            recover_sec=5.0,
            clear_sec=1.0,
            startup_grace_sec=20.0,
            on_fault=self.faults.append,
            on_clear=self._clear,
        )

    def _clear(self):
        self.clears += 1

    def run_for(self, start, end, step=0.02):
        t = start
        while t <= end + 1e-9:
            self.wd.check(t, 0.0)
            t += step

    def test_glitch_is_ignored(self):
        self.run_for(0.0, 1.0)
        self.hub.prox = LEFT_FAILED
        self.run_for(1.02, 1.10)
        self.hub.prox = GOOD
        self.run_for(1.12, 2.0)
        self.assertEqual(self.faults, [])
        self.assertIsNone(self.wd.motion_fault())

    def test_short_fault_pauses_without_ending_anything(self):
        self.run_for(0.0, 1.0)
        self.hub.prox = LEFT_FAILED
        self.run_for(1.02, 3.0)
        self.hub.prox = GOOD
        self.run_for(3.02, 5.0)
        self.assertEqual(self.faults, [])
        self.assertEqual(self.clears, 0)

    def test_fault_that_does_not_recover_is_reported_once_and_latched(self):
        self.run_for(0.0, 1.0)
        self.hub.prox = LEFT_FAILED
        self.run_for(1.02, 7.0)
        self.assertEqual(self.faults, ["left read error"])
        self.assertEqual(self.wd.motion_fault(), "left read error")
        self.hub.prox = GOOD
        self.run_for(7.02, 7.5)
        self.assertIsNotNone(self.wd.motion_fault())  # needs clear_sec of clean reads
        self.run_for(7.52, 8.5)
        self.assertIsNone(self.wd.motion_fault())
        self.assertEqual(self.clears, 1)

    def test_stale_data_counts(self):
        self.run_for(0.0, 1.0)
        self.hub.age = 0.8
        self.run_for(1.02, 6.5)
        self.assertEqual(self.faults, ["stale (0.80 s)"])

    def test_startup_waits_for_the_sensors_then_reports_a_pair_that_never_came_up(self):
        self.hub.prox = None
        self.hub.age = None
        self.run_for(0.0, 19.9)
        self.assertEqual(self.faults, [])
        self.assertEqual(self.wd.motion_fault(), "no data")  # refused while not yet armed
        self.run_for(20.0, 25.2)
        self.assertEqual(self.faults, ["no data"])


class RequireMotionOkTest(unittest.TestCase):
    def tearDown(self):
        set_floor_watchdog(None)

    def test_refuses_while_the_watchdog_holds_a_fault(self):
        class Latched:
            def motion_fault(self):
                return "left read error"

        set_floor_watchdog(Latched())
        with patch("robot_support.speak_status") as speak:
            self.assertFalse(require_motion_ok("drive", FakeHub()))
        speak.assert_called_once_with("Floor sensor error")

    def test_allows_without_a_watchdog_or_a_fault(self):
        self.assertTrue(require_motion_ok("drive", FakeHub()))

        class Clear:
            def motion_fault(self):
                return None

        set_floor_watchdog(Clear())
        self.assertTrue(require_motion_ok("drive", FakeHub()))


if __name__ == "__main__":
    unittest.main(verbosity=2)
