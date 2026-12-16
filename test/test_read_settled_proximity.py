# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Regression test for navigation/runtime.py's `read_settled_proximity()`.

2026-08-27: `read_settled_proximity()` used to force `samples` separate synchronous
`refresh_proximity_now()` IPC calls, each a real round trip through the i2c-commands thread.
`sensorHub.refresh_proximity_now()` can legitimately return `None` (the proxy's shared snapshot
may not have a `proximity` key populated yet) and the function trusted every sample was a dict --
this crashed a live `robo scan` (`AttributeError: 'NoneType' object has no attribute 'get'`, inside
`apply_shared_proximity_safety`'s post-hazard settle-and-verify read), taking the whole scan
behavior down to IDLE. First fixed to fail closed on an all-None window instead of crashing.

2026-08-28: redesigned further, at the operator's request, to stop forcing extra bus reads at all
and instead trust the background ~20Hz proximity poll loop that is already running --
`sensorHub.latest_proximity()` (the same passive, IPC-free snapshot read every other consumer
uses) is polled until `min_fresh_samples` genuinely distinct timestamps have been observed, or
`max_wait_sec` elapses (fail closed). `refresh_proximity_now()` is no longer called by this
function at all -- pinned below by asserting it's never invoked on the mock.

No hardware needed -- this is pure function logic against a fake sensor hub.
"""

from __future__ import annotations

import unittest
from unittest.mock import Mock

from navigation.runtime import read_settled_proximity


def _fast(sensorHub, **overrides):
    kwargs = {"settle_sec": 0.0, "min_fresh_samples": 2, "max_wait_sec": 0.2}
    kwargs.update(overrides)
    return read_settled_proximity(sensorHub, **kwargs)


class TestReadSettledProximityNeverForcesABusRead(unittest.TestCase):
    def test_refresh_proximity_now_is_never_called(self):
        """The whole point of the 2026-08-28 redesign: zero forced reads, ever."""
        sensorHub = Mock()
        sensorHub.latest_proximity.side_effect = [
            {"ts": 1.0, "valid": True, "distance_cm": 10.0, "status": 0},
            {"ts": 2.0, "valid": True, "distance_cm": 11.0, "status": 0},
        ]
        _fast(sensorHub)
        sensorHub.refresh_proximity_now.assert_not_called()


class TestReadSettledProximityNoneHandling(unittest.TestCase):
    def test_all_none_samples_fail_closed_instead_of_crashing(self):
        sensorHub = Mock()
        sensorHub.latest_proximity.return_value = None
        result = _fast(sensorHub, max_wait_sec=0.05)
        self.assertIsInstance(result, dict)
        self.assertFalse(result["valid"])
        # Every field the callers index must be present -- this is exactly what crashed before.
        self.assertIn("distance_cm", result)
        self.assertIn("status", result)

    def test_mixed_none_and_valid_samples_ignores_the_none_ones(self):
        sensorHub = Mock()
        sensorHub.latest_proximity.side_effect = [
            None,
            {"ts": 1.0, "valid": True, "distance_cm": 12.5, "status": 0},
            {"ts": 2.0, "valid": True, "distance_cm": 9.0, "status": 0},
        ]
        result = _fast(sensorHub)
        self.assertTrue(result["valid"])


class TestReadSettledProximitySelection(unittest.TestCase):
    def test_all_invalid_but_present_samples_returns_last_reading_unchanged(self):
        """Pre-existing behavior (no None involved) must not regress."""
        sensorHub = Mock()
        sensorHub.latest_proximity.side_effect = [
            {"ts": 1.0, "valid": False, "distance_cm": -1.0, "status": -3},
            {"ts": 2.0, "valid": False, "distance_cm": -1.0, "status": -3},
        ]
        result = _fast(sensorHub)
        self.assertFalse(result["valid"])
        self.assertEqual(result["status"], -3)

    def test_picks_the_farthest_valid_reading_among_samples(self):
        """Pre-existing behavior must not regress."""
        sensorHub = Mock()
        sensorHub.latest_proximity.side_effect = [
            {"ts": 1.0, "valid": True, "distance_cm": 5.0, "status": 0},
            {"ts": 2.0, "valid": True, "distance_cm": 20.0, "status": 0},
        ]
        result = _fast(sensorHub)
        self.assertEqual(result["distance_cm"], 20.0)

    def test_requires_a_sensor_hub(self):
        with self.assertRaises(RuntimeError):
            read_settled_proximity(None)


class TestReadSettledProximityTrustsTheRunningPollLoop(unittest.TestCase):
    """The core of the 2026-08-28 redesign: wait for real, distinct fresh samples from the
    already-running ~20Hz poll loop rather than forcing new ones."""

    def test_repeated_timestamp_does_not_count_as_a_new_fresh_sample(self):
        """A stalled background poll thread republishes the same sample forever -- that must not
        look like N fresh samples arriving, or this stops being a real freshness check."""
        sensorHub = Mock()
        stale = {"ts": 1.0, "valid": True, "distance_cm": 30.0, "status": 0}
        sensorHub.latest_proximity.return_value = stale  # same object every call, same ts
        result = _fast(sensorHub, min_fresh_samples=5, max_wait_sec=0.05)
        # Never reached 5 distinct timestamps -> falls through to the fail-closed reading, not a
        # reading that only ever proved the loop published ONE thing.
        self.assertFalse(result["valid"])

    def test_collects_min_fresh_samples_via_distinct_timestamps_before_returning(self):
        sensorHub = Mock()
        readings = [
            {"ts": float(i), "valid": True, "distance_cm": 10.0 + i, "status": 0}
            for i in range(5)
        ]
        sensorHub.latest_proximity.side_effect = readings + [readings[-1]] * 20
        result = _fast(sensorHub, min_fresh_samples=5, max_wait_sec=0.5)
        # Farthest among the 5 distinct fresh readings collected (10..14 -> 14.0).
        self.assertEqual(result["distance_cm"], 14.0)

    def test_settle_sec_is_a_real_delay_before_sampling_begins(self):
        sensorHub = Mock()
        sensorHub.latest_proximity.return_value = {
            "ts": 1.0, "valid": True, "distance_cm": 10.0, "status": 0
        }
        import time

        t0 = time.monotonic()
        read_settled_proximity(sensorHub, settle_sec=0.05, min_fresh_samples=1, max_wait_sec=0.5)
        self.assertGreaterEqual(time.monotonic() - t0, 0.05)


if __name__ == "__main__":
    unittest.main()
