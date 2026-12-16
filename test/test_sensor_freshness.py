# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""drivers/sensor_freshness.py and its two callers, without hardware or real sleeps.

The wait used to return the cached frame on timeout and to certify a frame by a separate age
query. A dead 8x8 then put a minutes-old frame into every sweep step and escape sector.
"""

import unittest
from contextlib import ExitStack
from unittest.mock import Mock, patch

from drivers.sensor_freshness import fresh_distance_array
from mapping.sweep import run_live_sweep
from navigation.escape import scan_sectors


class TestFreshDistanceArray(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.hub = Mock()
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(patch("drivers.sensor_freshness.monotonic", side_effect=lambda: self.now))
        self.stack.enter_context(patch("drivers.sensor_freshness.sleep", side_effect=self.advance))

    def advance(self, seconds):
        self.now += seconds

    def test_timeout_never_returns_cached_frame_even_if_separate_age_is_fresh(self):
        self.hub.refresh_distance_array_now.return_value = {"ts": 99.0}
        self.hub.latest_distance_array_age_sec.return_value = 0.0
        self.assertIsNone(fresh_distance_array(self.hub, 0.1))
        self.hub.latest_distance_array_age_sec.assert_not_called()

    def test_uses_timestamp_of_frame_that_is_returned(self):
        fresh = {"ts": 100.05, "distance_mm": [500]}
        self.hub.refresh_distance_array_now.side_effect = [{"ts": 99.0}, fresh]
        self.assertIs(fresh_distance_array(self.hub), fresh)

    def test_frame_at_start_boundary_is_accepted(self):
        frame = {"ts": 100.0}
        self.hub.refresh_distance_array_now.return_value = frame
        self.assertIs(fresh_distance_array(self.hub), frame)

    def test_missing_invalid_and_future_timestamps_are_unavailable(self):
        for frame in (None, {}, {"ts": None}, {"ts": "bad"}, {"ts": float("nan")},
                      {"ts": float("inf")}, {"ts": 200.0}):
            with self.subTest(frame=frame):
                self.hub.refresh_distance_array_now.return_value = frame
                self.assertIsNone(fresh_distance_array(self.hub, 0.1))

    def test_refresh_that_outlasts_deadline_cannot_succeed(self):
        def delayed_refresh():
            self.advance(0.2)
            return {"ts": self.now}

        self.hub.refresh_distance_array_now.side_effect = delayed_refresh
        self.assertIsNone(fresh_distance_array(self.hub, 0.1))

    def test_missing_hub_and_read_exception_are_unavailable(self):
        self.assertIsNone(fresh_distance_array(None))
        self.hub.refresh_distance_array_now.side_effect = OSError("read failed")
        self.assertIsNone(fresh_distance_array(self.hub))

    def test_cancel_returns_none_without_reading(self):
        self.assertIsNone(fresh_distance_array(self.hub, cancelled=lambda: True))
        self.hub.refresh_distance_array_now.assert_not_called()

    def test_live_sweep_does_not_project_stale_frame_at_new_angle(self):
        self.hub.refresh_distance_array_now.return_value = {
            "ts": 99.0, "distance_mm": [1000] * 64, "target_status": [5] * 64,
        }
        with patch("navigation.abort_requested", return_value=False), patch("mapping.sweep.servoMove"), \
                patch("mapping.sweep.sleep"), patch("mapping.sweep.classify_zone") as classify:
            points = run_live_sweep(
                Mock(), self.hub, 1, pan_start=90, pan_end=90, settle_sec=0.0, frame_timeout_sec=0.1,
            )
        self.assertEqual(points, [])
        classify.assert_not_called()

    def test_escape_scores_stale_observations_as_zero_clearance(self):
        self.hub.refresh_distance_array_now.return_value = {
            "ts": 99.0, "distance_mm": [1000] * 64, "target_status": [5] * 64,
        }
        with patch("navigation.escape.servo.servoJump"), patch("navigation.escape.sleep"):
            sectors = scan_sectors("test", Mock(), self.hub, 1)
        self.assertTrue(sectors)
        self.assertTrue(all(sector["clear_cm"] == 0.0 and sector["zones"] == 0 for sector in sectors))


if __name__ == "__main__":
    unittest.main()
