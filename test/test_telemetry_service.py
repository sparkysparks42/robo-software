# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import unittest
from pathlib import Path

from telemetry_service import TelemetryService


class TestTelemetryBackoff(unittest.TestCase):
    def test_retry_delay_honors_current_backoff(self):
        telemetry = TelemetryService(env_path=Path("/tmp/missing-robo-influx.env"), max_backoff_sec=30.0)
        telemetry._backoff_sec = 4.0

        self.assertEqual(telemetry._retry_delay_sec(), 4.0)

    def test_retry_delay_is_capped_by_max_backoff(self):
        telemetry = TelemetryService(env_path=Path("/tmp/missing-robo-influx.env"), max_backoff_sec=5.0)
        telemetry._backoff_sec = 30.0

        self.assertEqual(telemetry._retry_delay_sec(), 5.0)

    def test_increase_backoff_is_capped(self):
        telemetry = TelemetryService(env_path=Path("/tmp/missing-robo-influx.env"), max_backoff_sec=5.0)
        telemetry._backoff_sec = 4.0

        telemetry._increase_backoff()

        self.assertEqual(telemetry._backoff_sec, 5.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
