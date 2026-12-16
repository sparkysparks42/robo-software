# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Regression test for the proxL/proxR rendering on `[TELEMETRY][i2c]` (2026-08-26) -- added after
the operator asked whether prox's combined rd=/wt=/cl= was one sensor or both, and then asked for
the per-sensor split. Mirrors test_log_i2c_rates_cmd.py's style: a fake sensor_hub whose
i2c_rate_stats() carries proxL/proxR so log_i2c_rates()'s rendering can be tested without hardware.
"""

from __future__ import annotations

import unittest
from unittest.mock import patch

import robot_telemetry


class _FakeSensorHub:
    def __init__(self, i2c_stats):
        self._i2c_stats = i2c_stats

    def i2c_rate_stats(self, reset=False):
        return self._i2c_stats

    def bus_hold_stats(self, reset=False):
        return {"holds": 0}


_BASE = {"tick": None, "canary": None, "imu": None, "enc": None, "prox": None, "tof": None}


class TestProxLProxRRendering(unittest.TestCase):
    def test_renders_rd_wt_cl_without_the_meaningless_hz_prefix(self):
        stats = dict(_BASE)
        stats["proxL"] = {
            "reads": 10, "mean_dur_ms": 5.0, "max_dur_ms": 9.0,
            "waits": 10, "mean_wait_ms": 0.1, "max_wait_ms": 0.3,
            "extras": 10, "mean_extra_ms": 3.5, "max_extra_ms": 6.2,
        }
        stats["proxR"] = {
            "reads": 10, "mean_dur_ms": 4.5, "max_dur_ms": 8.0,
            "waits": 10, "mean_wait_ms": 0.1, "max_wait_ms": 0.2,
            "extras": 10, "mean_extra_ms": 3.0, "max_extra_ms": 5.5,
        }
        with patch.object(robot_telemetry.sensor_logger, "telemetry") as mock_telemetry:
            robot_telemetry.log_i2c_rates(_FakeSensorHub(stats))
        line = mock_telemetry.call_args[0][4]
        self.assertIn("proxL(rd=5.0/9.0 wt=0.1/0.3 cl=3.5/6.2)", line)
        self.assertIn("proxR(rd=4.5/8.0 wt=0.1/0.2 cl=3.0/5.5)", line)
        self.assertNotIn("proxL(hz=", line)

    def test_absent_when_a_sensor_never_read(self):
        """A partial pair (one sensor missing) must omit that sensor's field entirely rather than
        rendering a misleading all-zero one."""
        stats = dict(_BASE)
        stats["proxL"] = {"reads": 0, "mean_dur_ms": 0.0, "max_dur_ms": 0.0}
        stats["proxR"] = {
            "reads": 5, "mean_dur_ms": 4.0, "max_dur_ms": 6.0,
            "waits": 5, "mean_wait_ms": 0.1, "max_wait_ms": 0.2,
            "extras": 5, "mean_extra_ms": 2.8, "max_extra_ms": 4.1,
        }
        with patch.object(robot_telemetry.sensor_logger, "telemetry") as mock_telemetry:
            robot_telemetry.log_i2c_rates(_FakeSensorHub(stats))
        line = mock_telemetry.call_args[0][4]
        self.assertNotIn("proxL(", line)
        self.assertIn("proxR(rd=4.0/6.0 wt=0.1/0.2 cl=2.8/4.1)", line)


if __name__ == "__main__":
    unittest.main()
