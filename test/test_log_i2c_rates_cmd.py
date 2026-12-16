# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Regression test for a real bug found while wiring up the `cmd(...)` field on
`[TELEMETRY][i2c]` (2026-08-25): `log_i2c_rates` first read it as `stats.get("cmd")` off the dict
returned by `sensor_hub.i2c_rate_stats()` -- but that dict IS the "i2c" entry of
`drivers/i2c_proc.py::_collect_stats`'s output, and "cmd" is a SIBLING top-level key next to "i2c",
not nested inside it (same shape as "bus_hold", which is already its own separate call below). The
bug meant `cmd.get(...)` was always reading from the wrong dict and the field could never appear,
silently, in production -- would have looked identical to "no commands ran this window" and defeated
the entire point of the diagnostic. Caught during hardware validation only because a `robo scan` run
produced zero `cmd(...)` output despite `CMD_RESET_STATS`/servo-pan traffic definitely having gone
through the command thread.
"""

from __future__ import annotations

import unittest
from unittest.mock import patch

import robot_telemetry


class _FakeSensorHub:
    def __init__(self, cmd_stats, cmd_lock_stats=None, cmd_name_stats=None):
        self._cmd_stats = cmd_stats
        self._cmd_lock_stats = cmd_lock_stats
        self._cmd_name_stats = cmd_name_stats

    def i2c_rate_stats(self, reset=False):
        # Deliberately does NOT contain a "cmd" key -- this is the real shape SensorHub returns.
        return {"tick": None, "canary": None, "imu": None, "enc": None, "prox": None, "tof": None}

    def cmd_rate_stats(self, reset=False):
        return self._cmd_stats

    def cmd_lock_rate_stats(self, reset=False):
        return self._cmd_lock_stats

    def cmd_name_stats(self, reset=False):
        return self._cmd_name_stats

    def bus_hold_stats(self, reset=False):
        return {"holds": 0}


class TestLogI2cRatesCmdField(unittest.TestCase):
    def test_cmd_field_is_read_via_its_own_call_not_off_the_i2c_dict(self):
        hub = _FakeSensorHub({"reads": 5, "mean_wait_ms": 12.5, "max_wait_ms": 480.0,
                               "mean_dur_ms": 1.2, "max_dur_ms": 3.4})
        with patch.object(robot_telemetry.sensor_logger, "telemetry") as mock_telemetry:
            robot_telemetry.log_i2c_rates(hub)
        self.assertTrue(mock_telemetry.called)
        line = mock_telemetry.call_args[0][4]
        self.assertIn("cmd(n=5 wt=12.5/480.0 rd=1.2/3.4)", line)

    def test_no_cmd_field_when_no_commands_ran(self):
        hub = _FakeSensorHub({"reads": 0, "mean_wait_ms": 0.0, "max_wait_ms": 0.0,
                               "mean_dur_ms": 0.0, "max_dur_ms": 0.0})
        with patch.object(robot_telemetry.sensor_logger, "telemetry") as mock_telemetry:
            robot_telemetry.log_i2c_rates(hub)
        self.assertFalse(mock_telemetry.called)

    def test_tolerates_a_hub_with_no_cmd_rate_stats_method(self):
        class _OldHub:
            def i2c_rate_stats(self, reset=False):
                return {"tick": None}

            def bus_hold_stats(self, reset=False):
                return {"holds": 0}

        with patch.object(robot_telemetry.sensor_logger, "telemetry") as mock_telemetry:
            robot_telemetry.log_i2c_rates(_OldHub())
        self.assertFalse(mock_telemetry.called)


class TestLogI2cRatesCmdLockField(unittest.TestCase):
    """cmd_lock is the wait-vs-hold breakdown of cmd's bundled dur (2026-08-26) -- added after the
    operator asked whether cmd's rd= was measured before/after the bus lock. It wasn't separated;
    this field is."""

    def test_cmdlock_field_present_when_waits_recorded(self):
        hub = _FakeSensorHub(
            {"reads": 0, "mean_wait_ms": 0.0, "max_wait_ms": 0.0, "mean_dur_ms": 0.0, "max_dur_ms": 0.0},
            cmd_lock_stats={"reads": 40, "waits": 40, "mean_wait_ms": 0.3, "max_wait_ms": 9.0,
                            "mean_dur_ms": 0.4, "max_dur_ms": 3.7},
        )
        with patch.object(robot_telemetry.sensor_logger, "telemetry") as mock_telemetry:
            robot_telemetry.log_i2c_rates(hub)
        self.assertTrue(mock_telemetry.called)
        line = mock_telemetry.call_args[0][4]
        # No "extras" key in this fake's dict -- oh= must still render, defaulting to 0.0/0.0,
        # rather than KeyError or silently disappearing.
        self.assertIn("cmdlock(n=40 wt=0.3/9.0 cl=0.4/3.7 oh=0.0/0.0)", line)

    def test_cmdlock_oh_field_reports_off_lock_time(self):
        """oh= is what's left of a command's total execution once queue-wait and lock-hold are
        both subtracted out -- time the thread was running but touching the lock at all (GIL
        preemption between sub-transactions, not bus contention). Added 2026-08-26 after `cmd`'s
        rd= and cmdlock's wt=+cl= didn't add up under real driving+escape load and the gap looked
        unexplained."""
        hub = _FakeSensorHub(
            {"reads": 0, "mean_wait_ms": 0.0, "max_wait_ms": 0.0, "mean_dur_ms": 0.0, "max_dur_ms": 0.0},
            cmd_lock_stats={"reads": 4, "waits": 4, "mean_wait_ms": 3.9, "max_wait_ms": 14.2,
                            "mean_dur_ms": 4.5, "max_dur_ms": 6.8,
                            "extras": 4, "mean_extra_ms": 20.7, "max_extra_ms": 31.4},
        )
        with patch.object(robot_telemetry.sensor_logger, "telemetry") as mock_telemetry:
            robot_telemetry.log_i2c_rates(hub)
        line = mock_telemetry.call_args[0][4]
        self.assertIn("cmdlock(n=4 wt=3.9/14.2 cl=4.5/6.8 oh=20.7/31.4)", line)

    def test_absent_when_no_lock_activity(self):
        hub = _FakeSensorHub(
            {"reads": 0, "mean_wait_ms": 0.0, "max_wait_ms": 0.0, "mean_dur_ms": 0.0, "max_dur_ms": 0.0},
            cmd_lock_stats={"reads": 0, "waits": 0, "mean_wait_ms": 0.0, "max_wait_ms": 0.0,
                            "mean_dur_ms": 0.0, "max_dur_ms": 0.0},
        )
        with patch.object(robot_telemetry.sensor_logger, "telemetry") as mock_telemetry:
            robot_telemetry.log_i2c_rates(hub)
        self.assertFalse(mock_telemetry.called)


class TestLogI2cRatesCmdNamesField(unittest.TestCase):
    """cmdnames(...) is which command actually ran, not just aggregate cmd()/cmdlock() timing --
    added 2026-08-26 after idle-time cmd() traffic turned up with no way to tell which command it
    was."""

    def test_sorted_by_count_descending(self):
        hub = _FakeSensorHub(
            {"reads": 0, "mean_wait_ms": 0.0, "max_wait_ms": 0.0, "mean_dur_ms": 0.0, "max_dur_ms": 0.0},
            cmd_name_stats={"servo_move": 3, "refresh_proximity_now": 9, "reset_encoder_zero": 1},
        )
        with patch.object(robot_telemetry.sensor_logger, "telemetry") as mock_telemetry:
            robot_telemetry.log_i2c_rates(hub)
        line = mock_telemetry.call_args[0][4]
        self.assertIn(
            "cmdnames(refresh_proximity_now=9 servo_move=3 reset_encoder_zero=1)", line
        )

    def test_absent_when_no_commands_ran(self):
        hub = _FakeSensorHub(
            {"reads": 0, "mean_wait_ms": 0.0, "max_wait_ms": 0.0, "mean_dur_ms": 0.0, "max_dur_ms": 0.0},
            cmd_name_stats={},
        )
        with patch.object(robot_telemetry.sensor_logger, "telemetry") as mock_telemetry:
            robot_telemetry.log_i2c_rates(hub)
        self.assertFalse(mock_telemetry.called)


class TestLogI2cRatesToleratesAMissingPayload(unittest.TestCase):
    """Real recurring bug, found live 2026-09-09: `SensorHubProxy._stat()` returns None whenever
    the child's published payload hasn't landed yet or the "i2c" key is momentarily absent from
    it (e.g. right after a restart) -- but `log_i2c_rates` read it with a bare `stats.get(key)`,
    unlike every other stats dict in the function, and crashed with `'NoneType' object has no
    attribute 'get'` every time this genuinely-possible shape occurred. Logged as
    "i2c rate log error: ..." and silently skipped the whole telemetry line for that window."""

    def test_a_hub_returning_none_for_i2c_rate_stats_does_not_raise(self):
        class _HubWithNoPayloadYet:
            def i2c_rate_stats(self, reset=False):
                return None

            def bus_hold_stats(self, reset=False):
                return {"holds": 0}

        with patch.object(robot_telemetry.sensor_logger, "telemetry"):
            robot_telemetry.log_i2c_rates(_HubWithNoPayloadYet())  # must not raise

    def test_still_logs_cmd_field_when_i2c_rate_stats_is_none(self):
        # The per-stream stats (tick/canary/imu/enc/prox/tof/batt) are unavailable this window, but
        # a cmd() call still happened -- the line should still go out with just that field, not be
        # dropped just because i2c_rate_stats() came back empty.
        hub = _FakeSensorHub(
            {"reads": 2, "mean_wait_ms": 1.0, "max_wait_ms": 2.0, "mean_dur_ms": 3.0, "max_dur_ms": 4.0}
        )
        hub.i2c_rate_stats = lambda reset=False: None
        with patch.object(robot_telemetry.sensor_logger, "telemetry") as mock_telemetry:
            robot_telemetry.log_i2c_rates(hub)
        self.assertTrue(mock_telemetry.called)
        line = mock_telemetry.call_args[0][4]
        self.assertIn("cmd(n=2", line)


if __name__ == "__main__":
    unittest.main()
