# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Battery-based command/shutdown gating, added 2026-08-13. No hardware -- sensor_hub is a
lightweight fake, and speak_status/subprocess.Popen are patched out so running these tests never
actually speaks or powers off the robot (`check_battery_shutdown` calls `sudo systemctl poweroff`
for real if the mock is ever missing -- do not remove the patches from these tests).
"""

import unittest
from unittest.mock import patch

from config import (
    BATTERY_REFUSE_COMMANDS_PERCENT,
    BATTERY_RETURN_HOME_CONSECUTIVE,
    BATTERY_RETURN_HOME_PCT,
    BATTERY_SHUTDOWN_PERCENT,
)
from robot_support import (
    battery_low_for_motion,
    battery_percent_reading,
    check_battery_alert,
    check_battery_return_home,
    check_battery_shutdown,
    require_motion_ok,
)


class FakeSensorHub:
    def __init__(self, percent=None, valid=True):
        self._percent = percent
        self._valid = valid

    def latest_battery(self):
        if self._percent is None:
            return None
        return {"percent": self._percent, "valid": self._valid}


class TestBatteryPercentReading(unittest.TestCase):
    def test_no_sensor_hub(self):
        self.assertIsNone(battery_percent_reading(None))

    def test_no_sample_yet(self):
        self.assertIsNone(battery_percent_reading(FakeSensorHub(percent=None)))

    def test_invalid_sample_is_not_trusted(self):
        self.assertIsNone(battery_percent_reading(FakeSensorHub(percent=3.0, valid=False)))

    def test_valid_sample(self):
        self.assertEqual(battery_percent_reading(FakeSensorHub(percent=42.0)), 42.0)


class TestBatteryLowForMotion(unittest.TestCase):
    def test_missing_reading_does_not_block(self):
        """A missing/invalid battery sample must fail OPEN for motion gating -- otherwise a battery
        monitor outage would silently refuse every command, which is a worse failure than the one
        this gate exists to prevent."""
        self.assertFalse(battery_low_for_motion(None))
        self.assertFalse(battery_low_for_motion(FakeSensorHub(percent=None)))

    def test_at_threshold_blocks(self):
        self.assertTrue(battery_low_for_motion(FakeSensorHub(percent=BATTERY_REFUSE_COMMANDS_PERCENT)))

    def test_above_threshold_allows(self):
        self.assertFalse(
            battery_low_for_motion(FakeSensorHub(percent=BATTERY_REFUSE_COMMANDS_PERCENT + 1.0))
        )

    def test_below_threshold_blocks(self):
        self.assertTrue(
            battery_low_for_motion(FakeSensorHub(percent=BATTERY_REFUSE_COMMANDS_PERCENT - 1.0))
        )


class TestRequireBatteryOk(unittest.TestCase):
    @patch("robot_support.speak_status")
    def test_refuses_and_speaks_once_when_low(self, speak_mock):
        ok = require_motion_ok("scan", FakeSensorHub(percent=5.0))
        self.assertFalse(ok)
        speak_mock.assert_called_once_with("Battery low")

    @patch("robot_support.speak_status")
    def test_allows_and_stays_silent_when_ok(self, speak_mock):
        ok = require_motion_ok("scan", FakeSensorHub(percent=50.0))
        self.assertTrue(ok)
        speak_mock.assert_not_called()

    @patch("robot_support.speak_status")
    def test_missing_reading_allows(self, speak_mock):
        ok = require_motion_ok("scan", None)
        self.assertTrue(ok)
        speak_mock.assert_not_called()


class TestCheckBatteryShutdown(unittest.TestCase):
    @patch("robot_support.BATTERY_SHUTDOWN_ENABLE", True)
    @patch("robot_support.subprocess.Popen")
    @patch("robot_support.speak_status")
    def test_triggers_poweroff_once_at_threshold(self, speak_mock, popen_mock):
        state = {"triggered": False}
        hub = FakeSensorHub(percent=BATTERY_SHUTDOWN_PERCENT)
        self.assertTrue(check_battery_shutdown(hub, state))
        self.assertTrue(state["triggered"])
        popen_mock.assert_called_once_with(["sudo", "systemctl", "poweroff"])
        speak_mock.assert_called_once()

    @patch("robot_support.subprocess.Popen")
    @patch("robot_support.speak_status")
    def test_does_not_trigger_above_threshold(self, speak_mock, popen_mock):
        state = {"triggered": False}
        hub = FakeSensorHub(percent=BATTERY_SHUTDOWN_PERCENT + 1.0)
        self.assertFalse(check_battery_shutdown(hub, state))
        self.assertFalse(state["triggered"])
        popen_mock.assert_not_called()

    @patch("robot_support.BATTERY_SHUTDOWN_ENABLE", True)
    @patch("robot_support.subprocess.Popen")
    @patch("robot_support.speak_status")
    def test_latches_so_a_second_low_reading_does_not_retrigger(self, speak_mock, popen_mock):
        state = {"triggered": False}
        hub = FakeSensorHub(percent=1.0)
        self.assertTrue(check_battery_shutdown(hub, state))
        self.assertFalse(check_battery_shutdown(hub, state))
        popen_mock.assert_called_once()

    @patch("robot_support.subprocess.Popen")
    @patch("robot_support.speak_status")
    def test_missing_reading_does_not_trigger(self, speak_mock, popen_mock):
        """Same fail-open reasoning as battery_low_for_motion: a dead/missing battery monitor must
        not power off the robot."""
        state = {"triggered": False}
        self.assertFalse(check_battery_shutdown(None, state))
        popen_mock.assert_not_called()

    @patch("robot_support.subprocess.Popen")
    @patch("robot_support.speak_status")
    def test_disabled_via_config_flag(self, speak_mock, popen_mock):
        with patch("robot_support.BATTERY_SHUTDOWN_ENABLE", False):
            state = {"triggered": False}
            hub = FakeSensorHub(percent=0.0)
            self.assertFalse(check_battery_shutdown(hub, state))
        popen_mock.assert_not_called()


class TestCheckBatteryReturnHome(unittest.TestCase):
    """Workstream G's low-battery return-home trigger (2026-09-10)."""

    @patch("robot_support.BATTERY_RETURN_HOME_ENABLE", True)
    @patch("robot_support.speak_status")
    def test_does_not_trigger_before_consecutive_count_is_reached(self, speak_mock):
        state = {"triggered": False, "consecutive": 0}
        hub = FakeSensorHub(percent=BATTERY_RETURN_HOME_PCT)
        for _ in range(BATTERY_RETURN_HOME_CONSECUTIVE - 1):
            self.assertFalse(check_battery_return_home(hub, state))
        self.assertFalse(state["triggered"])
        speak_mock.assert_not_called()

    @patch("robot_support.BATTERY_RETURN_HOME_ENABLE", True)
    @patch("robot_support.speak_status")
    def test_triggers_once_consecutive_count_is_reached(self, speak_mock):
        state = {"triggered": False, "consecutive": 0}
        hub = FakeSensorHub(percent=BATTERY_RETURN_HOME_PCT)
        for _ in range(BATTERY_RETURN_HOME_CONSECUTIVE - 1):
            check_battery_return_home(hub, state)
        self.assertTrue(check_battery_return_home(hub, state))
        self.assertTrue(state["triggered"])
        speak_mock.assert_called_once()

    @patch("robot_support.BATTERY_RETURN_HOME_ENABLE", True)
    @patch("robot_support.speak_status")
    def test_a_single_low_reading_does_not_trigger(self, speak_mock):
        """The whole point of the consecutive-count requirement -- a lone noisy sample must not
        launch an autonomous drive home."""
        state = {"triggered": False, "consecutive": 0}
        hub = FakeSensorHub(percent=BATTERY_RETURN_HOME_PCT)
        self.assertFalse(check_battery_return_home(hub, state))
        self.assertFalse(state["triggered"])

    @patch("robot_support.BATTERY_RETURN_HOME_ENABLE", True)
    @patch("robot_support.speak_status")
    def test_a_healthy_reading_resets_the_streak(self, speak_mock):
        state = {"triggered": False, "consecutive": 0}
        low = FakeSensorHub(percent=BATTERY_RETURN_HOME_PCT)
        healthy = FakeSensorHub(percent=BATTERY_RETURN_HOME_PCT + 5.0)
        for _ in range(BATTERY_RETURN_HOME_CONSECUTIVE - 1):
            check_battery_return_home(low, state)
        check_battery_return_home(healthy, state)
        self.assertEqual(state["consecutive"], 0)
        for _ in range(BATTERY_RETURN_HOME_CONSECUTIVE - 1):
            self.assertFalse(check_battery_return_home(low, state))
        self.assertFalse(state["triggered"])

    @patch("robot_support.BATTERY_RETURN_HOME_ENABLE", True)
    @patch("robot_support.speak_status")
    def test_does_not_trigger_above_threshold(self, speak_mock):
        state = {"triggered": False, "consecutive": 0}
        hub = FakeSensorHub(percent=BATTERY_RETURN_HOME_PCT + 1.0)
        for _ in range(BATTERY_RETURN_HOME_CONSECUTIVE + 2):
            self.assertFalse(check_battery_return_home(hub, state))
        self.assertFalse(state["triggered"])

    @patch("robot_support.BATTERY_RETURN_HOME_ENABLE", True)
    @patch("robot_support.speak_status")
    def test_latches_so_it_never_fires_twice(self, speak_mock):
        state = {"triggered": False, "consecutive": 0}
        hub = FakeSensorHub(percent=BATTERY_RETURN_HOME_PCT)
        for _ in range(BATTERY_RETURN_HOME_CONSECUTIVE - 1):
            check_battery_return_home(hub, state)
        self.assertTrue(check_battery_return_home(hub, state))
        # Still low, still latched -- must not re-fire.
        self.assertFalse(check_battery_return_home(hub, state))
        self.assertFalse(check_battery_return_home(hub, state))
        speak_mock.assert_called_once()

    @patch("robot_support.speak_status")
    def test_missing_reading_does_not_trigger(self, speak_mock):
        state = {"triggered": False, "consecutive": 0}
        self.assertFalse(check_battery_return_home(None, state))
        self.assertFalse(state["triggered"])

    @patch("robot_support.speak_status")
    def test_disabled_via_config_flag(self, speak_mock):
        with patch("robot_support.BATTERY_RETURN_HOME_ENABLE", False):
            state = {"triggered": False, "consecutive": 0}
            hub = FakeSensorHub(percent=0.0)
            for _ in range(BATTERY_RETURN_HOME_CONSECUTIVE + 2):
                self.assertFalse(check_battery_return_home(hub, state))
        self.assertFalse(state["triggered"])
        speak_mock.assert_not_called()

    @patch("robot_support.BATTERY_RETURN_HOME_ENABLE", True)
    @patch("robot_support.speak_status")
    def test_no_state_dict_does_not_trigger(self, speak_mock):
        hub = FakeSensorHub(percent=BATTERY_RETURN_HOME_PCT)
        self.assertFalse(check_battery_return_home(hub, None))


class _SeqHub:
    """latest_battery() returns the next reading each call, each a new sample (its own ts)."""

    def __init__(self, percents):
        self.readings = [{"percent": p, "valid": True, "voltage_v": 12.0, "ts": float(i)}
                         for i, p in enumerate(percents)]
        self.i = -1

    def latest_battery(self):
        self.i = min(self.i + 1, len(self.readings) - 1)
        return self.readings[self.i]


@patch("robot_support.BATTERY_ALERT_ENABLE", True)
@patch("robot_support.BATTERY_RETURN_HOME_PCT", 20.0)
@patch("robot_support.BATTERY_RETURN_HOME_CONSECUTIVE", 3)
@patch("robot_support.BATTERY_SHUTDOWN_PERCENT", 5.0)
@patch("robot_support.BATTERY_ALERT_REARM_PCT", 10.0)
class TestCheckBatteryAlert(unittest.TestCase):
    def run_seq(self, percents, state=None):
        hub, state = _SeqHub(percents), ({} if state is None else state)
        return [check_battery_alert(hub, state) for _ in percents], state

    def test_low_then_critical_each_once(self):
        fired, _ = self.run_seq([60, 50, 20, 19, 18, 10, 6, 5, 4])
        self.assertEqual([f for f in fired if f], ["low", "critical"])
        self.assertEqual(fired.index("low"), 4)       # third reading at/below 20
        self.assertEqual(fired.index("critical"), 7)  # first reading at/below 5, like the shutdown

    def test_critical_and_low_on_one_reading_logs_critical(self):
        fired, state = self.run_seq([4, 4, 4])
        self.assertEqual(fired, ["critical", None, "low"])

    def test_a_reading_back_above_resets_the_count(self):
        fired, _ = self.run_seq([19, 18, 21, 19, 18])
        self.assertEqual(fired, [None] * 5)

    def test_rearms_only_after_charging_past_the_margin(self):
        fired, state = self.run_seq([15, 15, 15, 25, 15, 15, 15])  # 25 is not 10 above 20
        self.assertEqual([f for f in fired if f], ["low"])
        fired, _ = self.run_seq([31, 15, 15, 15], state)
        self.assertEqual([f for f in fired if f], ["low"])

    def test_a_repeated_sample_does_not_count(self):
        hub, state = _SeqHub([10]), {}  # the same sample (same ts) every call
        self.assertEqual([check_battery_alert(hub, state) for _ in range(5)], [None] * 5)

    def test_invalid_or_missing_reading_changes_nothing(self):
        self.assertIsNone(check_battery_alert(FakeSensorHub(percent=5, valid=False), {}))
        self.assertIsNone(check_battery_alert(FakeSensorHub(percent=None), {}))
        self.assertIsNone(check_battery_alert(None, {}))


if __name__ == "__main__":
    unittest.main(verbosity=2)
