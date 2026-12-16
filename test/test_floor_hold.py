# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Floor-sensor pause in the motion thread (NavigationController._floor_fault / _service_floor_hold).

A floor sensor down for longer than FLOOR_SENSOR_GLITCH_SEC holds the active move (motors braked, the
command left active), the move resumes with its clocks restarted once the sensor reads again, and a
fault outlasting FLOOR_SENSOR_RECOVER_SEC ends it as stopped_for_safety `floor_sensor_error`. Uses the
same stub motor driver as test_commanded_stop_ramp.py: no test may claim the real motor GPIO.
"""

import unittest
from time import monotonic

from config import FLOOR_SENSOR_GLITCH_SEC, FLOOR_SENSOR_RECOVER_SEC
from navigation.controller import MotionCommand, NavigationController


class _StubMotorDriver:
    def __init__(self):
        self.stops = []
        self.drive_calls = []

    def stop(self, brake: bool = False):
        self.stops.append(brake)

    def set_motor(self, motor_id, signed_speed):
        pass

    def drive(self, left, right):
        self.drive_calls.append((left, right))


class _Hub:
    proximity_enable = True


def reading(distance_cm, status=0):
    return {"distance_cm": float(distance_cm), "valid": status == 0, "status": status}


def sample(left, right, age=0.02):
    return {"ts": monotonic() - age, "sensors": {"left": left, "right": right}}


class FloorHoldTest(unittest.TestCase):
    def setUp(self):
        self.c = NavigationController()
        self.stub = _StubMotorDriver()
        self.c._motor_driver = self.stub
        self.c._sensor_hub = _Hub()
        self.cmd = MotionCommand(1, "drive_distance", {"inches": 8.0, "speed": 0.6, "safety": True})
        self.c._activate_accepted_command(self.cmd)

    def tick(self, prox, now):
        fault = self.c._floor_fault(prox, now)
        return fault, self.c._service_floor_hold(self.cmd, fault, now)

    def test_glitch_does_not_hold(self):
        self.tick(sample(reading(22.0), reading(23.0)), 100.0)
        fault, held = self.tick(sample(reading(-1.0, -1), reading(23.0)), 100.05)
        self.assertIsNone(fault)
        self.assertFalse(held)
        self.assertEqual(self.c._floor_filtered_prox["sensors"]["left"]["distance_cm"], 22.0)

    def test_fault_holds_then_resumes_with_restarted_clocks(self):
        self.tick(sample(reading(22.0), reading(23.0)), 100.0)
        bad = sample(reading(-1.0, -1), reading(23.0))
        self.tick(bad, 100.05)
        t_fault = 100.05 + FLOOR_SENSOR_GLITCH_SEC + 0.05
        fault, held = self.tick(bad, t_fault)
        self.assertEqual(fault, "left read error")
        self.assertTrue(held)
        self.assertEqual(self.stub.stops, [True])  # braked once
        self.assertIs(self.c._active_command, self.cmd)  # not ended
        self.assertTrue(self.tick(bad, t_fault + 1.0)[1])
        self.assertEqual(self.stub.stops, [True])

        before = self.c._active_started_ts
        fault, held = self.tick(sample(reading(22.0), reading(23.0)), t_fault + 2.0)
        self.assertIsNone(fault)
        self.assertFalse(held)
        self.assertIs(self.c._active_command, self.cmd)
        self.assertEqual(self.c._active_started_ts, t_fault + 2.0)
        self.assertEqual(self.c._active_last_progress_ts, t_fault + 2.0)
        self.assertNotEqual(before, self.c._active_started_ts)
        self.assertIsNone(self.c._floor_hold_since)

    def test_fault_that_outlasts_the_recover_window_ends_the_move(self):
        bad = sample(reading(-1.0, -1), reading(23.0))
        self.tick(bad, 100.0)  # no good reading yet: a fault at once
        self.assertTrue(self.tick(bad, 100.0 + FLOOR_SENSOR_RECOVER_SEC + 0.1)[1])
        self.assertTrue(self.cmd.done.is_set())
        self.assertFalse(self.cmd.result.ok)
        self.assertEqual(self.cmd.result.status, "stopped_for_safety")
        self.assertEqual(self.cmd.result.reason, "floor_sensor_error")
        self.assertIsNone(self.c._active_command)

    def test_stale_sample_holds(self):
        fault, held = self.tick(sample(reading(22.0), reading(23.0), age=0.9), 100.0)
        self.assertTrue(fault.startswith("stale"))
        self.assertTrue(held)

    def test_rig_without_floor_sensors_never_holds(self):
        self.c._sensor_hub = None
        fault, held = self.tick(None, 100.0)
        self.assertIsNone(fault)
        self.assertFalse(held)


if __name__ == "__main__":
    unittest.main(verbosity=2)
