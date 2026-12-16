# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Tilt safety stop (TODO §1, SAF-9): drivers/tilt.TiltStopGate, the controller's forward-only gate
and retry cap, and navigation/runtime.recover_from_tilt_stop.

Uses the same stub motor driver as test_floor_hold.py: no test may claim the real motor GPIO.
"""

import threading
import unittest
from time import monotonic
from unittest import mock

from config import TILT_STOP_BACKUP_IN, TILT_STOP_MAX_STOPS
from drivers.tilt import TILT_STOP_REASON, TILT_STOP_STALE_REASON, TiltStopGate, tilt_raised_side
from navigation.controller import MotionCommand, NavigationController


def imu(tilt_deg, *, age=0.01, now=100.0, tip_ok=True, fx=0.0, fy=0.0, fz=1.0):
    return {"ts": now - age, "tilt_deg": float(tilt_deg), "tip_ok": tip_ok, "tip_fx": fx, "tip_fy": fy, "tip_fz": fz}


def gate():
    return TiltStopGate(stop_deg=12.0, dwell_sec=0.10, max_age_sec=0.25, side_min_roll_deg=4.0,
                        clear_deg=8.0, clear_sec=0.5)


def trip(g, deg=20.0, t0=100.0):
    g.update(imu(deg, now=t0), t0)
    hazard = g.update(imu(deg, now=t0 + 0.2), t0 + 0.2)
    assert hazard is not None
    return t0 + 0.2


class _Calls(list):
    """Collects limit-callback records; the controller calls it on its own thread."""

    def __init__(self):
        super().__init__()
        self.event = threading.Event()
        self.threads = []

    def __call__(self, record):
        self.threads.append(threading.current_thread())
        self.append(record)
        self.event.set()

    def wait(self):
        return self.event.wait(2.0)


def fast_imu(fast_deg, slow_deg, *, now=100.0, fast_ok=True):
    return {"ts": now - 0.01, "tilt_deg": float(slow_deg), "tip_ok": True, "tip_fx": 0.0, "tip_fy": 0.0, "tip_fz": 1.0,
            "fast_tilt_deg": float(fast_deg), "fast_tilt_ok": fast_ok, "fast_fx": 0.3, "fast_fy": 0.0, "fast_fz": 0.95}


class TiltStopGateTest(unittest.TestCase):
    def test_prefers_the_fast_tilt(self):
        g = gate()
        g.update(fast_imu(20.0, 6.0, now=100.0), 100.0)
        hazard = g.update(fast_imu(20.0, 6.0, now=100.2), 100.2)
        assert hazard is not None
        self.assertEqual(hazard["source"], "fast")
        self.assertAlmostEqual(float(hazard["tilt_deg"]), 20.0)
        self.assertGreater(float(hazard["pitch_deg"]), 15.0)  # from fast_fx/fz, not tip_*

    def test_slow_tilt_alone_does_not_stop_when_fast_is_level(self):
        g = gate()
        g.update(fast_imu(3.0, 20.0, now=100.0), 100.0)
        self.assertIsNone(g.update(fast_imu(3.0, 20.0, now=100.2), 100.2))

    def test_fast_gravity_reject_holds(self):
        g = gate()
        g.update(fast_imu(20.0, 0.0, now=100.0), 100.0)
        self.assertIsNone(g.update(fast_imu(2.0, 0.0, now=100.05, fast_ok=False), 100.05))
        self.assertIsNotNone(g.update(fast_imu(20.0, 0.0, now=100.11), 100.11))

    def test_falls_back_to_the_tracker_tilt(self):
        g = gate()
        g.update(imu(20.0, now=100.0), 100.0)
        hazard = g.update(imu(20.0, now=100.2), 100.2)
        assert hazard is not None
        self.assertEqual(hazard["source"], "tracker")

    def test_level_never_stops(self):
        g = gate()
        for i in range(20):
            self.assertIsNone(g.update(imu(3.0, now=100.0 + i * 0.02), 100.0 + i * 0.02))

    def test_stops_only_after_the_dwell(self):
        g = gate()
        self.assertIsNone(g.update(imu(20.0, now=100.0), 100.0))
        self.assertIsNone(g.update(imu(20.0, now=100.05), 100.05))
        hazard = g.update(imu(20.0, now=100.11), 100.11)
        self.assertIsNotNone(hazard)
        self.assertEqual(hazard["reason"], TILT_STOP_REASON)
        self.assertAlmostEqual(hazard["tilt_deg"], 20.0)

    def test_dipping_below_threshold_restarts_the_dwell(self):
        g = gate()
        g.update(imu(20.0, now=100.0), 100.0)
        g.update(imu(5.0, now=100.06), 100.06)
        self.assertIsNone(g.update(imu(20.0, now=100.12), 100.12))
        self.assertIsNotNone(g.update(imu(20.0, now=100.23), 100.23))

    def test_gravity_rejected_samples_hold_the_timer(self):
        # tip_ok False (braking / an impact): not trusted, but it must not reset a climb either.
        g = gate()
        g.update(imu(20.0, now=100.0), 100.0)
        self.assertIsNone(g.update(imu(2.0, now=100.05, tip_ok=False), 100.05))
        self.assertIsNotNone(g.update(imu(20.0, now=100.11), 100.11))

    def test_stale_sample_fails_closed(self):
        hazard = gate().update(imu(0.0, age=0.5), 100.0)
        self.assertEqual(hazard["reason"], TILT_STOP_STALE_REASON)

    def test_missing_sample_or_tilt_fails_closed(self):
        self.assertEqual(gate().update(None, 100.0)["reason"], TILT_STOP_STALE_REASON)
        no_tilt = {"ts": 99.99, "ax": 0, "ay": 0, "az": 16384}  # daemon tilt tracker off
        hazard = gate().update(no_tilt, 100.0)
        self.assertEqual(hazard["reason"], TILT_STOP_STALE_REASON)
        self.assertFalse(hazard["has_tilt"])

    def test_latch_holds_while_the_chassis_rocks_back(self):
        # 2026-11-05: rocking under 12 deg for a tick let the next jog keepalive drive.
        g = gate()
        t = trip(g)
        for i in range(1, 10):
            hazard = g.update(imu(10.0, now=t + i * 0.02), t + i * 0.02)  # under 12, over clear 8
            self.assertIsNotNone(hazard)
        self.assertTrue(g.tripped)

    def test_latch_clears_only_after_clear_sec_below_clear_deg(self):
        g = gate()
        t = trip(g)
        self.assertIsNotNone(g.update(imu(5.0, now=t + 0.1), t + 0.1))
        self.assertIsNotNone(g.update(imu(5.0, now=t + 0.5), t + 0.5))  # 0.4 s below
        self.assertIsNotNone(g.update(imu(9.0, now=t + 0.55), t + 0.55))  # back over 8: restart
        self.assertIsNotNone(g.update(imu(5.0, now=t + 0.6), t + 0.6))
        self.assertIsNotNone(g.update(imu(5.0, now=t + 1.0), t + 1.0))
        self.assertIsNone(g.update(imu(5.0, now=t + 1.15), t + 1.15))
        self.assertFalse(g.tripped)

    def test_gravity_reject_keeps_a_tripped_gate_tripped(self):
        g = gate()
        t = trip(g)
        self.assertIsNotNone(g.update(imu(2.0, now=t + 0.05, tip_ok=False), t + 0.05))

    def test_a_torn_read_uses_the_last_good_sample_while_it_is_fresh(self):
        g = gate()
        self.assertIsNone(g.update(imu(3.0, now=100.0), 100.0))
        self.assertIsNone(g.update(None, 100.05))  # one None read: last sample is 0.06 s old
        hazard = g.update(None, 100.5)  # last good sample now 0.51 s old
        assert hazard is not None
        self.assertEqual(hazard["reason"], TILT_STOP_STALE_REASON)

    def test_raised_side_from_roll(self):
        # +fy = left axis toward the sky = left side up.
        self.assertEqual(tilt_raised_side(0.26, 0.96, 4.0), "left")
        self.assertEqual(tilt_raised_side(-0.26, 0.96, 4.0), "right")
        self.assertEqual(tilt_raised_side(0.02, 0.99, 4.0), "both")  # pure nose-up

    def test_hazard_reports_pitch_sign(self):
        g = gate()
        g.update(imu(30.0, now=100.0, fx=0.5, fz=0.87), 100.0)
        hazard = g.update(imu(30.0, now=100.2, fx=0.5, fz=0.87), 100.2)
        self.assertGreater(hazard["pitch_deg"], 25.0)  # nose up reads positive
        self.assertEqual(hazard["side"], "both")


class _StubMotorDriver:
    def __init__(self):
        self.stops = []

    def stop(self, brake: bool = False):
        self.stops.append(brake)

    def set_motor(self, motor_id, signed_speed):
        pass

    def drive(self, left, right):
        pass


class ControllerTiltGateTest(unittest.TestCase):
    def setUp(self):
        self.c = NavigationController()
        self.c._motor_driver = _StubMotorDriver()
        self.c._tilt_stop_enabled = True

    def tilt_now(self, deg):
        now = monotonic()
        self.c._update_tilt_gate(imu(deg, now=now), now - 1.0)
        self.c._update_tilt_gate(imu(deg, now=now), now)

    def test_disabled_gate_never_reports(self):
        self.c._tilt_stop_enabled = False
        self.tilt_now(40.0)
        cmd = MotionCommand(1, "drive_distance", {"inches": 8.0, "speed": 0.6, "safety": True})
        self.assertIsNone(self.c._detect_tilt_hazard(cmd))

    def test_forward_motion_is_stopped_even_without_safety(self):
        self.tilt_now(20.0)
        for cmd in (
            MotionCommand(1, "drive_distance", {"inches": 8.0, "speed": 0.6, "safety": True}),
            MotionCommand(2, "arc_distance", {"inches": 8.0, "speed": 0.6, "safety": False}),  # escape
            MotionCommand(3, "drive_velocity", {"left": 0.5, "right": 0.5, "safety": True}),
        ):
            hazard = self.c._detect_tilt_hazard(cmd)
            self.assertIsNotNone(hazard, cmd.kind)
            self.assertEqual(hazard["reason"], TILT_STOP_REASON)

    def test_reverse_and_spin_are_not_stopped(self):
        self.tilt_now(20.0)
        reverse = MotionCommand(1, "drive_distance", {"inches": -3.0, "speed": 0.6, "safety": True})
        rev_vel = MotionCommand(2, "drive_velocity", {"left": -0.5, "right": -0.5, "safety": True})
        spin = MotionCommand(3, "spin", {"deg": 90.0, "speed": 0.8})
        for cmd in (reverse, rev_vel, spin):
            self.assertIsNone(self.c._detect_tilt_hazard(cmd), cmd.kind)

    def test_tilt_stop_is_pending_once(self):
        self.c._record_tilt_stop({"reason": TILT_STOP_REASON, "tilt_deg": 20.0, "side": "left"})
        pending = self.c.pop_tilt_stop(2.0)
        self.assertEqual(pending["side"], "left")
        self.assertEqual(pending["count_in_window"], 1)
        self.assertIsNone(self.c.pop_tilt_stop(2.0))

    def test_old_pending_stop_is_dropped(self):
        self.c._record_tilt_stop({"reason": TILT_STOP_REASON, "tilt_deg": 20.0})
        self.c._pending_tilt_stop["ts"] -= 10.0
        self.assertIsNone(self.c.pop_tilt_stop(2.0))

    def test_stale_imu_stop_is_not_pending(self):
        self.c._record_tilt_stop({"reason": TILT_STOP_STALE_REASON, "age_sec": 1.0})
        self.assertIsNone(self.c.pop_tilt_stop(2.0))

    def test_retry_cap_ends_the_behavior_off_the_motor_thread(self):
        calls = _Calls()
        self.c.set_on_tilt_limit(calls)
        for _ in range(int(TILT_STOP_MAX_STOPS) - 1):
            self.c._record_tilt_stop({"reason": TILT_STOP_REASON, "tilt_deg": 20.0})
            self.assertIsNotNone(self.c.pop_tilt_stop(2.0))
        self.assertEqual(list(calls), [])
        self.c._record_tilt_stop({"reason": TILT_STOP_REASON, "tilt_deg": 20.0})
        self.assertTrue(calls.wait())
        self.assertEqual(len(calls), 1)
        self.assertTrue(calls[0]["limit"])
        # Speech in the callback blocks: it must never run on the caller (motor) thread.
        self.assertIsNot(calls.threads[0], threading.current_thread())
        self.assertIsNone(self.c.pop_tilt_stop(2.0))  # the capped stop is not backed off from
        # The window restarts after the limit fires.
        self.c._record_tilt_stop({"reason": TILT_STOP_REASON, "tilt_deg": 20.0})
        self.assertEqual(self.c.pop_tilt_stop(2.0)["count_in_window"], 1)


    def test_re_stops_in_one_episode_count_once(self):
        calls = _Calls()
        self.c.set_on_tilt_limit(calls)
        t = [500.0]
        with mock.patch("navigation.controller.monotonic", lambda: t[0]):
            for _ in range(10):  # a chase re-sending forward every tick of the same climb
                self.c._record_tilt_stop({"reason": TILT_STOP_REASON, "tilt_deg": 20.0})
                t[0] += 0.02
            pending = self.c.pop_tilt_stop(2.0)
        self.assertIsNotNone(pending)
        assert pending is not None
        self.assertEqual(pending["count_in_window"], 1)
        self.assertFalse(calls.wait())

    def test_braking_that_goes_on_reaches_the_cap(self):
        # No recovery (follow-me, jog, or a stale IMU): one count per TILT_STOP_EPISODE_SEC.
        from config import TILT_STOP_EPISODE_SEC

        calls = _Calls()
        self.c.set_on_tilt_limit(calls)
        t = [500.0]
        with mock.patch("navigation.controller.monotonic", lambda: t[0]):
            while not calls.event.wait(0.01) and t[0] < 500.0 + 10 * float(TILT_STOP_EPISODE_SEC):
                self.c._record_tilt_stop({"reason": TILT_STOP_STALE_REASON, "age_sec": 1.0})
                t[0] += 0.02
        self.assertEqual(len(calls), 1)
        self.assertLess(t[0] - 500.0, float(TILT_STOP_EPISODE_SEC) * int(TILT_STOP_MAX_STOPS))

    def test_a_recovery_starts_a_new_episode(self):
        t = [500.0]
        with mock.patch("navigation.controller.monotonic", lambda: t[0]):
            self.c._record_tilt_stop({"reason": TILT_STOP_REASON, "tilt_deg": 20.0})
            self.assertIsNotNone(self.c.pop_tilt_stop(2.0))
            t[0] += 0.3  # a quick back-off, then straight back up
            self.c._record_tilt_stop({"reason": TILT_STOP_REASON, "tilt_deg": 20.0})
            pending = self.c.pop_tilt_stop(2.0)
        assert pending is not None
        self.assertEqual(pending["count_in_window"], 2)


    def test_every_stop_brakes_while_tilted(self):
        self.tilt_now(20.0)
        self.c._force_stop_motors()  # a coast request (operator STOP's ramp end, allStop)
        self.assertEqual(self.c._motor_driver.stops[-1], True)

    def test_a_stale_imu_does_not_force_the_brake(self):
        self.c._update_tilt_gate(None, monotonic())  # tilt_imu_stale, not a tilt
        self.c._force_stop_motors()
        self.assertEqual(self.c._motor_driver.stops[-1], False)

    def test_stops_coast_as_before_when_level(self):
        self.tilt_now(2.0)
        self.c._force_stop_motors()
        self.assertEqual(self.c._motor_driver.stops[-1], False)

    def test_tilt_aborts_a_stop_ramp_like_a_cliff(self):
        self.tilt_now(20.0)
        with mock.patch.object(self.c, "_proximity_expected", return_value=False), mock.patch.object(
            self.c, "_detect_overhead_hazard", return_value=None
        ):
            hazard = self.c._detect_hazard_for_stop_ramp(None, None)
        assert hazard is not None
        self.assertEqual(hazard["reason"], TILT_STOP_REASON)


class RecoverFromTiltStopTest(unittest.TestCase):
    def test_no_pending_stop_is_a_noop(self):
        import navigation.runtime as runtime

        with mock.patch.object(runtime, "navigation") as nav, mock.patch.object(
            runtime, "hazard_backup_and_turn"
        ) as backup:
            nav.pop_tilt_stop.return_value = None
            self.assertIsNone(runtime.recover_from_tilt_stop(
                "scan", None, None, None, None, {}, backup_speed=0.5, turn_speed=0.8,
            ))
            backup.assert_not_called()
            nav.allStop.assert_not_called()

    def test_pending_stop_backs_off_and_turns_away_from_the_raised_side(self):
        import navigation.runtime as runtime

        with mock.patch.object(runtime, "navigation") as nav, mock.patch.object(
            runtime, "hazard_backup_and_turn", return_value=False
        ) as backup:
            nav.pop_tilt_stop.return_value = {"reason": TILT_STOP_REASON, "tilt_deg": 18.0, "side": "left",
                                              "threshold_deg": 12.0, "count_in_window": 1}
            nav.abort_requested.return_value = False
            self.assertFalse(runtime.recover_from_tilt_stop(
                "scan", None, None, None, None, {}, backup_speed=0.5, turn_speed=0.8,
            ))
            nav.allStop.assert_called_once()
            args, kwargs = backup.call_args
            self.assertEqual(args[1], "tilt")
            self.assertEqual(args[2], "left")
            self.assertEqual(kwargs["backup_in"], TILT_STOP_BACKUP_IN)

    def test_operator_stop_skips_the_recovery(self):
        import navigation.runtime as runtime

        with mock.patch.object(runtime, "navigation") as nav, mock.patch.object(
            runtime, "hazard_backup_and_turn"
        ) as backup:
            nav.pop_tilt_stop.return_value = {"reason": TILT_STOP_REASON, "tilt_deg": 18.0, "side": "both"}
            nav.abort_requested.return_value = True
            self.assertIsNone(runtime.recover_from_tilt_stop(
                "scan", None, None, None, None, {}, backup_speed=0.5, turn_speed=0.8,
            ))
            backup.assert_not_called()


if __name__ == "__main__":
    unittest.main()
