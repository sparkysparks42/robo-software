# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Hold-to-move jog policy tests. No hardware: the clock and every motion call are injected.

Two properties matter most here and both are safety properties:
  1. `jog_allowed` is STATE_IDLE or STATE_MANUAL_MAP only -- a jog must never override a running
     behavior (manual-map is the operator-driven mapping mode, which exists to be jogged).
  2. Motion always stops on its own. The browser is trusted to keep the robot going, never to
     stop it, so every path out of a held button (TTL, hold cap, cancel, release) must call
     stop_fn exactly once.
"""

import unittest

from config import (
    JOG_MAX_HOLD_SEC,
    JOG_REVERSE_MAX_HOLD_SEC,
    JOG_STALE_SEC,
    JOG_TTL_SEC,
    STATE_APRIL_TAG,
    STATE_EXPLORE,
    STATE_FOLLOW_FACE,
    STATE_FOLLOW_LINE,
    STATE_GOTO,
    STATE_IDLE,
    STATE_MANUAL_MAP,
    STATE_MAP_SPACE,
    STATE_SCAN_SPACE,
    STATE_SECURITY,
    STATE_SLEEP,
    STATE_WAITING_COMMAND,
)
from robot_jog import JogController, jog_allowed


class Recorder:
    def __init__(self):
        self.drives = []
        self.stops = 0
        self.logs = []

    def drive(self, direction, ttl_sec):
        self.drives.append((direction, ttl_sec))

    def stop(self):
        self.stops += 1

    def log(self, level, message):
        self.logs.append((level, message))


def make_controller(rec, **overrides):
    kwargs = dict(
        drive_fn=rec.drive,
        stop_fn=rec.stop,
        log_fn=rec.log,
        ttl_sec=JOG_TTL_SEC,
        max_hold_sec=JOG_MAX_HOLD_SEC,
        reverse_max_hold_sec=JOG_REVERSE_MAX_HOLD_SEC,
        stale_sec=JOG_STALE_SEC,
        log_every_sec=1.0,
    )
    kwargs.update(overrides)
    return JogController(**kwargs)


class TestJogAllowed(unittest.TestCase):
    """The idle / manual-map gate. Both robotmain and the web server read this one predicate."""

    def test_idle_and_manual_map_only(self):
        self.assertTrue(jog_allowed(STATE_IDLE))
        self.assertTrue(jog_allowed(STATE_MANUAL_MAP))
        for state in (
            STATE_WAITING_COMMAND,
            STATE_APRIL_TAG,
            STATE_FOLLOW_LINE,
            STATE_SCAN_SPACE,
            STATE_SLEEP,
            STATE_FOLLOW_FACE,
            STATE_SECURITY,
            STATE_MAP_SPACE,
            STATE_EXPLORE,
            STATE_GOTO,
        ):
            self.assertFalse(jog_allowed(state), "state %s must not allow jog" % state)

    def test_wake_word_state_is_not_idle(self):
        """Documented consequence: saying "robo" disables manual control until the ~60s
        STATE_WAITING_COMMAND window times out."""
        self.assertFalse(jog_allowed(STATE_WAITING_COMMAND))

    def test_garbage_state_is_refused(self):
        self.assertFalse(jog_allowed(None))
        self.assertFalse(jog_allowed("idle"))


class TestDeadman(unittest.TestCase):
    def test_keepalives_hold_motion(self):
        rec = Recorder()
        jog = make_controller(rec)
        now = 100.0
        jog.on_command("fwd", now, now)
        for _ in range(10):
            now += 0.15
            jog.on_command("fwd", now, now)
            self.assertIsNone(jog.tick(now))
        self.assertEqual(rec.stops, 0)
        self.assertTrue(jog.active())

    def test_ttl_stops_once_when_keepalives_stop(self):
        rec = Recorder()
        jog = make_controller(rec)
        now = 100.0
        jog.on_command("fwd", now, now)
        reasons = []
        for _ in range(10):
            now += 0.15
            reason = jog.tick(now)
            if reason:
                reasons.append(reason)
        self.assertEqual(reasons, ["ttl"])
        self.assertEqual(rec.stops, 1, "stop_fn must fire exactly once")
        self.assertFalse(jog.active())

    def test_max_hold_fires_despite_perfect_keepalives(self):
        rec = Recorder()
        jog = make_controller(rec)
        now = 200.0
        jog.on_command("fwd", now, now)
        fired_at = None
        for _ in range(200):
            now += 0.05
            jog.on_command("fwd", now, now)
            if jog.tick(now):
                fired_at = now - 200.0
                break
        self.assertIsNotNone(fired_at)
        self.assertAlmostEqual(fired_at, JOG_MAX_HOLD_SEC, delta=0.1)
        self.assertEqual(rec.stops, 1)

    def test_reverse_has_a_tighter_cap_than_forward(self):
        """Reverse is unguarded -- the cliff/obstacle gate is forward-only."""
        self.assertLess(JOG_REVERSE_MAX_HOLD_SEC, JOG_MAX_HOLD_SEC)
        rec = Recorder()
        jog = make_controller(rec)
        now = 300.0
        jog.on_command("rev", now, now)
        fired_at = None
        for _ in range(200):
            now += 0.05
            jog.on_command("rev", now, now)
            if jog.tick(now):
                fired_at = now - 300.0
                break
        self.assertIsNotNone(fired_at)
        self.assertAlmostEqual(fired_at, JOG_REVERSE_MAX_HOLD_SEC, delta=0.1)

    def test_max_hold_is_not_restarted_by_a_still_held_button(self):
        """The cap only bounds displacement if a STILL-HELD button cannot re-arm it.

        When max_hold fires the operator's finger is usually still down, so keepalives keep
        arriving. If each one looked like a fresh press the robot would stutter onward forever and
        JOG_MAX_HOLD_SEC would bound nothing.
        """
        rec = Recorder()
        jog = make_controller(rec)
        now = 400.0
        jog.on_command("fwd", now, now)
        # Hold continuously for four times the cap.
        for _ in range(int(JOG_MAX_HOLD_SEC * 4 / 0.05)):
            now += 0.05
            jog.on_command("fwd", now, now)
            jog.tick(now)
        self.assertEqual(rec.stops, 1, "must stop once and stay stopped while still held")
        self.assertFalse(jog.active())

    def test_release_then_press_again_is_allowed(self):
        """The lockout must clear on a real release, or the operator is stuck."""
        rec = Recorder()
        jog = make_controller(rec)
        now = 500.0
        jog.on_command("fwd", now, now)
        for _ in range(int(JOG_MAX_HOLD_SEC * 2 / 0.05)):
            now += 0.05
            jog.on_command("fwd", now, now)
            jog.tick(now)
        self.assertFalse(jog.active())
        # Explicit release, then a fresh press.
        jog.on_command("stop", now, now)
        now += 0.5
        self.assertEqual(jog.on_command("fwd", now, now), "applied")
        self.assertTrue(jog.active())

    def test_lockout_also_clears_after_a_keepalive_gap(self):
        """A dropped connection is a release too -- the stream simply ends."""
        rec = Recorder()
        jog = make_controller(rec)
        now = 600.0
        jog.on_command("fwd", now, now)
        for _ in range(int(JOG_MAX_HOLD_SEC * 2 / 0.05)):
            now += 0.05
            jog.on_command("fwd", now, now)
            jog.tick(now)
        now += JOG_TTL_SEC + 0.2
        self.assertEqual(jog.on_command("fwd", now, now), "applied")

    def test_tick_is_a_noop_when_idle(self):
        rec = Recorder()
        jog = make_controller(rec)
        self.assertIsNone(jog.tick(500.0))
        self.assertEqual(rec.stops, 0)


class TestCommands(unittest.TestCase):
    def test_stale_command_is_discarded(self):
        """A jog that sat in the queue behind a blocking primitive describes a button that may
        already have been released."""
        rec = Recorder()
        jog = make_controller(rec)
        now = 100.0
        result = jog.on_command("fwd", now - (JOG_STALE_SEC + 0.2), now)
        self.assertEqual(result, "stale")
        self.assertEqual(rec.drives, [])
        self.assertFalse(jog.active())

    def test_stop_releases(self):
        rec = Recorder()
        jog = make_controller(rec)
        now = 100.0
        jog.on_command("fwd", now, now)
        self.assertEqual(jog.on_command("stop", now, now), "stopped")
        self.assertEqual(rec.stops, 1)
        self.assertFalse(jog.active())

    def test_unknown_direction_is_rejected(self):
        rec = Recorder()
        jog = make_controller(rec)
        self.assertEqual(jog.on_command("sideways", 100.0, 100.0), "rejected")
        self.assertEqual(rec.drives, [])

    def test_direction_change_rearms_without_stopping(self):
        rec = Recorder()
        jog = make_controller(rec)
        now = 100.0
        jog.on_command("fwd", now, now)
        now += 0.1
        jog.on_command("cw", now, now)
        self.assertEqual(rec.stops, 0)
        self.assertEqual(jog.direction(), "cw")

    def test_direction_change_restarts_the_hold_budget(self):
        rec = Recorder()
        jog = make_controller(rec)
        now = 100.0
        jog.on_command("fwd", now, now)
        now += JOG_MAX_HOLD_SEC - 0.2
        jog.on_command("cw", now, now)
        self.assertIsNone(jog.tick(now), "a fresh direction gets a fresh budget")

    def test_drive_fn_receives_the_ttl(self):
        rec = Recorder()
        jog = make_controller(rec)
        jog.on_command("fwd", 100.0, 100.0)
        self.assertEqual(rec.drives, [("fwd", JOG_TTL_SEC)])


class TestCancelAndReject(unittest.TestCase):
    def test_cancel_stops_once_and_is_then_inert(self):
        rec = Recorder()
        jog = make_controller(rec)
        now = 100.0
        jog.on_command("fwd", now, now)
        self.assertEqual(jog.cancel(now, reason="left-idle"), "left-idle")
        self.assertEqual(rec.stops, 1)
        self.assertIsNone(jog.tick(now + 1.0))
        self.assertIsNone(jog.cancel(now + 1.0))
        self.assertEqual(rec.stops, 1)

    def test_keepalive_after_cancel_restarts_only_deliberately(self):
        """cancel() clears the hold; a later keepalive is a NEW press, which is correct -- but the
        main loop only forwards keepalives while idle, so a left-idle cancel cannot be undone by
        the in-flight stream."""
        rec = Recorder()
        jog = make_controller(rec)
        now = 100.0
        jog.on_command("fwd", now, now)
        jog.cancel(now, reason="left-idle")
        now += 0.15
        jog.on_command("fwd", now, now)
        self.assertTrue(jog.active())
        self.assertEqual(rec.stops, 1)

    def test_reject_does_not_move_anything(self):
        rec = Recorder()
        jog = make_controller(rec)
        self.assertEqual(jog.reject("fwd", STATE_SCAN_SPACE, 100.0), "rejected")
        self.assertEqual(rec.drives, [])
        self.assertEqual(rec.stops, 0)
        self.assertFalse(jog.active())

    def test_reject_rate_limits_its_logging(self):
        """A held button against a running scan would otherwise emit ~7 lines/sec."""
        rec = Recorder()
        jog = make_controller(rec, log_every_sec=1.0)
        now = 100.0
        for _ in range(40):
            now += 0.15
            jog.reject("fwd", STATE_SCAN_SPACE, now)
        # 40 rejections over 6 s at one line per second.
        self.assertLessEqual(len(rec.logs), 8, rec.logs)
        self.assertGreaterEqual(len(rec.logs), 1)

    def test_reject_still_honours_stop(self):
        """Refusing to stop because the state changed would be exactly backwards."""
        rec = Recorder()
        jog = make_controller(rec)
        now = 100.0
        jog.on_command("fwd", now, now)
        self.assertEqual(jog.reject("stop", STATE_SCAN_SPACE, now), "stopped")
        self.assertEqual(rec.stops, 1)

    def test_reject_reason_defaults_to_idle_only(self):
        rec = Recorder()
        jog = make_controller(rec)
        jog.reject("fwd", STATE_IDLE, 100.0)
        self.assertEqual(len(rec.logs), 1)
        self.assertIn("manual control is idle-only", rec.logs[0][1])

    def test_reject_reason_carries_a_caller_supplied_reason(self):
        """robotmain passes "battery low" here so the journal doesn't blame a battery refusal on
        state, even when the state genuinely is idle (jog_allowed() true, battery still refuses)."""
        rec = Recorder()
        jog = make_controller(rec)
        jog.reject("fwd", STATE_IDLE, 100.0, reason="battery low")
        self.assertEqual(len(rec.logs), 1)
        self.assertIn("battery low", rec.logs[0][1])
        self.assertNotIn("idle-only", rec.logs[0][1])

    def test_reject_still_honours_stop_regardless_of_reason(self):
        rec = Recorder()
        jog = make_controller(rec)
        now = 100.0
        jog.on_command("fwd", now, now)
        self.assertEqual(jog.reject("stop", STATE_IDLE, now, reason="battery low"), "stopped")
        self.assertEqual(rec.stops, 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
