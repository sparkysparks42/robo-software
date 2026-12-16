# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Restart lifecycle regressions; no real processes or hardware are started."""

import unittest
from unittest.mock import Mock, patch

from procs.supervisor import ChildProcess
from robot_logging import LoggingSettings


class SupervisorRestartTest(unittest.TestCase):
    def setUp(self):
        self.clock = patch("procs.supervisor.monotonic", return_value=100.0).start()
        self.factory = patch("procs.supervisor._CTX.Process").start()
        self.addCleanup(patch.stopall)
        self.processes = []

        def make_process(**_kwargs):
            proc = Mock(exitcode=1)
            proc.is_alive.return_value = True
            self.processes.append(proc)
            return proc

        self.factory.side_effect = make_process
        self.child = ChildProcess("fake", Mock(), restart_backoff_sec=2.0, max_restarts=2)
        self.child.rebuild = Mock(return_value=("fresh-channel",))
        self.child.start(LoggingSettings())

    def crash_and_poll(self, now):
        self.processes[-1].is_alive.return_value = False
        self.clock.return_value = now
        self.child.poll(now)

    def test_early_replacement_exit_retries_after_backoff(self):
        self.crash_and_poll(101.0)
        self.assertEqual(self.factory.call_count, 2)
        self.crash_and_poll(101.5)
        self.child.poll(102.9)
        self.assertEqual(self.factory.call_count, 2)
        self.child.poll(103.0)
        self.assertEqual(self.factory.call_count, 3)
        self.assertEqual(self.child.rebuild.call_count, 2)

    def test_restart_budget_still_stops_a_crash_loop(self):
        self.crash_and_poll(101.0)
        self.crash_and_poll(103.0)
        self.crash_and_poll(105.0)
        self.child.poll(500.0)
        self.assertTrue(self.child._gave_up)
        self.assertEqual(self.factory.call_count, 3)

    def test_stop_cancels_pending_restart(self):
        self.crash_and_poll(101.0)
        self.crash_and_poll(101.5)
        self.child.stop()
        self.child.poll(104.0)
        self.assertEqual(self.factory.call_count, 2)

    def test_failed_spawn_can_retry_but_obeys_backoff(self):
        self.factory.side_effect = OSError("cannot spawn")
        self.crash_and_poll(101.0)
        self.child.poll(102.0)
        self.assertEqual(self.factory.call_count, 2)
        self.child.poll(103.0)
        self.assertEqual(self.factory.call_count, 3)
        self.child.poll(105.0)
        self.assertTrue(self.child._gave_up)

    def test_disabled_restart_does_not_spawn(self):
        self.child.restart = False
        self.crash_and_poll(101.0)
        self.child.poll(105.0)
        self.assertEqual(self.factory.call_count, 1)

    def test_rebuild_failure_is_terminal(self):
        self.child.rebuild.side_effect = RuntimeError("cannot replace queue")
        self.crash_and_poll(101.0)
        self.child.poll(105.0)
        self.assertTrue(self.child._gave_up)
        self.assertEqual(self.factory.call_count, 1)

    def test_unstarted_child_is_not_implicitly_started(self):
        child = ChildProcess("unstarted", Mock())
        child.poll(101.0)
        self.assertEqual(self.factory.call_count, 1)

    def test_expired_attempts_leave_room_in_restart_budget(self):
        self.crash_and_poll(101.0)
        self.crash_and_poll(402.0)
        self.assertEqual(self.child._restart_times, [402.0])
        self.assertFalse(self.child._gave_up)
