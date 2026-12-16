# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Operator-stop abort latch. Needs the robot's deps (navigation -> gpiozero).

Pins the 2026-08-03 fix for a DANGEROUS defect: `robo stop` pressed during a corner escape did not
stop the robot. `robo stop` was only ever observed at the top of a behavior's tick in robotmain's
main loop, and the escape sequence blocks that loop for its whole duration (37 s measured against
the five-stage ladder this replaced). The token sat in the queue while robo kept manoeuvring.

The fix has two halves and both are pinned here: the FIFO reader thread stops the motors
immediately (it is never blocked by a behavior), and a latch lets any long blocking sequence unwind
instead of issuing its next leg.
"""

import unittest
from unittest.mock import patch

import navigation
from navigation.runtime import init_escape_state


class AbortLatchTest(unittest.TestCase):
    def setUp(self):
        from navigation.controller import NavigationController

        controller_patch = patch("navigation._controller", NavigationController())
        controller_patch.start()
        self.addCleanup(controller_patch.stop)
        navigation.clear_abort()

    def tearDown(self):
        navigation.clear_abort()

    def test_latch_is_down_by_default(self):
        self.assertFalse(navigation.abort_requested())

    def test_request_abort_raises_the_latch(self):
        navigation.request_abort("test")
        self.assertTrue(navigation.abort_requested())

    def test_clear_abort_drops_it(self):
        """robotmain clears it once the stop reaches the main loop; without that the NEXT escape
        would abort the instant it started."""
        navigation.request_abort("test")
        navigation.clear_abort()
        self.assertFalse(navigation.abort_requested())

    def test_latch_is_idempotent(self):
        navigation.request_abort("test")
        navigation.request_abort("test")
        self.assertTrue(navigation.abort_requested())
        navigation.clear_abort()
        self.assertFalse(navigation.abort_requested())


class EscapeAbortPlumbingTest(unittest.TestCase):
    def setUp(self):
        from navigation.controller import NavigationController

        controller_patch = patch("navigation._controller", NavigationController())
        controller_patch.start()
        self.addCleanup(controller_patch.stop)
        navigation.clear_abort()

    def tearDown(self):
        navigation.clear_abort()

    def test_escape_abort_helper_reports_and_stops(self):
        from navigation.escape import _aborted

        self.assertFalse(_aborted("test", "nowhere"))
        navigation.request_abort("test")
        self.assertTrue(_aborted("test", "somewhere"))

    def test_aborted_state_is_initialised(self):
        state = init_escape_state({})
        self.assertFalse(state["escape_aborted"])


class _StubMotorDriver:
    """Stands in for the GPIO driver so no test ever claims a pin the service is holding."""

    def __init__(self):
        self.stopped = False

    def stop(self, brake: bool = False):
        self.stopped = True

    def set_motor(self, motor_id, signed_speed):
        pass

    def drive(self, left, right):
        pass


class StopResultSemanticsTest(unittest.TestCase):
    """⚠️ The trap: a stop completes the in-flight primitive with ok=True, status='stopped'.

    So an aborted leg is indistinguishable from a successful one by its result alone -- callers MUST
    ask navigation.abort_requested() explicitly. This test pins the controller behaviour that makes
    that true, so nobody later "simplifies" the escape ladder into checking result.ok instead.
    """

    def test_stop_completes_the_active_command_as_ok(self):
        from navigation.controller import MotionCommand, NavigationController

        controller = NavigationController()
        # Inject a stub driver. _force_stop_motors would otherwise lazily build the real one and
        # claim motor GPIO, which robot.service already owns -- 'GPIO busy', and per AGENTS.md rule
        # 7 a unit test must never contend with the running service for hardware.
        controller._motor_driver = _StubMotorDriver()
        active = MotionCommand(command_id=1, kind="drive_distance", params={"inches": 10.0}, blocking=False)
        controller._active_command = active
        stop = MotionCommand(command_id=2, kind="stop", params={}, blocking=False)
        controller._activate_command(stop)

        self.assertTrue(controller._motor_driver.stopped, "the motors must actually be commanded off")

        self.assertIsNotNone(active.result)
        assert active.result is not None
        self.assertTrue(active.result.ok, "a stopped primitive still reports ok=True")
        self.assertEqual(active.result.status, "stopped")
        self.assertTrue(active.done.is_set(), "the blocking caller must be released")
        self.assertIsNone(controller._active_command)


if __name__ == "__main__":
    unittest.main()
