# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""STOP must preempt blocked motion without help from robotmain or real hardware."""

import unittest
from queue import Queue
from threading import Event, Thread
from unittest.mock import patch

from config import OWW_COMMAND_SCAN, OWW_COMMAND_STOP
from navigation.controller import MotionCommand, NavigationController
from procs.wakeword import bridge_into
from robot_commands import OperatorCommandQueue
from test_injector import parse_fifo_command


class StubMotor:
    def __init__(self):
        self.stopped = Event()
        self.drive_calls = []

    def stop(self, brake=False):
        self.stopped.set()

    def drive(self, left, right):
        self.drive_calls.append((left, right))


class TestCommandIngress(unittest.TestCase):
    def setUp(self):
        self.controller = NavigationController()
        self.commands = OperatorCommandQueue(self.controller.request_abort, self.controller.clear_abort)

    def test_voice_bridge_cancels_before_main_loop_consumes_stop(self):
        remote = Queue()
        remote.put(OWW_COMMAND_SCAN)
        remote.put(OWW_COMMAND_STOP)
        remote.put(None)
        bridge_into(lambda: remote, self.commands)
        self.assertTrue(self.controller.abort_requested())
        self.assertEqual(self.commands.get_nowait(), OWW_COMMAND_STOP)
        self.assertTrue(self.commands.empty())  # earlier action was discarded

    def test_fifo_and_direct_audio_use_the_same_cancellation_hook(self):
        for command in (parse_fifo_command("STOP"), OWW_COMMAND_STOP):
            with self.subTest(command=command):
                self.commands.put(command)
                self.assertTrue(self.controller.abort_requested())
                self.commands.get_nowait()
                self.commands.acknowledge_stop()
                self.assertFalse(self.controller.abort_requested())

    def test_consuming_older_stop_cannot_clear_a_newer_stop(self):
        self.commands.put(OWW_COMMAND_STOP)
        self.commands.get_nowait()
        self.commands.put(OWW_COMMAND_STOP)
        self.commands.acknowledge_stop()
        self.assertTrue(self.controller.abort_requested())
        self.commands.get_nowait()
        self.commands.acknowledge_stop()
        self.assertFalse(self.controller.abort_requested())

    def test_command_after_stop_is_retained_for_explicit_next_request(self):
        self.commands.put(OWW_COMMAND_SCAN)
        self.commands.put(OWW_COMMAND_STOP)
        self.commands.put(OWW_COMMAND_SCAN)
        self.assertEqual(self.commands.get_nowait(), OWW_COMMAND_STOP)
        self.assertEqual(self.commands.get_nowait(), OWW_COMMAND_SCAN)
        self.commands.task_done()
        self.commands.task_done()
        self.assertEqual(self.commands.unfinished_tasks, 0)


class TestControllerCancellation(unittest.TestCase):
    def setUp(self):
        self.controller = NavigationController()
        self.motor = StubMotor()
        self.controller._motor_driver = self.motor

    def test_abort_discards_queued_primitives_and_releases_every_waiter(self):
        commands = [MotionCommand(i, kind, {}, blocking=True) for i, kind in enumerate(
            ("spin", "drive_distance", "arc_distance", "drive_velocity", "test_motor"), start=1
        )]
        for command in commands:
            self.controller._command_queue.put(command)
        self.controller.request_abort("test")
        self.assertTrue(self.controller._command_queue.empty())
        for command in commands:
            self.assertTrue(command.done.is_set())
            self.assertFalse(command.result.ok)
            self.assertEqual(command.result.reason, "operator-stop")

    def test_followup_legs_are_refused_while_abort_is_latched(self):
        self.controller.request_abort()
        self.controller._service_abort()
        for kind in ("spin", "drive_distance", "arc_distance", "drive_velocity", "arc", "test_motor"):
            with self.subTest(kind=kind):
                result = self.controller._submit(kind, {}, blocking=True)
                self.assertFalse(result.ok)
                self.assertEqual(result.status, "canceled")
        self.assertTrue(self.controller._command_queue.empty())

    def test_acknowledgment_before_motor_tick_does_not_lose_stop(self):
        active = MotionCommand(1, "spin", {"deg": 720.0})
        self.controller._active_command = active
        self.controller.request_abort()
        self.controller.clear_abort()
        self.assertFalse(self.controller.submit_velocity(0.5, 0.5).ok)
        self.controller._drain_command_queue()
        self.assertTrue(active.done.is_set())
        self.assertFalse(active.result.ok)
        self.assertIsNone(self.controller._active_command)
        self.assertTrue(self.motor.stopped.is_set())
        self.assertTrue(self.controller.submit_velocity(0.5, 0.5).ok)

    def test_command_already_popped_before_stop_cannot_start_after_acknowledgment(self):
        self.controller.submit_velocity(0.5, 0.5)
        stale = self.controller._command_queue.get_nowait()
        self.controller.request_abort()
        self.controller._service_abort()
        self.controller.clear_abort()
        self.controller._activate_command(stale)
        self.assertTrue(stale.done.is_set())
        self.assertFalse(stale.result.ok)
        self.assertIsNone(self.controller._active_command)

    def test_cancel_preserves_stop_ramp_and_repeated_stops_do_not_restart_it(self):
        active = MotionCommand(1, "drive_distance", {"inches": 1000.0})
        self.controller._active_command = active
        self.controller._applied_drive = {"left": 0.8, "right": 0.4}
        with patch("navigation.controller.JERK_LIMITER_ENABLE", True):
            self.controller.request_abort()
            self.controller._service_abort()
            deadline = self.controller._stop_ramp_deadline_ts
            self.assertTrue(self.controller._stop_ramp_active)
            self.assertTrue(active.done.is_set())
            self.assertFalse(active.result.ok)
            self.assertFalse(self.motor.stopped.is_set())
            self.controller.request_abort()
            self.controller._service_abort()
            self.assertEqual(self.controller._stop_ramp_deadline_ts, deadline)
        with patch.object(self.controller, "_detect_hazard_for_stop_ramp", return_value=None):
            self.controller._service_stop_ramp(deadline + 0.1, None, None)
        self.assertTrue(self.motor.stopped.is_set())

    def test_stop_wakes_motor_loop_and_interrupts_blocked_primitive_without_main_loop(self):
        for kind in ("spin", "drive_distance", "arc_distance"):
            with self.subTest(kind=kind):
                controller = NavigationController()
                motor = StubMotor()
                controller._motor_driver = motor
                controller._loop_sleep_sec = 10.0  # STOP must wake it, not wait this long
                entered = Event()
                returned = Event()
                results = []

                def moving_tick(*_args):
                    controller._write_drive_state(0.8, 0.8)
                    entered.set()

                def blocked_behavior():
                    results.append(controller._submit(kind, {}, blocking=True))
                    # Simulate a caller that ignores cancellation and attempts another leg.
                    results.append(controller._submit("spin", {}, blocking=True))
                    returned.set()

                commands = OperatorCommandQueue(controller.request_abort, controller.clear_abort)
                with patch.object(controller, "_handle_" + kind, side_effect=moving_tick), \
                        patch("navigation.controller.JERK_LIMITER_ENABLE", False):
                    behavior = Thread(target=blocked_behavior, daemon=True)
                    behavior.start()
                    # Wait on queue arrival rather than arbitrary sleep before starting motor loop.
                    queued = controller._command_queue.get(timeout=1.0)
                    controller._command_queue.put(queued)
                    controller.start()
                    try:
                        self.assertTrue(entered.wait(1.0), "primitive never became active")
                        commands.put(OWW_COMMAND_STOP)
                        self.assertTrue(returned.wait(1.0), "STOP waited for motion completion")
                        self.assertTrue(motor.stopped.is_set())
                        self.assertTrue(all(not result.ok for result in results))
                        self.assertIsNone(controller._active_command)
                        self.assertEqual(commands.get_nowait(), OWW_COMMAND_STOP)
                    finally:
                        controller.stop()
                        behavior.join(timeout=1.0)


if __name__ == "__main__":
    unittest.main()
