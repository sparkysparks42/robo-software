# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Headless dance safety and ingress coverage; hardware calls are replaced."""
import unittest
from unittest.mock import MagicMock, patch

import config
from behaviors import dance
from command_catalog import build_catalog_text
from test_injector import parse_fifo_command


class DanceTests(unittest.TestCase):
    def setUp(self):
        self.nav_patch = patch.object(dance, "navigation")
        self.nav = self.nav_patch.start()
        self.addCleanup(self.nav_patch.stop)
        self.nav.abort_requested.return_value = False
        self.head_patch = patch.object(dance.servo, "servoJump")
        self.head = self.head_patch.start()
        self.addCleanup(self.head_patch.stop)
        self.sway_patch = patch.object(dance, "DanceSway")
        self.sway = self.sway_patch.start().return_value
        self.sway.tick.return_value = False
        self.addCleanup(self.sway_patch.stop)
        self.outputs = MagicMock()
        self.outputs.names.return_value = ["laser"]
        self.state = dance.new_dance_state()

    def tick(self, now):
        return dance.run_dance_mode(state=self.state, servokit=None, outputs=self.outputs, now=now)

    def test_catalog_and_fifo_discover_dance(self):
        self.assertIn("robo dance", build_catalog_text())
        self.assertEqual(parse_fifo_command("DANCE"), config.OWW_COMMAND_DANCE)

    def test_stop_latch_prevents_start_and_laser(self):
        self.nav.abort_requested.return_value = True
        self.assertEqual(self.tick(100), config.STATE_IDLE)
        self.nav.spinLeft.assert_not_called()
        self.head.assert_not_called()
        self.outputs.set.assert_not_called()

    def test_randomized_endpoints_alternate_about_original_heading_on_beats(self):
        with patch.object(config, "DANCE_BPM", 120), patch.object(config, "DANCE_FULL_SPIN_PROBABILITY", 0.0), \
                patch.object(dance.random, "uniform", side_effect=[60, 80]) as choose:
            self.assertEqual(self.tick(100), config.STATE_DANCE)
            self.assertEqual(self.sway.tick.call_args.kwargs["target_offset"], 60)
            choose.assert_called_with(config.DANCE_SWING_MIN_DEG, config.DANCE_SWING_MAX_DEG)
            self.sway.tick.return_value = True
            self.tick(100.1)
            self.tick(100.2)
            self.assertIsNone(self.sway.tick.call_args.kwargs["target_offset"])
            self.tick(100.51)
            self.assertEqual(self.sway.tick.call_args.kwargs["target_offset"], -80)

    def test_no_default_duration_limit(self):
        with patch.object(config, "DANCE_DURATION_SEC", 0):
            for i in range(160):
                self.assertEqual(self.tick(100 + i * .25), config.STATE_DANCE)
        self.outputs.set.assert_called_once_with("laser", True)

    def test_optional_duration_limit_and_late_tick_cleanup_laser(self):
        self.tick(100)
        self.assertEqual(self.tick(100.6), config.STATE_IDLE)
        self.outputs.set.assert_called_with("laser", False)
        self.nav.allStop.assert_called_with(brake=True)
        self.state = dance.new_dance_state()
        with patch.object(config, "DANCE_DURATION_SEC", 1):
            for i in range(4):
                self.assertEqual(self.tick(100 + i * .25), config.STATE_DANCE)
            self.assertEqual(self.tick(101), config.STATE_IDLE)

    def test_cancellation_after_start_cleans_up(self):
        self.tick(100)
        self.nav.abort_requested.return_value = True
        self.assertEqual(self.tick(100.02), config.STATE_IDLE)
        self.outputs.set.assert_called_with("laser", False)
        self.nav.allStop.assert_called_with(brake=True)

    def test_servo_exception_retains_cleanup_ownership(self):
        self.head.side_effect = RuntimeError("servo failed")
        with self.assertRaises(RuntimeError):
            self.tick(100)
        dance.stop_dance(self.state, self.outputs)
        self.outputs.set.assert_called_with("laser", False)
        self.assertFalse(self.state["active"])

    def test_head_targets_stay_inside_autonomous_limits(self):
        for i in range(30):
            self.tick(100 + i * .1)
        pans = [c.args[2] for c in self.head.call_args_list if c.args[1] == config.SERVO_PAN]
        tilts = [c.args[2] for c in self.head.call_args_list if c.args[1] == config.SERVO_TILT]
        self.assertGreater(max(pans), min(pans))
        self.assertGreater(max(tilts), min(tilts))
        self.assertTrue(all(config.CAM_PAN_MIN_DEG <= x <= config.CAM_PAN_MAX_DEG for x in pans))
        self.assertTrue(all(config.CAM_TILT_MIN_DEG <= x <= config.AUTONOMOUS_TILT_MAX_DEG for x in tilts))
