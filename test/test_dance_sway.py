# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import unittest
from unittest.mock import MagicMock, patch

import config
from navigation import dance_sway


class DanceSwayTests(unittest.TestCase):
    def setUp(self):
        self.nav_patch = patch.object(dance_sway, "navigation")
        self.nav = self.nav_patch.start()
        self.nav.abort_requested.return_value = False
        self.addCleanup(self.nav_patch.stop)
        self.clock_patch = patch.object(dance_sway, "monotonic")
        self.clock = self.clock_patch.start()
        self.addCleanup(self.clock_patch.stop)
        self.hub = MagicMock()
        self.sway = dance_sway.DanceSway()

    def tick(self, heading, now=100, target=None, epoch=1, ts=None):
        self.clock.return_value = now
        self.hub.latest_imu.return_value = {
            "heading_deg_total": heading, "heading_epoch": epoch, "ts": now if ts is None else ts,
        }
        return self.sway.tick(self.hub, now, target_offset=target)

    def test_large_swing_crosses_center_to_the_opposite_endpoint(self):
        self.assertFalse(self.tick(300, target=60))
        self.nav.spinLeft.assert_called_with(config.DANCE_SPIN_SPEED, ttl_sec=config.DANCE_MOTION_TTL_SEC)
        self.assertFalse(self.tick(320, now=100.3))  # keep turning beyond one music beat
        self.assertTrue(self.tick(359, now=102))
        self.nav.allStop.assert_called_with(brake=True)
        self.assertFalse(self.tick(359, now=102.5, target=-85))
        self.nav.spinRight.assert_called_with(config.DANCE_SPIN_SPEED, ttl_sec=config.DANCE_MOTION_TTL_SEC)
        self.assertFalse(self.tick(300, now=104))  # center is not the right endpoint
        self.assertTrue(self.tick(216, now=106))

    def test_motor_request_keeps_turn_torque_until_endpoint(self):
        # Preserve the controller's launch ramp instead of reissuing lower duties.
        with patch.object(config, "DANCE_SPIN_SPEED", 1.0):
            self.assertFalse(self.tick(300, target=60))
            self.assertFalse(self.tick(350, now=101))
            self.nav.spinLeft.assert_called_with(1.0, ttl_sec=config.DANCE_MOTION_TTL_SEC)
            self.assertTrue(self.tick(358, now=101.1))
            self.nav.allStop.assert_called_with(brake=True)

    def test_stale_or_invalid_imu_holds_position(self):
        """No usable heading: brake and wait (False), never turn on a guess."""
        for kwargs in ({"ts": 99}, {"heading": float("nan")}):
            self.nav.reset_mock()
            self.sway = dance_sway.DanceSway()
            self.tick(300, target=90)
            self.nav.reset_mock()
            self.assertFalse(self.tick(**{"heading": 300, "now": 100.1, **kwargs}))
            self.nav.allStop.assert_called_with(brake=True)
            self.nav.spinLeft.assert_not_called()

    def test_heading_reset_ends_the_leg_and_rebases(self):
        self.tick(300, target=90)
        self.assertTrue(self.tick(5, now=100.1, epoch=2))
        self.nav.allStop.assert_called_with(brake=True)
        self.assertIsNone(self.sway.target)
        self.assertEqual(self.sway.origin, 5)

    def test_overshoot_counts_as_reached(self):
        """Past the endpoint is reached (brake, new swing next beat), not an abort."""
        self.tick(300, target=90)
        self.assertTrue(self.tick(400, now=100.1))
        self.nav.allStop.assert_called_with(brake=True)
        self.assertIsNone(self.sway.target)

    def test_new_sample_published_after_behavior_tick_is_fresh(self):
        self.hub.latest_imu.return_value = {"heading_deg_total": 300, "heading_epoch": 1, "ts": 100.01}
        self.clock.return_value = 100.02
        self.assertFalse(self.sway.tick(self.hub, 100, target_offset=60))
        self.nav.spinLeft.assert_called_once()

    def test_stall_has_bounded_leg_timeout(self):
        """A leg that never arrives stops after DANCE_SWING_TIMEOUT_SEC and gives up its target."""
        self.tick(300, target=90)
        self.nav.reset_mock()
        self.assertTrue(self.tick(300, now=100 + config.DANCE_SWING_TIMEOUT_SEC + .1))
        self.nav.allStop.assert_called_with(brake=True)
        self.nav.spinLeft.assert_not_called()
        self.assertIsNone(self.sway.target)

    def test_cancellation_does_not_start_or_resume_turn(self):
        self.nav.abort_requested.return_value = True
        self.assertTrue(self.tick(300, target=90))
        self.nav.allStop.assert_called_with(brake=True)
        self.nav.spinLeft.assert_not_called()
        self.nav.spinRight.assert_not_called()

    def test_targets_outside_configured_envelope_are_rejected(self):
        """A full spin plus the largest swing is the most a leg may ask for."""
        limit = 360.0 + config.DANCE_SWING_MAX_DEG
        for target in (limit + 1, -(limit + 1), float("nan")):
            self.sway = dance_sway.DanceSway()
            with self.assertRaises(ValueError):
                self.tick(300, target=target)
        self.nav.spinLeft.assert_not_called()
        self.nav.spinRight.assert_not_called()
        self.sway = dance_sway.DanceSway()
        self.assertFalse(self.tick(300, target=limit))
        self.nav.spinLeft.assert_called_once()
