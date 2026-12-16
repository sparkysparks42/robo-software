# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""STOP during Explore's blocking camera work must prevent subsequent actions."""

import unittest
from threading import Event
from unittest.mock import Mock, patch

from behaviors import localize
from config import STATE_IDLE
from drivers import servo
from mapping import sweep
from robot_cancellation import wait_cancelled
from test.test_explore import _call, _make_worker
from vision.vision_proc import MODE_APRILTAG


class TestSweepCancellation(unittest.TestCase):
    def setUp(self):
        self.stopped = Event()
        p = patch('navigation.abort_requested', side_effect=self.stopped.is_set)
        p.start()
        self.addCleanup(p.stop)
        p = patch('behaviors.localize.PLACE_RECOG_ENABLE', False)  # the tag sweep's own cancellation
        p.start()
        self.addCleanup(p.stop)

    def test_long_wait_exits_on_first_cancelled_slice(self):
        sleeps = []

        def stop(seconds):
            sleeps.append(seconds)
            self.stopped.set()

        self.assertTrue(wait_cancelled(10, self.stopped.is_set, stop))
        self.assertEqual(sleeps, [0.05])

    def test_smooth_servo_stops_between_steps(self):
        driver = Mock()
        with patch.dict(servo._last_command, {999: {'angle': 90, 'at': 0}}), \
             patch.dict(servo._last_requested), \
             patch('drivers.servo.sleep', side_effect=lambda _: self.stopped.set()):
            servo.servoMove(driver, 999, 130, cancelled=self.stopped.is_set)
        driver.move_servo_position.assert_called_once_with(999, 91)

    def test_live_sweep_cancelled_during_settle_does_not_pan_or_sample(self):
        with patch('mapping.sweep.servoMove') as move, \
             patch('mapping.sweep.sleep', side_effect=lambda _: self.stopped.set()), \
             patch('mapping.sweep._fresh_hub_distance_array') as sample:
            self.assertEqual(sweep.run_live_sweep(Mock(), Mock(), 1), [])
        self.assertEqual(move.call_count, 1)  # initial tilt only
        sample.assert_not_called()

    def test_live_sweep_cancelled_in_frame_wait_does_not_recenter(self):
        hub = Mock()
        hub.refresh_distance_array_now.return_value = None
        hub.latest_distance_array_age_sec.return_value = None
        with patch('mapping.sweep.servoMove') as move, \
             patch('drivers.sensor_freshness.sleep', side_effect=lambda _: self.stopped.set()):
            points = sweep.run_live_sweep(Mock(), hub, 1, settle_sec=0)
        self.assertEqual(points, [])
        self.assertEqual(move.call_count, 2)  # tilt and first pan, no next pan/home
        hub.refresh_distance_array_now.assert_called_once()

    def test_localize_cancelled_during_settle_does_not_sample_spin_or_recenter(self):
        # 2026-09-22: latest_mode() must already report MODE_APRILTAG -- a bare Mock()'s
        # auto-generated return value never equals it, so pan_sweep_for_fix's own
        # mode-switch-readiness wait would consume the first (mocked) sleep() itself and cancel
        # before the servoJump under test here ever happens, which is not what this test means to
        # exercise (settle-phase cancellation, after the first pan move).
        vision_proxy = Mock()
        vision_proxy.latest_mode.return_value = MODE_APRILTAG
        with patch('behaviors.localize.servoJump') as move, \
             patch('behaviors.localize.sleep', side_effect=lambda _: self.stopped.set()), \
             patch('behaviors.localize.try_pose_fix_from_visible_tags') as fix, \
             patch('navigation.robotSpin') as spin:
            self.assertFalse(localize.localize_before_roaming(Mock(), vision_proxy, Mock(), 1))
        move.assert_called_once()
        fix.assert_not_called()
        spin.assert_not_called()

    def test_fresh_tag_wait_exits_before_polling_again(self):
        vision = Mock()
        vision.latest_tags_age_sec.return_value = 100
        with patch('behaviors.localize.monotonic', return_value=1), \
             patch('behaviors.localize.sleep', side_effect=lambda _: self.stopped.set()):
            self.assertFalse(localize.wait_for_fresh_tags(vision, 1))
        vision.latest_tags_age_sec.assert_called_once()

    def test_explore_cancelled_localization_never_starts_bootstrap(self):
        def cancel(*args, **kwargs):
            self.stopped.set()
            return False

        with patch('behaviors.explore.localize_before_roaming', side_effect=cancel), \
             patch('behaviors.explore._bootstrap_grid_sweep') as bootstrap, \
             patch('behaviors.explore.speak_status') as speak:
            result = _call(_make_worker(), explore_state={'fresh': True, 'localize_done': False})
        self.assertEqual(result, STATE_IDLE)
        bootstrap.assert_not_called()
        speak.assert_not_called()

    def test_explore_cancelled_bootstrap_skips_followup_wait_and_speech(self):
        def cancel(*args):
            self.stopped.set()
            return 0

        with patch('behaviors.explore.localize_before_roaming', return_value=False), \
             patch('behaviors.explore._bootstrap_grid_sweep', side_effect=cancel), \
             patch('behaviors.explore._wait_for_bootstrap_grid_to_land') as wait, \
             patch('behaviors.explore.speak_status') as speak:
            result = _call(_make_worker(), explore_state={'fresh': True, 'localize_done': False})
        self.assertEqual(result, STATE_IDLE)
        wait.assert_not_called()
        speak.assert_not_called()


class TestSweepOnStep(unittest.TestCase):
    def test_on_step_sees_every_pan_step_after_it_settles(self):
        seen = []
        hub = Mock()
        with patch('navigation.abort_requested', return_value=False), \
             patch('mapping.sweep.servoMove'), \
             patch('mapping.sweep.sleep'), \
             patch('mapping.sweep._fresh_hub_distance_array', return_value=None):
            sweep.run_live_sweep(Mock(), hub, 1, pan_start=60, pan_end=120, pan_step=15, settle_sec=0,
                                 on_step=lambda pan, ts: seen.append(pan))
        self.assertEqual(seen, [60, 75, 90, 105, 120])
