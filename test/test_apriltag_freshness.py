# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Freshness gating for the apriltag approach/follow steering decision (2026-08-09).

Importing `navigation` is safe here (see test_escape_trigger.py's note): NavigationController.__init__
only sets `_motor_driver = None`, and the driver is built in start(), which this test never calls.

WHY THIS EXISTS
----------------
Hardware evidence, 2026-08-09: with the vision process (stage 4) driving apriltag detection, the
main loop free-runs far faster than the vision process publishes (nothing blocks it during active
approach, unlike the search sub-modes). Journal capture showed `followAprilTag` re-evaluating and
re-issuing a steering decision against the IDENTICAL stale tag reading ~8-9 times before a genuinely
new one arrived -- diameter jumped 151->217 (44%) between two consecutive FRESH readings while the
robot held a constant "far away, full speed" assessment the whole time in between. That is the
mechanism behind an observed real overshoot.

The fix restores the old synchronous design's invariant -- exactly one steering decision per fresh
detection -- by comparing `vision_proxy.latest_meta_ts()` across calls and skipping `followAprilTag()`
when nothing has changed. These tests pin that gate, and the two things it must NOT touch:
`apply_shared_proximity_safety()` must still run every call regardless of freshness (removing that
would be a real safety regression), and the legacy in-process path (vision_proxy=None) must never be
gated at all, since it already captures a fresh frame on every call.
"""

from __future__ import annotations

import unittest
from unittest.mock import patch

from behaviors.apriltag import run_apriltag_mode
from config import STATE_APRIL_TAG


class FakeVisionProxy:
    """Just enough VisionProxy surface for run_apriltag_mode's vision_proxy path."""

    def __init__(self, tags, ts):
        self._tags = tags
        self._ts = ts
        self.modes_set = []

    def set_mode(self, mode):
        self.modes_set.append(mode)

    def latest_tags(self):
        return self._tags

    def latest_meta_ts(self):
        return self._ts


def _fake_tag(tag_id=1):
    return {
        "tag_id": tag_id,
        "tag_family": "tag36h11",
        "center": [320.0, 240.0],
        "corners": [[300.0, 220.0], [340.0, 220.0], [340.0, 260.0], [300.0, 260.0]],
        "decision_margin": 50.0,
        "hamming": 0,
    }


def _call_kwargs(vision_proxy, search_mode="approach", last_tags_ts=0.0):
    """Every kwarg run_apriltag_mode requires, beyond what a given test overrides.

    None/Mock() is fine for everything downstream that this test patches out (mapper, imuReader,
    etc. are only ever passed through to apply_shared_proximity_safety / the patrol,
    both mocked below) or that the vision_proxy path never touches (picam, at_detector).
    """
    return dict(
        picam=None,
        at_detector=None,
        sensorHub=None,
        encoderTracker=None,
        mapper=None,
        imuReader=None,
        imu_age=None,
        metrics=None,
        servokit=None,
        telemetry=None,
        tof_state={},
        verbalCommand=0,
        headless_test=True,
        search_mode=search_mode,
        spin_accum_deg=0.0,
        stuck_state={},
        servo_pan_channel=0,
        proximity_left_forward_cm=0.0,
        proximity_left_lateral_cm=0.0,
        proximity_right_forward_cm=0.0,
        proximity_right_lateral_cm=0.0,
        proximity_sensor_pitch_down_deg=0.0,
        publish_tof_telemetry_fn=lambda *a, **k: None,
        vision_proxy=vision_proxy,
        last_tags_ts=last_tags_ts,
    )


@patch("behaviors.apriltag.require_mode_hardware", return_value=True)
@patch("behaviors.apriltag.apply_shared_proximity_safety")
@patch("behaviors.apriltag.navigation.allStop")
@patch("behaviors.apriltag.followAprilTag", return_value=False)
class TestApriltagBrakeOnApproachTransition(unittest.TestCase):
    """2026-08-09: a tag can be spotted mid-roam, where the shared scan-drive behavior may already
    have the chassis accelerating. Switching straight into followAprilTag()'s slower commanded
    speed doesn't cancel that momentum -- observed on hardware covering 4.58in in one report
    interval and losing the tag. A brake at the search->approach transition kills it first."""

    def test_brakes_exactly_once_on_search_to_approach_transition(
        self, mock_follow, mock_allstop, mock_safety, mock_hw
    ):
        proxy = FakeVisionProxy(tags=[_fake_tag()], ts=100.0)
        kwargs = _call_kwargs(proxy, search_mode="scan", last_tags_ts=0.0)

        run_apriltag_mode(**kwargs)

        mock_allstop.assert_called_once_with(brake=True)

    def test_does_not_re_brake_on_subsequent_approach_iterations(
        self, mock_follow, mock_allstop, mock_safety, mock_hw
    ):
        """Braking every iteration while already approaching would fight the graduated speed ramp
        followAprilTag() is trying to run -- must fire exactly once, at the transition."""
        proxy = FakeVisionProxy(tags=[_fake_tag()], ts=100.0)
        search_mode = "scan"
        last_ts = 0.0
        for i in range(3):
            proxy._ts = 100.0 + i
            kwargs = _call_kwargs(proxy, search_mode=search_mode, last_tags_ts=last_ts)
            _, search_mode, _, last_ts = run_apriltag_mode(**kwargs)

        mock_allstop.assert_called_once_with(brake=True)

    def test_no_brake_when_already_approaching(self, mock_follow, mock_allstop, mock_safety, mock_hw):
        # search_mode is already "approach" (not a transition) with a genuinely FRESH reading
        # (last_tags_ts != proxy's ts), isolating this from the freshness gate's own skip-logic.
        proxy = FakeVisionProxy(tags=[_fake_tag()], ts=100.0)
        kwargs = _call_kwargs(proxy, search_mode="approach", last_tags_ts=50.0)

        run_apriltag_mode(**kwargs)

        mock_follow.assert_called_once()
        mock_allstop.assert_not_called()


@patch("behaviors.apriltag.require_mode_hardware", return_value=True)
@patch("behaviors.apriltag.apply_shared_proximity_safety")
@patch("behaviors.apriltag.followAprilTag", return_value=False)
class TestApriltagFreshnessGate(unittest.TestCase):
    def test_same_ts_does_not_reissue_steering(self, mock_follow, mock_safety, mock_hw):
        proxy = FakeVisionProxy(tags=[_fake_tag()], ts=100.0)
        kwargs = _call_kwargs(proxy, last_tags_ts=100.0)

        next_state, search_mode, spin_deg, last_ts = run_apriltag_mode(**kwargs)

        mock_follow.assert_not_called()
        self.assertEqual(last_ts, 100.0)
        self.assertEqual(next_state, STATE_APRIL_TAG)

    def test_new_ts_reissues_steering_exactly_once(self, mock_follow, mock_safety, mock_hw):
        proxy = FakeVisionProxy(tags=[_fake_tag()], ts=101.0)
        kwargs = _call_kwargs(proxy, last_tags_ts=100.0)

        _, _, _, last_ts = run_apriltag_mode(**kwargs)

        mock_follow.assert_called_once()
        self.assertEqual(last_ts, 101.0)

    def test_three_calls_same_stale_reading_only_steers_once(self, mock_follow, mock_safety, mock_hw):
        """Reproduces the hardware observation directly: several main-loop iterations against the
        same published sample must collapse to ONE steering decision, not N."""
        proxy = FakeVisionProxy(tags=[_fake_tag()], ts=100.0)
        last_ts = 0.0
        for _ in range(3):
            kwargs = _call_kwargs(proxy, last_tags_ts=last_ts)
            _, _, _, last_ts = run_apriltag_mode(**kwargs)

        mock_follow.assert_called_once()

    def test_safety_check_runs_every_call_regardless_of_freshness(self, mock_follow, mock_safety, mock_hw):
        """The one thing the freshness gate must NEVER touch: removing this would be a real
        regression in hazard-check frequency, not just a wasted-cycles cleanup."""
        proxy = FakeVisionProxy(tags=[_fake_tag()], ts=100.0)
        last_ts = 0.0
        for _ in range(3):
            kwargs = _call_kwargs(proxy, last_tags_ts=last_ts)
            _, _, _, last_ts = run_apriltag_mode(**kwargs)

        self.assertEqual(mock_safety.call_count, 3)

    def test_legacy_path_is_never_gated(self, mock_follow, mock_safety, mock_hw):
        """vision_proxy=None (in-process path) always captures a fresh frame per call, so it must
        steer on every single call -- this fix must not accidentally throttle it too."""
        with patch("behaviors.apriltag.capture_image_bundle") as mock_capture, patch(
            "behaviors.apriltag.apriltag.Find", return_value=[_fake_tag()]
        ), patch("behaviors.apriltag.apriltag.Overlay", return_value=None):
            mock_capture.return_value.gray = None
            mock_capture.return_value.rgb.copy.return_value = None

            for _ in range(3):
                kwargs = _call_kwargs(vision_proxy=None)
                run_apriltag_mode(**kwargs)

        self.assertEqual(mock_follow.call_count, 3)


if __name__ == "__main__":
    unittest.main()
