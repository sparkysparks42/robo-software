# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Workstream B: behaviors/relocalize.py's repurposed run_relocalize -- a real position fix
against any already-known (persistently mapped) tag, refusing cleanly rather than guessing, and
(2026-09-09) approaching a too-far known tag before giving up on it.

2026-09-15: run_relocalize switched from calling try_pose_fix_from_visible_tags directly (a
single sample at whatever direction the camera already happened to face) to
localize_before_roaming (its pan-sweep-plus-chassis-rotation search wrapper -- operator finding:
relocalize is run specifically when the robot's current facing/pose is NOT trusted, so requiring
the destination tag to already be dead ahead defeated a lot of the point). Since none of the fake
vision proxies below are pan-angle-aware (latest_tags() returns the same thing regardless of
where servoJump was last told to point), a fix that used to succeed/fail on the single direct
call still succeeds/fails identically on the sweep's FIRST position -- these tests still exercise
the exact same _sample_tag_observation/_approach_known_tag/_reacquire_tag logic they always did.
The one real behavior change: a fake that never produces a usable sample now also drives the
sweep through all its positions plus the bounded chassis-rotation fallback (LOCALIZE_CHASSIS_
MAX_SPINS real navigation.robotSpin calls, harmless/cheap with sleep mocked) before refusing --
servoJump/navigation.robotSpin/navigation.abort_requested are now module-level-mocked with safe
defaults (same values several tests here already used individually) so that fallback doesn't hit
real hardware code on the servokit=object() sentinel.

Pattern follows test_mark_tag.py's _FakeVisionProxy/_make_worker() style: real SimpleMapper +
MappingWorker (proximity kwargs stubbed to simple floats), no hardware mocking needed since
SimpleMapper is pure numpy/opencv. servokit/servo_pan_channel are passed as plain sentinels.
"""

import math
import unittest
from contextlib import nullcontext as _nullcontext
from types import SimpleNamespace
from unittest.mock import patch

from behaviors.relocalize import run_relocalize
from mapping.map2d import SimpleMapper
from mapping.runtime import MappingWorker
from mapping.tag_map import (
    camera_to_robot_observation,
    robot_pose_from_tag_observation,
    robot_theta_from_tag_heading,
)

# try_pose_fix_from_visible_tags (and everything it calls -- _sample_tag_observation,
# _approach_known_tag, _reacquire_tag) is the thing under test here, so it can't be mocked out
# the way test_localize.py mocks it -- but its real `sleep()` calls (RELOC_FIX_SAMPLE_INTERVAL_SEC
# per sample, LOCALIZE_PAN_SETTLE_SEC per reacquire pan step, and now per sweep position too) can
# be. Found 2026-09-11: this file had no sleep patch at all and was the largest single
# contributor to the full suite's runtime -- a single "gives up approaching" test alone chains
# RELOC_FIX_APPROACH_MAX_ROUNDS rounds of real sampling/reacquire sleeps. behaviors.relocalize's
# own sleep(0.1) is separate and also patched.
#
# servoJump/robotSpin/abort_requested added 2026-09-15 alongside the localize_before_roaming
# switch above -- every test now goes through at least one real pan-sweep position (its own
# servoJump call), and a fake that never produces a usable sample also reaches the
# chassis-rotation fallback (robotSpin). Safe defaults matching what individual tests below
# already patched by hand for the approach path; a test that cares about a specific call/return
# still layers its own `with patch(...)` on top, which overrides these cleanly for its duration.
_module_patchers = [
    patch("behaviors.localize.sleep"),
    patch("behaviors.relocalize.sleep"),
    patch("behaviors.localize.servoJump"),
    patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")),
    patch("navigation.abort_requested", return_value=False),
    # The tag paths only: the place-recognition fallback after a failed tag fix is test_place_flow.py's.
    patch("behaviors.localize.PLACE_RECOG_ENABLE", False),
    patch("behaviors.relocalize.PLACE_RECOG_ENABLE", False),
]


def setUpModule():
    for p in _module_patchers:
        p.start()


def tearDownModule():
    for p in _module_patchers:
        p.stop()


# Camera-script tests below feed LITERAL camera readings (what the vision child publishes: from
# the lens, in the camera's own frame). What the code must do with them goes through the
# calibrated head model (mapping.tag_map.camera_to_robot_observation, 2026-09-24), so the
# expected spin/heading/position are derived through it too -- at the pan the test sets (None =
# CAM_HOME_PAN_DEG, where every post-centering sample is taken).
def _chassis_bearing(cam_range_cm, cam_bearing_deg, pan_deg=None):
    return camera_to_robot_observation(cam_range_cm, cam_bearing_deg, None, pan_deg)[1]


def _expected_theta(known_tag_heading_deg, cam_normal_bearing_deg, pan_deg=None):
    robot_normal = camera_to_robot_observation(1.0, 0.0, cam_normal_bearing_deg, pan_deg)[2]
    return robot_theta_from_tag_heading(known_tag_heading_deg, robot_normal)


def _expected_fix(tag_x, tag_y, theta_deg, cam_range_cm, cam_bearing_deg, pan_deg=None):
    r, b, _ = camera_to_robot_observation(cam_range_cm, cam_bearing_deg, None, pan_deg)
    return robot_pose_from_tag_observation(tag_x, tag_y, theta_deg, r, b)


def _as_camera_sees(tags):
    """Fixture tag dicts describe the PHYSICAL truth: range/bearing/normal from the robot's spin
    centre. Return what the camera -- 12.7cm ahead of centre on the pan head, looking where the
    currently commanded pan actually points it -- would report for them, through the calibrated
    head model (2026-09-24). The code under test converts back with the same pan it reads, so a
    correct pipeline recovers the fixture's truth."""
    import behaviors.localize as localize_mod
    from config import SERVO_PAN
    from mapping.tag_map import robot_to_camera_observation

    pan = localize_mod.last_requested_angle(SERVO_PAN)
    seen = []
    for t in tags:
        t = dict(t)
        if t.get("range_cm") is not None and t.get("bearing_deg") is not None:
            r, b, n = robot_to_camera_observation(
                t["range_cm"], t["bearing_deg"], t.get("normal_bearing_deg"), pan,
            )
            t["range_cm"], t["bearing_deg"] = r, b
            if t.get("normal_bearing_deg") is not None:
                t["normal_bearing_deg"] = n
        seen.append(t)
    return seen


class _FakeVisionProxy:
    """tags_sequence is either one list of tag-dicts (returned on every latest_tags() call) or a
    list of such lists (one per successive call, for tests exercising the sampling loop).

    2026-09-22 fix: `pan_sweep_for_fix` now takes a cheap PEEK pass (`_sample_one_round`, up to
    `RELOC_FIX_SAMPLES` raw reads) at EVERY position of the sweep before ever reaching the real
    fix/heading-solve call chain these scripted list-of-lists sequences below were written
    against -- confirmed via a raw stack trace once the resulting mismatch corrupted a settle
    check. Without accounting for it, that peek pass silently consumes/misaligns the first
    `positions_per_sweep * RELOC_FIX_SAMPLES` entries meant for the real sequence, and every test
    downstream reads garbage. Auto-prepends that many extra copies of the sequence's own FIRST
    entry (already the steady reading `_sample_tag_observation`'s own settle-round logic expects
    repeated at the start of every scripted sequence here) so the peek harmlessly re-discovers
    the same tag at every position, and the ORIGINAL scripted sequence a test wrote begins exactly
    where that test's own real fix logic starts consuming it -- zero changes needed to any
    individual test's fixture data."""

    def __init__(self, tags_sequence):
        self._is_list_of_lists = bool(tags_sequence) and isinstance(tags_sequence[0], list)
        if self._is_list_of_lists:
            from config import MAP_HAZARD_SWEEP_ARC_DEG, MAP_HAZARD_SWEEP_STEP_DEG, RELOC_FIX_SAMPLES
            positions_per_sweep = int(MAP_HAZARD_SWEEP_ARC_DEG / MAP_HAZARD_SWEEP_STEP_DEG) + 1
            peek_reads = positions_per_sweep * RELOC_FIX_SAMPLES
            self._sequence = [tags_sequence[0]] * peek_reads + tags_sequence
        else:
            self._sequence = tags_sequence
        self._call = 0
        self._mode = None

    def is_publishing(self):
        return True

    def set_mode(self, mode):
        # Mirrors the real proxy's mode instantly (no simulated vision-child latency) -- tests
        # care about the sampling/fix logic, not the mode-switch race behaviors.localize now
        # waits out (RELOC_MODE_SWITCH_TIMEOUT_SEC, 2026-09-15).
        self._mode = mode

    def latest_mode(self):
        return self._mode

    def latest_tags_age_sec(self):
        # Always fresh -- no simulated vision-child latency, matching latest_mode()'s own
        # instant-mirror stance above. RELOC_FIX_MAX_TAG_AGE_SEC (2026-09-16) staleness rejection
        # in _sample_tag_observation gets its own dedicated test with a stale-aware subclass
        # below rather than complicating every test here.
        return 0.0

    def latest_tags(self):
        if not self._is_list_of_lists:
            return self._sequence
        result = self._sequence[self._call] if self._call < len(self._sequence) else []
        self._call += 1
        return result


class _PhysicalVisionProxy(_FakeVisionProxy):
    """Same scripting as _FakeVisionProxy, but each fixture tag is the PHYSICAL truth (range/bearing/
    normal from the robot's spin centre) and is reported the way the real camera would see it --
    see _as_camera_sees. For tests that set up a real robot/tag geometry and assert the recovered
    pose; tests that script literal camera readings (centering loops) keep _FakeVisionProxy."""

    def latest_tags(self):
        return _as_camera_sees(super().latest_tags())


def _make_worker():
    mapper = SimpleMapper()
    worker = MappingWorker(
        mapper,
        proximity_edge_distance_cm=10.0,
        proximity_stop_distance_cm=10.0,
        proximity_left_forward_cm=0.0,
        proximity_left_lateral_cm=0.0,
        proximity_right_forward_cm=0.0,
        proximity_right_lateral_cm=0.0,
        proximity_sensor_pitch_down_deg=0.0,
    )
    return mapper, worker


def _run(mapper, vision_proxy, *, picam=None, look_ahead_first=False):
    # servokit/servo_pan_channel are never dereferenced by these tests: servoJump/robotSpin/
    # abort_requested are module-patched above; a test reaching robotDriveDistance patches that
    # itself (it has no safe universal default -- most tests must never call it at all).
    #
    # `look_ahead_first=False` (the default) skips localize_before_roaming's look-before-searching
    # step (fix_from_tag_ahead, 2026-10-27) so the scripted sequences here keep lining up with the
    # search path they were written against; TestRunRelocalizeLooksAheadFirst covers that step.
    with patch("behaviors.localize.fix_from_tag_ahead", return_value=False) if not look_ahead_first \
            else _nullcontext():
        run_relocalize(
            picam=picam, at_detector=None, mapper=mapper, servokit=object(), servo_pan_channel=1,
            vision_proxy=vision_proxy,
        )


class _PositionOnlyFixMixin:
    """2026-09-23: with RELOC_SOLVE_HEADING_FROM_TAG on (the default), a fix whose heading solve
    can't run is now REFUSED rather than falling back to a position-only fix on dead-reckoning
    theta (hardware finding: a 54cm-wrong relocalize after `robo map --load`). The classes using
    this mixin test position/approach/settle/staleness/pan mechanics with fixtures that carry no
    tag heading or normal_bearing_deg, so they run in flag-OFF mode, where the position-only fix is
    still the documented behavior. The heading-solve path itself is covered by
    TestRunRelocalizeSolvesHeadingFromTagWhenEnabled and TestFaceTagForHeading; a test here that
    patches the flag True itself still overrides this."""

    def setUp(self):
        patcher = patch("behaviors.localize.RELOC_SOLVE_HEADING_FROM_TAG", False)
        patcher.start()
        self.addCleanup(patcher.stop)  # type: ignore[attr-defined]


class TestRunRelocalizeRefusals(unittest.TestCase):
    def test_refuses_without_vision_proxy(self):
        _, worker = _make_worker()
        before = worker.pose
        # picam truthy so require_mode_hardware's own camera-presence gate passes and we reach
        # THIS function's own (narrower) vision_proxy requirement.
        _run(worker, None, picam=object())
        self.assertEqual(worker.pose, before)

    def test_refuses_on_zero_usable_samples(self):
        _, worker = _make_worker()
        before = worker.pose
        vision_proxy = _FakeVisionProxy([])
        _run(worker, vision_proxy)
        self.assertEqual(worker.pose, before)

    def test_refuses_on_inconsistent_tag_id_across_samples(self):
        _, worker = _make_worker()
        before = worker.pose
        vision_proxy = _FakeVisionProxy([
            [{"tag_id": 3, "range_cm": 50.0, "bearing_deg": 0.0}],
            [{"tag_id": 4, "range_cm": 50.0, "bearing_deg": 0.0}],
            [{"tag_id": 3, "range_cm": 50.0, "bearing_deg": 0.0}],
        ])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            3: {"x_cm": 50.0, "y_cm": 0.0}, 4: {"x_cm": 0.0, "y_cm": 50.0},
        }):
            _run(worker, vision_proxy)
        self.assertEqual(worker.pose, before)

    def test_refuses_on_unmapped_tag(self):
        _, worker = _make_worker()
        before = worker.pose
        vision_proxy = _FakeVisionProxy([{"tag_id": 3, "range_cm": 50.0, "bearing_deg": 0.0}])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={}):
            _run(worker, vision_proxy)
        self.assertEqual(worker.pose, before)

    def test_refuses_when_far_out_of_range_even_after_approaching(self):
        # Beyond RELOC_FIX_APPROACH_START_MAX_RANGE_CM -- too unreliable to trust even the
        # bearing, so this must refuse WITHOUT ever attempting an APPROACH drive toward it.
        # 2026-09-20: this ceiling used to be MARK_TAG_MAX_RANGE_CM (200), but that made
        # _approach_known_tag give up on round 1 (before ever driving) for ANY tag first sighted
        # beyond 200cm -- confirmed on hardware never letting HOME_TAG_ID's tag get auto-marked
        # during robo explore despite being spotted repeatedly at 260-434cm. The approach ceiling
        # is now its own, more permissive constant (see config.py's RELOC_FIX_APPROACH_START_MAX_
        # RANGE_CM docstring); MARK_TAG_MAX_RANGE_CM still gates the final trusted mark/fix
        # elsewhere, unchanged. Since 2026-09-15's switch to localize_before_roaming,
        # navigation.robotSpin legitimately DOES get called now (the sweep's own bounded
        # chassis-rotation search fallback, unrelated to this tag) -- the real invariant this test
        # protects is that the too-far refusal never leads to a DRIVE segment.
        from config import RELOC_FIX_APPROACH_START_MAX_RANGE_CM

        _, worker = _make_worker()
        before = worker.pose
        far_range = RELOC_FIX_APPROACH_START_MAX_RANGE_CM + 50.0
        vision_proxy = _FakeVisionProxy([{"tag_id": 3, "range_cm": far_range, "bearing_deg": 0.0}])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            3: {"x_cm": far_range, "y_cm": 0.0},
        }), patch("navigation.robotDriveDistance") as drive:
            _run(worker, vision_proxy)
        self.assertEqual(worker.pose, before)
        drive.assert_not_called()

    def test_gives_up_approaching_if_the_tag_never_gets_close_enough(self):
        # Within the approachable band but the fake proxy never reports getting closer -- the
        # approach must exhaust its bounded rounds and refuse, not loop forever or guess.
        from config import RELOC_FIX_MAX_RANGE_CM

        _, worker = _make_worker()
        before = worker.pose
        far_range = RELOC_FIX_MAX_RANGE_CM + 20.0
        vision_proxy = _FakeVisionProxy([{"tag_id": 3, "range_cm": far_range, "bearing_deg": 0.0}])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            3: {"x_cm": far_range, "y_cm": 0.0},
        }), patch("behaviors.localize.servoJump"), \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")), \
             patch(
                 "navigation.robotDriveDistance",
                 return_value=SimpleNamespace(ok=True, status="completed"),
             ), \
             patch("navigation.abort_requested", return_value=False):
            _run(worker, vision_proxy)
        self.assertEqual(worker.pose, before)


class TestRunRelocalizeSuccess(_PositionOnlyFixMixin, unittest.TestCase):
    def test_applies_a_real_position_fix_and_leaves_heading_untouched(self):
        _, worker = _make_worker()

        true_robot_x, true_robot_y, true_theta = 10.0, 20.0, 42.0
        tag_x, tag_y = 50.0, 80.0
        dx, dy = tag_x - true_robot_x, tag_y - true_robot_y
        range_cm = math.hypot(dx, dy)
        # Matches mapping/tag_map.py::expected_observation's convention (fixed 2026-09-09):
        # bearing_deg = theta - atan2(dy, dx).
        bearing_deg = true_theta - math.degrees(math.atan2(dy, dx))

        # Seed a WRONG prior position (drifted dead reckoning) but the CORRECT heading -- this
        # fallback design trusts heading and fixes only position, so the fix must recover the
        # true (x, y) regardless of how wrong the prior (x, y) was, and must leave theta alone.
        worker.set_pose(0.0, 0.0, true_theta)

        vision_proxy = _PhysicalVisionProxy([{"tag_id": 7, "range_cm": range_cm, "bearing_deg": bearing_deg}])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": tag_x, "y_cm": tag_y},
        }), patch.object(worker, "save"):  # success also calls mapper.save() -- persistence is
                                            # covered elsewhere; don't touch real disk paths here.
            _run(worker, vision_proxy)

        after = worker.pose
        self.assertAlmostEqual(after.x_cm, true_robot_x, places=3)
        self.assertAlmostEqual(after.y_cm, true_robot_y, places=3)
        self.assertAlmostEqual(after.theta_deg, true_theta, places=6)

    def test_approaches_a_too_far_tag_then_applies_the_fix(self):
        # First sample is out of range (but within the approachable band); after the approach's
        # spin+drive, the second sample reports a range inside RELOC_FIX_MAX_RANGE_CM and the fix
        # is applied against THAT sample.
        from config import RELOC_FIX_MAX_RANGE_CM

        _, worker = _make_worker()
        tag_x, tag_y, true_theta = 0.0, 0.0, 0.0
        far_range = RELOC_FIX_MAX_RANGE_CM + 30.0
        near_range = RELOC_FIX_MAX_RANGE_CM - 30.0
        worker.set_pose(-far_range, 5.0, true_theta)  # a wrong prior position, correct heading

        # 3 repeats of each reading -- RELOC_FIX_SAMPLES=3 raw latest_tags() calls per logical
        # sample, so a single-entry-per-call fake would blend readings together within one
        # logical sample instead of representing distinct ones. Three logical samples: the
        # initial one (far, triggers the approach), the approach's own first re-sample (still
        # far, so it actually drives), then a second re-sample (near, succeeds).
        vision_proxy = _PhysicalVisionProxy(
            [[{"tag_id": 5, "range_cm": far_range, "bearing_deg": 0.0}]] * 3
            + [[{"tag_id": 5, "range_cm": far_range, "bearing_deg": 0.0}]] * 3
            + [[{"tag_id": 5, "range_cm": near_range, "bearing_deg": 0.0}]] * 3
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            5: {"x_cm": tag_x, "y_cm": tag_y},
        }), patch("behaviors.localize.servoJump"), \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")), \
             patch(
                 "navigation.robotDriveDistance",
                 return_value=SimpleNamespace(ok=True, status="completed"),
             ) as drive, \
             patch("navigation.abort_requested", return_value=False), \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        drive.assert_called_once()  # one approach segment before getting close enough
        after = worker.pose
        # Fix computed from the FINAL (near_range, bearing=0) sample against a known tag at the
        # origin with theta=0: abs_bearing = theta - bearing = 0, robot = tag - range*(cos,sin)(0)
        # = (-near_range, 0).
        self.assertAlmostEqual(after.x_cm, -near_range, places=3)
        self.assertAlmostEqual(after.y_cm, 0.0, places=3)

    def test_reacquires_a_tag_lost_right_after_the_approach_drive(self):
        # Regression for a real hardware finding, 2026-09-09: after an approach drive segment,
        # the tag can be genuinely just outside the camera's narrow FOV rather than truly gone --
        # the very next plain re-sample came back with NOTHING, and the old code gave up right
        # there instead of trying a small look-around first. Simulates that exact shape: the
        # forward-facing re-sample after the drive finds nothing (empty tags every call), but
        # _reacquire_tag (mocked as its own unit -- its own pan-sweep mechanics are covered by
        # its localize-search sibling, pan_sweep_for_fix) finds it again in range.
        from config import RELOC_FIX_MAX_RANGE_CM

        _, worker = _make_worker()
        tag_x, tag_y, true_theta = 0.0, 0.0, 0.0
        far_range = RELOC_FIX_MAX_RANGE_CM + 30.0
        near_range = RELOC_FIX_MAX_RANGE_CM - 30.0
        worker.set_pose(-far_range, 5.0, true_theta)

        # Initial sample (far, triggers the approach), then the FIRST re-sample inside the
        # approach's round loop comes back with nothing at all (empty every raw call) --
        # simulating the tag genuinely not being where the plain forward-facing sample expects.
        vision_proxy = _FakeVisionProxy(
            [[{"tag_id": 6, "range_cm": far_range, "bearing_deg": 0.0}]] * 3 + [[]] * 3
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            6: {"x_cm": tag_x, "y_cm": tag_y},
        }), patch("behaviors.localize.servoJump"), \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")), \
             patch(
                 "navigation.robotDriveDistance",
                 return_value=SimpleNamespace(ok=True, status="completed"),
             ), \
             patch("navigation.abort_requested", return_value=False), \
             patch(
                 "behaviors.localize._reacquire_tag",
                 return_value=(6, near_range, 0.0, None),
             ) as reacquire, \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        reacquire.assert_called_once()
        after = worker.pose
        # _reacquire_tag returns camera-at-home readings
        expected_x, expected_y = _expected_fix(tag_x, tag_y, true_theta, near_range, 0.0)
        self.assertAlmostEqual(after.x_cm, expected_x, places=3)
        self.assertAlmostEqual(after.y_cm, expected_y, places=3)

    def test_gives_up_if_reacquire_also_fails(self):
        from config import RELOC_FIX_MAX_RANGE_CM

        _, worker = _make_worker()
        before = worker.pose
        far_range = RELOC_FIX_MAX_RANGE_CM + 30.0
        vision_proxy = _FakeVisionProxy(
            [[{"tag_id": 6, "range_cm": far_range, "bearing_deg": 0.0}]] * 3 + [[]] * 3
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            6: {"x_cm": 0.0, "y_cm": 0.0},
        }), patch("behaviors.localize.servoJump"), \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")), \
             patch(
                 "navigation.robotDriveDistance",
                 return_value=SimpleNamespace(ok=True, status="completed"),
             ), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.localize._reacquire_tag", return_value=None) as reacquire:
            _run(worker, vision_proxy)

        self.assertGreaterEqual(reacquire.call_count, 1)
        self.assertEqual(worker.pose, before)

    def test_off_center_sighting_triggers_squaring_up_even_when_already_in_range(self):
        # 2026-09-16 operator directive: pan_offset_deg is not trusted as a substitute for
        # actually being centered, even when range alone is already well within
        # RELOC_FIX_MAX_RANGE_CM -- an off-center sighting now forces the SAME centering spin
        # _approach_known_tag already does for a too-far tag, not just a too-far one.
        in_range_cm = 50.0  # well within RELOC_FIX_MAX_RANGE_CM -- range alone wouldn't approach
        live_pan_deg = 70.0  # off-center -- CAM_HOME_PAN_DEG is 93.0

        _, worker = _make_worker()
        worker.set_pose(-in_range_cm, 5.0, 0.0)  # wrong prior position, correct heading

        # Initial off-center sample (3 reads), then _approach_known_tag's own post-spin re-sample
        # (3 more) reports the same tag, now within range -- succeeds on the first round.
        vision_proxy = _FakeVisionProxy(
            [[{"tag_id": 5, "range_cm": in_range_cm, "bearing_deg": 0.0}]] * 6
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            5: {"x_cm": 0.0, "y_cm": 0.0},
        }), patch("behaviors.localize.last_requested_angle", return_value=live_pan_deg), \
             patch("behaviors.localize.servoJump"), \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")) as spin, \
             patch("navigation.abort_requested", return_value=False), \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        spin.assert_called()  # squared up even though range was already fine
        after = worker.pose
        # post-squaring sample is taken with the pan back at home
        expected_x, expected_y = _expected_fix(0.0, 0.0, 0.0, in_range_cm, 0.0)
        self.assertAlmostEqual(after.x_cm, expected_x, places=3)
        self.assertAlmostEqual(after.y_cm, expected_y, places=3)

    def test_still_off_center_after_the_initial_spin_gets_a_corrective_reaim(self):
        # 2026-09-16 hardware finding: a real run's initial spin (off an untrusted pan-offset
        # estimate) landed with bearing_deg=-19.5, ACCEPTED outright by the old code since range
        # was already fine ("it turned beyond the tag... the robot thinks it's pointing in a
        # different direction than it actually is"). Must now trigger a SECOND, corrective spin
        # off the fresh bearing and re-sample, not accept the first still-off-center reading.
        in_range_cm = 50.0
        live_pan_deg = 70.0  # off-center -- CAM_HOME_PAN_DEG is 93.0

        _, worker = _make_worker()
        worker.set_pose(-in_range_cm, 5.0, 0.0)

        # Initial off-center sample (3 reads, triggers approach). Approach round 1's sample is
        # STILL off-center (bearing=19.5 > RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG=15.0) --
        # simulates an imperfect initial spin. Approach round 2's sample is properly centered.
        vision_proxy = _FakeVisionProxy(
            [[{"tag_id": 5, "range_cm": in_range_cm, "bearing_deg": 0.0}]] * 3
            + [[{"tag_id": 5, "range_cm": in_range_cm, "bearing_deg": 19.5}]] * 3
            + [[{"tag_id": 5, "range_cm": in_range_cm, "bearing_deg": 0.0}]] * 3
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            5: {"x_cm": 0.0, "y_cm": 0.0},
        }), patch("behaviors.localize.last_requested_angle", return_value=live_pan_deg), \
             patch("behaviors.localize.servoJump"), \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")) as spin, \
             patch("navigation.abort_requested", return_value=False), \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        # initial rough aim (-23.0, from the off-center pan_offset) + one corrective re-aim (19.5)
        self.assertEqual(spin.call_count, 2)
        after = worker.pose
        expected_x, expected_y = _expected_fix(0.0, 0.0, 0.0, in_range_cm, 0.0)
        self.assertAlmostEqual(after.x_cm, expected_x, places=3)
        self.assertAlmostEqual(after.y_cm, expected_y, places=3)


class TestRunRelocalizeSolvesHeadingFromTagWhenEnabled(unittest.TestCase):
    """Workstream B step 2, gated behind RELOC_SOLVE_HEADING_FROM_TAG (config.py, default False
    -- see mapping/tag_map.py::tag_normal_bearing_from_pose_R's docstring for why it isn't on by
    default). These tests deliberately derive the fake `normal_bearing_deg` via the ALGEBRAIC
    INVERSE of the production formula (`true_theta - known_heading`, not
    `robot_theta_from_tag_heading` itself) so a sign regression in the code under test would
    actually be caught, not just tautologically confirmed."""

    def test_solves_theta_from_tag_heading_when_flag_enabled_and_data_available(self):
        tag_x, tag_y = 50.0, 0.0
        known_tag_heading_deg = 180.0
        true_theta = 30.0
        # Inverse of robot_theta_from_tag_heading's `known + normal_bearing`, computed by hand.
        normal_bearing_deg = true_theta - known_tag_heading_deg  # = -150.0
        range_cm, bearing_deg = 100.0, 0.0
        # abs_bearing = theta - bearing = 30deg -> tag at robot + range*(cos30, sin30).
        true_robot_x = tag_x - range_cm * math.cos(math.radians(true_theta - bearing_deg))
        true_robot_y = tag_y - range_cm * math.sin(math.radians(true_theta - bearing_deg))

        _, worker = _make_worker()
        worker.set_pose(0.0, 0.0, 0.0)  # wrong prior x/y/theta -- the fix must override all three
        vision_proxy = _PhysicalVisionProxy([{
            "tag_id": 7, "range_cm": range_cm, "bearing_deg": bearing_deg,
            "normal_bearing_deg": normal_bearing_deg,
        }])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": tag_x, "y_cm": tag_y, "theta_deg": known_tag_heading_deg},
        }), patch("behaviors.localize.RELOC_SOLVE_HEADING_FROM_TAG", True), \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        after = worker.pose
        self.assertAlmostEqual(after.theta_deg, true_theta, places=3)
        self.assertAlmostEqual(after.x_cm, true_robot_x, places=3)
        self.assertAlmostEqual(after.y_cm, true_robot_y, places=3)

    def test_refuses_the_fix_when_no_normal_bearing_available(self):
        # Flag ON, but this detection carries no normal_bearing_deg (e.g. pose_R wasn't available
        # that tick) -- 2026-09-23: must REFUSE (pose untouched), not crash, guess, or take a
        # position-only fix on a dead-reckoning heading that may be arbitrarily wrong.
        _, worker = _make_worker()
        prior_theta = 42.0
        worker.set_pose(0.0, 0.0, prior_theta)
        vision_proxy = _FakeVisionProxy([{"tag_id": 7, "range_cm": 50.0, "bearing_deg": 0.0}])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": 50.0, "y_cm": 0.0, "theta_deg": 180.0},
        }), patch("behaviors.localize.RELOC_SOLVE_HEADING_FROM_TAG", True), \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        self.assertAlmostEqual(worker.pose.theta_deg, prior_theta, places=6)
        self.assertAlmostEqual(worker.pose.x_cm, 0.0, places=6)
        self.assertAlmostEqual(worker.pose.y_cm, 0.0, places=6)

    def test_flag_off_ignores_tag_heading_even_when_available(self):
        # With the flag explicitly OFF: even with a usable normal_bearing_deg and known tag
        # heading present, theta must stay dead-reckoning -- RELOC_SOLVE_HEADING_FROM_TAG
        # defaults True as of 2026-09-09 (hardware-confirmed), so this pins the off-path still
        # works for a tag whose stored heading predates that fix.
        _, worker = _make_worker()
        prior_theta = 42.0
        worker.set_pose(0.0, 0.0, prior_theta)
        vision_proxy = _FakeVisionProxy([{
            "tag_id": 7, "range_cm": 50.0, "bearing_deg": 0.0, "normal_bearing_deg": -150.0,
        }])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": 50.0, "y_cm": 0.0, "theta_deg": 180.0},
        }), patch("behaviors.localize.RELOC_SOLVE_HEADING_FROM_TAG", False), \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        self.assertAlmostEqual(worker.pose.theta_deg, prior_theta, places=6)


class TestFaceTagForHeading(unittest.TestCase):
    """2026-09-16 operator directive, hardware finding: two localize fixes against the SAME
    stationary tag ~30s apart solved headings ~77deg apart -- traced to the heading solve
    trusting whatever sighting the search happened to catch, at whatever pan angle, rather than
    physically squaring up first. `try_pose_fix_from_visible_tags` now always centers the pan and
    turns the CHASSIS to face the tag (`_face_tag_for_heading`) before reading normal_bearing_deg
    for a heading solve -- these tests exercise a genuinely OFF-CENTER initial sighting (the
    existing heading-solve tests above all happen to use bearing_deg=0.0, which is dead-ahead
    already and so never exercised the actual squaring-up spin at all)."""

    def test_off_center_sighting_squares_up_before_solving_heading(self):
        tag_x, tag_y = 50.0, 0.0
        known_tag_heading_deg = 180.0
        true_theta = 30.0
        normal_bearing_deg = true_theta - known_tag_heading_deg  # -150.0, same inverse as above
        initial_bearing_deg = 20.0  # off-center -- must trigger a real face-the-tag spin
        range_cm = 100.0
        # The position fix must use the FRESH, post-spin sample (bearing=0.0), not the stale
        # initial off-center one -- theta and (range, bearing) have to describe the SAME moment.

        _, worker = _make_worker()
        worker.set_pose(0.0, 0.0, 0.0)
        vision_proxy = _FakeVisionProxy(
            [[{"tag_id": 7, "range_cm": range_cm, "bearing_deg": initial_bearing_deg}]] * 3
            + [[{
                "tag_id": 7, "range_cm": range_cm, "bearing_deg": 0.0,
                "normal_bearing_deg": normal_bearing_deg,
            }]] * 4  # 3 consumed by _face_tag_for_heading's settled-on-round-1 resample, 1 spare
            # (2026-09-16: normal_bearing_deg now comes straight out of that resample -- no
            # separate trailing read to feed any more, this spare is just headroom)
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": tag_x, "y_cm": tag_y, "theta_deg": known_tag_heading_deg},
        }), patch("behaviors.localize.RELOC_SOLVE_HEADING_FROM_TAG", True), \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")) as spin, \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        spin.assert_called_once_with(_chassis_bearing(range_cm, initial_bearing_deg))
        after = worker.pose
        expected_theta = _expected_theta(known_tag_heading_deg, normal_bearing_deg)
        expected_x, expected_y = _expected_fix(tag_x, tag_y, expected_theta, range_cm, 0.0)
        self.assertAlmostEqual(after.theta_deg, expected_theta, places=3)
        self.assertAlmostEqual(after.x_cm, expected_x, places=3)
        self.assertAlmostEqual(after.y_cm, expected_y, places=3)

    def test_failed_facing_spin_refuses_the_fix(self):
        # 2026-09-23 (hardware finding): the heading solve never got to run, so NO fix at all --
        # the old position-only fallback on dead-reckoning theta moved a relocalize 54cm wrong.
        tag_x, tag_y = 50.0, 0.0
        known_tag_heading_deg = 180.0
        prior_theta = 42.0
        initial_bearing_deg = 20.0
        range_cm = 100.0

        _, worker = _make_worker()
        worker.set_pose(0.0, 0.0, prior_theta)
        # Constant fake -- _face_tag_for_heading never gets far enough to read anything else.
        vision_proxy = _FakeVisionProxy([{
            "tag_id": 7, "range_cm": range_cm, "bearing_deg": initial_bearing_deg,
        }])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": tag_x, "y_cm": tag_y, "theta_deg": known_tag_heading_deg},
        }), patch("behaviors.localize.RELOC_SOLVE_HEADING_FROM_TAG", True), \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=False, status="stall")), \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        after = worker.pose
        self.assertAlmostEqual(after.theta_deg, prior_theta, places=6)
        self.assertAlmostEqual(after.x_cm, 0.0, places=6)
        self.assertAlmostEqual(after.y_cm, 0.0, places=6)

    def test_residual_bearing_within_tolerance_is_accepted_without_a_reaim(self):
        # 2026-09-23: a residual inside RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG (15.0) but above the
        # old 5.0 -- e.g. 5.5deg, below the ~6deg spin deadband where a re-aim is a no-op -- must
        # be accepted and solved from directly (hardware: three no-op re-aims, then a bad fix).
        tag_x, tag_y = 50.0, 0.0
        known_tag_heading_deg = 180.0
        true_theta = 30.0
        residual_bearing_deg = 5.5
        normal_bearing_deg = true_theta - known_tag_heading_deg  # -150.0
        range_cm = 100.0

        _, worker = _make_worker()
        worker.set_pose(0.0, 0.0, 0.0)
        vision_proxy = _FakeVisionProxy([{
            "tag_id": 7, "range_cm": range_cm, "bearing_deg": residual_bearing_deg,
            "normal_bearing_deg": normal_bearing_deg,
        }])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": tag_x, "y_cm": tag_y, "theta_deg": known_tag_heading_deg},
        }), patch("behaviors.localize.RELOC_SOLVE_HEADING_FROM_TAG", True), \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")) as spin, \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        # 2026-10-27: already within tolerance, so not even the initial aim -- no motion at all
        spin.assert_not_called()
        after = worker.pose
        expected_theta = _expected_theta(known_tag_heading_deg, normal_bearing_deg)
        expected_x, expected_y = _expected_fix(tag_x, tag_y, expected_theta, range_cm, residual_bearing_deg)
        self.assertAlmostEqual(after.theta_deg, expected_theta, places=3)
        self.assertAlmostEqual(after.x_cm, expected_x, places=3)
        self.assertAlmostEqual(after.y_cm, expected_y, places=3)

    def test_still_off_center_after_the_initial_spin_gets_a_corrective_reaim(self):
        # 2026-09-16 hardware finding, mirrors _approach_known_tag's own regression test: the
        # initial spin (off an untrusted pan-offset estimate) can land with residual bearing;
        # must corrective-reaim rather than accept the first still-off-center reading for a
        # heading solve.
        tag_x, tag_y = 50.0, 0.0
        known_tag_heading_deg = 180.0
        true_theta = 30.0
        normal_bearing_deg = true_theta - known_tag_heading_deg  # -150.0
        initial_bearing_deg = 20.0
        range_cm = 100.0
        true_robot_x = tag_x - range_cm * math.cos(math.radians(true_theta - 0.0))
        true_robot_y = tag_y - range_cm * math.sin(math.radians(true_theta - 0.0))

        _, worker = _make_worker()
        worker.set_pose(0.0, 0.0, 0.0)
        vision_proxy = _PhysicalVisionProxy(
            [[{"tag_id": 7, "range_cm": range_cm, "bearing_deg": initial_bearing_deg}]] * 3
            # still off-center (> RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG=15.0) after the rough
            # initial spin -- simulates an imperfect aim, same as the real hardware finding.
            + [[{"tag_id": 7, "range_cm": range_cm, "bearing_deg": 19.0}]] * 3
            + [[{
                "tag_id": 7, "range_cm": range_cm, "bearing_deg": 0.0,
                "normal_bearing_deg": normal_bearing_deg,
            }]] * 3
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": tag_x, "y_cm": tag_y, "theta_deg": known_tag_heading_deg},
        }), patch("behaviors.localize.RELOC_SOLVE_HEADING_FROM_TAG", True), \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")) as spin, \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        self.assertEqual(spin.call_count, 2)  # initial rough aim (20.0) + one corrective re-aim (19.0)
        after = worker.pose
        self.assertAlmostEqual(after.theta_deg, true_theta, places=3)
        self.assertAlmostEqual(after.x_cm, true_robot_x, places=3)
        self.assertAlmostEqual(after.y_cm, true_robot_y, places=3)



class TestRunRelocalizeLooksAheadFirst(unittest.TestCase):
    """2026-10-27 operator directive: `robo relocalize` facing a known tag in range fixes from it
    straight away -- no pan sweep, and no spin when it is already within
    RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG. Otherwise it falls back to the full search."""

    tag_x, tag_y, known_tag_heading_deg = 50.0, 0.0, 180.0
    normal_bearing_deg = -150.0  # true_theta 30 -- same inverse as the heading-solve tests above

    def _known(self, *tag_ids):
        return {
            tag_id: {"x_cm": self.tag_x, "y_cm": self.tag_y, "theta_deg": self.known_tag_heading_deg}
            for tag_id in tag_ids
        }

    def _tag(self, tag_id, range_cm, bearing_deg):
        return {
            "tag_id": tag_id, "range_cm": range_cm, "bearing_deg": bearing_deg,
            "normal_bearing_deg": self.normal_bearing_deg,
        }

    def _relocalize(self, tags, known):
        from config import CAM_HOME_PAN_DEG

        _, worker = _make_worker()
        worker.set_pose(0.0, 0.0, 0.0)
        with patch("behaviors.localize.read_persisted_tag_marks", return_value=known), \
             patch("behaviors.localize.servoJump") as jump, \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")) as spin, \
             patch("behaviors.localize.pan_sweep_for_fix", return_value=False) as search, \
             patch.object(worker, "save"):
            _run(worker, _FakeVisionProxy(tags), look_ahead_first=True)
        pans = [c.args[2] for c in jump.call_args_list]
        return worker, spin, search, all(p == CAM_HOME_PAN_DEG for p in pans)

    def test_tag_ahead_in_range_and_centered_fixes_without_any_motion(self):
        from config import RELOC_FIX_MAX_RANGE_CM

        range_cm, bearing_deg = RELOC_FIX_MAX_RANGE_CM - 40.0, 3.0
        worker, spin, search, pan_stayed_home = self._relocalize(
            [self._tag(7, range_cm, bearing_deg)], self._known(7),
        )

        search.assert_not_called()
        spin.assert_not_called()
        self.assertTrue(pan_stayed_home)
        expected_theta = _expected_theta(self.known_tag_heading_deg, self.normal_bearing_deg)
        expected_x, expected_y = _expected_fix(self.tag_x, self.tag_y, expected_theta, range_cm, bearing_deg)
        self.assertAlmostEqual(worker.pose.theta_deg, expected_theta, places=3)
        self.assertAlmostEqual(worker.pose.x_cm, expected_x, places=3)
        self.assertAlmostEqual(worker.pose.y_cm, expected_y, places=3)

    def test_closest_known_tag_ahead_is_the_one_used(self):
        # Two known tags in frame: the closer one wins (a multi-tag frame is rescued down to it).
        worker, spin, search, _ = self._relocalize(
            [self._tag(8, 90.0, -2.0), self._tag(7, 60.0, 2.0)], self._known(7, 8),
        )

        search.assert_not_called()
        spin.assert_not_called()
        expected_theta = _expected_theta(self.known_tag_heading_deg, self.normal_bearing_deg)
        expected_x, expected_y = _expected_fix(self.tag_x, self.tag_y, expected_theta, 60.0, 2.0)
        self.assertAlmostEqual(worker.pose.x_cm, expected_x, places=3)
        self.assertAlmostEqual(worker.pose.y_cm, expected_y, places=3)

    def test_tag_ahead_beyond_fix_range_falls_back_to_the_search(self):
        from config import RELOC_FIX_MAX_RANGE_CM

        worker, spin, search, _ = self._relocalize(
            [self._tag(7, RELOC_FIX_MAX_RANGE_CM + 20.0, 0.0)], self._known(7),
        )

        search.assert_called()
        self.assertAlmostEqual(worker.pose.x_cm, 0.0, places=6)

    def test_unknown_or_no_tag_ahead_falls_back_to_the_search(self):
        for tags in ([], [self._tag(9, 60.0, 0.0)]):
            with self.subTest(tags=tags):
                _, _, search, _ = self._relocalize(tags, self._known(7))
                search.assert_called()


    def test_late_or_empty_first_reads_still_fix_from_the_tag_ahead(self):
        # 2026-10-27 hardware: one late read sent a robot squarely facing tag 1 into the sweep.
        tag = self._tag(7, 60.0, 2.0)
        vision_proxy = _LateFirstReadsVisionProxy([[tag]], ages=[0.9, None], empties=1)
        _, worker = _make_worker()
        worker.set_pose(0.0, 0.0, 0.0)
        with patch("behaviors.localize.read_persisted_tag_marks", return_value=self._known(7)), \
             patch("behaviors.localize.servoJump"), \
             patch("behaviors.localize.wait_for_fresh_tags"), \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")) as spin, \
             patch("behaviors.localize.pan_sweep_for_fix", return_value=False) as search, \
             patch.object(worker, "save"):
            _run(worker, vision_proxy, look_ahead_first=True)

        search.assert_not_called()
        spin.assert_not_called()
        expected_theta = _expected_theta(self.known_tag_heading_deg, self.normal_bearing_deg)
        self.assertAlmostEqual(worker.pose.theta_deg, expected_theta, places=3)

    def test_every_read_stale_gives_up_after_bounded_reads_and_says_why(self):
        import behaviors.localize as localize_mod
        from config import RELOC_FIX_SAMPLES

        reads = 2 * RELOC_FIX_SAMPLES
        vision_proxy = _LateFirstReadsVisionProxy([[self._tag(7, 60.0, 0.0)]], ages=[0.9] * (reads + 5), empties=0)
        vision_proxy.set_mode(localize_mod.MODE_APRILTAG)
        with patch("behaviors.localize.read_persisted_tag_marks", return_value=self._known(7)), \
             patch("behaviors.localize.servoJump"), \
             patch("behaviors.localize.wait_for_fresh_tags"), \
             patch("behaviors.localize.try_pose_fix_from_visible_tags") as fix, \
             patch.object(localize_mod.logger, "info") as info:
            ok = localize_mod.fix_from_tag_ahead(object(), vision_proxy, object(), 1)

        self.assertFalse(ok)
        fix.assert_not_called()
        self.assertEqual(len(vision_proxy._ages), 5)  # exactly `reads` age checks, then gave up
        self.assertIn(("relocalize", reads, 0), [c.args[1:] for c in info.call_args_list])


class _LateFirstReadsVisionProxy(_FakeVisionProxy):
    """Reports the scripted `ages` (None = no frame yet) for the first age checks, then `empties`
    fresh-but-tagless reads, then the scripted tags -- the slow-camera start of a look-first."""

    def __init__(self, tags_sequence, *, ages, empties):
        super().__init__(tags_sequence[0])
        self._ages = list(ages)
        self._empties = empties

    def latest_tags_age_sec(self):
        return self._ages.pop(0) if self._ages else 0.0

    def latest_tags(self):
        if self._empties:
            self._empties -= 1
            return []
        return super().latest_tags()


class TestSampleWaitsForAStillFrame(unittest.TestCase):
    """2026-10-27 hardware finding: sampling right after a re-aim spin read a mid-spin frame, found
    nothing, and fell through to `_reacquire_tag`'s pan sweep with the tag still in view."""

    def test_face_for_heading_waits_for_a_fresh_frame_after_each_spin(self):
        import behaviors.localize as localize_mod

        order = []
        vision_proxy = _FakeVisionProxy([{"tag_id": 7, "range_cm": 60.0, "bearing_deg": 0.0}])
        with patch("navigation.robotSpin", side_effect=lambda *a, **k: order.append("spin") or
                   SimpleNamespace(ok=True, status="completed")), \
             patch("behaviors.localize.wait_for_fresh_tags", side_effect=lambda *a, **k: order.append("fresh")), \
             patch("behaviors.localize._sample_tag_observation", side_effect=lambda *a, **k: order.append("sample")
                   or (7, 60.0, 0.0, None)):
            localize_mod._face_tag_for_heading(
                vision_proxy, object(), 1, 7, 30.0, log_label="test",
            )

        self.assertEqual(order, ["spin", "fresh", "sample"])

    def test_reacquire_looks_in_place_before_sweeping(self):
        import behaviors.localize as localize_mod
        from config import CAM_HOME_PAN_DEG

        vision_proxy = _FakeVisionProxy([{"tag_id": 7, "range_cm": 60.0, "bearing_deg": 1.0}])
        with patch("behaviors.localize.servoJump") as jump:
            sample = localize_mod._reacquire_tag(vision_proxy, object(), 1, 7, log_label="test")

        self.assertIsNotNone(sample)
        self.assertEqual([c.args[2] for c in jump.call_args_list], [CAM_HOME_PAN_DEG])


class TestRunRelocalizeNoMove(_PositionOnlyFixMixin, unittest.TestCase):
    """`robo relocalize --no-move` (2026-09-16 operator directive): a diagnostic, zero-motion
    single-shot fix, for testing the localization MATH's own repeatability isolated from every
    source of movement-induced variability -- see try_pose_fix_from_visible_tags's own no_move
    docstring for the hardware finding that motivated it (three ordinary relocalizes from a fixed
    spot, in a sandbox too small for dead-reckoning POSITION drift to explain a 145cm swing,
    landed wildly apart -- pointing at a HEADING error accumulated across the search's own
    internal spins, not movement imprecision). These tests pin that no_move=True reaches NONE of
    localize_before_roaming's search, _approach_known_tag's drive, or _face_tag_for_heading's
    spin -- only ever the single already-in-view sample."""

    def _run_no_move(self, mapper, vision_proxy):
        run_relocalize(
            picam=None, at_detector=None, mapper=mapper, servokit=object(), servo_pan_channel=1,
            vision_proxy=vision_proxy, no_move=True,
        )

    def test_skips_the_search_and_takes_a_single_shot_fix(self):
        _, worker = _make_worker()
        true_robot_x, true_robot_y, true_theta = 10.0, 20.0, 42.0
        tag_x, tag_y = 50.0, 80.0
        dx, dy = tag_x - true_robot_x, tag_y - true_robot_y
        range_cm = math.hypot(dx, dy)
        bearing_deg = true_theta - math.degrees(math.atan2(dy, dx))
        worker.set_pose(0.0, 0.0, true_theta)

        vision_proxy = _PhysicalVisionProxy([{"tag_id": 7, "range_cm": range_cm, "bearing_deg": bearing_deg}])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": tag_x, "y_cm": tag_y},
        }), patch("behaviors.relocalize.localize_before_roaming") as search, \
             patch.object(worker, "save"):
            self._run_no_move(worker, vision_proxy)

        search.assert_not_called()
        after = worker.pose
        self.assertAlmostEqual(after.x_cm, true_robot_x, places=3)
        self.assertAlmostEqual(after.y_cm, true_robot_y, places=3)

    def test_skips_the_approach_drive_and_uses_the_far_sample_as_is(self):
        from config import MARK_TAG_MAX_RANGE_CM, RELOC_FIX_MAX_RANGE_CM

        _, worker = _make_worker()
        tag_x, tag_y, true_theta = 0.0, 0.0, 0.0
        far_range = min(RELOC_FIX_MAX_RANGE_CM + 30.0, MARK_TAG_MAX_RANGE_CM - 1.0)
        worker.set_pose(0.0, 0.0, true_theta)

        vision_proxy = _PhysicalVisionProxy([{"tag_id": 5, "range_cm": far_range, "bearing_deg": 0.0}])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            5: {"x_cm": tag_x, "y_cm": tag_y},
        }), patch("navigation.robotDriveDistance") as drive, \
             patch("navigation.robotSpin") as spin, \
             patch.object(worker, "save"):
            self._run_no_move(worker, vision_proxy)

        drive.assert_not_called()
        spin.assert_not_called()
        after = worker.pose
        self.assertAlmostEqual(after.x_cm, -far_range, places=3)
        self.assertAlmostEqual(after.y_cm, 0.0, places=3)

    def test_still_refuses_beyond_mark_tag_max_range(self):
        from config import MARK_TAG_MAX_RANGE_CM

        _, worker = _make_worker()
        before = worker.pose
        far_range = MARK_TAG_MAX_RANGE_CM + 50.0
        vision_proxy = _FakeVisionProxy([{"tag_id": 5, "range_cm": far_range, "bearing_deg": 0.0}])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            5: {"x_cm": far_range, "y_cm": 0.0},
        }), patch("navigation.robotDriveDistance") as drive:
            self._run_no_move(worker, vision_proxy)

        drive.assert_not_called()
        self.assertEqual(worker.pose, before)

    def test_still_solves_heading_from_whatever_is_in_view_without_any_spin(self):
        tag_x, tag_y = 50.0, 0.0
        known_tag_heading_deg = 180.0
        true_theta = 30.0
        normal_bearing_deg = true_theta - known_tag_heading_deg
        # Off-center: would normally trigger _face_tag_for_heading's squaring-up spin.
        off_center_bearing_deg = 20.0
        range_cm = 100.0
        true_robot_x = tag_x - range_cm * math.cos(math.radians(true_theta - off_center_bearing_deg))
        true_robot_y = tag_y - range_cm * math.sin(math.radians(true_theta - off_center_bearing_deg))

        _, worker = _make_worker()
        worker.set_pose(0.0, 0.0, 0.0)
        vision_proxy = _PhysicalVisionProxy([{
            "tag_id": 7, "range_cm": range_cm, "bearing_deg": off_center_bearing_deg,
            "normal_bearing_deg": normal_bearing_deg,
        }])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": tag_x, "y_cm": tag_y, "theta_deg": known_tag_heading_deg},
        }), patch("behaviors.localize.RELOC_SOLVE_HEADING_FROM_TAG", True), \
             patch("navigation.robotSpin") as spin, \
             patch.object(worker, "save"):
            self._run_no_move(worker, vision_proxy)

        spin.assert_not_called()
        after = worker.pose
        self.assertAlmostEqual(after.theta_deg, true_theta, places=3)
        self.assertAlmostEqual(after.x_cm, true_robot_x, places=3)
        self.assertAlmostEqual(after.y_cm, true_robot_y, places=3)


class TestRunRelocalizePanSweep(_PositionOnlyFixMixin, unittest.TestCase):
    """`robo relocalize --pan-sweep` (2026-09-16 operator directive): the next diagnostic tier
    once `--no-move` itself came back tight and repeatable on real hardware -- adds back ONLY the
    pan-servo sweep search, still with zero chassis rotation and a no-move fix once a tag is
    found (no approach drive, no face-for-heading spin). See run_relocalize's pan_sweep docstring.
    These tests pin that pan_sweep=True reaches pan_sweep_for_fix (never
    localize_before_roaming's full search, which would also chassis-rotate), that the pan servo
    itself DOES move (the one real difference from --no-move), and that navigation.robotSpin/
    robotDriveDistance are never reached -- same movement-exclusion shape as TestRunRelocalizeNoMove
    above, plus confirming the search actually pans."""

    def _run_pan_sweep(self, mapper, vision_proxy):
        run_relocalize(
            picam=None, at_detector=None, mapper=mapper, servokit=object(), servo_pan_channel=1,
            vision_proxy=vision_proxy, pan_sweep=True,
        )

    def test_uses_pan_sweep_not_the_full_chassis_rotating_search(self):
        _, worker = _make_worker()
        true_robot_x, true_robot_y, true_theta = 10.0, 20.0, 42.0
        tag_x, tag_y = 50.0, 80.0
        dx, dy = tag_x - true_robot_x, tag_y - true_robot_y
        range_cm = math.hypot(dx, dy)
        bearing_deg = true_theta - math.degrees(math.atan2(dy, dx))
        worker.set_pose(0.0, 0.0, true_theta)

        vision_proxy = _PhysicalVisionProxy([{"tag_id": 7, "range_cm": range_cm, "bearing_deg": bearing_deg}])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": tag_x, "y_cm": tag_y},
        }), patch("behaviors.relocalize.localize_before_roaming") as full_search, \
             patch("navigation.robotSpin") as spin, \
             patch.object(worker, "save"):
            self._run_pan_sweep(worker, vision_proxy)

        full_search.assert_not_called()
        spin.assert_not_called()
        after = worker.pose
        self.assertAlmostEqual(after.x_cm, true_robot_x, places=3)
        self.assertAlmostEqual(after.y_cm, true_robot_y, places=3)

    def test_skips_the_approach_drive_even_when_far(self):
        from config import MARK_TAG_MAX_RANGE_CM, RELOC_FIX_MAX_RANGE_CM

        _, worker = _make_worker()
        tag_x, tag_y, true_theta = 0.0, 0.0, 0.0
        far_range = min(RELOC_FIX_MAX_RANGE_CM + 30.0, MARK_TAG_MAX_RANGE_CM - 1.0)
        worker.set_pose(0.0, 0.0, true_theta)

        vision_proxy = _PhysicalVisionProxy([{"tag_id": 5, "range_cm": far_range, "bearing_deg": 0.0}])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            5: {"x_cm": tag_x, "y_cm": tag_y},
        }), patch("navigation.robotDriveDistance") as drive, \
             patch("navigation.robotSpin") as spin, \
             patch.object(worker, "save"):
            self._run_pan_sweep(worker, vision_proxy)

        drive.assert_not_called()
        spin.assert_not_called()
        after = worker.pose
        self.assertAlmostEqual(after.x_cm, -far_range, places=3)
        self.assertAlmostEqual(after.y_cm, 0.0, places=3)

    def test_actually_moves_the_pan_servo_unlike_no_move(self):
        # The one real behavior difference from --no-move: the search itself pans to look.
        _, worker = _make_worker()
        vision_proxy = _FakeVisionProxy([{"tag_id": 7, "range_cm": 50.0, "bearing_deg": 0.0}])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": 50.0, "y_cm": 0.0},
        }), patch("behaviors.localize.servoJump") as servo_jump, \
             patch.object(worker, "save"):
            self._run_pan_sweep(worker, vision_proxy)

        servo_jump.assert_called()

    def test_pan_sweep_visits_true_home_not_a_hardcoded_90(self):
        # 2026-09-16 regression: the sweep was centered on a hardcoded 90.0, 3deg off the real
        # CAM_HOME_PAN_DEG (93.0) -- harmless before try_pose_fix_from_visible_tags started
        # requiring a sighting within RELOC_FIX_MAX_PAN_OFFSET_DEG of true home, fatal after (a
        # tag dead ahead of the chassis could never be fixed from -- "could not get a fix" even
        # pointed straight at it, since the sweep's closest position was consistently 3deg
        # outside the 2deg tolerance). Pins that CAM_HOME_PAN_DEG itself gets visited.
        from config import CAM_HOME_PAN_DEG

        _, worker = _make_worker()
        vision_proxy = _FakeVisionProxy([])  # never finds anything -- exhausts the whole sweep
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={}), \
             patch("behaviors.localize.servoJump") as servo_jump:
            self._run_pan_sweep(worker, vision_proxy)

        visited = [call.args[2] for call in servo_jump.call_args_list]
        self.assertIn(CAM_HOME_PAN_DEG, visited)

    def test_no_move_refuses_a_tag_found_off_center_instead_of_trusting_pan_offset_math(self):
        # 2026-09-16 operator directive, superseding the PREVIOUS fix's approach of applying
        # pan_offset_deg arithmetic to an off-center no_move sighting: "I don't trust the camera
        # offset vs reality at this time, and the only thing we know for sure is that we can
        # trust when the camera is centered." --no-move cannot move to square up, so a sighting
        # more than RELOC_FIX_MAX_PAN_OFFSET_DEG off home must now be refused outright, not
        # corrected with arithmetic -- --pan-sweep's outer loop just tries the next pan position.
        _, worker = _make_worker()
        before = worker.pose
        live_pan_deg = 70.0  # off-center well past RELOC_FIX_MAX_PAN_OFFSET_DEG -- CAM_HOME_PAN_DEG is 93.0
        vision_proxy = _FakeVisionProxy([{"tag_id": 7, "range_cm": 50.0, "bearing_deg": 0.0}])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": 50.0, "y_cm": 0.0},
        }), patch("behaviors.localize.last_requested_angle", return_value=live_pan_deg):
            self._run_pan_sweep(worker, vision_proxy)

        self.assertEqual(worker.pose, before)

    def test_no_move_still_succeeds_when_within_the_pan_offset_tolerance(self):
        # Small, real-world pan-servo positioning slop right at home must still be trusted --
        # only a sighting genuinely off-center refuses. The tolerance is intentionally non-zero,
        # so the resulting fix has a small (but real) residual from that slop -- compute the
        # expected position from the same trig the code uses, rather than assuming it rounds to
        # exactly 0 (it doesn't: even 1deg of residual moves y_cm by ~0.87cm at this range).
        from config import CAM_HOME_PAN_DEG, RELOC_FIX_MAX_PAN_OFFSET_DEG

        _, worker = _make_worker()
        worker.set_pose(-99.0, -99.0, 0.0)
        residual_deg = RELOC_FIX_MAX_PAN_OFFSET_DEG / 2.0  # well within tolerance
        near_home_pan_deg = CAM_HOME_PAN_DEG - residual_deg  # below home = right (2026-09-16 sign fix)
        range_cm = 50.0
        # The sighting is converted at the pan it was actually taken at (near_home_pan_deg).
        true_robot_x, true_robot_y = _expected_fix(0.0, 0.0, 0.0, range_cm, 0.0, near_home_pan_deg)
        vision_proxy = _FakeVisionProxy([{"tag_id": 7, "range_cm": range_cm, "bearing_deg": 0.0}])
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": 0.0, "y_cm": 0.0},
        }), patch("behaviors.localize.last_requested_angle", return_value=near_home_pan_deg), \
             patch.object(worker, "save"):
            self._run_pan_sweep(worker, vision_proxy)

        self.assertAlmostEqual(worker.pose.x_cm, true_robot_x, places=3)
        self.assertAlmostEqual(worker.pose.y_cm, true_robot_y, places=3)


class _StaleThenFreshVisionProxy(_FakeVisionProxy):
    """Reports a stale age for its first `stale_reads` latest_tags_age_sec() calls, fresh (0.0)
    after that -- lets a test simulate vision lagging a pan/spin settle without a real clock."""

    def __init__(self, tags_sequence, *, stale_reads):
        super().__init__(tags_sequence)
        self._stale_reads = stale_reads
        self._age_calls = 0

    def latest_tags_age_sec(self):
        from config import RELOC_FIX_MAX_TAG_AGE_SEC
        self._age_calls += 1
        if self._age_calls <= self._stale_reads:
            return float(RELOC_FIX_MAX_TAG_AGE_SEC) + 1.0  # comfortably stale
        return 0.0


class TestStaleTagSampleRejection(_PositionOnlyFixMixin, unittest.TestCase):
    """2026-09-16 operator finding: tag samples were trusted with no check that the underlying
    vision frame was actually captured after the last pan move/spin settled -- hardware-observed
    as repeated tag-identity confusion (expected one tag, saw a different one that used to be in
    view before a spin). _sample_tag_observation now rejects a sample whose
    latest_tags_age_sec() exceeds RELOC_FIX_MAX_TAG_AGE_SEC, same as an empty/ambiguous read."""

    def test_always_stale_reading_refuses_cleanly(self):
        _, worker = _make_worker()
        before = worker.pose
        vision_proxy = _StaleThenFreshVisionProxy(
            [{"tag_id": 3, "range_cm": 50.0, "bearing_deg": 0.0}], stale_reads=999,
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            3: {"x_cm": 50.0, "y_cm": 0.0},
        }):
            _run(worker, vision_proxy)
        self.assertEqual(worker.pose, before)

    def test_recovers_once_a_fresh_reading_arrives(self):
        _, worker = _make_worker()
        # A deliberately wrong prior position, far from where the fix below must land -- so a
        # successful fix is unambiguous, not a coincidental match with the default origin pose.
        worker.set_pose(-99.0, -99.0, 0.0)
        before = worker.pose
        vision_proxy = _StaleThenFreshVisionProxy(
            [{"tag_id": 3, "range_cm": 50.0, "bearing_deg": 0.0}], stale_reads=1,
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            3: {"x_cm": 50.0, "y_cm": 0.0},
        }), patch.object(worker, "save"):
            _run(worker, vision_proxy)
        # One stale read (of RELOC_FIX_SAMPLES=3) was skipped, not fatal -- a fix still applies.
        self.assertNotEqual(worker.pose, before)


class _OscillatingThenSettledVisionProxy(_FakeVisionProxy):
    """Returns a widely varying range for its first `unstable_reads` raw latest_tags() calls
    (simulating a pan servo still oscillating after a move), settling to a constant, fresh
    reading after that -- lets a test simulate 2026-09-16's "occasional post-pan oscillation"
    hardware finding without a real clock."""

    def __init__(
        self, tag_id, unstable_ranges_cm, settled_range_cm, *, unstable_reads, bearing_deg=0.0,
        unstable_normal_bearings_deg=None, settled_normal_bearing_deg=None,
    ):
        super().__init__([])  # sequence unused -- latest_tags() is overridden below
        self._tag_id = tag_id
        self._unstable_ranges_cm = unstable_ranges_cm
        self._settled_range_cm = settled_range_cm
        self._unstable_reads = unstable_reads
        self._bearing_deg = bearing_deg
        self._unstable_normal_bearings_deg = unstable_normal_bearings_deg
        self._settled_normal_bearing_deg = settled_normal_bearing_deg
        self._tags_calls = 0

    def latest_tags(self):
        idx = self._tags_calls
        self._tags_calls += 1
        unstable = idx < self._unstable_reads
        range_cm = (
            self._unstable_ranges_cm[idx % len(self._unstable_ranges_cm)]
            if unstable else self._settled_range_cm
        )
        tag = {"tag_id": self._tag_id, "range_cm": range_cm, "bearing_deg": self._bearing_deg}
        if self._unstable_normal_bearings_deg is not None:
            tag["normal_bearing_deg"] = (
                self._unstable_normal_bearings_deg[idx % len(self._unstable_normal_bearings_deg)]
                if unstable else self._settled_normal_bearing_deg
            )
        return [tag]


class TestSettlesPastTransientInstability(_PositionOnlyFixMixin, unittest.TestCase):
    """2026-09-16 operator hardware finding, comparing repeated relocalizes: "occasionally the
    servo oscillates when the pan goes to center... it always eventually stops" and/or "not
    enough general settle time between pan movements and picture snapshot." Both are the same
    underlying gap -- a FRESH sample (per RELOC_FIX_MAX_TAG_AGE_SEC) can still be captured while
    the camera is physically still moving. _sample_tag_observation now retries an entire round of
    RELOC_FIX_SAMPLES readings, waiting RELOC_FIX_SETTLE_RETRY_SEC between rounds, whenever they
    disagree with each other beyond RELOC_FIX_SAMPLE_MAX_SPREAD_CM/DEG -- instead of averaging
    straight through a still-wobbling reading."""

    def test_retries_past_an_unsettled_first_round_and_uses_the_settled_reading(self):
        from config import RELOC_FIX_SAMPLES

        _, worker = _make_worker()
        worker.set_pose(-99.0, -99.0, 0.0)
        # First round (RELOC_FIX_SAMPLES reads) swings wildly -- spread far past
        # RELOC_FIX_SAMPLE_MAX_SPREAD_CM; every read after that settles to a constant 50.0cm.
        vision_proxy = _OscillatingThenSettledVisionProxy(
            3, [20.0, 90.0, 20.0], 50.0, unstable_reads=RELOC_FIX_SAMPLES,
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            3: {"x_cm": 0.0, "y_cm": 0.0},
        }), patch.object(worker, "save"):
            _run(worker, vision_proxy)

        after = worker.pose
        # theta stays dead-reckoning 0.0 (no stored heading given for tag 3) -- the fix must land
        # where the SETTLED 50cm reading puts it, not a value contaminated by the unstable round.
        expected_x, expected_y = _expected_fix(0.0, 0.0, 0.0, 50.0, 0.0)
        self.assertAlmostEqual(after.x_cm, expected_x, places=1)
        self.assertAlmostEqual(after.y_cm, expected_y, places=1)

    def test_never_hangs_forever_uses_the_last_round_if_it_never_settles(self):
        _, worker = _make_worker()
        before = worker.pose
        # Never settles within the round budget -- every raw read keeps swinging.
        vision_proxy = _OscillatingThenSettledVisionProxy(
            3, [20.0, 90.0], 999999.0, unstable_reads=10 ** 6,
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            3: {"x_cm": 0.0, "y_cm": 0.0},
        }), patch.object(worker, "save"):
            _run(worker, vision_proxy)

        # Still applies SOME fix from the last round's average rather than refusing outright or
        # looping forever waiting for agreement that never comes.
        self.assertNotEqual(worker.pose, before)

    def test_heading_solve_also_waits_for_normal_bearing_to_settle(self):
        # 2026-09-16 follow-up operator finding: the settle-retry above caught real oscillation
        # and STILL produced a wrong final pose -- traced to the heading solve reading
        # normal_bearing_deg via a separate, entirely unguarded single read downstream of here,
        # bypassing this whole settle check even when range/bearing had already settled cleanly.
        # range/bearing are constant/settled from the very first read here; only
        # normal_bearing_deg oscillates for the first round, isolating that this specific value
        # is now covered too.
        from config import RELOC_FIX_SAMPLES

        _, worker = _make_worker()
        worker.set_pose(0.0, 0.0, 0.0)
        vision_proxy = _OscillatingThenSettledVisionProxy(
            7, [100.0], 100.0, unstable_reads=RELOC_FIX_SAMPLES, bearing_deg=0.0,
            unstable_normal_bearings_deg=[-170.0, -130.0, -170.0],
            settled_normal_bearing_deg=-150.0,
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": 50.0, "y_cm": 0.0, "theta_deg": 180.0},
        }), patch("behaviors.localize.RELOC_SOLVE_HEADING_FROM_TAG", True), \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        # theta = known_heading_deg + (settled normal, converted to the robot frame) -- must come
        # from the SETTLED normal_bearing_deg, not a value contaminated by the unstable round.
        self.assertAlmostEqual(worker.pose.theta_deg, _expected_theta(180.0, -150.0), places=1)

    def test_heading_solve_from_a_tag_facing_the_camera_straddling_180(self):
        # A tag facing the camera reads a normal near +-180, so one round can hold 179 and -179. Those agree
        # (2 deg apart round the circle) and average to 180, not 0: a plain mean turned the tag round and set the
        # heading ~180 deg wrong, and the plain max-min (358) read as "never settled".
        _, worker = _make_worker()
        worker.set_pose(0.0, 0.0, 0.0)
        vision_proxy = _OscillatingThenSettledVisionProxy(
            7, [100.0], 100.0, unstable_reads=10 ** 6, bearing_deg=0.0,
            unstable_normal_bearings_deg=[179.0, -179.0, 180.0],
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            7: {"x_cm": 50.0, "y_cm": 0.0, "theta_deg": 180.0},
        }), patch("behaviors.localize.RELOC_SOLVE_HEADING_FROM_TAG", True), \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        self.assertAlmostEqual(worker.pose.theta_deg, _expected_theta(180.0, 180.0), places=1)


class TestWaitForFreshTags(unittest.TestCase):
    """2026-09-16 operator finding: "no usable tag samples" logged at a pan sweep's one correctly
    centered, at-rest position, tag visibly boxed on the live camera feed at that same instant --
    "that's a very fundamental problem that should never happen... there's no reason to not have
    a fresh frame at that location if the sequencing is correct." Root cause: a fixed settle sleep
    followed by sampling gambled the guessed duration covered whatever vision's own
    capture/detect/publish latency happened to be that moment. wait_for_fresh_tags replaces the
    guess with an explicit wait for the actual event (a frame published after the move) --
    bounded by a POLL COUNT, not a monotonic() deadline, so it stays fast under this file's
    module-patched sleep instead of busy-spinning for a real max_wait_sec."""

    def test_returns_immediately_once_a_fresh_reading_is_seen(self):
        from time import monotonic

        from behaviors.localize import wait_for_fresh_tags

        proxy = SimpleNamespace(latest_tags_age_sec=lambda: 0.0)
        with patch("behaviors.localize.sleep") as mock_sleep:
            self.assertTrue(wait_for_fresh_tags(proxy, monotonic()))
        mock_sleep.assert_not_called()

    def test_none_age_is_treated_as_nothing_to_wait_on(self):
        from time import monotonic

        from behaviors.localize import wait_for_fresh_tags

        proxy = SimpleNamespace(latest_tags_age_sec=lambda: None)
        with patch("behaviors.localize.sleep") as mock_sleep:
            self.assertTrue(wait_for_fresh_tags(proxy, monotonic()))
        mock_sleep.assert_not_called()

    def test_gives_up_after_the_bounded_poll_count_not_a_real_time_stall(self):
        from time import monotonic

        from behaviors.localize import wait_for_fresh_tags
        from config import RELOC_FIX_SAMPLE_INTERVAL_SEC, RELOC_FIX_VISION_FRESH_MAX_WAIT_SEC

        proxy = SimpleNamespace(latest_tags_age_sec=lambda: 999.0)  # never fresh
        with patch("behaviors.localize.sleep") as mock_sleep:
            result = wait_for_fresh_tags(proxy, monotonic())

        self.assertFalse(result)
        expected_polls = max(1, round(RELOC_FIX_VISION_FRESH_MAX_WAIT_SEC / RELOC_FIX_SAMPLE_INTERVAL_SEC))
        self.assertEqual(mock_sleep.call_count, expected_polls)

    def test_pan_sweep_waits_for_a_fresh_frame_after_each_servo_move(self):
        from behaviors.localize import pan_sweep_for_fix

        _, worker = _make_worker()
        vision_proxy = _FakeVisionProxy([])  # never finds anything -- exhausts the whole sweep
        with patch("behaviors.localize.wait_for_fresh_tags", return_value=True) as wait_fresh, \
             patch("behaviors.localize.read_persisted_tag_marks", return_value={}):
            pan_sweep_for_fix(worker, vision_proxy, object(), 1)

        wait_fresh.assert_called()


class _EmptyThenFoundVisionProxy(_FakeVisionProxy):
    """Reports nothing at all for its first `empty_reads` raw latest_tags() calls, a single
    consistent tag after that -- simulates one AprilTag detection-frame miss (not staleness, not
    settling -- latest_tags_age_sec() stays fresh/0.0 the whole time) at an otherwise-good,
    correctly-centered position."""

    def __init__(self, tag_dict, *, empty_reads):
        super().__init__([])  # sequence unused -- latest_tags() is overridden below
        self._tag_dict = tag_dict
        self._empty_reads = empty_reads
        self._calls = 0

    def latest_tags(self):
        idx = self._calls
        self._calls += 1
        return [] if idx < self._empty_reads else [self._tag_dict]


class TestSampleOneRoundQuickRetry(unittest.TestCase):
    """2026-09-16 second follow-up operator finding: two --pan-sweep runs still hit "no usable
    tag samples" at the correctly-centered position, even with wait_for_fresh_tags already
    guaranteeing a fresh frame before sampling starts -- a single AprilTag detection-frame miss,
    not staleness or settling. _sample_one_round now gets exactly one quick, cheap retry
    (RELOC_FIX_SAMPLE_INTERVAL_SEC delay) for a fully empty round, deliberately NOT the much more
    expensive RELOC_FIX_SETTLE_MAX_ROUNDS/RELOC_FIX_SETTLE_RETRY_SEC ladder (which stays reserved
    for noisy-but-present samples) -- that ladder was briefly applied here too and cost ~2.5-4s at
    nearly every --pan-sweep position, most of which genuinely have nothing to find."""

    def test_recovers_from_one_empty_round_via_the_quick_retry(self):
        from behaviors.localize import _sample_one_round
        from config import RELOC_FIX_SAMPLES

        vision_proxy = _EmptyThenFoundVisionProxy(
            {"tag_id": 3, "range_cm": 50.0, "bearing_deg": 0.0}, empty_reads=RELOC_FIX_SAMPLES,
        )
        result = _sample_one_round(vision_proxy)

        self.assertEqual(len(result), RELOC_FIX_SAMPLES)
        self.assertEqual(result[0][0], 3)

    def test_gives_up_after_exactly_one_retry_not_unbounded(self):
        from behaviors.localize import _sample_one_round
        from config import RELOC_FIX_SAMPLES

        # Two full empty rounds in a row (the initial attempt AND the one retry) -- still gives
        # up, doesn't keep retrying indefinitely.
        vision_proxy = _EmptyThenFoundVisionProxy(
            {"tag_id": 3, "range_cm": 50.0, "bearing_deg": 0.0}, empty_reads=RELOC_FIX_SAMPLES * 2,
        )
        self.assertEqual(_sample_one_round(vision_proxy), [])


class TestPanOffsetSignConvention(unittest.TestCase):
    """2026-09-16 hardware finding: robot spun CCW when the tag was to the right (found via a
    rightward pan sweep position), should have spun CW. Root cause: pan_offset_deg's polarity was
    backwards relative to bearing_deg's "positive = right" convention -- pan_deg - CAM_HOME_PAN_DEG
    has the OPPOSITE sign from what bearing_deg expects, since HIGHER pan_deg is LEFT, not right
    (config.py's ESCAPE_SECTOR_PAN_DEG comment, hardware-confirmed live 2026-08-17 after the
    2026-08-06 pan servo replacement -- the OLD "positive = right" claim in
    mapping/tag_map.py::measured_observation_from_pose_t's docstring predates that swap and was
    never re-validated). Fixed to CAM_HOME_PAN_DEG - pan_deg everywhere it's computed in this
    file. This test pins the CORRECTED polarity directly, independent of any of the
    magnitude/behavior-only assertions the rest of this file's off-center tests already make."""

    def test_tag_found_via_a_rightward_pan_produces_a_positive_cw_aim_spin(self):
        from config import CAM_HOME_PAN_DEG

        right_pan_deg = CAM_HOME_PAN_DEG - 15.0  # LOWER than home -- panned RIGHT under the
                                                   # corrected convention (higher pan_deg = LEFT)
        in_range_cm = 50.0

        _, worker = _make_worker()
        worker.set_pose(-in_range_cm, 5.0, 0.0)
        vision_proxy = _FakeVisionProxy(
            [[{"tag_id": 5, "range_cm": in_range_cm, "bearing_deg": 0.0}]] * 6
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            5: {"x_cm": 0.0, "y_cm": 0.0},
        }), patch("behaviors.localize.last_requested_angle", return_value=right_pan_deg), \
             patch("behaviors.localize.servoJump"), \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")) as spin, \
             patch("navigation.abort_requested", return_value=False), \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        initial_spin_deg = spin.call_args_list[0].args[0]
        # positive = right = CW (navigation/controller.py labels deg>=0 as "CW") -- a tag found
        # by panning RIGHT must aim the chassis spin RIGHT too, toward it, not away.
        self.assertGreater(initial_spin_deg, 0)

    def test_tag_found_via_a_leftward_pan_produces_a_negative_ccw_aim_spin(self):
        from config import CAM_HOME_PAN_DEG

        left_pan_deg = CAM_HOME_PAN_DEG + 15.0  # HIGHER than home -- panned LEFT
        in_range_cm = 50.0

        _, worker = _make_worker()
        worker.set_pose(-in_range_cm, 5.0, 0.0)
        vision_proxy = _FakeVisionProxy(
            [[{"tag_id": 5, "range_cm": in_range_cm, "bearing_deg": 0.0}]] * 6
        )
        with patch("behaviors.localize.read_persisted_tag_marks", return_value={
            5: {"x_cm": 0.0, "y_cm": 0.0},
        }), patch("behaviors.localize.last_requested_angle", return_value=left_pan_deg), \
             patch("behaviors.localize.servoJump"), \
             patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True, status="completed")) as spin, \
             patch("navigation.abort_requested", return_value=False), \
             patch.object(worker, "save"):
            _run(worker, vision_proxy)

        initial_spin_deg = spin.call_args_list[0].args[0]
        self.assertLess(initial_spin_deg, 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
