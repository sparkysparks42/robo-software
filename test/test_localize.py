# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""behaviors/localize.py::localize_before_roaming -- the bounded pan-sweep + chassis-rotation
localize attempt shared by `robo map` and `robo explore` before resuming a non-empty persisted
map.

Patches behaviors.localize's own bound names (servoJump, _sample_one_round,
try_pose_fix_from_visible_tags) rather than simulating real servo/vision hardware -- same
precedent as test_mark_tag.py patching behaviors.map_space.last_requested_angle. Patches
navigation.robotSpin/abort_requested at module level for the chassis-rotation fallback -- same
precedent as test_explore.py.

2026-09-22 rewrite: `pan_sweep_for_fix` no longer calls `try_pose_fix_from_visible_tags` once per
swept position (break on first success) -- it now ALWAYS walks the whole arc taking a cheap
`_sample_one_round` peek at each position (no fix applied), then commits the real fix only once,
against the closest known tag the peek found. Mocking `try_pose_fix_from_visible_tags` per
position (this file's old approach) no longer controls per-position behavior at all -- these tests
now mock `_sample_one_round` (what the peek "sees" at each position) instead, and
`try_pose_fix_from_visible_tags` only for whether the eventual COMMIT succeeds.
"""

import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from behaviors.localize import en_route_fix_due, localize_before_roaming
from config import EN_ROUTE_FIX_MAX_AGE_SEC, EN_ROUTE_FIX_MIN_SIGMA_CM
from mapping.map2d import SimpleMapper
from mapping.runtime import MappingWorker
from vision.vision_proc import MODE_APRILTAG

# `pan_sweep_for_fix`'s own real `sleep(LOCALIZE_PAN_SETTLE_SEC)` between pan steps runs even
# when `try_pose_fix_from_visible_tags` itself is mocked out below -- module-scoped so every test
# here (and any chassis-rotation-fallback retry, up to LOCALIZE_CHASSIS_MAX_SPINS extra sweeps)
# pays zero real wall-clock cost instead of ~0.35s/step. Found 2026-09-11: this file (and
# test_relocalize.py, which exercises the same sleeps for real -- try_pose_fix_from_visible_tags
# is the function under test there, not mockable) had no sleep patch at all, and was the largest
# single contributor to the full suite's runtime.
_sleep_patcher = patch("behaviors.localize.sleep")
# `pan_sweep_for_fix` also calls `wait_for_fresh_tags(vision_proxy, ...)` directly (2026-09-16),
# BEFORE `try_pose_fix_from_visible_tags` -- unlike that function, it isn't mocked out per-test
# here, so it would touch the bare vision_proxy fake and blow up on `.latest_tags_age_sec()`. This
# file tests the SWEEP's own control flow (which position it visits, when it falls back to a
# chassis spin), not sampling/freshness internals -- mock it out the same way
# `try_pose_fix_from_visible_tags` itself is handled per-test.
_wait_for_fresh_patcher = patch("behaviors.localize.wait_for_fresh_tags", return_value=True)
# The look-first step (`fix_from_tag_ahead`, 2026-10-27) finds nothing here, so these tests reach the
# sweep; TestLocalizeBeforeRoamingLooksFirst patches it per-test, and test_relocalize.py covers it.
_look_first_patcher = patch("behaviors.localize.fix_from_tag_ahead", return_value=False)
# Tag sweeps only: the place-recognition fallback after a failed sweep is test_place_flow.py's.
_place_off_patcher = patch("behaviors.localize.PLACE_RECOG_ENABLE", False)


def setUpModule():
    _sleep_patcher.start()
    _wait_for_fresh_patcher.start()
    _look_first_patcher.start()
    _place_off_patcher.start()


def tearDownModule():
    _sleep_patcher.stop()
    _wait_for_fresh_patcher.stop()
    _look_first_patcher.stop()
    _place_off_patcher.stop()


def _make_worker():
    mapper = SimpleMapper()
    return MappingWorker(
        mapper,
        proximity_edge_distance_cm=10.0,
        proximity_stop_distance_cm=10.0,
        proximity_left_forward_cm=0.0,
        proximity_left_lateral_cm=0.0,
        proximity_right_forward_cm=0.0,
        proximity_right_lateral_cm=0.0,
        proximity_sensor_pitch_down_deg=0.0,
    )


def _spin_result(ok=True, status="completed"):
    return SimpleNamespace(ok=ok, status=status, reason="ok", detail={})


class _FakeVisionProxy:
    """Minimal fake -- every test here mocks `_sample_one_round` (what the sweep's peek sees)
    and `try_pose_fix_from_visible_tags` (whether the commit succeeds) directly, rather than
    simulating real tag reads, so this only needs to satisfy `pan_sweep_for_fix`'s own
    mode-switch-readiness check -- already-in-mode, matching every real caller (robo map/explore/
    goto/relocalize), which always calls `vision_proxy.set_mode(MODE_APRILTAG)` before invoking
    `localize_before_roaming`."""

    def latest_mode(self):
        return MODE_APRILTAG


class TestLocalizeBeforeRoaming(unittest.TestCase):
    def test_returns_false_without_vision_proxy(self):
        with patch("behaviors.localize.servoJump") as jump:
            found = localize_before_roaming(_make_worker(), None, servokit=None, servo_pan_channel=1)
        self.assertFalse(found)
        jump.assert_not_called()

    def test_finds_and_fixes_a_known_tag_without_chassis_fallback(self):
        with patch("behaviors.localize.servoJump") as jump, \
             patch("behaviors.localize._sample_one_round", return_value=[(7, 50.0, 0.0, None)]), \
             patch("behaviors.localize.read_persisted_tag_marks", return_value={
                 7: {"x_cm": 0.0, "y_cm": 0.0},
             }), \
             patch("behaviors.localize.try_pose_fix_from_visible_tags", return_value=True) as fix, \
             patch("navigation.robotSpin") as spin, \
             patch("navigation.abort_requested", return_value=False):
            found = localize_before_roaming(_make_worker(), _FakeVisionProxy(), servokit=object(), servo_pan_channel=1)
        self.assertTrue(found)
        fix.assert_called_once()
        spin.assert_not_called()  # found during the first sweep -- no chassis fallback needed
        self.assertTrue(jump.called)

    def test_sweeps_whole_arc_then_falls_back_to_chassis_spins_on_failure(self):
        from config import (
            LOCALIZE_CHASSIS_MAX_SPINS,
            MAP_HAZARD_SWEEP_ARC_DEG,
            MAP_HAZARD_SWEEP_STEP_DEG,
        )

        positions_per_sweep = int(MAP_HAZARD_SWEEP_ARC_DEG / MAP_HAZARD_SWEEP_STEP_DEG) + 1
        sweeps = 1 + LOCALIZE_CHASSIS_MAX_SPINS  # the initial sweep + one per fallback spin
        with patch("behaviors.localize.servoJump") as jump, \
             patch("behaviors.localize._sample_one_round", return_value=[]), \
             patch("behaviors.localize.try_pose_fix_from_visible_tags") as fix, \
             patch("navigation.robotSpin", return_value=_spin_result()) as spin, \
             patch("navigation.abort_requested", return_value=False):
            found = localize_before_roaming(_make_worker(), _FakeVisionProxy(), servokit=object(), servo_pan_channel=1)
        self.assertFalse(found)
        fix.assert_not_called()  # peek never found a known tag anywhere -- nothing to commit to
        # +1 return-to-home jump per sweep; no revisit jumps since there were never any candidates.
        self.assertEqual(jump.call_count, (positions_per_sweep + 1) * sweeps)
        self.assertEqual(spin.call_count, LOCALIZE_CHASSIS_MAX_SPINS)

    def test_succeeds_on_a_later_fallback_spin(self):
        from config import MAP_HAZARD_SWEEP_ARC_DEG, MAP_HAZARD_SWEEP_STEP_DEG

        positions_per_sweep = int(MAP_HAZARD_SWEEP_ARC_DEG / MAP_HAZARD_SWEEP_STEP_DEG) + 1
        # Every peek of the first (initial) sweep finds nothing, then the very first peek of the
        # second sweep -- i.e. after exactly one fallback spin -- finds a known tag.
        side_effect = [[]] * positions_per_sweep + [[(7, 50.0, 0.0, None)]] + [[]] * (positions_per_sweep - 1)
        with patch("behaviors.localize.servoJump"), \
             patch("behaviors.localize._sample_one_round", side_effect=side_effect), \
             patch("behaviors.localize.read_persisted_tag_marks", return_value={
                 7: {"x_cm": 0.0, "y_cm": 0.0},
             }), \
             patch("behaviors.localize.try_pose_fix_from_visible_tags", return_value=True) as fix, \
             patch("navigation.robotSpin", return_value=_spin_result()) as spin, \
             patch("navigation.abort_requested", return_value=False):
            found = localize_before_roaming(_make_worker(), _FakeVisionProxy(), servokit=object(), servo_pan_channel=1)
        self.assertTrue(found)
        fix.assert_called_once()
        self.assertEqual(spin.call_count, 1)

    def test_gives_up_without_spinning_further_if_a_fallback_spin_fails(self):
        with patch("behaviors.localize.servoJump"), \
             patch("behaviors.localize._sample_one_round", return_value=[]), \
             patch("behaviors.localize.try_pose_fix_from_visible_tags") as fix, \
             patch("navigation.robotSpin", return_value=_spin_result(ok=False, status="stall")) as spin, \
             patch("navigation.abort_requested", return_value=False):
            found = localize_before_roaming(_make_worker(), _FakeVisionProxy(), servokit=object(), servo_pan_channel=1)
        self.assertFalse(found)
        spin.assert_called_once()  # gave up after the one failed spin, didn't try 2 more
        fix.assert_not_called()

    def test_aborts_early_without_spinning_if_stop_is_requested(self):
        with patch("behaviors.localize.servoJump"), \
             patch("behaviors.localize.try_pose_fix_from_visible_tags"), \
             patch("navigation.robotSpin") as spin, \
             patch("navigation.abort_requested", return_value=True):
            found = localize_before_roaming(_make_worker(), _FakeVisionProxy(), servokit=object(), servo_pan_channel=1)
        self.assertFalse(found)
        spin.assert_not_called()


class TestLocalizeBeforeRoamingMarksNewTags(unittest.TestCase):
    """2026-09-17 fix: operator live-observed a real tag clearly boxed on the camera feed during
    this exact search (confirmed in logs as `tag_id=N is not a known/mapped tag`) that never got
    marked -- `try_pose_fix_from_visible_tags` alone can only ever act on an ALREADY-known tag,
    so a brand-new one seen only during the search was silently discarded. This call is only ever
    reached on a RESUMED map -- a fresh one takes `robo explore`'s own bootstrap sweep instead
    (`explore_state["fresh"]`, behaviors/explore.py) -- so this search is still the only chance
    THIS path gets."""

    def test_marked_tag_ids_none_never_calls_auto_mark(self):
        # Default/omitted marked_tag_ids must reproduce the exact prior behavior -- this is what
        # `robo relocalize --pan-sweep` relies on to stay a pure position-fix diagnostic.
        with patch("behaviors.localize.servoJump"), \
             patch("behaviors.localize._sample_one_round", return_value=[(7, 50.0, 0.0, None)]), \
             patch("behaviors.localize.read_persisted_tag_marks", return_value={
                 7: {"x_cm": 0.0, "y_cm": 0.0},
             }), \
             patch("behaviors.localize.try_pose_fix_from_visible_tags", return_value=True), \
             patch("behaviors.localize.auto_mark_visible_tags") as auto_mark:
            localize_before_roaming(_make_worker(), _FakeVisionProxy(), servokit=object(), servo_pan_channel=1)
        auto_mark.assert_not_called()

    def test_marked_tag_ids_given_auto_marks_at_every_position_of_a_successful_sweep(self):
        from config import MAP_HAZARD_SWEEP_ARC_DEG, MAP_HAZARD_SWEEP_STEP_DEG

        positions_per_sweep = int(MAP_HAZARD_SWEEP_ARC_DEG / MAP_HAZARD_SWEEP_STEP_DEG) + 1
        marked_tag_ids = set()
        with patch("behaviors.localize.servoJump"), \
             patch("behaviors.localize._sample_one_round", return_value=[(7, 50.0, 0.0, None)]), \
             patch("behaviors.localize.read_persisted_tag_marks", return_value={
                 7: {"x_cm": 0.0, "y_cm": 0.0},
             }), \
             patch("behaviors.localize.try_pose_fix_from_visible_tags", return_value=True), \
             patch("behaviors.localize.auto_mark_visible_tags") as auto_mark, \
             patch("behaviors.localize.approach_and_mark_new_tag", return_value=False):
            found = localize_before_roaming(
                _make_worker(), _FakeVisionProxy(), servokit=object(), servo_pan_channel=1,
                marked_tag_ids=marked_tag_ids,
            )
        self.assertTrue(found)
        # 2026-09-22: the sweep now ALWAYS walks the whole arc (peek-then-commit, not break-on-
        # first-success), so every position gets its own before/after auto-mark pair now, not
        # just whichever position's tag happened to win the fix.
        self.assertEqual(auto_mark.call_count, positions_per_sweep * 2)
        # Forwards the caller's own set through, not a fresh/unrelated one.
        self.assertIs(auto_mark.call_args.args[2], marked_tag_ids)

    def test_marked_tag_ids_given_auto_marks_at_every_position_of_a_full_failed_sweep(self):
        from config import LOCALIZE_CHASSIS_MAX_SPINS, MAP_HAZARD_SWEEP_ARC_DEG, MAP_HAZARD_SWEEP_STEP_DEG

        positions_per_sweep = int(MAP_HAZARD_SWEEP_ARC_DEG / MAP_HAZARD_SWEEP_STEP_DEG) + 1
        sweeps = 1 + LOCALIZE_CHASSIS_MAX_SPINS
        with patch("behaviors.localize.servoJump"), \
             patch("behaviors.localize._sample_one_round", return_value=[]), \
             patch("behaviors.localize.try_pose_fix_from_visible_tags") as fix, \
             patch("behaviors.localize.auto_mark_visible_tags") as auto_mark, \
             patch("behaviors.localize.approach_and_mark_new_tag", return_value=False), \
             patch("navigation.robotSpin", return_value=_spin_result()), \
             patch("navigation.abort_requested", return_value=False):
            found = localize_before_roaming(
                _make_worker(), _FakeVisionProxy(), servokit=object(), servo_pan_channel=1,
                marked_tag_ids=set(),
            )
        self.assertFalse(found)
        fix.assert_not_called()  # peek never found a known tag -- nothing to ever commit to
        # x2: once before, once after the (mocked) commit attempt slot, at every position visited.
        self.assertEqual(auto_mark.call_count, positions_per_sweep * sweeps * 2)


class TestLocalizeBeforeRoamingLooksFirst(unittest.TestCase):
    """2026-10-27 operator directive: `robo explore` still ran the old sweep-first routine. The
    look-first step lives in `localize_before_roaming`, so explore/goto/relocalize all share it."""

    def test_tag_ahead_fixes_without_any_sweep_or_spin(self):
        with patch("behaviors.localize.fix_from_tag_ahead", return_value=True) as ahead, \
             patch("behaviors.localize.pan_sweep_for_fix") as sweep, \
             patch("navigation.robotSpin") as spin, \
             patch("navigation.abort_requested", return_value=False):
            found = localize_before_roaming(
                _make_worker(), _FakeVisionProxy(), servokit=object(), servo_pan_channel=1, approach_speed=0.4,
                marked_tag_ids=set(),
            )
        self.assertTrue(found)
        sweep.assert_not_called()
        spin.assert_not_called()
        self.assertEqual(ahead.call_args.kwargs["approach_speed"], 0.4)

    def test_nothing_ahead_falls_back_to_the_sweep(self):
        marked = set()
        with patch("behaviors.localize.fix_from_tag_ahead", return_value=False) as ahead, \
             patch("behaviors.localize.pan_sweep_for_fix", return_value=True) as sweep, \
             patch("navigation.abort_requested", return_value=False):
            found = localize_before_roaming(
                _make_worker(), _FakeVisionProxy(), servokit=object(), servo_pan_channel=1, marked_tag_ids=marked,
            )
        self.assertTrue(found)
        ahead.assert_called_once()
        sweep.assert_called_once()
        self.assertIs(sweep.call_args.kwargs["marked_tag_ids"], marked)

    def test_stop_during_look_first_skips_the_sweep(self):
        with patch("behaviors.localize.fix_from_tag_ahead", return_value=False), \
             patch("behaviors.localize.pan_sweep_for_fix") as sweep, \
             patch("navigation.abort_requested", return_value=True):
            found = localize_before_roaming(_make_worker(), _FakeVisionProxy(), servokit=object(), servo_pan_channel=1)
        self.assertFalse(found)
        sweep.assert_not_called()

    def test_fresh_map_with_no_known_tags_skips_look_first_reads(self):
        import behaviors.localize as localize_mod

        vision_proxy = _FakeVisionProxy()
        with _look_first_patcher_paused(), \
             patch("behaviors.localize.read_persisted_tag_marks", return_value={}), \
             patch("behaviors.localize.servoJump") as jump:
            found = localize_mod.fix_from_tag_ahead(_make_worker(), vision_proxy, object(), 1)
        self.assertFalse(found)
        jump.assert_not_called()  # no pan move, no camera reads: straight on to the marking search


class _look_first_patcher_paused:
    def __enter__(self):
        _look_first_patcher.stop()

    def __exit__(self, *exc):
        _look_first_patcher.start()


class _GlimpseVision:
    """A vision proxy whose latest_tag_check() is a fixed {"ts", "tags"}."""

    def __init__(self, ts, tags):
        self.check = {"ts": ts, "tags": tags}

    def latest_tag_check(self):
        return dict(self.check)


class TestNewTagSightings(unittest.TestCase):
    """2026-12-09: explore's look-around notes new tags at every pan step and goes to them after the sweep."""

    def setUp(self):
        p = patch("behaviors.localize.read_persisted_tag_marks", return_value={3: {}})
        p.start()
        self.addCleanup(p.stop)
        self.mapper = SimpleNamespace(pose=SimpleNamespace(x_cm=0.0, y_cm=0.0, theta_deg=0.0))

    def _sightings(self, marked=()):
        from behaviors.localize import NewTagSightings

        return NewTagSightings(self.mapper, None, set(marked))

    def _look(self, sightings, tags, *, ts=10.0, settled=9.0, pan=90.0):
        sightings._vision = _GlimpseVision(ts, tags)
        with patch("behaviors.localize.camera_to_robot_observation", side_effect=lambda r, b, n, p: (r, b, n)):
            sightings.look(pan, settled)

    def test_new_tag_is_noted_at_its_map_position(self):
        s = self._sightings()
        self._look(s, [{"tag_id": 7, "range_cm": 100.0, "bearing_deg": 90.0}])  # +90 = right
        x, y, r = s.tags[7]
        self.assertAlmostEqual(x, 0.0, places=6)
        self.assertAlmostEqual(y, -100.0, places=6)  # theta 0 faces +x, so the robot's right is -y
        self.assertEqual(r, 100.0)

    def test_marked_known_and_stale_sightings_are_ignored(self):
        s = self._sightings(marked={5})
        self._look(s, [{"tag_id": 5, "range_cm": 80.0, "bearing_deg": 0.0},
                       {"tag_id": 3, "range_cm": 80.0, "bearing_deg": 0.0}])
        self.assertEqual(s.tags, {})  # 5 marked this run, 3 already in the saved map
        self._look(s, [{"tag_id": 7, "range_cm": 80.0, "bearing_deg": 0.0}], ts=8.0, settled=9.0)
        self.assertEqual(s.tags, {})  # captured before the head settled

    def test_nearest_sighting_wins(self):
        s = self._sightings()
        self._look(s, [{"tag_id": 7, "range_cm": 150.0, "bearing_deg": 0.0}])
        self._look(s, [{"tag_id": 7, "range_cm": 90.0, "bearing_deg": 0.0}])
        self._look(s, [{"tag_id": 7, "range_cm": 120.0, "bearing_deg": 0.0}])
        self.assertEqual(s.tags[7][2], 90.0)

    def test_too_far_to_approach_is_left_for_later(self):
        from config import RELOC_FIX_APPROACH_START_MAX_RANGE_CM

        s = self._sightings()
        self._look(s, [{"tag_id": 7, "range_cm": RELOC_FIX_APPROACH_START_MAX_RANGE_CM + 1.0, "bearing_deg": 0.0}])
        self.assertEqual(s.tags, {})

    def test_uses_the_pan_of_the_step_it_was_seen_at(self):
        from behaviors.localize import NewTagSightings

        s = NewTagSightings(self.mapper, _GlimpseVision(10.0, [{"tag_id": 7, "range_cm": 100.0, "bearing_deg": 0.0}]),
                            set())
        with patch("behaviors.localize.camera_to_robot_observation", return_value=(100.0, -30.0, None)) as c2r:
            s.look(120.0, 9.0)
        self.assertEqual(c2r.call_args.args[3], 120.0)
        self.assertGreater(s.tags[7][1], 0.0)  # -30 deg bearing = left = +y


class TestApproachTagsGlimpsed(unittest.TestCase):
    def test_bearing_to_map_point(self):
        from behaviors.localize import bearing_to_map_point

        pose = SimpleNamespace(x_cm=0.0, y_cm=0.0, theta_deg=0.0)
        self.assertAlmostEqual(bearing_to_map_point(pose, 100.0, -100.0), 45.0)   # ahead-right
        self.assertAlmostEqual(bearing_to_map_point(pose, 100.0, 100.0), -45.0)   # ahead-left
        pose = SimpleNamespace(x_cm=10.0, y_cm=0.0, theta_deg=90.0)
        self.assertAlmostEqual(bearing_to_map_point(pose, 10.0, 50.0), 0.0)       # dead ahead

    def test_nearest_first_and_skips_tags_marked_on_the_way(self):
        from behaviors.localize import approach_tags_glimpsed

        mapper = SimpleNamespace(pose=SimpleNamespace(x_cm=0.0, y_cm=0.0, theta_deg=0.0))
        sightings = SimpleNamespace(tags={1: (200.0, 0.0, 200.0), 2: (0.0, -50.0, 50.0), 4: (0.0, 80.0, 80.0)})
        marked = set()
        visits = []

        def approach(_m, _v, _sk, _ch, marked_ids, tag_id, bearing, **_kw):
            visits.append((tag_id, round(bearing, 6)))
            marked_ids.add(tag_id)
            if tag_id == 2:
                marked_ids.add(4)  # tag 4 was centred in view when 2 got marked
            return True

        with patch("behaviors.localize._approach_and_mark_new_tag", side_effect=approach), \
             patch("navigation.abort_requested", return_value=False):
            n = approach_tags_glimpsed(mapper, None, None, 1, marked, sightings)
        self.assertEqual(visits, [(2, 90.0), (1, 0.0)])
        self.assertEqual(n, 2)


class TestEnRouteFixDue(unittest.TestCase):
    """En-route tag fixes only when the pose needs one (operator, 2026-11-09): not because a known tag is in view."""

    def _mapper(self, sigma_cm, fixed_ago_sec):
        m = SimpleNamespace(pose_sigma=(sigma_cm, 2.0))
        m.last_fix_mono = None if fixed_ago_sec is None else time.monotonic() - fixed_ago_sec
        return m

    def test_fresh_trusted_pose_keeps_to_the_route(self):
        self.assertIsNone(en_route_fix_due(self._mapper(8.0, 30.0)))

    def test_drift_makes_it_due(self):
        self.assertIn("drift", en_route_fix_due(self._mapper(EN_ROUTE_FIX_MIN_SIGMA_CM, 30.0)))

    def test_an_old_fix_makes_it_due(self):
        self.assertIn("ago", en_route_fix_due(self._mapper(8.0, EN_ROUTE_FIX_MAX_AGE_SEC + 1.0)))

    def test_no_fix_yet_is_due(self):
        self.assertEqual(en_route_fix_due(self._mapper(8.0, None)), "no fix yet")


class TestMappingWorkerFixTime(unittest.TestCase):
    def test_fixes_stamp_it_and_a_map_load_clears_it(self):
        w = MappingWorker(
            SimpleMapper(), proximity_edge_distance_cm=10.0, proximity_stop_distance_cm=10.0,
            proximity_left_forward_cm=0.0, proximity_left_lateral_cm=0.0, proximity_right_forward_cm=0.0,
            proximity_right_lateral_cm=0.0, proximity_sensor_pitch_down_deg=0.0,
        )
        self.assertIsNone(w.last_fix_mono)
        w.set_pose(0.0, 0.0, 0.0)
        self.assertIsNotNone(w.last_fix_mono)
        w.last_fix_mono = None
        w.apply_pose_fix(1.0, 0.0, None, sigma_cm=5.0, sigma_deg=0.0, source="test")
        self.assertIsNotNone(w.last_fix_mono)


if __name__ == "__main__":
    unittest.main(verbosity=2)
