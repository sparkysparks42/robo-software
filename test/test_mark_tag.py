# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Covers the mark-tag feature's storage layer: SimpleMapper.add_tag_mark (overwrite semantics,
JSON schema, save() smoke test), MappingWorker's passthrough, RemoteMapper's forwarding list,
render_map.py drawing a synthetic "tags" list without error, and the range/bearing -> map-frame
position math (tag_position_from_observation) that auto-mark now uses instead of the robot's own
pose."""

import json
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from behaviors.localize import auto_mark_visible_tags
from config import CAM_HOME_PAN_DEG, POSE_FIX_TAG_SIGMA_CM, POSE_FIX_TAG_SIGMA_DEG
from mapping.map2d import SimpleMapper
from mapping.proc import _FORWARDED
from mapping.render_map import render_from_json
from mapping.runtime import MappingWorker
from mapping.tag_map import camera_to_robot_observation, tag_position_from_observation
from vision.vision_proc import MODE_APRILTAG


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
    """Stands in for vision/vision_proxy.py::VisionProxy for auto_mark_visible_tags tests."""

    def __init__(self, tags, age_sec=0.0):
        self._tags = tags
        self._age_sec = age_sec

    def latest_tags_age_sec(self):
        return self._age_sec

    def latest_tags(self):
        return self._tags

    def latest_mode(self):
        # Always already-switched -- no simulated vision-child mode-switch latency, matching
        # test_relocalize.py's _FakeVisionProxy: these tests exercise marking/sweep logic, not
        # any caller's RELOC_MODE_SWITCH_TIMEOUT_SEC wait (2026-09-16).
        return MODE_APRILTAG


class _PhysicalVisionProxy(_FakeVisionProxy):
    """_FakeVisionProxy whose fixture tags are the PHYSICAL truth (from the robot's spin centre),
    reported the way the real camera would see them -- see _as_camera_sees."""

    def latest_tags(self):
        return _as_camera_sees(super().latest_tags())


class TestSimpleMapperAddTagMark(unittest.TestCase):
    def test_add_tag_mark_stores_expected_fields(self):
        mapper = SimpleMapper()
        mapper.add_tag_mark(5, 12.0, -8.0, 90.0)
        self.assertEqual(len(mapper.tag_marks), 1)
        mark = mapper.tag_marks[5]
        self.assertEqual(mark["tag_id"], 5)
        self.assertEqual(mark["x_cm"], 12.0)
        self.assertEqual(mark["y_cm"], -8.0)
        self.assertEqual(mark["theta_deg"], 90.0)
        self.assertIsNone(mark["quality"])

    def test_remarking_same_tag_overwrites_not_appends(self):
        mapper = SimpleMapper()
        mapper.add_tag_mark(5, 0.0, 0.0, 0.0)
        mapper.add_tag_mark(5, 20.0, 30.0, 45.0)
        self.assertEqual(len(mapper.tag_marks), 1)
        mark = mapper.tag_marks[5]
        self.assertEqual(mark["x_cm"], 20.0)
        self.assertEqual(mark["y_cm"], 30.0)


class TestSimpleMapperAddTagMarkQuality(unittest.TestCase):
    """2026-09-14: add_tag_mark's `quality` parameter (mapping.tag_map.tag_observation_quality) --
    "replace only if better," not always-overwrite, for the auto-mark path. See add_tag_mark's own
    docstring for the reasoning (this decision has to live here, not in the caller, because
    RemoteMapper is fire-and-forget with no read-back path -- see mapping/proc.py)."""

    def test_quality_none_always_overwrites_even_a_higher_quality_existing_mark(self):
        # The manual `robo mark-tag` path (quality=None) is a deliberate operator override -- it
        # must win even against a very good existing auto-mark.
        mapper = SimpleMapper()
        mapper.add_tag_mark(5, 0.0, 0.0, 0.0, quality=99.0)
        mapper.add_tag_mark(5, 20.0, 30.0, 45.0)  # quality=None
        mark = mapper.tag_marks[5]
        self.assertEqual(mark["x_cm"], 20.0)
        self.assertIsNone(mark["quality"])

    def test_first_auto_mark_is_always_accepted(self):
        mapper = SimpleMapper()
        mapper.add_tag_mark(5, 10.0, 0.0, 0.0, quality=0.001)
        mark = mapper.tag_marks[5]
        self.assertEqual(mark["x_cm"], 10.0)
        self.assertEqual(mark["quality"], 0.001)

    def test_a_lower_quality_auto_mark_does_not_replace_the_stored_one(self):
        mapper = SimpleMapper()
        mapper.add_tag_mark(5, 10.0, 0.0, 0.0, quality=0.5)
        mapper.add_tag_mark(5, 999.0, 999.0, 0.0, quality=0.1)
        mark = mapper.tag_marks[5]
        self.assertEqual(mark["x_cm"], 10.0)
        self.assertEqual(mark["quality"], 0.5)

    def test_an_equal_quality_auto_mark_does_not_replace_the_stored_one(self):
        # Strict improvement required (>, not >=) -- an identical-quality re-sighting is not a
        # reason to churn the stored position.
        mapper = SimpleMapper()
        mapper.add_tag_mark(5, 10.0, 0.0, 0.0, quality=0.5)
        mapper.add_tag_mark(5, 999.0, 999.0, 0.0, quality=0.5)
        self.assertEqual(mapper.tag_marks[5]["x_cm"], 10.0)

    def test_a_higher_quality_auto_mark_replaces_the_stored_one(self):
        mapper = SimpleMapper()
        mapper.add_tag_mark(5, 10.0, 0.0, 0.0, quality=0.1)
        mapper.add_tag_mark(5, 20.0, 0.0, 0.0, quality=0.5)
        mark = mapper.tag_marks[5]
        self.assertEqual(mark["x_cm"], 20.0)
        self.assertEqual(mark["quality"], 0.5)

    def test_auto_mark_never_beats_a_quality_less_existing_mark(self):
        # A manual mark (or anything saved before this field existed, see load()'s NaN->None
        # fallback) is treated as unbeatable by an auto-mark -- an auto process must never
        # silently undo a deliberate manual correction.
        mapper = SimpleMapper()
        mapper.add_tag_mark(5, 10.0, 0.0, 0.0)  # quality=None
        mapper.add_tag_mark(5, 999.0, 999.0, 0.0, quality=1e9)
        self.assertEqual(mapper.tag_marks[5]["x_cm"], 10.0)

    def test_reset_map_clears_tag_marks(self):
        mapper = SimpleMapper()
        mapper.add_tag_mark(1, 0.0, 0.0, 0.0)
        mapper.reset_map()
        self.assertEqual(mapper.tag_marks, {})

    def test_to_json_includes_tags(self):
        mapper = SimpleMapper()
        mapper.add_tag_mark(3, 5.0, 6.0, 0.0)
        data = mapper.to_json()
        self.assertIn("tags", data)
        self.assertEqual(len(data["tags"]), 1)
        self.assertEqual(data["tags"][0]["tag_id"], 3)

    def test_save_writes_npz_and_png_with_tag_marker(self):
        mapper = SimpleMapper()
        mapper.add_tag_mark(1, 0.0, 0.0, 0.0)
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = str(Path(tmp) / "current")
            out_png = str(Path(tmp) / "map.png")
            mapper.save_npz(out_dir=out_dir)
            mapper.render(out_png=out_png)
            self.assertTrue((Path(out_dir) / "map.npz").exists())
            self.assertTrue(Path(out_png).exists())

    def test_export_json_includes_tags(self):
        mapper = SimpleMapper()
        mapper.add_tag_mark(1, 0.0, 0.0, 0.0)
        with tempfile.TemporaryDirectory() as tmp:
            out_json = str(Path(tmp) / "map.json")
            mapper.export_json(out_json)
            self.assertTrue(Path(out_json).exists())
            data = json.loads(Path(out_json).read_text())
            self.assertEqual(len(data["tags"]), 1)


class TestMappingWorkerPassthrough(unittest.TestCase):
    def test_add_tag_mark_forwards_to_mapper(self):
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
        _localize(worker)
        worker.add_tag_mark(7, 1.0, 2.0, 3.0)
        self.assertIn(7, mapper.tag_marks)
        self.assertEqual(mapper.tag_marks[7]["x_cm"], 1.0)

    def test_add_tag_mark_forwards_quality(self):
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
        _localize(worker)
        worker.add_tag_mark(7, 1.0, 2.0, 3.0, quality=0.42)
        self.assertEqual(mapper.tag_marks[7]["quality"], 0.42)
        # A lower-quality forwarded mark must be rejected by the real SimpleMapper underneath,
        # same as calling add_tag_mark on it directly -- MappingWorker must not re-implement or
        # bypass that decision.
        worker.add_tag_mark(7, 99.0, 99.0, 0.0, quality=0.01)
        self.assertEqual(mapper.tag_marks[7]["x_cm"], 1.0)


class TestRemoteMapperForwardsAddTagMark(unittest.TestCase):
    def test_add_tag_mark_is_forwarded(self):
        self.assertIn("add_tag_mark", _FORWARDED)


class TestRenderMapTagMarkers(unittest.TestCase):
    def test_render_from_json_with_tags_does_not_raise(self):
        data = {
            "meta": {"cell_cm": 10, "grid_format": "log_odds"},
            "pose": {"x_cm": 0.0, "y_cm": 0.0, "theta_deg": 0.0},
            "barriers": [],
            "tags": [{"tag_id": 2, "x_cm": 30.0, "y_cm": -20.0, "theta_deg": 0.0}],
            "grid": [[0.0] * 10 for _ in range(10)],
        }
        with tempfile.TemporaryDirectory() as tmp:
            json_path = Path(tmp) / "map.json"
            json_path.write_text(json.dumps(data))
            out_path = Path(tmp) / "rendered.png"
            render_from_json(json_path, out_path)
            self.assertTrue(out_path.exists())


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
    _localize(worker)
    return mapper, worker


def _localize(worker):
    """A worker starts unlocalized and writes nothing (REQUIREMENTS LOC-5); these tests start from a fix."""
    worker._belief.set(POSE_FIX_TAG_SIGMA_CM, POSE_FIX_TAG_SIGMA_DEG)


class TestMappingWorkerInitialPose(unittest.TestCase):
    """MappingWorker's parent-side pose mirror used to always start at (0,0,0), even when the
    real mapper resumed a persisted map with a real prior pose -- see mapping/map2d.py::
    read_persisted_pose's docstring for the bug this fixes. Pins that the constructor's
    `initial_pose` seeds the mirror, and that omitting it keeps the old fresh-(0,0,0) behavior."""

    def test_initial_pose_seeds_the_mirror(self):
        from mapping.map2d import Pose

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
            initial_pose=Pose(12.5, -7.25, 33.0),
        )
        self.assertAlmostEqual(worker.pose.x_cm, 12.5)
        self.assertAlmostEqual(worker.pose.y_cm, -7.25)
        self.assertAlmostEqual(worker.pose.theta_deg, 33.0)

    def test_no_initial_pose_defaults_to_origin(self):
        _, worker = _make_worker()
        self.assertAlmostEqual(worker.pose.x_cm, 0.0)
        self.assertAlmostEqual(worker.pose.y_cm, 0.0)
        self.assertAlmostEqual(worker.pose.theta_deg, 0.0)


class TestAutoMarkVisibleTags(unittest.TestCase):
    def test_marks_a_newly_seen_tag(self):
        mapper, worker = _make_worker()
        # Robot pose is origin/theta=0 (worker's default). bearing_deg=0 = dead ahead, so the
        # marked position should land at (range_cm, 0), NOT at the robot's own pose -- that's the
        # bug this whole fix is for.
        vision_proxy = _PhysicalVisionProxy([{"tag_id": 4, "range_cm": 50.0, "bearing_deg": 0.0}])
        marked_tag_ids = set()
        auto_mark_visible_tags(worker, vision_proxy, marked_tag_ids)
        self.assertIn(4, mapper.tag_marks)
        self.assertEqual(marked_tag_ids, {4})
        mark = mapper.tag_marks[4]
        self.assertAlmostEqual(mark["x_cm"], 50.0, places=3)
        self.assertAlmostEqual(mark["y_cm"], 0.0, places=3)

    def test_skip_tag_ids_leaves_a_known_tag_where_it_was(self):
        """The pre-fix search (pan_sweep_for_fix) passes every mapped tag so a drifted pose cannot drag
        a known tag across the map (2026-09-30: tag 14 moved ~60cm on a resumed-map explore startup)."""
        mapper, worker = _make_worker()
        mapper.add_tag_mark(4, 99.0, 99.0, 0.0, quality=1e-9)
        vision_proxy = _PhysicalVisionProxy([{"tag_id": 4, "range_cm": 50.0, "bearing_deg": 0.0}])
        marked_tag_ids = set()
        count = auto_mark_visible_tags(worker, vision_proxy, marked_tag_ids, skip_tag_ids={4})
        self.assertEqual(count, 0)
        self.assertEqual(marked_tag_ids, set())
        self.assertAlmostEqual(mapper.tag_marks[4]["x_cm"], 99.0, places=3)
        self.assertAlmostEqual(mapper.tag_marks[4]["y_cm"], 99.0, places=3)

    def test_skip_tag_ids_still_marks_other_tags(self):
        mapper, worker = _make_worker()
        vision_proxy = _PhysicalVisionProxy([{"tag_id": 9, "range_cm": 50.0, "bearing_deg": 0.0}])
        auto_mark_visible_tags(worker, vision_proxy, set(), skip_tag_ids={4})
        self.assertIn(9, mapper.tag_marks)

    def test_marks_a_tag_to_the_side_using_bearing(self):
        mapper, worker = _make_worker()
        # bearing=+90 (right) at range 30 from a robot facing 0 should land at (0, -30) --
        # abs_bearing_deg = theta - bearing = -90, so x=cos(-90)*30=0, y=sin(-90)*30=-30. Matches
        # mapping/tag_map.py::tag_position_from_observation's own sign-convention tests below
        # (fixed 2026-09-09, see that module's docstring for the hardware-confirmed derivation).
        vision_proxy = _PhysicalVisionProxy([{"tag_id": 9, "range_cm": 30.0, "bearing_deg": 90.0}])
        marked_tag_ids = set()
        auto_mark_visible_tags(worker, vision_proxy, marked_tag_ids)
        mark = mapper.tag_marks[9]
        self.assertAlmostEqual(mark["x_cm"], 0.0, places=3)
        self.assertAlmostEqual(mark["y_cm"], -30.0, places=3)

    def test_does_not_override_a_manual_mark_regardless_of_marked_tag_ids(self):
        # 2026-09-14 rewrite: the reject decision now lives in SimpleMapper.add_tag_mark (a
        # quality-less existing mark is unbeatable by an auto-mark -- see its docstring), not in
        # `marked_tag_ids` membership. This seeds the manual mark WITHOUT seeding marked_tag_ids,
        # to prove the caller-side set no longer gates whether a mark attempt is even sent.
        mapper, worker = _make_worker()
        vision_proxy = _FakeVisionProxy([{"tag_id": 4, "range_cm": 50.0, "bearing_deg": 0.0}])
        mapper.add_tag_mark(4, 99.0, 99.0, 0.0)  # manual-style seed, quality=None
        auto_mark_visible_tags(worker, vision_proxy, marked_tag_ids=set())
        self.assertEqual(mapper.tag_marks[4]["x_cm"], 99.0)

    def test_every_visible_tag_gets_an_attempt_every_call_regardless_of_marked_tag_ids(self):
        # 2026-09-14 rewrite: marked_tag_ids no longer gates whether auto_mark_visible_tags even
        # tries a tag -- it now only affects the session-counting return value, since the real
        # accept/reject decision moved to SimpleMapper.add_tag_mark (quality-based). Pre-seeding
        # tag 1 into marked_tag_ids (but NOT into mapper.tag_marks -- these are different objects,
        # see this function's docstring) must not stop tag 1 from actually getting marked.
        mapper, worker = _make_worker()
        vision_proxy = _FakeVisionProxy(
            [
                {"tag_id": 1, "range_cm": 40.0, "bearing_deg": 0.0},
                {"tag_id": 2, "range_cm": 60.0, "bearing_deg": 0.0},
            ]
        )
        marked_tag_ids = {1}
        marked_count = auto_mark_visible_tags(worker, vision_proxy, marked_tag_ids)
        self.assertIn(1, mapper.tag_marks)
        self.assertIn(2, mapper.tag_marks)
        self.assertEqual(marked_tag_ids, {1, 2})
        self.assertEqual(marked_count, 1)  # only tag 2 is a NEW entry in marked_tag_ids this call

    def test_a_better_later_sighting_replaces_an_earlier_worse_one(self):
        # The actual feature requested: a tag glimpsed at a bad angle/range early, then seen again
        # later under better conditions, ends up at the BETTER position -- not stuck with the
        # first one. Bearing=0 (dead-on, incidence=0) beats bearing=80 at the same range/pose_err
        # by construction of tag_observation_quality's cos(incidence) term.
        mapper, worker = _make_worker()
        bad_tags = _PhysicalVisionProxy([{
            "tag_id": 4, "range_cm": 50.0, "bearing_deg": 80.0, "normal_bearing_deg": 100.0,
        }])
        auto_mark_visible_tags(worker, bad_tags, marked_tag_ids=set())
        bad_x = mapper.tag_marks[4]["x_cm"]
        good_tags = _PhysicalVisionProxy([{
            "tag_id": 4, "range_cm": 50.0, "bearing_deg": 0.0, "normal_bearing_deg": 180.0,
        }])
        auto_mark_visible_tags(worker, good_tags, marked_tag_ids=set())
        mark = mapper.tag_marks[4]
        self.assertNotAlmostEqual(mark["x_cm"], bad_x, places=3)
        self.assertAlmostEqual(mark["x_cm"], 50.0, places=3)  # dead-ahead at range 50
        self.assertGreater(mark["quality"], 0.0)

    def test_a_worse_later_sighting_does_not_replace_an_earlier_better_one(self):
        mapper, worker = _make_worker()
        good_tags = _PhysicalVisionProxy([{
            "tag_id": 4, "range_cm": 50.0, "bearing_deg": 0.0, "normal_bearing_deg": 180.0,
        }])
        auto_mark_visible_tags(worker, good_tags, marked_tag_ids=set())
        bad_tags = _PhysicalVisionProxy([{
            "tag_id": 4, "range_cm": 50.0, "bearing_deg": 80.0, "normal_bearing_deg": 100.0,
        }])
        auto_mark_visible_tags(worker, bad_tags, marked_tag_ids=set())
        mark = mapper.tag_marks[4]
        self.assertAlmostEqual(mark["x_cm"], 50.0, places=3)  # still the dead-ahead reading

    def test_debug_logs_every_sighting_including_already_marked_ones(self):
        # 2026-09-14, operator-requested: the per-mark INFO log only ever fires once per tag_id
        # per session (marked_tag_ids drops every later sighting before it's reached) -- this
        # unconditional DEBUG line is what actually lets a real pose_err distribution be built,
        # so it must fire for EVERY tag in view each tick, marked or not.
        mapper, worker = _make_worker()
        vision_proxy = _FakeVisionProxy(
            [
                {"tag_id": 1, "range_cm": 40.0, "bearing_deg": 0.0, "pose_err": 1e-6},
                {"tag_id": 2, "range_cm": 60.0, "bearing_deg": 0.0, "pose_err": 5e-4},
            ]
        )
        with patch("behaviors.localize.logger") as mock_logger:
            auto_mark_visible_tags(worker, vision_proxy, marked_tag_ids={1})
        self.assertEqual(mock_logger.debug.call_count, 2)

    def test_stale_detection_is_ignored(self):
        mapper, worker = _make_worker()
        vision_proxy = _FakeVisionProxy(
            [{"tag_id": 4, "range_cm": 50.0, "bearing_deg": 0.0}], age_sec=999.0
        )
        marked_tag_ids = set()
        auto_mark_visible_tags(worker, vision_proxy, marked_tag_ids)
        self.assertEqual(mapper.tag_marks, {})
        self.assertEqual(marked_tag_ids, set())

    def test_marks_fine_with_a_pose_err_field_present(self):
        # 2026-09-14 instrumentation (see this function's field-finding docstring note):
        # pose_err is logged, not yet gated -- a tag still gets marked regardless of its value.
        mapper, worker = _make_worker()
        vision_proxy = _FakeVisionProxy(
            [{"tag_id": 4, "range_cm": 50.0, "bearing_deg": 0.0, "pose_err": 12.5}]
        )
        auto_mark_visible_tags(worker, vision_proxy, set())
        self.assertIn(4, mapper.tag_marks)

    def test_marks_fine_without_a_pose_err_field_at_all(self):
        # Older/synthetic tag dicts without the key must not crash the new log line.
        mapper, worker = _make_worker()
        vision_proxy = _FakeVisionProxy([{"tag_id": 4, "range_cm": 50.0, "bearing_deg": 0.0}])
        auto_mark_visible_tags(worker, vision_proxy, set())
        self.assertIn(4, mapper.tag_marks)

    def test_no_vision_proxy_is_a_noop(self):
        mapper, worker = _make_worker()
        marked_tag_ids = set()
        auto_mark_visible_tags(worker, None, marked_tag_ids)
        self.assertEqual(mapper.tag_marks, {})

    def test_tag_with_no_pose_estimate_is_skipped_not_marked(self):
        # Same shape latest_tags() publishes when dt_apriltags couldn't solve a pose this tick
        # (see vision/vision_proc.py::_tag_to_dict's range_cm/bearing_deg=None default). Should be
        # retried next tick, not treated as seen.
        mapper, worker = _make_worker()
        vision_proxy = _FakeVisionProxy([{"tag_id": 4, "range_cm": None, "bearing_deg": None}])
        marked_tag_ids = set()
        auto_mark_visible_tags(worker, vision_proxy, marked_tag_ids)
        self.assertEqual(mapper.tag_marks, {})
        self.assertEqual(marked_tag_ids, set())

    def test_out_of_range_reading_is_rejected(self):
        from config import MARK_TAG_MAX_RANGE_CM

        mapper, worker = _make_worker()
        vision_proxy = _FakeVisionProxy(
            [{"tag_id": 4, "range_cm": MARK_TAG_MAX_RANGE_CM + 50.0, "bearing_deg": 0.0}]
        )
        marked_tag_ids = set()
        auto_mark_visible_tags(worker, vision_proxy, marked_tag_ids)
        self.assertEqual(mapper.tag_marks, {})
        self.assertEqual(marked_tag_ids, set())

    def test_degenerate_near_zero_range_is_rejected(self):
        mapper, worker = _make_worker()
        vision_proxy = _FakeVisionProxy([{"tag_id": 4, "range_cm": 0.0, "bearing_deg": 0.0}])
        marked_tag_ids = set()
        auto_mark_visible_tags(worker, vision_proxy, marked_tag_ids)
        self.assertEqual(mapper.tag_marks, {})

    def test_off_center_beyond_tolerance_refuses_to_mark(self):
        # 2026-09-18 fix (operator directive, originally 2026-09-16 for the pose-FIX path only):
        # "we should never be calculating bearing or position if the camera is not centered."
        # A tag seen with the head panned 30deg off home must NOT be marked at all -- pan_offset_
        # deg arithmetic is no longer trusted to convert an off-center sighting into a position,
        # only `approach_and_mark_new_tag`'s center-pan + face-with-the-chassis dance is.
        mapper, worker = _make_worker()
        vision_proxy = _FakeVisionProxy([{"tag_id": 4, "range_cm": 50.0, "bearing_deg": 0.0}])
        with patch("behaviors.localize.last_requested_angle", return_value=CAM_HOME_PAN_DEG - 30.0):
            marked_count = auto_mark_visible_tags(worker, vision_proxy, set())
        self.assertEqual(marked_count, 0)
        self.assertNotIn(4, mapper.tag_marks)

    def test_small_pan_offset_within_tolerance_still_applies_correction(self):
        # RELOC_FIX_MAX_PAN_OFFSET_DEG allows minor real-world pan-servo positioning slop right at
        # home -- a sighting just inside that tolerance still gets the pan_offset correction
        # applied, same math as before, just gated to genuinely-near-home sightings only.
        from config import RELOC_FIX_MAX_PAN_OFFSET_DEG

        small_offset = float(RELOC_FIX_MAX_PAN_OFFSET_DEG) / 2.0
        mapper, worker = _make_worker()
        vision_proxy = _FakeVisionProxy([{"tag_id": 4, "range_cm": 50.0, "bearing_deg": 0.0}])
        with patch("behaviors.localize.last_requested_angle", return_value=CAM_HOME_PAN_DEG - small_offset):
            auto_mark_visible_tags(worker, vision_proxy, set())
        mark = mapper.tag_marks[4]
        # converted at the pan it was actually seen at, through the calibrated head model
        r, b, _ = camera_to_robot_observation(50.0, 0.0, None, CAM_HOME_PAN_DEG - small_offset)
        expected_x, expected_y = tag_position_from_observation(0.0, 0.0, 0.0, r, b)
        self.assertAlmostEqual(mark["x_cm"], expected_x, places=3)
        self.assertAlmostEqual(mark["y_cm"], expected_y, places=3)

    def test_marks_the_tags_own_heading_not_the_robot_pose(self):
        # Fix for plan §5.9. Robot facing 90deg, detection carries a normal_bearing_deg of -30 ->
        # tag_heading_from_observation(90, -30) = 120, NOT the robot's own theta_deg (90).
        mapper, worker = _make_worker()
        worker.set_pose(0.0, 0.0, 90.0)
        vision_proxy = _PhysicalVisionProxy([{
            "tag_id": 4, "range_cm": 50.0, "bearing_deg": 0.0, "normal_bearing_deg": -30.0,
        }])
        auto_mark_visible_tags(worker, vision_proxy, set())
        self.assertAlmostEqual(mapper.tag_marks[4]["theta_deg"], 120.0, places=6)

    def test_falls_back_to_robot_pose_when_no_normal_bearing_available(self):
        # Same shape a pre-fix or normal_bearing-less detection would carry -- must still mark
        # (position is independent of this), just with the old, known-approximate heading value,
        # no worse than before this fix.
        mapper, worker = _make_worker()
        worker.set_pose(0.0, 0.0, 90.0)
        vision_proxy = _FakeVisionProxy([{"tag_id": 4, "range_cm": 50.0, "bearing_deg": 0.0}])
        auto_mark_visible_tags(worker, vision_proxy, set())
        self.assertAlmostEqual(mapper.tag_marks[4]["theta_deg"], 90.0, places=6)


class TestTagPositionFromObservation(unittest.TestCase):
    """Pins the sign convention before trusting it on hardware -- see the plan's own note that
    this needs a synthetic case checked in software first."""

    def test_tag_dead_ahead_of_robot_at_origin(self):
        x_cm, y_cm = tag_position_from_observation(0.0, 0.0, 0.0, 100.0, 0.0)
        self.assertAlmostEqual(x_cm, 100.0, places=6)
        self.assertAlmostEqual(y_cm, 0.0, places=6)

    def test_tag_to_the_right_of_robot_at_origin(self):
        # bearing=+90 (right), robot facing 0 (+x) -- abs_bearing_deg = theta - bearing = -90.
        # theta_deg is standard math/CCW-positive (confirmed on hardware: IMU heading increases
        # on a physical CCW turn), so CCW is a LEFT turn and the world angle you reach by
        # INCREASING theta is to the robot's left, not its right -- +90=right must therefore
        # SUBTRACT from theta, landing at -y, not +y. (Sign fixed 2026-09-09 after a live
        # robo relocalize test with the tag operator-confirmed to the robot's physical right
        # placed the fix on the wrong side under the old "+" convention -- see
        # mapping/tag_map.py::tag_position_from_observation's docstring.)
        x_cm, y_cm = tag_position_from_observation(0.0, 0.0, 0.0, 100.0, 90.0)
        self.assertAlmostEqual(x_cm, 0.0, places=6)
        self.assertAlmostEqual(y_cm, -100.0, places=6)

    def test_accounts_for_nonzero_robot_pose(self):
        # Robot at (10, 20) facing 90 deg (i.e. its "forward" points along +y), tag dead ahead at
        # range 50 should land at (10, 70).
        x_cm, y_cm = tag_position_from_observation(10.0, 20.0, 90.0, 50.0, 0.0)
        self.assertAlmostEqual(x_cm, 10.0, places=6)
        self.assertAlmostEqual(y_cm, 70.0, places=6)

    def test_is_the_exact_inverse_of_expected_observation(self):
        # expected_observation(robot_x, robot_y, robot_theta, tag_id) computes (range, bearing)
        # from a known map-frame tag position; feeding that straight back into
        # tag_position_from_observation should recover the original tag position exactly.
        from config import TAG_POSITIONS
        from mapping.tag_map import expected_observation

        tag_id = next(iter(TAG_POSITIONS))
        tag_x, tag_y, _ = TAG_POSITIONS[tag_id]
        robot_x, robot_y, robot_theta = -15.0, 40.0, 137.0
        range_cm, bearing_deg = expected_observation(robot_x, robot_y, robot_theta, tag_id)
        got_x, got_y = tag_position_from_observation(robot_x, robot_y, robot_theta, range_cm, bearing_deg)
        self.assertAlmostEqual(got_x, tag_x, places=6)
        self.assertAlmostEqual(got_y, tag_y, places=6)


class TestRobotPoseFromTagObservation(unittest.TestCase):
    """Workstream B: pins robot_pose_from_tag_observation as the exact algebraic inverse of
    tag_position_from_observation, holding theta fixed -- same style as
    TestTagPositionFromObservation.test_is_the_exact_inverse_of_expected_observation above."""

    def test_is_the_exact_inverse_of_tag_position_from_observation(self):
        from mapping.tag_map import robot_pose_from_tag_observation

        robot_x, robot_y, robot_theta = -15.0, 40.0, 137.0
        range_cm, bearing_deg = 62.0, 24.0
        tag_x, tag_y = tag_position_from_observation(robot_x, robot_y, robot_theta, range_cm, bearing_deg)
        got_x, got_y = robot_pose_from_tag_observation(tag_x, tag_y, robot_theta, range_cm, bearing_deg)
        self.assertAlmostEqual(got_x, robot_x, places=6)
        self.assertAlmostEqual(got_y, robot_y, places=6)

    def test_tag_dead_ahead_places_robot_behind_it(self):
        from mapping.tag_map import robot_pose_from_tag_observation

        # Tag at (100, 0), robot facing 0 (east), tag dead ahead (bearing=0) at range 100 --
        # robot must be at the origin.
        x_cm, y_cm = robot_pose_from_tag_observation(100.0, 0.0, 0.0, 100.0, 0.0)
        self.assertAlmostEqual(x_cm, 0.0, places=6)
        self.assertAlmostEqual(y_cm, 0.0, places=6)

    def test_tag_to_the_right_of_robot(self):
        from mapping.tag_map import robot_pose_from_tag_observation

        # Mirrors TestTagPositionFromObservation.test_tag_to_the_right_of_robot_at_origin: a tag
        # at (0, -100) [physically to the right of a robot facing +x, see that test's comment for
        # the sign derivation] seen at bearing=+90 (right) by a robot facing 0 must place the
        # robot back at the origin.
        x_cm, y_cm = robot_pose_from_tag_observation(0.0, -100.0, 0.0, 100.0, 90.0)
        self.assertAlmostEqual(x_cm, 0.0, places=6)
        self.assertAlmostEqual(y_cm, 0.0, places=6)


class TestTagNormalBearingFromPoseR(unittest.TestCase):
    """Pins mapping/tag_map.py::tag_normal_bearing_from_pose_R's convention -- HARDWARE-CONFIRMED
    2026-09-09 (see that function's docstring): the original un-negated `pose_R @ [0,0,1]` read
    -1.9deg for a robot squared up dead-on to a known tag, where the unambiguous physical
    prediction is ~180deg (the tag's outward face must point back toward the camera) -- so the
    third column is negated (`pose_R @ [0,0,-1]`)."""

    def test_tag_facing_squarely_toward_the_camera_reads_near_180(self):
        from mapping.tag_map import tag_normal_bearing_from_pose_R

        # pose_R's third column is the tag's local Z axis expressed in camera frame. A tag
        # squared up dead-on (camera sitting exactly along the tag's own physical face-normal)
        # has that column align with the camera's own +Z (n_x=0, n_z=1) -- the hardware-confirmed
        # case, and the reason for the negation: this must read ~180deg, not 0.
        pose_R = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        bearing_deg = tag_normal_bearing_from_pose_R(pose_R)
        self.assertAlmostEqual(abs(bearing_deg), 180.0, places=6)

    def test_tag_normal_turned_to_the_right_of_that_baseline(self):
        from mapping.tag_map import tag_normal_bearing_from_pose_R

        # Third column (n_x, n_y, n_z) = (0.6, 0, 0.8): negating both components before atan2
        # turns a positive-x column into a bearing to the LEFT of the 180deg baseline (i.e. a
        # smaller positive angle), matching atan2(-0.6, -0.8).
        pose_R = [[1.0, 0.0, 0.6], [0.0, 1.0, 0.0], [0.0, 0.0, 0.8]]
        bearing_deg = tag_normal_bearing_from_pose_R(pose_R)
        self.assertAlmostEqual(bearing_deg, math.degrees(math.atan2(-0.6, -0.8)), places=6)

    def test_pan_offset_is_added(self):
        from mapping.tag_map import tag_normal_bearing_from_pose_R

        pose_R = [[1.0, 0.0, 0.6], [0.0, 1.0, 0.0], [0.0, 0.0, 0.8]]
        without_offset = tag_normal_bearing_from_pose_R(pose_R)
        with_offset = tag_normal_bearing_from_pose_R(pose_R, pan_offset_deg=15.0)
        self.assertAlmostEqual(with_offset - without_offset, 15.0, places=6)

    def test_flip_n_x_negates_only_the_x_term_not_n_z(self):
        # 2026-09-15: flip_n_x is the diagnostic escape hatch for n_x's not-yet-off-axis-confirmed
        # sign (see this function's docstring) -- pins its exact effect: n_z (hardware-confirmed
        # 2026-09-09, unrelated to this flag) must be untouched, only n_x's sign inverted.
        from mapping.tag_map import tag_normal_bearing_from_pose_R

        pose_R = [[1.0, 0.0, 0.6], [0.0, 1.0, 0.0], [0.0, 0.0, 0.8]]
        default_bearing = tag_normal_bearing_from_pose_R(pose_R)
        flipped_bearing = tag_normal_bearing_from_pose_R(pose_R, flip_n_x=True)
        # default: atan2(-0.6, -0.8); flipped: atan2(+0.6, -0.8) -- n_z's sign (-0.8) unchanged.
        self.assertAlmostEqual(default_bearing, math.degrees(math.atan2(-0.6, -0.8)), places=6)
        self.assertAlmostEqual(flipped_bearing, math.degrees(math.atan2(0.6, -0.8)), places=6)
        # Mirror images of each other across the n_z axis, not unrelated values.
        self.assertAlmostEqual(flipped_bearing, -default_bearing, places=6)

    def test_flip_n_x_still_reads_near_180_dead_on(self):
        # The whole reason a dead-on test can't distinguish the two candidates: n_x is ~0 there,
        # so flipping its sign changes nothing observable at that degenerate geometry.
        from mapping.tag_map import tag_normal_bearing_from_pose_R

        pose_R = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        default_bearing = tag_normal_bearing_from_pose_R(pose_R)
        flipped_bearing = tag_normal_bearing_from_pose_R(pose_R, flip_n_x=True)
        self.assertAlmostEqual(abs(default_bearing), 180.0, places=6)
        self.assertAlmostEqual(abs(flipped_bearing), 180.0, places=6)


class TestTagHeadingFromObservation(unittest.TestCase):
    """Pins mapping/tag_map.py::tag_heading_from_observation -- reuses the same theta-minus-
    bearing transform hardware-confirmed for tag POSITION this session
    (tag_position_from_observation), applied to a facing direction instead of a point."""

    def test_zero_normal_bearing_means_tag_faces_the_same_way_as_robot_theta(self):
        from mapping.tag_map import tag_heading_from_observation

        self.assertAlmostEqual(tag_heading_from_observation(90.0, 0.0), 90.0, places=6)

    def test_matches_the_theta_minus_bearing_convention(self):
        from mapping.tag_map import tag_heading_from_observation

        # Same "+90=right must subtract from theta" rule as tag_position_from_observation.
        self.assertAlmostEqual(tag_heading_from_observation(90.0, 30.0), 60.0, places=6)


class TestRobotThetaFromTagHeading(unittest.TestCase):
    """Pins mapping/tag_map.py::robot_theta_from_tag_heading as the exact algebraic inverse of
    tag_heading_from_observation."""

    def test_is_the_exact_inverse_of_tag_heading_from_observation(self):
        from mapping.tag_map import robot_theta_from_tag_heading, tag_heading_from_observation

        robot_theta_deg, normal_bearing_deg = 137.0, -42.0
        known_tag_heading_deg = tag_heading_from_observation(robot_theta_deg, normal_bearing_deg)
        got_theta = robot_theta_from_tag_heading(known_tag_heading_deg, normal_bearing_deg)
        self.assertAlmostEqual(got_theta, robot_theta_deg, places=6)


class TestTagObservationQuality(unittest.TestCase):
    """mapping.tag_map.tag_observation_quality -- 2026-09-14, first-cut heuristic (see its own
    docstring for the field investigation this grew out of, and for why each factor has a real
    geometric/physical justification rather than an arbitrary curve). Higher = better."""

    def test_closer_range_scores_higher_all_else_equal(self):
        from mapping.tag_map import tag_observation_quality

        near = tag_observation_quality(30.0, 0.0, 180.0, None)
        far = tag_observation_quality(150.0, 0.0, 180.0, None)
        self.assertGreater(near, far)

    def test_dead_on_incidence_scores_higher_than_oblique(self):
        from mapping.tag_map import tag_observation_quality

        # bearing=0, normal_bearing=180 is dead-on (see tag_heading_from_observation's own
        # hardware-confirmed baseline: a robot squared up to a tag reads normal_bearing_deg~180).
        dead_on = tag_observation_quality(50.0, 0.0, 180.0, None)
        oblique = tag_observation_quality(50.0, 0.0, 120.0, None)  # 60deg incidence
        self.assertGreater(dead_on, oblique)
        # cos(60deg) = 0.5 exactly -- pins the factor, not just its direction.
        self.assertAlmostEqual(oblique / dead_on, 0.5, places=6)

    def test_missing_normal_bearing_is_not_penalized(self):
        from mapping.tag_map import tag_observation_quality

        known_dead_on = tag_observation_quality(50.0, 0.0, 180.0, None)
        unknown = tag_observation_quality(50.0, 0.0, None, None)
        self.assertAlmostEqual(known_dead_on, unknown, places=6)

    def test_incidence_is_clamped_before_squashing_a_pathological_input(self):
        from config import TAG_QUALITY_MAX_INCIDENCE_DEG
        from mapping.tag_map import tag_observation_quality

        # normal_bearing_deg pointing the SAME way as bearing_deg (0) is the maximum-incidence,
        # physically-nonsensical case (viewing the tag from directly behind its own face) --
        # must clamp rather than let incidence run past 90deg and flip the score negative.
        self.assertLess(TAG_QUALITY_MAX_INCIDENCE_DEG, 90.0)
        quality = tag_observation_quality(50.0, 0.0, 0.0, None)
        self.assertGreater(quality, 0.0)

    def test_pose_err_within_the_measured_hardware_range_barely_moves_the_score(self):
        # 2026-09-14 field data: real pose_err on this camera ranged 1e-8 to 7e-6. Confirms
        # TAG_QUALITY_POSE_ERR_SCALE keeps this a light tiebreaker over that whole range, not a
        # dominant term that would fight the range factor (which itself correlates with pose_err
        # in the real data -- see this function's own docstring).
        from mapping.tag_map import tag_observation_quality

        best_measured = tag_observation_quality(50.0, 0.0, 180.0, 1e-8)
        worst_measured = tag_observation_quality(50.0, 0.0, 180.0, 7e-6)
        self.assertAlmostEqual(worst_measured / best_measured, 1.0, delta=0.01)

    def test_pose_err_orders_of_magnitude_worse_than_measured_gets_a_real_penalty(self):
        from mapping.tag_map import tag_observation_quality

        clean = tag_observation_quality(50.0, 0.0, 180.0, 1e-8)
        bad = tag_observation_quality(50.0, 0.0, 180.0, 1e-2)
        self.assertLess(bad, clean * 0.5)

    def test_none_and_zero_pose_err_are_equivalent(self):
        from mapping.tag_map import tag_observation_quality

        self.assertAlmostEqual(
            tag_observation_quality(50.0, 0.0, 180.0, None),
            tag_observation_quality(50.0, 0.0, 180.0, 0.0),
            places=6,
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
