# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Place recognition plumbing (REQUIREMENTS LOC-3): when the parent asks for keyframes, how a match becomes a pose
fix, and the vision-side service answering requests. No hardware."""

import math
import os
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from behaviors import localize
from config import (
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    PLACE_KEYFRAME_MAX_SIGMA_CM,
    PLACE_KEYFRAME_SPACING_CM,
    PLACE_KEYFRAME_STILL_SEC,
    STATE_EXPLORE,
    STATE_IDLE,
)
from mapping import place_keyframes
from mapping.head_geometry import camera_yaw_deg
from mapping.map2d import Pose
from test.test_visual_place import _texture
from vision.place_service import PlaceService


class _Mapper:
    def __init__(self, pose=(0.0, 0.0, 0.0), sigma=10.0):
        self.pose = Pose(*pose)
        self.pose_sigma = (sigma, 2.0)
        self.fixes = []

    def apply_pose_fix(self, x, y, theta, **kw):
        self.fixes.append((x, y, theta, kw))
        return SimpleNamespace(applied=True)


class KeyframerTest(unittest.TestCase):
    def setUp(self):
        self.vision = Mock()
        self.vision.place_keyframe.return_value = 7
        self.vision.place_result.return_value = None
        self.state = STATE_EXPLORE
        self.mapper = _Mapper()
        self.pan = CAM_HOME_PAN_DEG
        self.k = place_keyframes.PlaceKeyframer(
            self.mapper, self.vision, get_main_state=lambda: self.state,
            get_pan_tilt=lambda: (self.pan, CAM_HOME_TILT_DEG),
            path=os.path.join(tempfile.mkdtemp(), "places.npz"),
        )

    def _still(self, start=100.0):
        self.k.tick(start)
        return self.k.tick(start + PLACE_KEYFRAME_STILL_SEC + 0.01)

    def test_asks_once_still_and_not_again_at_the_same_spot(self):
        self.assertEqual(self._still(), 7)
        self.vision.place_keyframe.assert_called_once()
        pose, pan = self.vision.place_keyframe.call_args.args
        self.assertEqual((pose, pan), ((0.0, 0.0, 0.0), CAM_HOME_PAN_DEG))
        self.assertGreaterEqual(self.vision.place_keyframe.call_args.kwargs["after_ts"], 100.0)
        self.assertEqual(self.vision.place_keyframe.call_args.kwargs["pose_sigma_cm"], 10.0)  # the belief's, now
        self.vision.place_result.return_value = {"req_id": 7, "ok": True}
        self.assertIsNone(self.k.tick(102.0))
        self.assertIsNone(self.k.tick(103.0))
        self.vision.place_keyframe.assert_called_once()

    def test_not_while_moving_untrusted_or_outside_mapping(self):
        self.k.tick(100.0)
        self.mapper.pose = Pose(5.0, 0.0, 0.0)
        self.assertIsNone(self.k.tick(101.0))  # moved: the still spell restarts
        self.mapper.pose_sigma = (PLACE_KEYFRAME_MAX_SIGMA_CM + 1.0, 2.0)
        self.assertIsNone(self.k.tick(102.0))
        self.mapper.pose_sigma = (5.0, 2.0)
        self.state = STATE_IDLE
        self.assertIsNone(self._still(200.0))
        self.vision.place_keyframe.assert_not_called()

    def test_not_with_the_head_panned(self):
        self.pan = CAM_HOME_PAN_DEG - 30.0  # held still mid tag search: the commanded pan is not trusted
        self.assertIsNone(self._still())
        self.vision.place_keyframe.assert_not_called()
        self.pan = CAM_HOME_PAN_DEG
        self.assertEqual(self._still(200.0), 7)

    def test_spacing(self):
        existing = [(0.0, 0.0, 0.0)]
        self.assertFalse(place_keyframes.needs_keyframe((10.0, 0.0, 5.0), existing))
        self.assertTrue(place_keyframes.needs_keyframe((PLACE_KEYFRAME_SPACING_CM + 1.0, 0.0, 0.0), existing))
        self.assertTrue(place_keyframes.needs_keyframe((0.0, 0.0, 90.0), existing))


class PlaceFixTest(unittest.TestCase):
    def test_pose_from_a_match_with_both_heads_home(self):
        x, y, th = localize.place_fix_pose(
            {"pose": (100.0, 50.0, 30.0), "pan": CAM_HOME_PAN_DEG, "rel_yaw_deg": 12.0}, CAM_HOME_PAN_DEG)
        self.assertEqual((x, y), (100.0, 50.0))
        self.assertAlmostEqual(th, 42.0)

    def test_offset_moves_the_fix_off_the_keyframe(self):
        # 40 cm behind and 30 cm right of a keyframe camera facing +y: the robot stands 40 cm further -y, 30 cm +x.
        kf = {"pose": (100.0, 50.0, 90.0), "pan": CAM_HOME_PAN_DEG, "rel_yaw_deg": 0.0}
        x0, y0, _ = localize.place_fix_pose(kf, CAM_HOME_PAN_DEG)
        x, y, th = localize.place_fix_pose(dict(kf, offset_cm=[30.0, -40.0]), CAM_HOME_PAN_DEG)
        self.assertEqual((x0, y0), (100.0, 50.0))
        heading = 90.0 + camera_yaw_deg(CAM_HOME_PAN_DEG)  # the camera's own axis, a degree or so off the chassis
        h = math.radians(heading)
        self.assertAlmostEqual(x, 100.0 - 40.0 * math.cos(h) + 30.0 * math.sin(h), delta=0.5)
        self.assertAlmostEqual(y, 50.0 - 40.0 * math.sin(h) - 30.0 * math.cos(h), delta=0.5)
        self.assertAlmostEqual(th, 90.0, delta=0.01)

    def test_head_pan_is_taken_out(self):
        from mapping.head_geometry import camera_yaw_deg

        _, _, th = localize.place_fix_pose({"pose": (0.0, 0.0, 0.0), "pan": CAM_HOME_PAN_DEG, "rel_yaw_deg": 20.0},
                                           CAM_HOME_PAN_DEG + 20.0)
        expected = camera_yaw_deg(CAM_HOME_PAN_DEG) + 20.0 - camera_yaw_deg(CAM_HOME_PAN_DEG + 20.0)
        self.assertAlmostEqual(th, expected)

    def test_a_query_with_the_head_off_home_is_refused(self):
        vision = Mock()
        with patch.object(localize, "last_requested_angle", return_value=CAM_HOME_PAN_DEG - 30.0):
            self.assertEqual(localize.query_place(_Mapper(), vision, lost=True), (None, None))
        vision.place_query.assert_not_called()

    def test_try_place_fix_centres_the_head_first(self):
        vision = Mock()
        vision.place_result.return_value = {"req_id": 1, "ok": False, "info": {}}
        order = []
        with patch.object(localize, "PLACE_RECOG_ENABLE", True), \
                patch.object(localize, "_center_pan", side_effect=lambda *a: order.append("centre") or True), \
                patch.object(localize, "_await_still_frame", side_effect=lambda *a, **k: order.append("still") or 1), \
                patch.object(localize, "last_requested_angle", return_value=CAM_HOME_PAN_DEG), \
                patch("navigation.abort_requested", return_value=False):
            vision.place_query.side_effect = lambda *a, **k: order.append("query") or 1
            self.assertFalse(localize.try_place_fix(_Mapper(), vision, Mock(), 1))
        self.assertEqual(order, ["centre", "still", "query"])

    def test_try_place_fix_applies_through_the_funnel(self):
        mapper = _Mapper(pose=(90.0, 40.0, 25.0), sigma=40.0)
        vision = Mock()
        vision.place_query.return_value = 3
        vision.place_result.return_value = {"req_id": 3, "ok": True, "pose": (100.0, 50.0, 30.0),
                                            "pan": CAM_HOME_PAN_DEG, "rel_yaw_deg": 0.0, "inliers": 80, "index": 0,
                                            "depth_cm": 150, "sigma_cm": 45.0}
        with patch.object(localize, "PLACE_RECOG_ENABLE", True), \
                patch.object(localize, "last_requested_angle", return_value=CAM_HOME_PAN_DEG), \
                patch("navigation.abort_requested", return_value=False):
            self.assertTrue(localize.try_place_fix(mapper, vision))
        x, y, _, kw = mapper.fixes[0]
        self.assertEqual((x, y), (100.0, 50.0))
        self.assertEqual(kw["sigma_cm"], 45.0)  # the keyframe's own, from its scene depth
        self.assertGreater(vision.place_query.call_args.kwargs["radius_cm"], 100.0)

    def test_switched_off(self):
        vision = Mock()
        with patch.object(localize, "PLACE_RECOG_ENABLE", False):
            self.assertFalse(localize.try_place_fix(_Mapper(), vision))
        vision.place_query.assert_not_called()


class PlaceServiceTest(unittest.TestCase):
    def test_keyframe_then_query_answer_with_request_ids(self):
        img = _texture(11).astype(np.uint8)
        bundle = SimpleNamespace(ts=10.0, gray=img)
        svc = PlaceService(lambda: bundle, db_path=os.path.join(tempfile.mkdtemp(), "places.npz"))
        r1 = svc._handle("keyframe", 1, bundle, {"pose": (1.0, 2.0, 3.0), "pan": 93.0, "pose_sigma": 15.0})
        self.assertTrue(r1["ok"])
        r2 = svc._handle("query", 2, bundle, {"near_xy": None, "radius": None})
        self.assertTrue(r2["ok"], r2)
        self.assertEqual(r2["pose"], (1.0, 2.0, 3.0))
        self.assertEqual(r2["keyframe_sigma_cm"], 15)


if __name__ == "__main__":
    unittest.main()


class PlaceCheckTest(unittest.TestCase):
    def test_injector_parses_place_check(self):
        import test_injector
        from config import OWW_COMMAND_RELOCALIZE
        self.assertEqual(test_injector._parse_relocalize_command("RELOCALIZE --place-check"),
                         (OWW_COMMAND_RELOCALIZE, ("place_check",)))
        self.assertEqual(test_injector._parse_relocalize_command("RELOCALIZE --no-move"),
                         (OWW_COMMAND_RELOCALIZE, ("no_move",)))

    def test_compares_the_unapplied_place_estimate_with_the_tag_fix(self):
        from behaviors import relocalize
        mapper = _Mapper(pose=(110.0, 50.0, 33.0))
        mapper.save = Mock()
        log = os.path.join(tempfile.mkdtemp(), "pc.jsonl")
        found = ({"index": 2, "inliers": 90}, (100.0, 50.0, 30.0))

        def fix_in_place(*a, **kw):
            mapper.last_pose_fix = (mapper.pose, Pose(110.0, 50.0, 33.0))
            return True

        with patch.object(relocalize, "_center_pan", return_value=False), \
                patch.object(relocalize, "_await_still_frame", return_value=True), \
                patch.object(relocalize, "query_place", return_value=found) as q, \
                patch.object(relocalize, "try_pose_fix_from_visible_tags", side_effect=fix_in_place) as loc, \
                patch.object(relocalize, "speak") as speak, \
                patch.object(relocalize, "PLACE_CHECK_LOG", log), \
                patch("navigation.robotSpin") as spin, \
                patch("navigation.abort_requested", return_value=False):
            relocalize._place_check(mapper, Mock(), Mock(), 1)
        spin.assert_not_called()  # the tag was ahead: nothing to undo
        self.assertTrue(q.call_args.kwargs["lost"])
        self.assertTrue(loc.call_args.kwargs["no_drive"])
        self.assertEqual(mapper.fixes, [])  # the place estimate is never applied
        import json
        row = json.loads(open(log).read())
        self.assertEqual((row["err_cm"], row["err_deg"]), (10.0, 3.0))
        speak.assert_called_once_with("Place check: 10 centimeters, 3 degrees")

    def test_the_tag_search_only_spins(self):
        from behaviors import relocalize
        from config import PLACE_CHECK_SPIN_STEP_DEG
        tries = iter([False, False, True])
        found = lambda *a, **kw: next(tries)  # noqa: E731
        with patch.object(relocalize, "try_pose_fix_from_visible_tags", side_effect=found) as fix, \
                patch.object(relocalize, "_await_still_frame", return_value=True), \
                patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True)) as spin, \
                patch("navigation.abort_requested", return_value=False):
            self.assertTrue(relocalize._spin_for_fix(_Mapper(), Mock(), Mock(), 1))
        self.assertEqual([c.args for c in spin.call_args_list], [(PLACE_CHECK_SPIN_STEP_DEG,)] * 2)
        self.assertTrue(all(c.kwargs["no_drive"] for c in fix.call_args_list))

    def test_the_fix_is_carried_back_to_where_the_query_was_taken(self):
        """The search drove 60 cm ahead and turned 90 deg left before the tag fixed it at (200, 100, 180): the
        query spot was 60 cm behind that, facing 90."""
        from behaviors import relocalize
        mapper = _Mapper(pose=(0.0, 0.0, 0.0))
        mapper.save = Mock()
        log = os.path.join(tempfile.mkdtemp(), "pc.jsonl")

        def drive_then_fix(*a, **kw):
            mapper.last_pose_fix = (Pose(60.0, 0.0, 90.0), Pose(200.0, 100.0, 180.0))
            mapper.pose = Pose(200.0, 100.0, 180.0)
            return True

        with patch.object(relocalize, "_center_pan", return_value=False), \
                patch.object(relocalize, "_await_still_frame", return_value=True), \
                patch.object(relocalize, "query_place", return_value=({"index": 0}, (205.0, 40.0, 93.0))), \
                patch.object(relocalize, "try_pose_fix_from_visible_tags", side_effect=drive_then_fix), \
                patch.object(relocalize, "speak"), \
                patch.object(relocalize, "PLACE_CHECK_LOG", log), \
                patch("navigation.robotSpin", return_value=SimpleNamespace(ok=True)) as spin, \
                patch("navigation.abort_requested", return_value=False):
            relocalize._place_check(mapper, Mock(), Mock(), 1)
        spin.assert_called_once_with(90.0)  # it turned 90 CCW finding the tag, so it spins 90 CW back
        import json
        row = json.loads(open(log).read())
        self.assertEqual(row["tag"], [200.0, 40.0, 90.0])
        self.assertEqual((row["err_cm"], row["err_deg"], row["moved_cm"]), (5.0, 3.0, 60.0))
