# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Passive tag fixes (mapping/tag_passive_fix.py): heading and position from a known tag near dead ahead, position only
off to the side, and only through the gates -- centred camera, still robot, agreeing frames, trusted heading for the
position-only fix, one fix per stop."""

import unittest
from time import monotonic
from unittest.mock import Mock, patch

from mapping import tag_passive_fix
from mapping.map2d import Pose
from mapping.pose_belief import FixResult
from mapping.tag_map import camera_to_robot_observation, tag_heading_from_observation
from mapping.tag_passive_fix import PassiveTagFixer, fix_from_samples, full_fix_from_samples

HOME_PAN, HOME_TILT = tag_passive_fix.CAM_HOME_PAN_DEG, tag_passive_fix.CAM_HOME_TILT_DEG
KNOWN = {7: {"x_cm": 100.0, "y_cm": 0.0, "theta_deg": 180.0}}


class _Vision:
    def __init__(self):
        # Off to the side: past RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG, so only a position fix applies.
        self.tags = [{"tag_id": 7, "range_cm": 80.0, "bearing_deg": 20.0, "normal_bearing_deg": 0.0}]

    def latest_tag_check(self):
        return {"ts": monotonic(), "tags": list(self.tags)}


def _mapper(heading_sigma=2.0):
    m = Mock()
    m.pose = Pose(10.0, 0.0, 0.0)
    m.pose_sigma = (20.0, heading_sigma)

    def fix(x, y, theta, **kw):
        m.pose = Pose(x, y, m.pose.theta_deg)
        return FixResult(x, y, m.pose.theta_deg, True, "applied", 0.0, 100.0)

    m.apply_pose_fix.side_effect = fix
    return m


class PassiveTagFixTest(unittest.TestCase):
    def _run(self, mapper, vision, frames, pan_tilt=(None, None)):
        f = PassiveTagFixer(mapper, vision, get_pan_tilt=lambda: pan_tilt)
        with patch.object(f, "_known_tags", return_value=KNOWN):
            for _ in range(frames):
                f.tick()
        return f

    def test_fix_is_position_only_and_blended(self):
        m = _mapper()
        self._run(m, _Vision(), 3)
        m.apply_pose_fix.assert_called_once()
        args, kw = m.apply_pose_fix.call_args
        self.assertIsNone(args[2])
        self.assertNotIn("lost", kw)
        x, y, sigma = fix_from_samples(
            [{"range_cm": 80.0, "bearing_deg": 20.0, "pan": HOME_PAN}] * 3, KNOWN[7], 0.0, 2.0,
        )
        self.assertAlmostEqual(args[0], x, places=3)
        self.assertAlmostEqual(args[1], y, places=3)
        self.assertAlmostEqual(kw["sigma_cm"], sigma, places=3)
        self.assertGreater(sigma, tag_passive_fix.POSE_FIX_TAG_SIGMA_CM)  # heading's share included

    def test_untrusted_heading_gives_no_fix(self):
        # The 2026-09-23 rule: right after a map load the heading can be anything.
        m = _mapper(heading_sigma=180.0)
        self._run(m, _Vision(), 6)
        m.apply_pose_fix.assert_not_called()

    def test_off_centre_camera_gives_no_fix(self):
        m = _mapper()
        self._run(m, _Vision(), 6, pan_tilt=(HOME_PAN + 10.0, HOME_TILT))
        m.apply_pose_fix.assert_not_called()

    def test_too_far_or_unknown_tag_gives_no_fix(self):
        for tags in ([{"tag_id": 7, "range_cm": 150.0, "bearing_deg": 0.0, "normal_bearing_deg": 0.0}],
                     [{"tag_id": 9, "range_cm": 80.0, "bearing_deg": 0.0, "normal_bearing_deg": 0.0}]):
            m, v = _mapper(), _Vision()
            v.tags = tags
            self._run(m, v, 6)
            m.apply_pose_fix.assert_not_called()

    def test_disagreeing_frames_give_no_fix(self):
        m, v = _mapper(), _Vision()
        f = PassiveTagFixer(m, v)
        with patch.object(f, "_known_tags", return_value=KNOWN):
            for rng in (80.0, 95.0, 80.0, 95.0):
                v.tags = [{"tag_id": 7, "range_cm": rng, "bearing_deg": 20.0}]
                f.tick()
        m.apply_pose_fix.assert_not_called()

    def test_one_fix_per_stop(self):
        m = _mapper()
        self._run(m, _Vision(), 12)
        self.assertEqual(m.apply_pose_fix.call_count, 1)

    def test_next_stop_fixes_again(self):
        m, v = _mapper(), _Vision()
        f = PassiveTagFixer(m, v)
        with patch.object(f, "_known_tags", return_value=KNOWN):
            for _ in range(3):
                f.tick()
            m.pose = Pose(m.pose.x_cm - 30.0, m.pose.y_cm, 0.0)  # drove back 30 cm
            v.tags = [{"tag_id": 7, "range_cm": 95.0, "bearing_deg": 20.0}]
            for _ in range(4):
                f.tick()
        self.assertEqual(m.apply_pose_fix.call_count, 2)


    def test_no_fix_while_held(self):
        # robo relocalize --place-check holds passive fixes: one landing mid-check corrupted its measurement.
        m = _mapper()
        with tag_passive_fix.held():
            self._run(m, _Vision(), 6)
        m.apply_pose_fix.assert_not_called()
        m.set_pose.assert_not_called()


class FullFixTest(unittest.TestCase):
    """Tag near dead ahead: the squared-up fix's own sighting, so heading and position, whatever the pose's trust."""

    def _ahead(self, normal=3.0):
        return [{"tag_id": 7, "range_cm": 80.0, "bearing_deg": 4.0, "normal_bearing_deg": normal}]

    def _run(self, mapper, tags, frames=3, pan_tilt=(None, None)):
        v = _Vision()
        v.tags = tags
        f = PassiveTagFixer(mapper, v, get_pan_tilt=lambda: pan_tilt)
        with patch.object(f, "_known_tags", return_value=KNOWN):
            for _ in range(frames):
                f.tick()

    def test_heading_and_position_even_when_lost(self):
        m = _mapper(heading_sigma=180.0)  # just after startup or a map load
        with patch.object(tag_passive_fix, "POSE_FIX_BLEND_TAGS", False):
            self._run(m, self._ahead())
        m.apply_pose_fix.assert_not_called()
        m.set_pose.assert_called_once()
        x, y, theta = m.set_pose.call_args[0]
        ex, ey, eth = full_fix_from_samples([dict(self._ahead()[0], pan=HOME_PAN)] * 3, KNOWN[7])
        self.assertAlmostEqual(x, ex, places=3)
        self.assertAlmostEqual(y, ey, places=3)
        self.assertAlmostEqual(theta, eth, places=3)

    def test_solved_heading_reproduces_the_tag(self):
        # Seen from the solved pose, the tag's normal points where the map says the tag faces.
        s = dict(self._ahead(normal=7.0)[0], pan=HOME_PAN)
        _, _, theta = full_fix_from_samples([s], KNOWN[7])
        _, _, r_normal = camera_to_robot_observation(80.0, 4.0, 7.0, HOME_PAN)
        self.assertAlmostEqual(tag_heading_from_observation(theta, r_normal) % 360.0, KNOWN[7]["theta_deg"] % 360.0,
                               places=3)

    def test_heading_from_normals_straddling_180(self):
        # Dead ahead the tag faces the camera, so its normals sit near +-180 and can straddle the wrap. A plain mean
        # of 179 and -179 is 0 -- the tag turned round, the heading ~180 deg wrong.
        straddling = [dict(self._ahead(normal=n)[0], pan=HOME_PAN) for n in (179.0, -179.0, 180.0)]
        got = full_fix_from_samples(straddling, KNOWN[7])
        want = full_fix_from_samples([dict(self._ahead(normal=180.0)[0], pan=HOME_PAN)], KNOWN[7])
        assert got is not None and want is not None
        self.assertAlmostEqual(got[2], want[2], places=3)

    def test_blended_tags_use_the_ungated_funnel(self):
        m = _mapper(heading_sigma=180.0)
        with patch.object(tag_passive_fix, "POSE_FIX_BLEND_TAGS", True):
            self._run(m, self._ahead())
        args, kw = m.apply_pose_fix.call_args
        self.assertIsNotNone(args[2])
        self.assertTrue(kw["lost"])

    def test_no_stored_heading_or_normal_falls_back(self):
        m = _mapper(heading_sigma=180.0)
        with patch.object(tag_passive_fix, "POSE_FIX_BLEND_TAGS", False):
            self._run(m, self._ahead(normal=None))
        m.set_pose.assert_not_called()
        m.apply_pose_fix.assert_not_called()  # and the heading is untrusted, so no position fix either

    def test_off_centre_camera_gives_no_fix(self):
        m = _mapper(heading_sigma=180.0)
        self._run(m, self._ahead(), frames=6, pan_tilt=(HOME_PAN + 10.0, HOME_TILT))
        m.set_pose.assert_not_called()
        m.apply_pose_fix.assert_not_called()

    def test_switch_off_keeps_position_only(self):
        m = _mapper(heading_sigma=2.0)
        with patch.object(tag_passive_fix, "TAG_PASSIVE_FIX_SOLVE_HEADING", False):
            self._run(m, self._ahead())
        m.set_pose.assert_not_called()
        self.assertIsNone(m.apply_pose_fix.call_args[0][2])


if __name__ == "__main__":
    unittest.main()
