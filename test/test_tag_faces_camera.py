# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""mapping/tag_map.tag_faces_camera: a pose solve must have the tag's face toward the camera before its normal
is used (a solve that faced away set the map heading ~120 deg wrong at the dock)."""

import math
import unittest

from mapping.tag_map import tag_faces_camera, tag_normal_bearing_from_pose_R


def _rot_y(deg):
    """Rotation about the camera's vertical (y down) axis."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


class TagFacesCameraTests(unittest.TestCase):
    T_AHEAD = [[0.0], [0.0], [0.4]]  # 40 cm straight ahead

    def test_head_on_faces_the_camera(self):
        r = _rot_y(0.0)  # tag +z into its face, along the camera's forward axis
        self.assertTrue(tag_faces_camera(r, self.T_AHEAD))
        self.assertAlmostEqual(abs(tag_normal_bearing_from_pose_R(r)), 180.0)

    def test_oblique_but_visible_faces_the_camera(self):
        self.assertTrue(tag_faces_camera(_rot_y(60.0), self.T_AHEAD))
        self.assertTrue(tag_faces_camera(_rot_y(-80.0), self.T_AHEAD))

    def test_turned_away_does_not(self):
        # The dock's bad solves: a normal ~60 deg off the nose, i.e. the face turned away from the camera.
        r = _rot_y(120.0)
        self.assertAlmostEqual(abs(tag_normal_bearing_from_pose_R(r)), 60.0)
        self.assertFalse(tag_faces_camera(r, self.T_AHEAD))

    def test_flat_pose_t_works_too(self):
        self.assertTrue(tag_faces_camera(_rot_y(0.0), [0.0, 0.0, 0.4]))


if __name__ == "__main__":
    unittest.main()
