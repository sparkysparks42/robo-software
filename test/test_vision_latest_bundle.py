# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Tests for vision/vision_proc.py::_LatestBundle (TIMEBASE_PLAN.md Step 2) and _tag_to_dict. No
hardware: these and their imports are dependency-free -- see vision_proc.py's module docstring for
why heavy imports are deferred into vision_main()'s body rather than module scope.
"""

import unittest
from types import SimpleNamespace

from vision.vision_proc import _LatestBundle, _tag_to_dict


class TestLatestBundle(unittest.TestCase):
    def test_starts_empty(self):
        holder = _LatestBundle()
        self.assertIsNone(holder.get())

    def test_get_returns_the_last_put_value(self):
        holder = _LatestBundle()
        holder.put("frame-1")
        holder.put("frame-2")
        self.assertEqual(holder.get(), "frame-2")

    def test_get_does_not_consume_the_value(self):
        # Unlike a queue: multiple reads (e.g. a slow detector pass polling while capture races
        # ahead) must all see the same latest value until a newer one is put.
        holder = _LatestBundle()
        holder.put("frame-1")
        self.assertEqual(holder.get(), "frame-1")
        self.assertEqual(holder.get(), "frame-1")


def _fake_tag(**overrides):
    fields = dict(
        tag_id=1, tag_family=b"tag36h11", center=[1.0, 2.0], corners=[[0, 0], [1, 0], [1, 1], [0, 1]],
        decision_margin=50.0, hamming=0, pose_err=None,
    )
    fields.update(overrides)
    return SimpleNamespace(**fields)


class TestTagToDict(unittest.TestCase):
    """2026-09-14: pose_err instrumentation (see behaviors/localize.py::auto_mark_visible_tags'
    field-finding note) -- a bad dt_apriltags pose solve at a steep viewing angle can lock in a
    wrong auto-marked position forever, so pose_err is now carried through as far as vision_proc.py
    publishes, ahead of any threshold being picked."""

    def test_pose_err_defaults_to_none(self):
        d = _tag_to_dict(_fake_tag())
        self.assertIsNone(d["pose_err"])

    def test_pose_err_is_not_populated_here(self):
        # _tag_to_dict itself never reads pose_err off the tag -- the detection loop in
        # vision_main() populates it afterward, same pattern as range_cm/bearing_deg (see
        # _tag_to_dict's own docstring). This just pins that division of labor.
        d = _tag_to_dict(_fake_tag(pose_err=0.0042))
        self.assertIsNone(d["pose_err"])


if __name__ == "__main__":
    unittest.main()
