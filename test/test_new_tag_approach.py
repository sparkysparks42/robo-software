# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""behaviors/localize.py::approach_and_mark_new_tag: a new tag too far to approach is not turned
toward, and one whose approach failed waits NEW_TAG_APPROACH_RETRY_SEC (robot2, 2026-11-11: explore
turned toward a tag 6 m away three times in ten seconds, each time giving up on range)."""

import unittest
from types import SimpleNamespace
from unittest.mock import patch

import behaviors.localize as localize
from config import NEW_TAG_APPROACH_RETRY_SEC, RELOC_FIX_APPROACH_START_MAX_RANGE_CM


class _Vision:
    def __init__(self, range_cm):
        self._tags = [{"tag_id": 16, "range_cm": range_cm, "bearing_deg": 10.0}]

    def latest_tags_age_sec(self):
        return 0.0

    def latest_tags(self):
        return self._tags


def _call(range_cm):
    return localize.approach_and_mark_new_tag(
        SimpleNamespace(), _Vision(range_cm), None, 1, set(),
    )


class NewTagApproachTest(unittest.TestCase):
    def setUp(self):
        localize._new_tag_approach_failed.clear()
        self._patches = [
            patch("behaviors.localize.read_persisted_tag_marks", return_value={}),
            patch("behaviors.localize.last_requested_angle", return_value=None),
            patch("navigation.abort_requested", return_value=False),
        ]
        for p in self._patches:
            p.start()

    def tearDown(self):
        for p in self._patches:
            p.stop()
        localize._new_tag_approach_failed.clear()

    def test_tag_beyond_approach_range_is_not_turned_toward(self):
        with patch("behaviors.localize._approach_known_tag") as approach:
            self.assertFalse(_call(RELOC_FIX_APPROACH_START_MAX_RANGE_CM + 100.0))
        approach.assert_not_called()

    def test_failed_approach_is_not_retried_until_the_cooldown_passes(self):
        with patch("behaviors.localize._approach_known_tag", return_value=None) as approach, \
             patch("behaviors.localize.monotonic", return_value=1000.0):
            self.assertFalse(_call(300.0))
            self.assertFalse(_call(300.0))
        self.assertEqual(approach.call_count, 1)
        with patch("behaviors.localize._approach_known_tag", return_value=None) as approach, \
             patch("behaviors.localize.monotonic", return_value=1000.0 + NEW_TAG_APPROACH_RETRY_SEC + 1.0):
            _call(300.0)
        approach.assert_called_once()


if __name__ == "__main__":
    unittest.main(verbosity=2)
