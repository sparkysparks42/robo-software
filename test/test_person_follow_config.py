# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Relations between the person-following config values (2026-10-28 follow-me work) that the code relies on; a
retune that breaks one of these silently changes behavior rather than failing anywhere else."""

import unittest

import config as C


class PersonFollowConfigTest(unittest.TestCase):
    def test_score_bars(self):
        # Clues are people UNDER the bar; the bar is shared by the stream boxes and every behavior.
        self.assertLess(C.PERSON_CLUE_MIN_SCORE, C.PERSON_MIN_SCORE)
        self.assertEqual(C.DETECT_MIN_SCORES["person"], C.PERSON_MIN_SCORE)
        self.assertEqual(C.DETECT_MIN_SCORES["dog"], C.DOG_MIN_SCORE)

    def test_appearance_bars_nest(self):
        # Learn only from close matches; several people need a closer match than a lone one.
        self.assertLessEqual(C.PERSON_APPEARANCE_UPDATE_MAX, C.PERSON_APPEARANCE_MATCH_MAX)
        self.assertLess(C.PERSON_APPEARANCE_MATCH_MAX, C.PERSON_APPEARANCE_LONE_MAX)
        self.assertLess(C.PERSON_APPEARANCE_LONE_MAX, 1.0)
        # The operator, re-seen alone, scored 0.41-0.43 (2026-10-28): must be taken back.
        self.assertGreater(C.PERSON_APPEARANCE_LONE_MAX, 0.43)

    def test_lock_and_search_timing(self):
        self.assertGreater(C.PERSON_LOCK_REACQUIRE_SEC, C.FOLLOW_LOST_SEC)
        self.assertGreater(C.PERSON_SEARCH_MAX_SEC, C.PERSON_SEARCH_CLUE_DWELL_SEC)
        # One fresh grey box must be enough to go and look.
        self.assertLess(C.PERSON_SEARCH_MIN_EVIDENCE, C.PERSON_SEARCH_WEAK_WEIGHT)
        # Sweep steps overlap: under the camera's horizontal field of view.
        self.assertLess(C.FOLLOW_SEARCH_STEP_DEG, C.CAMERA_HFOV_DEG)

    def test_obstacle_geometry(self):
        # In-path strip is inside the hold's strip, and at least the robot's own half width.
        self.assertGreaterEqual(C.FOLLOW_AVOID_BODY_HALF_WIDTH_CM, C.ROBOT_WIDTH_CM / 2.0)
        self.assertLess(C.FOLLOW_AVOID_BODY_HALF_WIDTH_CM, C.HALLOWEEN_APPROACH_HALF_WIDTH_CM)
        # Arcing is only tried inside the hold's reach, and spinning takes over before the treads get close.
        self.assertLess(C.FOLLOW_AVOID_MIN_X_CM, C.HALLOWEEN_APPROACH_STOP_DISTANCE_CM)
        self.assertGreater(C.FOLLOW_AVOID_MIN_X_CM, 5.5 * 2.54)  # ahead of the tread fronts
        self.assertGreater(C.FOLLOW_AVOID_ARC_OUTER, C.FOLLOW_AVOID_ARC_INNER)
        self.assertGreaterEqual(C.FOLLOW_AVOID_ARC_INNER, 0.0)  # an arc never reverses a track


if __name__ == "__main__":
    unittest.main()
