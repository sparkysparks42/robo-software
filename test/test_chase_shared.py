# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Follow-me, come-here and halloween's chase choose and drive with the SAME functions (operator, 2026-10-28:
"use the same code so there is no question about behavior differences"). They may differ only in the numbers they
pass (stop/resume distance, top speed) and halloween's costume overhang stop."""

import unittest

from behaviors import follow_me, halloween, person_chase


class SharedChaseCodeTest(unittest.TestCase):
    def test_both_behaviors_use_the_one_target_choice_and_drive_decision(self):
        for name in ("choose_target", "plan_drive", "new_drive", "new_lock", "imu_heading_deg", "stalled"):
            self.assertIs(getattr(follow_me, name), getattr(person_chase, name), name)
            self.assertIs(getattr(halloween, name), getattr(person_chase, name), name)

    def test_neither_behavior_steers_or_ranges_on_its_own(self):
        # The pieces plan_drive / choose_target wrap must not be called directly by either behavior again.
        for module in (follow_me, halloween):
            for name in ("steer_command", "avoid_command", "obstacle_plan", "forward_speed", "select_person",
                         "person_range_cm", "pick_target"):
                self.assertFalse(hasattr(module, name), "%s imports %s" % (module.__name__, name))


if __name__ == "__main__":
    unittest.main()
