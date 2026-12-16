# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Arc inner-track trim (2026-10-14): the inner track's travelled distance must hold |bias| x the outer's.

Hardwood `robo arc` runs showed CW arcs delivering inner/outer 0.50/0.73/0.91 for bias 0.4/0.6/0.8
with the old open-loop duty split, so CW arcs under-turned up to 2x. These pin the correction's
direction, its clamps, and where it must NOT act (launch phase, kill switch).
"""

import unittest
from time import monotonic
from unittest.mock import patch

from navigation.controller import MotionCommand, NavigationController


class TestArcInnerTrim(unittest.TestCase):
    def _tick(self, bias, left_in, right_in, inches=24.0, enable=True, kp=0.5):
        controller = NavigationController()
        controller._active_command = MotionCommand(
            1, "arc_distance", {"inches": inches, "turn_bias": bias, "speed": 1.0}
        )
        applied = []
        rel = {"left_inches": left_in, "right_inches": right_in, "avg_inches": (left_in + right_in) / 2.0}
        with patch.object(controller, "_maybe_capture_baseline"), \
                patch.object(controller, "_relative_encoder_sample", return_value=rel), \
                patch.object(controller, "_apply_drive", side_effect=lambda lt, rt: applied.append((lt, rt))), \
                patch("navigation.controller.STALL_DEMAND_RELATIVE_ENABLE", False), \
                patch("navigation.controller.MOTION_RAMP_ENABLE", False), \
                patch("navigation.controller.ARC_INNER_TRIM_ENABLE", enable), \
                patch("navigation.controller.ARC_INNER_TRIM_KP_PER_IN", kp):
            controller._active_started_ts = monotonic()
            controller._active_last_progress_ts = controller._active_started_ts
            controller._handle_arc_distance(controller._active_command, {"stub": True})
        self.assertEqual(len(applied), 1)
        return applied[0]

    def test_cw_inner_running_ahead_is_slowed(self):
        # The measured CW fault direction: bias 0.4 but the right (inner) track ahead of 0.4 x outer.
        left, right = self._tick(0.4, left_in=10.0, right_in=4.2)
        self.assertEqual(left, 1.0)
        self.assertAlmostEqual(right, 0.4 - 0.5 * 0.2)

    def test_inner_lagging_is_sped_up(self):
        left, right = self._tick(0.6, left_in=10.0, right_in=5.8)
        self.assertAlmostEqual(right, 0.6 + 0.5 * 0.2)

    def test_on_ratio_is_the_plain_split(self):
        self.assertEqual(self._tick(0.6, left_in=10.0, right_in=6.0), (1.0, 0.6))

    def test_ccw_trims_the_left_track(self):
        left, right = self._tick(-0.4, left_in=4.2, right_in=10.0)
        self.assertEqual(right, 1.0)
        self.assertAlmostEqual(left, 0.4 - 0.5 * 0.2)

    def test_trim_is_clamped_to_zero_and_the_outer_duty(self):
        self.assertEqual(self._tick(0.2, left_in=10.0, right_in=9.0)[1], 0.0)
        self.assertEqual(self._tick(0.8, left_in=10.0, right_in=2.0)[1], 1.0)

    def test_reverse_arc_trims_magnitudes_then_flips_sign(self):
        left, right = self._tick(0.4, left_in=-10.0, right_in=-4.2, inches=-24.0)
        self.assertEqual(left, -1.0)
        self.assertAlmostEqual(right, -(0.4 - 0.5 * 0.2))

    def test_no_trim_during_launch(self):
        # Outer under MOTION_LAUNCH_BREAKFREE_IN: launch ramp owns the duty, split stays plain.
        left, right = self._tick(0.4, left_in=0.1, right_in=0.1)
        self.assertAlmostEqual(right / left, 0.4)

    def test_kill_switch_restores_open_loop_split(self):
        self.assertEqual(self._tick(0.4, left_in=10.0, right_in=5.0, enable=False), (1.0, 0.4))


if __name__ == "__main__":
    unittest.main()
