# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""behaviors/apriltag.py: with no tag in view the search spins a full turn, then patrols the map with
scan's patrol (no map writes) until one comes into view, and ends when the patrol does."""

import unittest
from unittest.mock import patch

from behaviors.apriltag import run_apriltag_mode
from config import STATE_APRIL_TAG, STATE_IDLE
from test.test_apriltag_freshness import FakeVisionProxy, _call_kwargs


def _tick(search_mode, spin_accum_deg, patrol_state, patrol_ok=True):
    kwargs = _call_kwargs(FakeVisionProxy([], ts=1.0), search_mode=search_mode)
    kwargs.update(spin_accum_deg=spin_accum_deg, patrol_state=patrol_state)
    with patch("behaviors.apriltag.require_mode_hardware", return_value=True), \
         patch("behaviors.apriltag.apply_measured_motion_odometry"), \
         patch("behaviors.apriltag.patrol_tick", return_value=patrol_ok) as patrol, \
         patch("navigation.robotSpin"), patch("navigation.allStop"):
        result = run_apriltag_mode(**kwargs)
    return result, patrol


class TagSearchPatrolTest(unittest.TestCase):
    def test_full_spin_hands_over_to_a_localized_patrol(self):
        patrol_state = {}
        (state, mode, _accum, _ts), patrol = _tick("spin", 350.0, patrol_state)
        self.assertEqual((state, mode), (STATE_APRIL_TAG, "patrol"))
        patrol.assert_not_called()
        self.assertTrue(patrol_state["localize_done"])

    def test_patrol_mode_runs_scans_patrol_without_map_writes(self):
        (state, mode, _accum, _ts), patrol = _tick("patrol", 0.0, {})
        self.assertEqual((state, mode), (STATE_APRIL_TAG, "patrol"))
        patrol.assert_called_once()
        self.assertFalse(patrol.call_args.kwargs["map_writes"])

    def test_patrol_ending_ends_the_search(self):
        (state, mode, _accum, _ts), _patrol = _tick("patrol", 0.0, {}, patrol_ok=False)
        self.assertEqual((state, mode), (STATE_IDLE, "spin"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
