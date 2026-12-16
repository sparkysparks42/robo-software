# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Corner-escape trigger and re-bind feedback. Needs the robot's deps (navigation -> gpiozero).

These pin the two silent failures found on 2026-08-03, both of which made the escape ladder run far
more often than it should have while never counting a failure:

1. `MappingWorker` did not forward `pose`, so nothing in the parent process could measure how far
   robo had travelled. The hazard-thrash detector that first exposed this was removed on
   2026-08-03, but the pose mirror it forced is still what tells a repeat escape from a new wedge.
2. A bind arriving inside `ESCAPE_COOLDOWN_SEC` -- evidence the escape did not hold -- was dropped
   with an "escape suppressed (cooldown)" line, so a false success could loop indefinitely.

Importing `navigation` is safe here: NavigationController.__init__ only sets `_motor_driver = None`
and the driver is built in start(), so nothing claims GPIO at import time.
"""

import unittest
from time import monotonic

from config import (
    ESCAPE_COOLDOWN_SEC,
    ESCAPE_MAX_CONSECUTIVE_FAILURES,
    ESCAPE_REBIND_TRAVEL_RESET_IN,
)
from mapping.map2d import Pose
from mapping.runtime import MappingWorker
from navigation.runtime import init_escape_state, request_escape


class FakeMapper:
    """Just enough SimpleMapper surface for MappingWorker to wrap."""

    def __init__(self, x_cm=0.0, y_cm=0.0, theta_deg=0.0):
        self.pose = Pose(x_cm, y_cm, theta_deg)


def worker(mapper):
    return MappingWorker(
        mapper,
        proximity_edge_distance_cm=0.0,
        proximity_stop_distance_cm=0.0,
        proximity_left_forward_cm=0.0,
        proximity_left_lateral_cm=0.0,
        proximity_right_forward_cm=0.0,
        proximity_right_lateral_cm=0.0,
        proximity_sensor_pitch_down_deg=0.0,
    )


class RemoteLikeMapper:
    """Fire-and-forget mapper with NO pose, exactly like mapping.proc.RemoteMapper.

    This is the real production shape under PROC_MAPPING_PROCESS: the SimpleMapper lives in the
    mapping child and the parent's handle returns None from everything. The first attempt at the
    pose fix forwarded to `self._mapper.pose` and therefore did nothing here.
    """

    def __init__(self):
        self.calls = []

    def apply_odometry_delta_inches(self, inches: float, heading_delta_deg: float = 0.0, mark_path: bool = True):
        self.calls.append((inches, heading_delta_deg))
        return None

    def apply_travel_inches(self, inches: float):
        self.calls.append((inches, 0.0))
        return None

    def reset_home_pose(self):
        return None


class PoselessMapper:
    """A mapper that cannot report a pose -- what MappingWorker effectively was."""


class MappingWorkerPoseTest(unittest.TestCase):
    def test_worker_starts_at_the_origin(self):
        self.assertAlmostEqual(worker(RemoteLikeMapper()).pose.x_cm, 0.0)

    def test_worker_does_NOT_forward_to_the_wrapped_mapper(self):
        """Pinned deliberately. Forwarding was the first (wrong) fix: it works against a bare
        SimpleMapper and silently does nothing against the RemoteMapper the robot actually runs,
        which is how the thrash gate stayed dead after being 'fixed'."""
        w = worker(FakeMapper(12.0, -3.5, 47.0))
        self.assertAlmostEqual(w.pose.x_cm, 0.0, msg="the parent mirror must not read the wrapped mapper")

    def test_worker_pose_is_a_copy_not_the_live_object(self):
        w = worker(RemoteLikeMapper())
        w.apply_odometry_delta_inches(inches=2.0, heading_delta_deg=0.0)
        snapshot = w.pose
        moved = snapshot.x_cm
        snapshot.x_cm = 999.0
        self.assertAlmostEqual(w.pose.x_cm, moved)

    def test_pose_tracks_odometry_through_a_poseless_remote_mapper(self):
        """The production case: RemoteMapper has no pose, so the parent must keep its own."""
        remote = RemoteLikeMapper()
        w = worker(remote)
        w.apply_odometry_delta_inches(inches=10.0, heading_delta_deg=0.0)
        self.assertAlmostEqual(w.pose.x_cm, 25.4, places=3)
        self.assertEqual(remote.calls, [(10.0, 0.0)], "the child must still receive the delta")

    def test_pose_resets_with_the_map(self):
        w = worker(RemoteLikeMapper())
        w.apply_odometry_delta_inches(inches=10.0, heading_delta_deg=0.0)
        w.reset_home_pose()
        self.assertAlmostEqual(w.pose.x_cm, 0.0)
        self.assertAlmostEqual(w.pose.y_cm, 0.0)

    def test_pose_mirror_matches_the_real_mapper(self):
        """integrate_pose and SimpleMapper.apply_odometry_delta_inches must not drift apart.

        SimpleMapper is deliberately not refactored to call the shared helper (it also marks free
        space along the path), so this is what keeps the duplicate honest.
        """
        from mapping.map2d import SimpleMapper

        real = SimpleMapper(width_cm=600, height_cm=600, cell_cm=10)
        mirror = worker(RemoteLikeMapper())
        for inches, heading in ((6.0, 0.0), (3.0, 25.0), (-4.0, -40.0), (0.0, 90.0), (12.0, 5.5)):
            real.apply_odometry_delta_inches(inches=inches, heading_delta_deg=heading)
            mirror.apply_odometry_delta_inches(inches=inches, heading_delta_deg=heading)
        self.assertAlmostEqual(mirror.pose.x_cm, real.pose.x_cm, places=6)
        self.assertAlmostEqual(mirror.pose.y_cm, real.pose.y_cm, places=6)
        self.assertAlmostEqual(mirror.pose.theta_deg, real.pose.theta_deg, places=6)


    def test_pose_mirror_matches_the_real_mapper_with_sideways_travel(self):
        from mapping.map2d import Pose, SimpleMapper, integrate_pose

        real = SimpleMapper(width_cm=600, height_cm=600, cell_cm=10)
        pose = Pose(real.pose.x_cm, real.pose.y_cm, real.pose.theta_deg)
        for inches, heading, lateral in ((6.0, 0.0, 0.5), (3.0, 25.0, -0.2), (0.0, 90.0, 0.3), (-4.0, -40.0, 0.0)):
            real.apply_odometry_delta_inches(inches=inches, heading_delta_deg=heading, lateral_inches=lateral)
            pose = integrate_pose(pose, inches, heading, lateral)
        self.assertAlmostEqual(pose.x_cm, real.pose.x_cm, places=6)
        self.assertAlmostEqual(pose.y_cm, real.pose.y_cm, places=6)
        self.assertAlmostEqual(pose.theta_deg, real.pose.theta_deg, places=6)

    def test_sideways_travel_moves_the_pose_to_its_left(self):
        from mapping.map2d import Pose, integrate_pose

        moved = integrate_pose(Pose(0.0, 0.0, 90.0), 0.0, 0.0, 1.0)  # facing +y, 1 in left = -x
        self.assertAlmostEqual(moved.x_cm, -2.54)
        self.assertAlmostEqual(moved.y_cm, 0.0)

class RebindFailureCountTest(unittest.TestCase):
    def setUp(self):
        self.state = init_escape_state({})

    def test_plain_request_outside_cooldown(self):
        self.assertTrue(request_escape("test", self.state, "spin-bind"))
        self.assertEqual(self.state["escape_requested"], "spin-bind")

    def test_bind_inside_cooldown_is_counted_instead_of_being_dropped(self):
        self.state["last_escape_ts"] = monotonic()
        self.assertTrue(request_escape("test", self.state, "spin-bind"))
        self.assertEqual(self.state["escape_fail_streak"], 1)
        self.assertFalse(self.state["escape_gave_up"])

    def test_gives_up_after_the_failure_budget(self):
        self.state["last_escape_ts"] = monotonic()
        for _ in range(int(ESCAPE_MAX_CONSECUTIVE_FAILURES)):
            self.assertTrue(request_escape("test", self.state, "spin-bind"))
        self.assertFalse(request_escape("test", self.state, "spin-bind"))
        self.assertTrue(self.state["escape_gave_up"])

    def test_giving_up_leaves_a_clean_slate_for_the_next_run(self):
        """robotmain shares ONE stuck_state dict for the process lifetime, so a spent streak would
        otherwise still be there when the operator repositions robo and re-issues the behavior."""
        self.state["last_escape_ts"] = monotonic()
        for _ in range(int(ESCAPE_MAX_CONSECUTIVE_FAILURES) + 1):
            request_escape("test", self.state, "spin-bind")
        self.assertTrue(self.state["escape_gave_up"])
        self.assertEqual(self.state["escape_fail_streak"], 0)
        self.assertEqual(self.state["last_escape_ts"], 0.0)
        # A re-issued behavior starts with a plain request, not another re-bind.
        self.state["escape_gave_up"] = False
        self.assertTrue(request_escape("test", self.state, "spin-bind"))
        self.assertEqual(self.state["escape_requested"], "spin-bind")
        self.assertFalse(self.state["escape_gave_up"])

    def test_travel_since_the_last_escape_means_a_NEW_wedge(self):
        """Measured 2026-08-03: an escape verified itself with a real 3.37 in move into 105 cm of
        open space, robo drove off, bound again 11 s later, and the escalation counter read that as
        a failed escape and forced a give-up while it was winning."""
        w = worker(RemoteLikeMapper())
        self.state["last_escape_ts"] = monotonic()
        self.state["escape_end_pose"] = (0.0, 0.0)
        w.apply_odometry_delta_inches(
            inches=float(ESCAPE_REBIND_TRAVEL_RESET_IN) + 2.0, heading_delta_deg=0.0
        )
        self.assertTrue(request_escape("test", self.state, "spin-bind", mapper=w))
        self.assertEqual(self.state["escape_fail_streak"], 0, "travel means this is not a re-bind")
        self.assertEqual(self.state["escape_requested"], "spin-bind")

    def test_binding_in_the_same_spot_still_escalates(self):
        """The other half: no travel means the escape really did not work."""
        w = worker(RemoteLikeMapper())
        self.state["last_escape_ts"] = monotonic()
        self.state["escape_end_pose"] = (0.0, 0.0)
        w.apply_odometry_delta_inches(inches=1.0, heading_delta_deg=0.0)
        self.assertTrue(request_escape("test", self.state, "spin-bind", mapper=w))
        self.assertEqual(self.state["escape_fail_streak"], 1)

    def test_streak_resets_once_an_escape_holds(self):
        """An escape that survives a full cooldown is not a failure, so it must not count as one."""
        self.state["last_escape_ts"] = monotonic()
        request_escape("test", self.state, "spin-bind")
        self.assertEqual(self.state["escape_fail_streak"], 1)
        self.state["last_escape_ts"] = monotonic() - (float(ESCAPE_COOLDOWN_SEC) + 1.0)
        self.assertTrue(request_escape("test", self.state, "spin-bind"))
        self.assertEqual(self.state["escape_fail_streak"], 0)


if __name__ == "__main__":
    unittest.main()
