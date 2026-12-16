# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Workstream E: behaviors/goto.py's run_goto_mode. Patches behaviors.goto's own bound names
(read_persisted_grid, read_persisted_tag_marks, _plan_to_tag, localize_before_roaming,
try_pose_fix_from_visible_tags, the sweep helper) and navigation's module-level primitives
directly (navigation.robotSpin/robotDriveDistance/allStop/abort_requested) -- same precedent as
test_explore.py.
"""

import unittest
from types import SimpleNamespace
from unittest.mock import patch

from behaviors.goto import _direct_approach_to_standoff, _face_tag, _segment_to_waypoint, run_goto_mode
from mapping.map2d import SimpleMapper
from mapping.runtime import MappingWorker


def _make_worker():
    mapper = SimpleMapper()
    return MappingWorker(
        mapper,
        proximity_edge_distance_cm=10.0,
        proximity_stop_distance_cm=10.0,
        proximity_left_forward_cm=0.0,
        proximity_left_lateral_cm=0.0,
        proximity_right_forward_cm=0.0,
        proximity_right_lateral_cm=0.0,
        proximity_sensor_pitch_down_deg=0.0,
    )


class _FakeSensorHub:
    def __init__(self, proximity_enable=True):
        self.proximity_enable = proximity_enable


def _result(ok=True, status="completed"):
    return SimpleNamespace(ok=ok, status=status, reason="ok", detail={})


# _plan_to_tag's return shape: (path, refusal, standoff_xy, direct_ok, route_map).
_NO_ROUTE_CLEAR_LINE = (None, "no route (start_in_obstacle)", (70.0, 0.0), True, None)


def _call(worker, **overrides):
    kwargs = dict(
        sensorHub=_FakeSensorHub(),
        mapper=worker,
        servokit=None,
        imuReader=None,
        encoderTracker=None,
        metrics=SimpleNamespace(loop_count=1),
        verbalCommand=0,
        servo_pan_channel=1,
        vision_proxy=None,
        goto_state=overrides.pop("goto_state", None),
    )
    kwargs.update(overrides)
    return run_goto_mode(**kwargs)


class TestHardwareAndPreflight(unittest.TestCase):
    def test_refuses_without_proximity_hardware(self):
        from config import STATE_IDLE
        with patch("navigation.allStop") as stop:
            next_state = _call(
                _make_worker(),
                sensorHub=_FakeSensorHub(proximity_enable=False),
                goto_state={"target_tag_id": 3, "localize_done": True},
            )
        self.assertEqual(next_state, STATE_IDLE)
        stop.assert_called_once()

    def test_no_target_tag_refuses(self):
        from config import STATE_IDLE
        with patch("navigation.allStop") as stop:
            next_state = _call(_make_worker(), goto_state={"target_tag_id": None, "localize_done": True})
        self.assertEqual(next_state, STATE_IDLE)
        stop.assert_called_once()

    def test_session_time_bound_stops_cleanly(self):
        from config import STATE_IDLE
        state = {"target_tag_id": 3, "localize_done": True, "session_start_ts": 0.0}
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("behaviors.goto.monotonic", return_value=1e12):
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        save.assert_called_once()
        stop.assert_called_once()

    def test_distance_bound_stops_cleanly(self):
        from config import GOTO_MAX_PATH_LENGTH_IN, STATE_IDLE
        state = {"target_tag_id": 3, "localize_done": True, "distance_in": GOTO_MAX_PATH_LENGTH_IN}
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop:
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        save.assert_called_once()
        stop.assert_called_once()


class TestLocalizeGate(unittest.TestCase):
    def test_success_saves_and_stays_in_goto(self):
        from config import STATE_GOTO
        state = {"target_tag_id": 3, "localize_done": False}
        worker = _make_worker()
        with patch.object(worker, "save") as save, \
             patch("behaviors.goto.localize_before_roaming", return_value=True):
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_GOTO)
        self.assertTrue(state["localize_done"])
        save.assert_called_once()

    def test_failure_continues_on_dead_reckoning(self):
        # 2026-09-17: a missing/out-of-range tag at startup must never refuse the route -- goto
        # now matches robo explore's best-effort stance, proceeding on whatever pose is already
        # in mapper.pose rather than stopping outright.
        from config import STATE_GOTO
        state = {"target_tag_id": 3, "localize_done": False}
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("behaviors.goto.localize_before_roaming", return_value=False):
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_GOTO)
        self.assertTrue(state["localize_done"])
        save.assert_not_called()
        stop.assert_not_called()


class TestPlanning(unittest.TestCase):
    def test_unknown_tag_refuses(self):
        from config import STATE_IDLE
        state = {"target_tag_id": 99, "localize_done": True}
        with patch("navigation.allStop") as stop, \
             patch("behaviors.goto.read_persisted_tag_marks", return_value={}):
            next_state = _call(_make_worker(), goto_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        stop.assert_called_once()

    def test_no_persisted_map_refuses(self):
        from config import STATE_IDLE
        state = {"target_tag_id": 3, "localize_done": True}
        known = {3: {"x_cm": 100.0, "y_cm": 0.0, "theta_deg": 180.0}}
        with patch("navigation.allStop") as stop, \
             patch("behaviors.goto.read_persisted_tag_marks", return_value=known), \
             patch("behaviors.goto.read_persisted_grid", return_value=None):
            next_state = _call(_make_worker(), goto_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        stop.assert_called_once()

    def test_no_route_falls_back_to_direct_approach_and_arrives(self):
        # 2026-09-10: a plan_path failure (unlike an unknown tag or missing map) still has a real
        # destination -- goto now falls back to a direct approach instead of refusing outright.
        from config import STATE_IDLE
        state = {"target_tag_id": 3, "localize_done": True}
        known = {3: {"x_cm": 100.0, "y_cm": 0.0, "theta_deg": 180.0}}
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("behaviors.goto.read_persisted_tag_marks", return_value=known), \
             patch("behaviors.goto._plan_to_tag", return_value=_NO_ROUTE_CLEAR_LINE), \
             patch("navigation.robotSpin", return_value=_result()) as spin, \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.goto._direct_approach_to_standoff", return_value=True) as fallback:
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        fallback.assert_called_once()
        spin.assert_called_once()  # the post-arrival face-the-tag spin (2026-09-15)
        save.assert_called_once()
        stop.assert_called_once()

    def test_no_route_fallback_failure_forces_a_replan(self):
        from config import STATE_GOTO
        state = {"target_tag_id": 3, "localize_done": True, "replans": 0}
        known = {3: {"x_cm": 100.0, "y_cm": 0.0, "theta_deg": 180.0}}
        worker = _make_worker()
        with patch("behaviors.goto.read_persisted_tag_marks", return_value=known), \
             patch("behaviors.goto._plan_to_tag", return_value=_NO_ROUTE_CLEAR_LINE), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.goto._direct_approach_to_standoff", return_value=False):
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_GOTO)
        self.assertEqual(state["replans"], 1)

    def test_no_route_fallback_exhausts_replans_and_gives_up(self):
        from config import GOTO_MAX_REPLANS, STATE_IDLE
        state = {"target_tag_id": 3, "localize_done": True, "replans": GOTO_MAX_REPLANS}
        known = {3: {"x_cm": 100.0, "y_cm": 0.0, "theta_deg": 180.0}}
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("behaviors.goto.read_persisted_tag_marks", return_value=known), \
             patch("behaviors.goto._plan_to_tag", return_value=_NO_ROUTE_CLEAR_LINE), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.goto._direct_approach_to_standoff", return_value=False):
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        self.assertEqual(state["replans"], GOTO_MAX_REPLANS + 1)
        save.assert_called_once()
        stop.assert_called_once()

    def test_already_at_standoff_arrives_immediately(self):
        from config import STATE_IDLE
        state = {"target_tag_id": 3, "localize_done": True}
        known = {3: {"x_cm": 100.0, "y_cm": 0.0, "theta_deg": 180.0}}
        worker = _make_worker()
        # A single-cell path (just the start) means path[1:] is empty -- already there.
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("behaviors.goto.read_persisted_tag_marks", return_value=known), \
             patch("behaviors.goto._plan_to_tag", return_value=([], None, (70.0, 0.0), True, None)), \
             patch("navigation.robotSpin", return_value=_result()) as spin, \
             patch("navigation.abort_requested", return_value=False):
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        spin.assert_called_once()  # the post-arrival face-the-tag spin (2026-09-15)
        save.assert_called_once()
        stop.assert_called_once()

    def test_dock_route_hands_off_to_the_dock_approach_on_arrival(self):
        from behaviors.goto import new_goto_state
        from config import STATE_DOCK
        state = new_goto_state(3, standoff_cm=110.0, standoff_max_cm=130.0, dock=True)
        state["localize_done"] = True
        known = {3: {"x_cm": 100.0, "y_cm": 0.0, "theta_deg": 180.0}}
        worker = _make_worker()
        with patch.object(worker, "save"), patch("navigation.allStop"), \
             patch("behaviors.goto.read_persisted_tag_marks", return_value=known), \
             patch("behaviors.goto._plan_to_tag", return_value=([], None, (-10.0, 0.0), True, None)) as plan, \
             patch("behaviors.goto.speak_status") as speak, \
             patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.abort_requested", return_value=False):
            next_state = _call(worker, goto_state=state, vision_proxy=SimpleNamespace(set_mode=lambda _m: None))
        self.assertEqual(next_state, STATE_DOCK)
        self.assertEqual(plan.call_args.kwargs, {"standoff_cm": 110.0, "standoff_max_cm": 130.0})
        speak.assert_not_called()  # no "I have arrived": the dock approach speaks next

    def test_dock_route_has_no_visual_final_approach(self):
        from behaviors.goto import _final_approach_ready, new_goto_state
        state = new_goto_state(3, dock=True)
        with patch("behaviors.goto.read_persisted_tag_marks") as marks:
            self.assertFalse(_final_approach_ready(_make_worker(), state, object(), None, 1))
        marks.assert_not_called()

    def test_final_approach_blocker_says_why(self):
        """The arrival log names what kept the visual final approach from starting."""
        from behaviors.goto import _final_approach_blocker, new_goto_state
        state = new_goto_state(3)
        worker = _make_worker()  # pose (0, 0) facing +x
        cases = (({3: {"x_cm": 300.0, "y_cm": 0.0, "theta_deg": 180.0}}, "map range 300cm"),
                 ({3: {"x_cm": 0.0, "y_cm": 100.0, "theta_deg": -90.0}}, "map bearing +90deg"),
                 ({}, "tag_id=3 is not on the map"))
        for known, why in cases:
            with patch("behaviors.goto.read_persisted_tag_marks", return_value=known), \
                 patch("behaviors.goto.GOTO_FINAL_APPROACH_ENABLE", True):
                self.assertIn(why, _final_approach_blocker(worker, state, object(), None, 1))

    def test_plans_and_drives_first_segment(self):
        from config import STATE_GOTO
        state = {"target_tag_id": 3, "localize_done": True}
        known = {3: {"x_cm": 100.0, "y_cm": 0.0, "theta_deg": 180.0}}
        worker = _make_worker()
        # Two waypoints with a real corner: the first primitive is the straight run-in to the
        # corner's fillet arc (robot starts at (0,0) facing +x, already aligned -- no spin), so
        # one drive happens and neither waypoint is consumed yet (the pose is mocked static).
        plan = ([(100.0, 0.0), (100.0, 100.0)], None, (100.0, 100.0), True, None)
        with patch("behaviors.goto.read_persisted_tag_marks", return_value=known), \
             patch("behaviors.goto._plan_to_tag", return_value=plan), \
             patch("navigation.robotSpin", return_value=_result()) as spin, \
             patch("navigation.robotDriveDistance", return_value=_result()) as drive, \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.goto.try_pose_fix_from_visible_tags", return_value=False):
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_GOTO)
        spin.assert_not_called()
        drive.assert_called_once()
        self.assertLess(drive.call_args.args[0], 100.0 / 2.54)  # stops short of the corner for the arc
        self.assertEqual(len(state["path"]), 2)


class TestUndrivableMoves(unittest.TestCase):
    """2026-11-02: a 0.53 cm leading move completed without the robot moving (under the controller's stop
    margin) and was planned and "driven" again every tick for 15 minutes."""

    def test_a_move_too_short_to_drive_is_skipped(self):
        from config import STATE_GOTO
        from mapping.path_smoothing import Line
        state = {
            "target_tag_id": 3, "localize_done": True, "path": [(100.0, 0.0), (100.0, 100.0)],
            "replans": 0, "distance_in": 0.0,
        }
        prims = [Line((0.0, 0.0), (0.5, 0.0)), Line((0.5, 0.0), (100.0, 0.0), pops_waypoint=True)]
        with patch("navigation.route_follow.smooth_route", return_value=prims), \
             patch("navigation.robotDriveDistance", return_value=_result()) as drive, \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.goto.try_pose_fix_from_visible_tags", return_value=False):
            self.assertEqual(_call(_make_worker(), goto_state=state), STATE_GOTO)
        drive.assert_called_once()
        self.assertAlmostEqual(drive.call_args.args[0], 99.5 / 2.54, places=3)

    def test_moves_that_leave_the_pose_unchanged_force_a_replan(self):
        from config import GOTO_NO_PROGRESS_MAX_MOVES, STATE_GOTO
        state = {
            "target_tag_id": 3, "localize_done": True, "path": [(300.0, 0.0), (300.0, 300.0)],
            "replans": 0, "distance_in": 0.0,
        }
        worker = _make_worker()  # its pose never changes: every "successful" drive goes nowhere
        with patch("navigation.robotDriveDistance", return_value=_result()) as drive, \
             patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.goto.try_pose_fix_from_visible_tags", return_value=False):
            for _ in range(GOTO_NO_PROGRESS_MAX_MOVES):
                self.assertEqual(_call(worker, goto_state=state), STATE_GOTO)
        self.assertEqual(drive.call_count, GOTO_NO_PROGRESS_MAX_MOVES)
        self.assertEqual(state["replans"], 1)
        self.assertEqual(state["path"], [])


class TestSegmentFailureHandling(unittest.TestCase):
    def _state_with_one_segment(self):
        return {
            "target_tag_id": 3, "localize_done": True, "path": [(50.0, 0.0)],
            "replans": 0, "distance_in": 0.0,
        }

    def _state_with_two_segments(self):
        return {
            "target_tag_id": 3, "localize_done": True, "path": [(50.0, 0.0), (50.0, 80.0)],
            "replans": 0, "distance_in": 0.0,
        }

    def test_failed_segment_forces_replan_and_counts_it(self):
        from config import STATE_GOTO
        state = self._state_with_one_segment()
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result(ok=False, status="stopped_for_safety")), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.goto._hazard_sweep") as hazard_sweep, \
             patch("behaviors.goto.apply_measured_motion_odometry") as sync_pose:
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_GOTO)
        self.assertEqual(state["replans"], 1)
        self.assertEqual(state["path"], [])
        hazard_sweep.assert_called_once()
        # 2026-09-16: pose must be force-synced BEFORE the hazard sweep reads it, same pattern
        # explore's corner-escape ladder and robo map's own hazard recovery already use.
        sync_pose.assert_called_once()

    def test_exceeding_max_replans_gives_up(self):
        from config import GOTO_MAX_REPLANS, STATE_IDLE
        state = self._state_with_one_segment()
        state["replans"] = GOTO_MAX_REPLANS
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result(ok=False, status="stopped_for_safety")), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.goto._hazard_sweep"), \
             patch("behaviors.goto.apply_measured_motion_odometry"):
            # apply_measured_motion_odometry (real one patched out above) saves on its own --
            # not this test's concern, see the dedicated pose-sync assertions elsewhere.
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        self.assertEqual(state["replans"], GOTO_MAX_REPLANS + 1)
        save.assert_called_once()
        stop.assert_called_once()

    def test_successful_segment_advances_accumulates_distance_and_tries_a_fix(self):
        from config import STATE_GOTO
        state = self._state_with_two_segments()
        worker = _make_worker()
        # (0,0)->(50,0)->(50,80): the 90deg corner's fillet starts right at the robot, so the first
        # primitive is the corner arc itself, which consumes waypoint (50,0).
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result()), \
             patch("navigation.robotArcDistance", return_value=_result()) as arc, \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.goto.try_pose_fix_from_visible_tags", return_value=True) as fix:
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_GOTO)
        self.assertEqual(state["replans"], 0)
        self.assertGreater(state["distance_in"], 0.0)
        arc.assert_called_once()
        self.assertLess(arc.call_args.args[1], 0.0)  # left (CCW) turn -> negative turn_bias
        self.assertEqual(len(state["path"]), 1)
        fix.assert_called_once()

    def test_arrival_after_last_segment_stops_and_saves(self):
        from config import STATE_IDLE
        state = self._state_with_one_segment()
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result()), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.goto.try_pose_fix_from_visible_tags", return_value=False):
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        self.assertEqual(state["path"], [])
        save.assert_called_once()
        stop.assert_called_once()

    def test_abort_mid_segment_stops_cleanly_regardless_of_spin_result(self):
        from config import STATE_IDLE
        state = self._state_with_one_segment()
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("navigation.robotSpin", return_value=_result(ok=True, status="stopped")), \
             patch("navigation.abort_requested", return_value=True):
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        save.assert_called_once()
        stop.assert_called_once()

    def test_abort_right_after_a_successful_fix_stops_at_that_boundary(self):
        # The opportunistic pose fix after a successful segment can itself drive (an approach,
        # see behaviors/localize.py::_approach_known_tag) -- a `robo stop` requested during that
        # must be honoured at this boundary too, not just at the next segment's own spin/drive.
        from config import STATE_IDLE
        state = self._state_with_one_segment()
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result()), \
             patch("navigation.abort_requested", side_effect=[False, False, True]), \
             patch("behaviors.goto.try_pose_fix_from_visible_tags", return_value=False):
            next_state = _call(worker, goto_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        save.assert_called_once()
        stop.assert_called_once()


class TestDirectApproachToStandoff(unittest.TestCase):
    """Isolated tests for the fallback approach itself (2026-09-10, operator directive after
    live testing found A* can refuse to plan at all from a tight start position)."""

    def test_already_within_tolerance_arrives_without_moving(self):
        worker = _make_worker()
        with patch("navigation.robotSpin") as spin, patch("navigation.robotDriveDistance") as drive:
            result = _direct_approach_to_standoff(
                worker, 0.0, 0.0, servokit=None, sensorHub=None, servo_pan_channel=1,
                log_label="test",
            )
        self.assertTrue(result)
        spin.assert_not_called()
        drive.assert_not_called()

    def test_drive_distance_is_capped_per_round(self):
        from config import GOTO_DIRECT_FALLBACK_MAX_STEP_CM
        worker = _make_worker()
        # Target is far enough that one round's cap should bind, not the raw distance.
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result()) as drive, \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.goto.try_pose_fix_from_visible_tags", return_value=False):
            _direct_approach_to_standoff(
                worker, 1000.0, 0.0, servokit=None, sensorHub=None, servo_pan_channel=1,
                log_label="test",
            )
        driven_in = drive.call_args_list[0].args[0]
        self.assertAlmostEqual(driven_in, float(GOTO_DIRECT_FALLBACK_MAX_STEP_CM) / 2.54)

    def test_multiple_rounds_make_progress_toward_a_far_target(self):
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result()) as drive, \
             patch("navigation.abort_requested", return_value=False):
            _direct_approach_to_standoff(
                worker, 250.0, 0.0, servokit=None, sensorHub=None, servo_pan_channel=1,
                log_label="test",
            )
        # 250cm target, 100cm cap per round -- must take more than one round to get close.
        self.assertGreater(drive.call_count, 1)

    def test_successful_round_tries_an_opportunistic_tag_fix(self):
        # 2026-09-16: previously this fallback never called try_pose_fix_from_visible_tags at
        # all, unlike the normal A*-segment loop's identical call after every successful
        # segment -- the asymmetry that let a real dead-reckoning drift go completely uncaught
        # for an entire goto session whenever plan_path failed.
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result()), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.goto.try_pose_fix_from_visible_tags", return_value=False) as fix:
            _direct_approach_to_standoff(
                worker, 1000.0, 0.0, servokit=None, sensorHub=None, servo_pan_channel=1,
                log_label="test", vision_proxy=object(),
            )
        fix.assert_called()

    def test_spin_failure_gives_up_without_driving(self):
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result(ok=False)), \
             patch("navigation.robotDriveDistance") as drive, \
             patch("navigation.abort_requested", return_value=False):
            result = _direct_approach_to_standoff(
                worker, 100.0, 0.0, servokit=None, sensorHub=None, servo_pan_channel=1,
                log_label="test",
            )
        self.assertFalse(result)
        drive.assert_not_called()

    def test_safety_stop_marks_the_obstacle_and_gives_up(self):
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result(ok=False, status="stopped_for_safety")), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.goto._hazard_sweep") as hazard_sweep, \
             patch("behaviors.goto.apply_measured_motion_odometry") as sync_pose:
            result = _direct_approach_to_standoff(
                worker, 50.0, 0.0, servokit=None, sensorHub=None, servo_pan_channel=1,
                log_label="test",
            )
        self.assertFalse(result)
        hazard_sweep.assert_called_once()
        # 2026-09-16: the direct-approach fallback used to have neither this sync nor the
        # opportunistic tag-fix below -- the asymmetry with the normal A*-segment loop that let
        # it drive a whole goto session fully open-loop whenever plan_path failed.
        sync_pose.assert_called_once()

    def test_abort_mid_round_gives_up(self):
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.abort_requested", return_value=True):
            result = _direct_approach_to_standoff(
                worker, 100.0, 0.0, servokit=None, sensorHub=None, servo_pan_channel=1,
                log_label="test",
            )
        self.assertFalse(result)

    def test_exhausting_rounds_without_arriving_gives_up(self):
        from config import GOTO_DIRECT_FALLBACK_MAX_ROUNDS
        worker = _make_worker()
        # A target far enough that GOTO_DIRECT_FALLBACK_MAX_ROUNDS capped steps never arrive.
        far_cm = float(GOTO_DIRECT_FALLBACK_MAX_ROUNDS) * 1000.0
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result()), \
             patch("navigation.abort_requested", return_value=False):
            result = _direct_approach_to_standoff(
                worker, far_cm, 0.0, servokit=None, sensorHub=None, servo_pan_channel=1,
                log_label="test",
            )
        self.assertFalse(result)


class TestFaceTag(unittest.TestCase):
    """2026-09-15: the post-arrival square-up spin -- operator finding, goto's own segments only
    ever aim at the STANDOFF point (offset out along the tag's stored heading), never the tag
    itself, so arrival heading was previously incidental."""

    def test_spins_to_face_the_tag_itself_not_the_standoff(self):
        worker = _make_worker()
        worker.set_pose(0.0, 0.0, 0.0)
        # theta_deg=270 here is the TAG's own stored facing -- irrelevant to this spin, which
        # must aim at the tag's (x_cm, y_cm) directly, not project a standoff point from it.
        known = {5: {"x_cm": 0.0, "y_cm": 100.0, "theta_deg": 270.0}}
        expected_spin_deg, _ = _segment_to_waypoint(worker.pose, 0.0, 100.0)
        with patch("behaviors.goto.read_persisted_tag_marks", return_value=known), \
             patch("navigation.robotSpin", return_value=_result()) as spin, \
             patch("navigation.abort_requested", return_value=False):
            _face_tag(worker, 5, log_label="test")
        spin.assert_called_once_with(expected_spin_deg)

    def test_unknown_tag_is_a_silent_no_op(self):
        worker = _make_worker()
        with patch("behaviors.goto.read_persisted_tag_marks", return_value={}), \
             patch("navigation.robotSpin") as spin:
            _face_tag(worker, 99, log_label="test")
        spin.assert_not_called()

    def test_failed_spin_does_not_raise(self):
        # Best-effort polish -- a failed square-up spin must not blow up the caller, which has
        # already committed to declaring arrival by the time this runs.
        worker = _make_worker()
        known = {5: {"x_cm": 0.0, "y_cm": 100.0, "theta_deg": 270.0}}
        with patch("behaviors.goto.read_persisted_tag_marks", return_value=known), \
             patch("navigation.robotSpin", return_value=_result(ok=False, status="stall")), \
             patch("navigation.abort_requested", return_value=False):
            _face_tag(worker, 5, log_label="test")  # must not raise


if __name__ == "__main__":
    unittest.main(verbosity=2)
