# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Workstream D: behaviors/explore.py's run_explore_mode.

Patches behaviors.explore's own bound names (detect_frontiers, select_frontier,
read_persisted_grid, read_persisted_planning_state, localize_before_roaming, run_corner_escape,
the sweep helpers) and navigation's module-level primitives directly
(navigation.robotSpin/robotDriveDistance/allStop/abort_requested).

read_persisted_grid is only still called by _wait_for_bootstrap_grid_to_land -- the main replan
path (the `if not explore_state["path"]:` branch of _drive_explore_tick) reads
read_persisted_planning_state instead, so it needs a PersistedPlanningState, not a bare tuple.
"""

import unittest
from time import monotonic
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from behaviors.explore import run_explore_mode
from config import EXPLORE_BLACKLIST_EXPIRE_SEC
from mapping.frontier import Frontier, FrontierChoice
from mapping.map2d import PersistedPlanningState, SimpleMapper
from mapping.runtime import MappingWorker


def _fake_planning_state(grid=None, cell_cm=5.0, origin_col=10, origin_row=10):
    if grid is None:
        grid = np.full((40, 40), -3.0)  # all free: arcs and lines validate against it
    return PersistedPlanningState(
        grid=grid, evidence_count=None, evidence_last_seen_s=None,
        cell_cm=cell_cm, origin_col=origin_col, origin_row=origin_row,
    )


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


class _BatteryHub(_FakeSensorHub):
    """A hub whose battery reads `percent` (valid)."""

    def __init__(self, percent):
        super().__init__()
        self.percent = percent

    def latest_battery(self):
        return {"valid": True, "percent": self.percent}


def _result(ok=True, status="completed", reason="ok"):
    return SimpleNamespace(ok=ok, status=status, reason=reason, detail={})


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
        explore_state=overrides.pop("explore_state", None),
    )
    kwargs.update(overrides)
    return run_explore_mode(**kwargs)


class TestHardwareAndBounds(unittest.TestCase):
    def test_refuses_without_proximity_hardware(self):
        from config import STATE_IDLE
        with patch("navigation.allStop") as stop:
            next_state = _call(_make_worker(), sensorHub=_FakeSensorHub(proximity_enable=False))
        self.assertEqual(next_state, STATE_IDLE)
        stop.assert_called_once()

    def test_session_time_bound_stops_cleanly(self):
        from config import STATE_IDLE
        state = {"session_start_ts": 0.0, "localize_done": True}
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("behaviors.explore.monotonic", return_value=1e12):  # far past any session start
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        save.assert_called_once()
        stop.assert_called_once()

    def test_distance_bound_stops_cleanly(self):
        from config import EXPLORE_MAX_DISTANCE_IN, STATE_IDLE
        state = {"localize_done": True, "distance_in": EXPLORE_MAX_DISTANCE_IN}
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop:
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        save.assert_called_once()
        stop.assert_called_once()


class TestLocalizeGate(unittest.TestCase):
    def test_success_saves_and_stays_in_explore(self):
        from config import STATE_EXPLORE
        state = {"localize_done": False}
        worker = _make_worker()
        with patch.object(worker, "save") as save, \
             patch("behaviors.explore.localize_before_roaming", return_value=True):
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_EXPLORE)
        self.assertTrue(state["localize_done"])
        save.assert_called_once()

    def test_failure_continues_exploring_on_dead_reckoning(self):
        # 2026-09-10, operator direction: a missing/out-of-range tag must NEVER stop exploration --
        # this is now a best-effort attempt, same stance the fresh-map branch below takes for a
        # brand-new map. No save (nothing new to persist), no allStop (never drove), but the
        # session continues rather than idling out.
        from config import STATE_EXPLORE
        state = {"localize_done": False}
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("behaviors.explore.localize_before_roaming", return_value=False):
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_EXPLORE)
        self.assertTrue(state["localize_done"])
        save.assert_not_called()
        stop.assert_not_called()


class TestFreshMapBootstrap(unittest.TestCase):
    """Documentation/TODO.md's map/explore consolidation (2026-09-18): `explore_state["fresh"]` folds in the old
    `robo map` startup path (`_anchor_fresh_map`, behaviors/map_space.py, retired) -- the same
    tag-only search `localize_before_roaming` already uses (no chassis-spin's ToF data ever
    reaches the grid) plus exactly ONE `_bootstrap_grid_sweep` at whatever single heading that
    search ends on, since a just-reset grid has no free cells anywhere yet for `detect_frontiers`
    to find until something seeds it.

    2026-09-18, two hardware-observed problems this went through before landing here:
    1. An earlier version used `_viewpoint_surround_sweep` (4 sectors of pan-sweep + 90deg spin,
       stitching all four ToF sweeps into the grid with no pose correction between them) -- on
       carpet, where a `robotSpin` demand-relative stall is common, that left the four sweeps
       captured from inconsistent, unevenly-slipped headings all stacked into one map, producing a
       visible ghost/duplicate-wall artifact in the middle of an otherwise-open test box.
    2. Swapping in `_hazard_sweep` (one sweep, one heading -- no more cross-heading risk) fixed
       that, but its narrow/coarse MAP_HAZARD_SWEEP_ARC/STEP_DEG (60deg/15deg, ~5 positions) left
       too little free-cell coverage for the very first frontier replan to find anything reachable
       -- confirmed live: only 6 free cells total, one frontier barely above the minimum-cluster
       threshold, no route ever planned to it. `_bootstrap_grid_sweep` uses the wider/finer full
       mapping sweep instead (90deg/4deg, 23 positions) -- still exactly one sweep, one heading,
       zero chassis rotation, just substantially more real coverage from it.

    These tests pin that only ONE grid-seeding sweep happens here, at ONE heading, with no chassis
    spin in between."""

    def test_tag_found_stays_in_explore_and_seeds_the_grid(self):
        from config import STATE_EXPLORE

        def fake_localize(mapper, vision_proxy, servokit, servo_pan_channel, approach_speed=None, marked_tag_ids=None):
            marked_tag_ids.add(7)
            return True

        state = {"localize_done": False, "fresh": True}
        worker = _make_worker()
        marked = set()
        with patch.object(worker, "save") as save, \
             patch("behaviors.explore.localize_before_roaming", side_effect=fake_localize), \
             patch("behaviors.explore._bootstrap_grid_sweep") as grid_sweep, \
             patch("behaviors.explore._wait_for_bootstrap_grid_to_land") as wait_land:
            next_state = _call(worker, explore_state=state, marked_tag_ids=marked)
        self.assertEqual(next_state, STATE_EXPLORE)
        self.assertTrue(state["localize_done"])
        self.assertEqual(marked, {7})
        grid_sweep.assert_called_once()
        wait_land.assert_called_once()
        save.assert_called_once()

    def test_no_tag_found_still_seeds_the_grid_and_stays_in_explore(self):
        from config import STATE_EXPLORE
        state = {"localize_done": False, "fresh": True}
        worker = _make_worker()
        with patch.object(worker, "save") as save, \
             patch("behaviors.explore.localize_before_roaming", return_value=False), \
             patch("behaviors.explore._bootstrap_grid_sweep") as grid_sweep, \
             patch("behaviors.explore._wait_for_bootstrap_grid_to_land"):
            next_state = _call(worker, explore_state=state, marked_tag_ids=set())
        self.assertEqual(next_state, STATE_EXPLORE)
        grid_sweep.assert_called_once()
        save.assert_called_once()

    def test_no_chassis_spin_happens_during_the_grid_seed_itself(self):
        # The regression this replaced came from spinning BETWEEN ToF sweeps -- pin that the
        # bootstrap's own grid-seeding step never calls robotSpin at all (only localize_before_
        # roaming's own bounded chassis-rotation fallback may, and that's mocked away here).
        state = {"localize_done": False, "fresh": True}
        worker = _make_worker()
        with patch.object(worker, "save"), \
             patch("behaviors.explore.localize_before_roaming", return_value=False), \
             patch("behaviors.explore._bootstrap_grid_sweep"), \
             patch("behaviors.explore._wait_for_bootstrap_grid_to_land"), \
             patch("navigation.robotSpin") as spin:
            _call(worker, explore_state=state, marked_tag_ids=set())
        spin.assert_not_called()

    def test_non_fresh_still_uses_localize_before_roaming_without_the_grid_seed(self):
        # "fresh" absent/falsy is the shape every pre-existing explore_state dict in this test
        # file uses -- must keep taking the resume-map path, which never seeds the grid itself
        # (a resumed map already has real cells on it).
        from config import STATE_EXPLORE
        state = {"localize_done": False}
        worker = _make_worker()
        with patch.object(worker, "save"), \
             patch("behaviors.explore.localize_before_roaming", return_value=True) as loc, \
             patch("behaviors.explore._bootstrap_grid_sweep") as grid_sweep:
            next_state = _call(worker, explore_state=state, marked_tag_ids=set())
        self.assertEqual(next_state, STATE_EXPLORE)
        loc.assert_called_once()
        grid_sweep.assert_not_called()


class TestWaitForBootstrapGridToLand(unittest.TestCase):
    """The mapping process (PROC_MAPPING_PROCESS's RemoteMapper, mapping/proc.py) only enqueues
    save/update_from_point_cloud calls -- confirmed live 2026-09-18 that on a just-cleared map,
    the very next tick's read_persisted_grid() reliably lost the race against the child, still
    reading the pre-sweep empty file. This bounded poll is the fix; these tests exercise its
    retry/timeout logic directly, decoupled from the fresh-bootstrap branch that calls it."""

    def test_returns_immediately_when_a_frontier_is_already_there(self):
        from behaviors.explore import _wait_for_bootstrap_grid_to_land
        with patch("behaviors.explore.read_persisted_grid", return_value=(object(), 5.0, 10, 10)), \
             patch("behaviors.explore.detect_frontiers", return_value=[object()]), \
             patch("behaviors.explore.sleep") as sleep_fn:
            _wait_for_bootstrap_grid_to_land()
        sleep_fn.assert_not_called()

    def test_retries_until_the_write_lands(self):
        from behaviors.explore import _wait_for_bootstrap_grid_to_land
        # First check: nothing persisted yet at all (the pre-sweep state). Second check: the
        # child has caught up and the sweep's frontier is now on disk.
        with patch("behaviors.explore.read_persisted_grid", side_effect=[None, (object(), 5.0, 10, 10)]), \
             patch("behaviors.explore.detect_frontiers", return_value=[object()]), \
             patch("behaviors.explore.sleep") as sleep_fn:
            _wait_for_bootstrap_grid_to_land()
        sleep_fn.assert_called_once()

    def test_gives_up_after_the_bounded_timeout_without_hanging(self):
        from behaviors.explore import _wait_for_bootstrap_grid_to_land
        # monotonic() is read once to compute the deadline, then again on the loop's own
        # condition check -- simulate time already past the deadline by the time that second
        # read happens, so this returns after zero iterations instead of looping (or sleeping)
        # for real.
        with patch("behaviors.explore.monotonic", side_effect=[0.0, 100.0]), \
             patch("behaviors.explore.read_persisted_grid") as read_grid, \
             patch("behaviors.explore.sleep") as sleep_fn:
            _wait_for_bootstrap_grid_to_land()
        read_grid.assert_not_called()
        sleep_fn.assert_not_called()



class TestAbortSavesTheMap(unittest.TestCase):
    """2026-09-27 fix: an operator STOP ends explore through the abort latch, and robotmain's own
    STOP save never runs because mainState is already IDLE by then -- the wrapper must save."""

    def test_stop_during_a_tick_saves_the_map_before_returning_idle(self):
        from config import STATE_EXPLORE, STATE_IDLE
        worker = _make_worker()
        with patch("behaviors.explore._drive_explore_tick", return_value=STATE_EXPLORE), \
             patch("navigation.abort_requested", return_value=True), \
             patch.object(worker, "save") as save:
            next_state = _call(worker, explore_state={"localize_done": True}, marked_tag_ids=set())
        self.assertEqual(next_state, STATE_IDLE)
        save.assert_called_once()

class TestFreshSessionTagWarning(unittest.TestCase):
    """`run_explore_mode` (the public wrapper around `_drive_explore_tick`) checks after every
    call whether this was a fresh session ending with zero tags marked -- folded in from `robo
    map`'s own `_warn_if_fresh_session_marked_no_tags` (behaviors/map_space.py, retired). Checked
    at the WRAPPER level, not sprinkled through every STATE_IDLE exit inside the driving function,
    so it can't be missed by a future exit path the way `robo map`'s own two-call-site version
    could have been -- explore's most common ending ("exploration complete") is exercised here via
    the distance-bound exit, which is just as much a real session end as an explicit stop."""

    def test_warns_when_a_fresh_session_ends_with_zero_tags(self):
        from config import EXPLORE_MAX_DISTANCE_IN, STATE_IDLE
        state = {"localize_done": True, "fresh": True, "distance_in": EXPLORE_MAX_DISTANCE_IN}
        worker = _make_worker()
        with patch.object(worker, "save"), patch("navigation.allStop"), \
             patch("behaviors.explore.speak_status") as speak:
            next_state = _call(worker, explore_state=state, marked_tag_ids=set())
        self.assertEqual(next_state, STATE_IDLE)
        speak.assert_any_call("Warning, no tags were marked this session")

    def test_no_warning_when_the_session_marked_a_tag(self):
        from config import EXPLORE_MAX_DISTANCE_IN, STATE_IDLE
        state = {"localize_done": True, "fresh": True, "distance_in": EXPLORE_MAX_DISTANCE_IN}
        worker = _make_worker()
        with patch.object(worker, "save"), patch("navigation.allStop"), \
             patch("behaviors.explore.speak_status") as speak:
            next_state = _call(worker, explore_state=state, marked_tag_ids={3})
        self.assertEqual(next_state, STATE_IDLE)
        for call in speak.call_args_list:
            self.assertNotIn("Warning", call.args[0])

    def test_no_warning_for_a_resumed_non_fresh_session(self):
        from config import EXPLORE_MAX_DISTANCE_IN, STATE_IDLE
        state = {"localize_done": True, "fresh": False, "distance_in": EXPLORE_MAX_DISTANCE_IN}
        worker = _make_worker()
        with patch.object(worker, "save"), patch("navigation.allStop"), \
             patch("behaviors.explore.speak_status") as speak:
            next_state = _call(worker, explore_state=state, marked_tag_ids=set())
        self.assertEqual(next_state, STATE_IDLE)
        for call in speak.call_args_list:
            self.assertNotIn("Warning", call.args[0])


class TestFrontierSelection(unittest.TestCase):
    def test_no_persisted_map_refuses(self):
        from config import STATE_IDLE
        state = {"localize_done": True}
        with patch("navigation.allStop") as stop, \
             patch("behaviors.explore.read_persisted_planning_state", return_value=None):
            next_state = _call(_make_worker(), explore_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        stop.assert_called_once()

    def test_no_frontiers_hands_off_to_scan(self):
        from config import STATE_SCAN_SPACE
        state = {"localize_done": True}
        worker = _make_worker()
        with patch.object(worker, "save") as save, \
             patch("behaviors.explore.read_persisted_planning_state", return_value=_fake_planning_state()), \
             patch("behaviors.explore.detect_frontiers", return_value=[]), \
             patch("behaviors.explore.select_frontier", return_value=None):
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_SCAN_SPACE)
        save.assert_called()

    def _fake_choice(self):
        # path includes the (start) cell first, per mapping.planner.astar's convention -- the
        # function under test must drop it. One real waypoint follows, 50 cm dead ahead.
        frontier = Frontier(cells=[(20, 10)], centroid_cell=(20, 10), size=5)
        return FrontierChoice(frontier=frontier, goal_cell=(20, 10), path=[(10, 10), (20, 10)], score=1.0)

    def test_selects_frontier_skips_start_cell_and_drives_first_segment(self):
        from config import STATE_EXPLORE
        state = {"localize_done": True}
        worker = _make_worker()
        with patch("behaviors.explore.read_persisted_planning_state", return_value=_fake_planning_state()), \
             patch("behaviors.explore.detect_frontiers", return_value=[object()]), \
             patch("behaviors.explore.select_frontier", return_value=self._fake_choice()) as sel, \
             patch("navigation.robotSpin", return_value=_result()) as spin, \
             patch("navigation.robotDriveDistance", return_value=_result()) as drive, \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.explore._viewpoint_surround_sweep") as sweep:
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_EXPLORE)
        sel.assert_called_once()
        spin.assert_not_called()  # the waypoint is dead ahead: one straight line, no turn
        drive.assert_called_once()
        # One real waypoint, one segment -> path is now empty -> the viewpoint sweep fires.
        sweep.assert_called_once()
        self.assertEqual(state["path"], [])
        self.assertIsNone(state["target_cell"])


class TestTightInflationAndHandOff(unittest.TestCase):
    """2026-10-14 (hardware): normal padding sealed a real open lane, so frontier planning returned
    None with 68 frontiers still on the map. It must retry at EXPLORE_TIGHT_INFLATION_CM; with still
    nothing reachable, explore hands off to the patrol (scan, or security) instead of ending."""

    _FRONTIER = Frontier(cells=[(30, 30)], centroid_cell=(30, 30), size=5)

    def _state(self, **extra):
        state = {
            "localize_done": True, "target_cell": None, "path": [],
            "blacklist": {}, "consecutive_failures": 0, "distance_in": 0.0, "escape_state": {},
        }
        state.update(extra)
        return state

    def test_retries_frontier_selection_at_tight_inflation(self):
        from config import EXPLORE_TIGHT_INFLATION_CM, STATE_EXPLORE
        choice = FrontierChoice(
            frontier=self._FRONTIER, goal_cell=(20, 10), path=[(10, 10), (20, 10)], score=1.0,
        )
        worker = _make_worker()
        with patch("behaviors.explore.read_persisted_planning_state", return_value=_fake_planning_state()), \
             patch("behaviors.explore.detect_frontiers", return_value=[self._FRONTIER]), \
             patch("behaviors.explore.select_frontier", side_effect=[None, choice]) as sel, \
             patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result()) as drive, \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.explore._viewpoint_surround_sweep"):
            next_state = _call(worker, explore_state=self._state())
        self.assertEqual(next_state, STATE_EXPLORE)
        self.assertEqual(sel.call_count, 2)
        self.assertNotIn("inflation_cm", sel.call_args_list[0].kwargs)
        self.assertEqual(sel.call_args_list[1].kwargs["inflation_cm"], EXPLORE_TIGHT_INFLATION_CM)
        drive.assert_called_once()

    def _hand_off_call(self, state, frontiers):
        worker = _make_worker()
        with patch.object(worker, "save") as save, \
             patch("behaviors.explore.read_persisted_planning_state", return_value=_fake_planning_state()), \
             patch("behaviors.explore.detect_frontiers", return_value=frontiers), \
             patch("behaviors.explore.select_frontier", return_value=None), \
             patch("navigation.abort_requested", return_value=False), \
             patch("navigation.robotDriveDistance") as drive, \
             patch("behaviors.explore.speak_status") as speak, \
             patch("behaviors.explore._viewpoint_surround_sweep") as sweep:
            next_state = _call(worker, explore_state=state)
        drive.assert_not_called()
        sweep.assert_not_called()
        save.assert_called()
        return next_state, [c.args[0] for c in speak.call_args_list]

    def test_unreachable_frontiers_hand_off_to_scan(self):
        from config import STATE_SCAN_SPACE
        next_state, spoken = self._hand_off_call(self._state(), [self._FRONTIER])
        self.assertEqual(next_state, STATE_SCAN_SPACE)
        self.assertIn("I can't reach the rest of the map, patrolling", spoken)

    def test_no_frontiers_left_hands_off_to_scan(self):
        from config import STATE_SCAN_SPACE
        state = self._state(blacklist={(30, 30): monotonic()})
        next_state, spoken = self._hand_off_call(state, [self._FRONTIER])
        self.assertEqual(next_state, STATE_SCAN_SPACE)
        self.assertIn("Map done, patrolling", spoken)

    def test_hands_off_to_the_patrol_named_at_dispatch(self):
        from config import STATE_SECURITY
        next_state, _spoken = self._hand_off_call(self._state(handoff_state=STATE_SECURITY), [])
        self.assertEqual(next_state, STATE_SECURITY)


class TestDegenerateFrontierSelection(unittest.TestCase):
    """The frontier target is already effectively where the robot is standing (path is empty
    right after selection, no real waypoint at all) -- a real bug found live 2026-09-09."""

    def _fake_degenerate_choice(self):
        # path has ONLY the start cell -- path[1:] is empty, so run_explore_mode never drives at
        # all, straight into the degenerate branch.
        frontier = Frontier(cells=[(10, 10)], centroid_cell=(10, 10), size=5)
        return FrontierChoice(frontier=frontier, goal_cell=(10, 10), path=[(10, 10)], score=1.0)

    def test_degenerate_target_is_blacklisted_so_it_cannot_repeat_forever(self):
        # Regression for a real hardware finding, 2026-09-09: this used to leave the degenerate
        # target un-blacklisted, so select_frontier handed back the SAME cell on every following
        # tick, re-entering this same branch and re-sweeping forever ("cycling the pan sequence
        # over and over", per the operator watching it happen live).
        from config import STATE_EXPLORE

        state = {"localize_done": True}
        worker = _make_worker()
        with patch("behaviors.explore.read_persisted_planning_state", return_value=_fake_planning_state()), \
             patch("behaviors.explore.detect_frontiers", return_value=[object()]), \
             patch("behaviors.explore.select_frontier", return_value=self._fake_degenerate_choice()), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.explore._viewpoint_surround_sweep", return_value=True) as sweep:
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_EXPLORE)
        sweep.assert_called_once()
        self.assertIn((10, 10), state["blacklist"])
        self.assertIsNone(state["target_cell"])

    def test_stop_requested_mid_sweep_stops_dead_instead_of_restarting_next_tick(self):
        # Regression for a second real finding from the SAME live session: even with the
        # infinite-loop fixed, a `robo stop` during the viewpoint sweep used to be silently
        # discarded here -- this branch always returned STATE_EXPLORE regardless of whether the
        # sweep completed or was cut short, so the very next tick just started an entirely fresh
        # sweep. From the outside that looked exactly like the stop being ignored.
        from config import STATE_IDLE

        state = {"localize_done": True}
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("behaviors.explore.read_persisted_planning_state", return_value=_fake_planning_state()), \
             patch("behaviors.explore.detect_frontiers", return_value=[object()]), \
             patch("behaviors.explore.select_frontier", return_value=self._fake_degenerate_choice()), \
             patch("behaviors.explore._viewpoint_surround_sweep", return_value=False):
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        save.assert_called_once()
        stop.assert_called_once()
        # Still retired, even though the sweep was cut short -- a repeat of THIS target on some
        # future explore session is an acceptable cost next to a guaranteed-simple abort path.
        self.assertIn((10, 10), state["blacklist"])


class TestSegmentFailureHandling(unittest.TestCase):
    def _state_with_one_segment(self):
        return {
            "localize_done": True, "target_cell": (5, 5), "path": [(50.0, 0.0)],
            "blacklist": {}, "consecutive_failures": 0, "distance_in": 0.0,
            "escape_state": {},
        }

    def test_failed_segment_forces_replan_and_counts_failure(self):
        from config import STATE_EXPLORE
        state = self._state_with_one_segment()
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result(ok=False, status="stopped_for_safety")), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.route_drive._hazard_sweep") as hazard_sweep:
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_EXPLORE)
        self.assertEqual(state["consecutive_failures"], 1)
        self.assertEqual(state["path"], [])  # forced replan
        hazard_sweep.assert_called_once()

    def test_floor_hazard_stop_backs_up_and_turns_away_like_scan(self):
        # A cliff/obstacle stop used to get only a sweep, leaving robo nosed up to the hazard to
        # fail the same target in place until the corner escape fired. It now runs the shared
        # backup-and-turn, with the sweep as its on_hazard_stop hook (backed off, still facing it).
        from config import STATE_EXPLORE
        state = self._state_with_one_segment()
        worker = _make_worker()
        stopped = SimpleNamespace(
            ok=False, status="stopped_for_safety", reason="cliff_right",
            detail={"side": "right", "distance_cm": 40.0, "threshold_cm": 34.0},
        )
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=stopped), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.route_drive.hazard_backup_and_turn") as backup_turn, \
             patch("behaviors.route_drive._hazard_sweep") as hazard_sweep, \
             patch.object(worker, "save") as save:
            next_state = _call(worker, explore_state=state)
            backup_turn.assert_called_once()
            # The cliff hits are saved before the backup and turn, so the replan reads them.
            save.assert_called_once()
            args, kwargs = backup_turn.call_args
            hazard_sweep.assert_not_called()  # runs inside the hook, which the mock never fires
            kwargs["on_hazard_stop"]()
            hazard_sweep.assert_called_once()
        self.assertEqual(next_state, STATE_EXPLORE)
        self.assertEqual(args[1:3], ("edge", "right"))

    def test_cliff_stop_drops_the_whole_frontier_without_expiry(self):
        # Blacklisting only the goal cell let the next replan pick a neighbouring cell of the same
        # frontier and drive back to the same edge.
        from behaviors.route_drive import active_blacklist_cells
        from config import EXPLORE_BLACKLIST_EXPIRE_SEC, STATE_EXPLORE
        state = self._state_with_one_segment()
        state["target_cells"] = [(5, 5), (5, 6), (6, 6)]
        worker = _make_worker()
        stopped = SimpleNamespace(
            ok=False, status="stopped_for_safety", reason="cliff_left",
            detail={"side": "left", "distance_cm": 40.0, "threshold_cm": 34.0},
        )
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=stopped), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.route_drive.hazard_backup_and_turn"), \
             patch("behaviors.route_drive.run_corner_escape") as escape, \
             patch.object(worker, "save"), patch.object(worker, "maybe_save"):
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_EXPLORE)
        self.assertIsNone(state["target_cell"])
        self.assertEqual(state["path"], [])
        self.assertEqual(state["consecutive_failures"], 0)
        escape.assert_not_called()
        with patch("behaviors.route_drive.monotonic", return_value=1e9 + EXPLORE_BLACKLIST_EXPIRE_SEC):
            self.assertEqual(active_blacklist_cells(state), {(5, 5), (5, 6), (6, 6)})

    def test_obstacle_stop_still_counts_a_failure(self):
        from config import STATE_EXPLORE
        state = self._state_with_one_segment()
        worker = _make_worker()
        stopped = SimpleNamespace(
            ok=False, status="stopped_for_safety", reason="obstacle_left",
            detail={"side": "left", "distance_cm": 5.0, "threshold_cm": 8.0},
        )
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=stopped), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.route_drive.hazard_backup_and_turn"):
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_EXPLORE)
        self.assertEqual(state["consecutive_failures"], 1)
        self.assertEqual(state["target_cell"], (5, 5))

    def test_non_hazard_safety_stop_only_sweeps(self):
        # A floor_sensor_error stop gets no turn, as in apply_shared_proximity_safety: moving with one eye shut.
        state = self._state_with_one_segment()
        worker = _make_worker()
        stopped = SimpleNamespace(
            ok=False, status="stopped_for_safety", reason="floor_sensor_error", detail={"side": "left"},
        )
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=stopped), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.route_drive.hazard_backup_and_turn") as backup_turn, \
             patch("behaviors.route_drive._hazard_sweep") as hazard_sweep:
            _call(worker, explore_state=state)
        backup_turn.assert_not_called()
        hazard_sweep.assert_called_once()

    def test_repeated_replans_to_the_same_target_still_reach_the_failure_threshold(self):
        # Regression for a real bug found on hardware 2026-09-09: re-planning to the SAME target
        # after a failed segment used to unconditionally reset consecutive_failures to 0, so an
        # obstacle sitting right at a frontier's edge (invisible to the map until a hazard sweep
        # looked at it) made explore re-plan and re-drive the IDENTICAL failing segment forever,
        # never reaching EXPLORE_TARGET_MAX_FAILURES. Chains multiple ticks, each starting with
        # an empty path (forcing a fresh replan) that select_frontier resolves to the SAME
        # goal_cell every time, and the drive always fails the same way.
        from config import EXPLORE_TARGET_MAX_FAILURES, STATE_EXPLORE

        frontier = Frontier(cells=[(20, 10)], centroid_cell=(20, 10), size=5)
        same_choice = FrontierChoice(frontier=frontier, goal_cell=(20, 10), path=[(10, 10), (20, 10)], score=1.0)
        state = {
            "localize_done": True, "target_cell": None, "path": [],
            "blacklist": {}, "consecutive_failures": 0, "distance_in": 0.0,
            "escape_state": {},
        }
        worker = _make_worker()
        with patch("behaviors.explore.read_persisted_planning_state", return_value=_fake_planning_state()), \
             patch("behaviors.explore.detect_frontiers", return_value=[object()]), \
             patch("behaviors.explore.select_frontier", return_value=same_choice), \
             patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result(ok=False, status="stopped_for_safety")), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.route_drive._hazard_sweep"), \
             patch("behaviors.route_drive.run_corner_escape") as escape:
            for _ in range(EXPLORE_TARGET_MAX_FAILURES):
                next_state = _call(worker, explore_state=state)
                self.assertEqual(next_state, STATE_EXPLORE)

        self.assertIn((20, 10), state["blacklist"])
        escape.assert_not_called()

    def test_max_failures_blacklists_target_without_escape(self):
        from config import EXPLORE_TARGET_MAX_FAILURES, STATE_EXPLORE
        state = self._state_with_one_segment()
        state["consecutive_failures"] = EXPLORE_TARGET_MAX_FAILURES - 1
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result(ok=False, status="stopped_for_safety")), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.route_drive._hazard_sweep"), \
             patch("behaviors.route_drive.run_corner_escape", return_value=True) as escape:
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_EXPLORE)
        self.assertIn((5, 5), state["blacklist"])
        self.assertIsNone(state["target_cell"])
        self.assertEqual(state["consecutive_failures"], 0)
        escape.assert_not_called()

    def test_repeated_stall_faults_invoke_escape(self):
        from config import EXPLORE_STUCK_FAULTS_BEFORE_ESCAPE, STATE_EXPLORE
        state = self._state_with_one_segment()
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result(ok=False, status="fault", reason="stall")), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.route_drive.run_corner_escape", return_value=True) as escape:
            for index in range(EXPLORE_STUCK_FAULTS_BEFORE_ESCAPE):
                state["path"] = [(50.0, 0.0)]
                self.assertEqual(_call(worker, explore_state=state), STATE_EXPLORE)
                self.assertEqual(escape.call_count, int(index + 1 == EXPLORE_STUCK_FAULTS_BEFORE_ESCAPE))
        self.assertEqual(escape.call_args.kwargs["trigger"], "explore-stuck")
        self.assertEqual(state["stuck_faults"], 0)

    def test_safety_stop_is_not_a_stuck_fault(self):
        state = self._state_with_one_segment()
        state["stuck_faults"] = 1
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result(ok=False, status="stopped_for_safety")), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.route_drive._hazard_sweep"), \
             patch("behaviors.route_drive.run_corner_escape") as escape:
            _call(worker, explore_state=state)
        self.assertEqual(state["stuck_faults"], 0)
        escape.assert_not_called()

    def test_escape_giving_up_stops_the_behavior_instead_of_continuing(self):
        # 2026-09-18 fix (operator-observed live): run_corner_escape's return value used to be
        # discarded entirely, so a genuine "gave up" (it already announced "I am stuck" internally)
        # was silently ignored and explore just replanned to a new frontier and kept driving.
        from config import EXPLORE_STUCK_FAULTS_BEFORE_ESCAPE, STATE_IDLE
        state = self._state_with_one_segment()
        state["stuck_faults"] = EXPLORE_STUCK_FAULTS_BEFORE_ESCAPE - 1
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result(ok=False, status="fault", reason="stall")), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.route_drive._hazard_sweep"), \
             patch("behaviors.route_drive.run_corner_escape", return_value=False):
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        save.assert_called_once()
        stop.assert_called_once()

    def test_escape_giving_up_but_relocated_keeps_exploring(self):
        # The one False outcome that must NOT stop explore -- run_corner_escape's own "relocated"
        # flag means the robot demonstrably moved during the retry, so treating it as a give-up
        # would throw away a robot that just proved it isn't stuck.
        from config import EXPLORE_STUCK_FAULTS_BEFORE_ESCAPE, STATE_EXPLORE
        state = self._state_with_one_segment()
        state["stuck_faults"] = EXPLORE_STUCK_FAULTS_BEFORE_ESCAPE - 1

        def fake_escape(*args, **kwargs):
            kwargs["escape_state"]["relocated"] = True
            return False

        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result(ok=False, status="fault", reason="stall")), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.route_drive._hazard_sweep"), \
             patch("behaviors.route_drive.run_corner_escape", side_effect=fake_escape):
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_EXPLORE)

    def test_successful_segment_advances_and_accumulates_distance(self):
        from config import STATE_EXPLORE
        state = self._state_with_one_segment()
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result()), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.explore._viewpoint_surround_sweep") as sweep:
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_EXPLORE)
        self.assertEqual(state["consecutive_failures"], 0)
        self.assertGreater(state["distance_in"], 0.0)
        self.assertEqual(state["path"], [])
        sweep.assert_called_once()

    def test_abort_mid_segment_stops_cleanly_regardless_of_spin_result(self):
        from config import STATE_IDLE
        state = self._state_with_one_segment()
        worker = _make_worker()
        with patch.object(worker, "save") as save, patch("navigation.allStop") as stop, \
             patch("navigation.robotSpin", return_value=_result(ok=True, status="stopped")), \
             patch("navigation.abort_requested", return_value=True):
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_IDLE)
        # At least once: this exit saves inside the tick AND run_explore_mode's wrapper saves on
        # every abort exit (2026-09-27 STOP-save fix); a repeated save of the same state is harmless.
        save.assert_called()
        stop.assert_called_once()

    def test_spin_fault_with_successful_recovery_does_not_count_as_a_failure(self):
        # 2026-09-18 fix (operator directive, live-observed): a spin FAULT (carpet traction on a
        # large turn) is not evidence of being wedged -- if the space is genuinely open,
        # _recover_from_spin_stall's nudge/arc should resolve it without ever touching
        # consecutive_failures or running the corner-escape ladder.
        from config import STATE_EXPLORE
        state = self._state_with_one_segment()
        state["path"] = [(0.0, 50.0)]  # 90 deg off: the first move is an in-place spin
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result(ok=False, status="fault")), \
             patch("behaviors.route_drive.recover_from_spin_stall", return_value=True) as recover, \
             patch("navigation.abort_requested", return_value=False):
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_EXPLORE)
        recover.assert_called_once()
        self.assertEqual(state["consecutive_failures"], 0)
        self.assertEqual(state["path"], [])

    def test_spin_fault_with_failed_recovery_falls_back_to_normal_counting(self):
        # The scan said it ISN'T actually clear (or neither nudge worked) -- this must behave
        # exactly like the pre-existing failure path: count it, force a replan, no hazard sweep
        # (drive_result is still None -- a failed spin never reaches the drive attempt at all).
        from config import STATE_EXPLORE
        state = self._state_with_one_segment()
        state["path"] = [(0.0, 50.0)]  # 90 deg off: the first move is an in-place spin
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result(ok=False, status="fault")), \
             patch("behaviors.route_drive.recover_from_spin_stall", return_value=False) as recover, \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.route_drive._hazard_sweep") as hazard_sweep:
            next_state = _call(worker, explore_state=state)
        self.assertEqual(next_state, STATE_EXPLORE)
        recover.assert_called_once()
        self.assertEqual(state["consecutive_failures"], 1)
        hazard_sweep.assert_not_called()


class TestSpinStallStop(unittest.TestCase):
    """2026-10-23, robot on a block: every spin faulted and every spin-stall nudge "succeeded" on encoder travel
    alone, so explore looped. EXPLORE_SPIN_STALL_MAX_IN_A_ROW recoveries with no good segment between -> stop."""

    def _state(self, recoveries):
        return {
            "localize_done": True, "target_cell": (5, 5), "path": [(0.0, 50.0)],  # 90 deg off: a spin first
            "blacklist": {}, "consecutive_failures": 0, "distance_in": 0.0,
            "escape_state": {}, "spin_stall_recoveries": recoveries,
        }

    def _spin_fault_tick(self, state, hub=None):
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result(ok=False, status="fault")), \
             patch("behaviors.route_drive.recover_from_spin_stall", return_value=True), \
             patch("navigation.abort_requested", return_value=False), \
             patch("navigation.allStop"), \
             patch("behaviors.route_drive.speak_status") as speak, \
             patch.object(worker, "save") as save:
            next_state = _call(worker, explore_state=state, **({} if hub is None else {"sensorHub": hub}))
        return next_state, speak, save

    def test_recoveries_below_the_limit_keep_exploring(self):
        from config import STATE_EXPLORE
        state = self._state(0)
        next_state, speak, _ = self._spin_fault_tick(state)
        self.assertEqual(next_state, STATE_EXPLORE)
        self.assertEqual(state["spin_stall_recoveries"], 1)
        speak.assert_not_called()

    def test_limit_reached_stops_and_saves(self):
        from config import EXPLORE_SPIN_STALL_MAX_IN_A_ROW, STATE_IDLE
        state = self._state(EXPLORE_SPIN_STALL_MAX_IN_A_ROW - 1)
        next_state, speak, save = self._spin_fault_tick(state)
        self.assertEqual(next_state, STATE_IDLE)
        speak.assert_called_once_with("I am stuck")
        save.assert_called()

    def test_stalls_on_a_low_battery_say_battery_too_low_to_move(self):
        from config import BATTERY_TOO_LOW_TO_MOVE_PCT, EXPLORE_SPIN_STALL_MAX_IN_A_ROW, STATE_IDLE
        state = self._state(EXPLORE_SPIN_STALL_MAX_IN_A_ROW - 1)
        next_state, speak, _ = self._spin_fault_tick(state, _BatteryHub(BATTERY_TOO_LOW_TO_MOVE_PCT - 10.0))
        self.assertEqual(next_state, STATE_IDLE)
        speak.assert_called_once_with("Battery too low to move")

    def test_the_lowest_reading_over_the_stalls_decides(self):
        """The pack recovers between stalls: a low reading at an earlier stall counts at the stop."""
        from config import BATTERY_TOO_LOW_TO_MOVE_PCT, EXPLORE_SPIN_STALL_MAX_IN_A_ROW
        state = self._state(EXPLORE_SPIN_STALL_MAX_IN_A_ROW - 1)
        state["stall_battery_min_pct"] = BATTERY_TOO_LOW_TO_MOVE_PCT - 10.0
        _, speak, _ = self._spin_fault_tick(state, _BatteryHub(BATTERY_TOO_LOW_TO_MOVE_PCT + 15.0))
        speak.assert_called_once_with("Battery too low to move")

    def test_stalls_on_a_good_battery_still_say_stuck(self):
        from config import BATTERY_TOO_LOW_TO_MOVE_PCT, EXPLORE_SPIN_STALL_MAX_IN_A_ROW
        state = self._state(EXPLORE_SPIN_STALL_MAX_IN_A_ROW - 1)
        _, speak, _ = self._spin_fault_tick(state, _BatteryHub(BATTERY_TOO_LOW_TO_MOVE_PCT + 30.0))
        speak.assert_called_once_with("I am stuck")

    def test_a_good_segment_resets_the_count(self):
        state = self._state(2)
        worker = _make_worker()
        with patch("navigation.robotSpin", return_value=_result()), \
             patch("navigation.robotDriveDistance", return_value=_result()), \
             patch("navigation.abort_requested", return_value=False), \
             patch("behaviors.explore._viewpoint_surround_sweep"):
            _call(worker, explore_state=state)
        self.assertEqual(state["spin_stall_recoveries"], 0)
        self.assertIsNone(state["stall_battery_min_pct"])


class RecoverFromSpinStallTest(unittest.TestCase):
    """2026-09-18 fix (operator directive, live-observed): a navigation SPIN FAULT is carpet
    traction on a large turn, not evidence of being wedged the way corner-escape exists to
    recover from -- confirmed live, escape's own sector scan found 50-100cm clear in every
    direction, every time, the session this fired repeatedly. Reuses that exact same sector scan
    to check whether the space is genuinely open before trying anything."""

    @staticmethod
    def _sectors(forward_clear):
        return [
            {"pan_deg": 45.0, "clear_cm": 80.0, "zones": 10},
            {"pan_deg": 90.0, "clear_cm": forward_clear, "zones": 10},
            {"pan_deg": 135.0, "clear_cm": 80.0, "zones": 10},
        ]

    def test_not_clear_enough_refuses_without_moving(self):
        from behaviors.route_drive import recover_from_spin_stall
        from config import EXPLORE_SPIN_STALL_MIN_CLEAR_CM

        with patch(
            "navigation.escape.scan_sectors",
            return_value=self._sectors(float(EXPLORE_SPIN_STALL_MIN_CLEAR_CM) - 1.0),
        ), patch("navigation.robotDriveDistance") as drive:
            result = recover_from_spin_stall("explore", None, None, 1, 0.7)
        self.assertFalse(result)
        drive.assert_not_called()

    def test_clear_forward_nudge_succeeds(self):
        from behaviors.route_drive import recover_from_spin_stall

        with patch("navigation.escape.scan_sectors", return_value=self._sectors(100.0)), \
             patch("navigation.robotDriveDistance", return_value=_result(ok=True)) as drive, \
             patch("navigation.abort_requested", return_value=False), \
             patch("navigation.robotArcDistance") as arc:
            result = recover_from_spin_stall("explore", None, None, 1, 0.7)
        self.assertTrue(result)
        drive.assert_called_once()
        arc.assert_not_called()

    def test_clear_but_nudge_blocked_falls_back_to_a_safety_gated_arc(self):
        from behaviors.route_drive import recover_from_spin_stall

        with patch("navigation.escape.scan_sectors", return_value=self._sectors(100.0)), \
             patch("navigation.escape.choose_direction", return_value=(1, 80.0)), \
             patch(
                 "navigation.robotDriveDistance",
                 return_value=_result(ok=False, status="stopped_for_safety"),
             ), \
             patch("navigation.abort_requested", return_value=False), \
             patch("navigation.robotArcDistance", return_value=_result(ok=True)) as arc:
            result = recover_from_spin_stall("explore", None, None, 1, 0.7)
        self.assertTrue(result)
        arc.assert_called_once()
        # robotArcDistance defaults to safety=False (opt-in) -- this is forward motion and must
        # arm the proximity/overhead gates explicitly, same as navigation/escape.py's own
        # _forward_arc does for the identical reason.
        self.assertTrue(arc.call_args.kwargs.get("safety"))

    def test_both_nudge_and_arc_fail(self):
        from behaviors.route_drive import recover_from_spin_stall

        with patch("navigation.escape.scan_sectors", return_value=self._sectors(100.0)), \
             patch("navigation.escape.choose_direction", return_value=(1, 80.0)), \
             patch(
                 "navigation.robotDriveDistance",
                 return_value=_result(ok=False, status="stopped_for_safety"),
             ), \
             patch("navigation.abort_requested", return_value=False), \
             patch(
                 "navigation.robotArcDistance",
                 return_value=_result(ok=False, status="stopped_for_safety"),
             ):
            result = recover_from_spin_stall("explore", None, None, 1, 0.7)
        self.assertFalse(result)


class TestViewpointSurroundSweepTagFreshness(unittest.TestCase):
    """2026-09-17 fix: `_viewpoint_surround_sweep` used to call `auto_mark_visible_tags`
    immediately after `_hazard_sweep`'s multi-position pan sweep with no check that the vision
    child had actually published a tags reading for the sweep's FINAL pan position yet --
    `auto_mark_visible_tags` only rejects a reading older than MARK_TAG_STALE_SEC (0.5s), loose
    enough at ~10Hz vision publish to still admit a detection captured at an earlier pan step,
    misattributing the wrong pan_offset_deg to it. `wait_for_fresh_tags` must now run between the
    two calls, on a real vision_proxy (None is exempted -- auto_mark_visible_tags already no-ops
    on it, nothing to wait for)."""

    def _call_sweep(self, *, vision_proxy, glimpsed=None, approach_new_tags=True):
        from behaviors.explore import _viewpoint_surround_sweep
        from config import EXPLORE_VIEWPOINT_SWEEP_SECTORS

        worker = _make_worker()
        manager = unittest.mock.Mock()
        sightings = SimpleNamespace(tags=dict(glimpsed or {}), look=manager.look)
        manager.sightings.return_value = sightings
        with patch("behaviors.explore._hazard_sweep", manager.hazard_sweep), \
             patch("behaviors.explore.wait_for_fresh_tags", manager.wait_fresh), \
             patch("behaviors.explore.auto_mark_visible_tags", manager.auto_mark), \
             patch("behaviors.explore.NewTagSightings", manager.sightings), \
             patch("behaviors.explore.approach_tags_glimpsed", manager.approach_glimpsed), \
             patch("behaviors.explore.approach_and_mark_new_tag", manager.approach_and_mark), \
             patch.object(worker, "maybe_save"), \
             patch("navigation.robotSpin", manager.spin, create=True), \
             patch("navigation.abort_requested", return_value=False):
            manager.spin.return_value = _result()
            result = _viewpoint_surround_sweep(
                worker, servokit=None, sensorHub=_FakeSensorHub(),
                servo_pan_channel=1, vision_proxy=vision_proxy, marked_tag_ids=set(),
                approach_new_tags=approach_new_tags,
            )
        self.assertTrue(result)
        self.assertEqual(manager.hazard_sweep.call_count, EXPLORE_VIEWPOINT_SWEEP_SECTORS)
        return manager, sightings

    def test_waits_for_a_fresh_tags_reading_between_sweep_and_mark(self):
        manager, sightings = self._call_sweep(vision_proxy=SimpleNamespace(latest_tags_age_sec=lambda: 0.0))
        manager.wait_fresh.assert_called()
        calls = [c for c in manager.mock_calls if c[0] in ("hazard_sweep", "wait_fresh", "auto_mark")]
        expected = [
            unittest.mock.call.hazard_sweep(
                unittest.mock.ANY, unittest.mock.ANY, unittest.mock.ANY, unittest.mock.ANY, on_step=sightings.look,
            ),
            unittest.mock.call.wait_fresh(unittest.mock.ANY, unittest.mock.ANY),
            unittest.mock.call.auto_mark(unittest.mock.ANY, unittest.mock.ANY, unittest.mock.ANY),
        ]
        self.assertEqual(calls[:3], expected)

    def test_skips_the_wait_when_there_is_no_vision_proxy(self):
        manager, _ = self._call_sweep(vision_proxy=None)
        manager.wait_fresh.assert_not_called()
        manager.auto_mark.assert_called()
        manager.sightings.assert_not_called()  # no camera: nothing to glimpse


class TestViewpointSurroundSweepGoesToGlimpsedTags(unittest.TestCase):
    """2026-12-09 operator request: a tag seen while the head pans during the look-around must not be dropped. The
    sweep notes it at every pan step (NewTagSightings.look as the 8x8 sweep's on_step), finishes all sectors, and only
    then goes to it (approach_tags_glimpsed), so the 360deg survey from one spot stays intact."""

    _call_sweep = TestViewpointSurroundSweepTagFreshness._call_sweep

    def test_goes_to_glimpsed_tags_once_after_the_last_spin(self):
        from config import EXPLORE_VIEWPOINT_SWEEP_SECTORS

        manager, sightings = self._call_sweep(
            vision_proxy=SimpleNamespace(latest_tags_age_sec=lambda: 0.0), glimpsed={7: (100.0, -50.0, 120.0)},
        )
        manager.approach_glimpsed.assert_called_once()
        self.assertIs(manager.approach_glimpsed.call_args.args[5], sightings)
        names = [c[0] for c in manager.mock_calls if c[0] in ("spin", "approach_glimpsed")]
        self.assertEqual(names, ["spin"] * EXPLORE_VIEWPOINT_SWEEP_SECTORS + ["approach_glimpsed"])

    def test_no_glimpse_no_detour(self):
        manager, _ = self._call_sweep(vision_proxy=SimpleNamespace(latest_tags_age_sec=lambda: 0.0))
        manager.approach_glimpsed.assert_not_called()

    def test_no_per_sector_approach_mid_look_around(self):
        manager, _ = self._call_sweep(vision_proxy=SimpleNamespace(latest_tags_age_sec=lambda: 0.0))
        manager.approach_and_mark.assert_not_called()

    def test_operator_scan_never_drives_to_a_tag(self):
        manager, _ = self._call_sweep(
            vision_proxy=SimpleNamespace(latest_tags_age_sec=lambda: 0.0), approach_new_tags=False,
        )
        manager.sightings.assert_not_called()
        manager.approach_glimpsed.assert_not_called()
        manager.approach_and_mark.assert_not_called()
        for c in manager.hazard_sweep.call_args_list:
            self.assertIsNone(c.kwargs["on_step"])


class ActiveBlacklistCellsTest(unittest.TestCase):
    """2026-09-18 fix (operator directive): a blacklisted point must not stay blacklisted forever
    just because the map hasn't been cleared -- furniture/people move, and the SLAM map's own
    boundary at a spot can simply be wrong and later resolve. Every entry expires on its own after
    EXPLORE_BLACKLIST_EXPIRE_SEC, independent of the map-clear-only reset in robotmain.py."""

    def test_fresh_entry_stays_blacklisted(self):
        from behaviors.route_drive import active_blacklist_cells

        state = {"blacklist": {(1, 2): monotonic()}}
        self.assertEqual(active_blacklist_cells(state), {(1, 2)})
        self.assertIn((1, 2), state["blacklist"])  # not pruned -- still fresh

    def test_expired_entry_is_dropped_and_pruned_from_the_dict(self):
        from behaviors.route_drive import active_blacklist_cells

        state = {"blacklist": {(1, 2): monotonic() - float(EXPLORE_BLACKLIST_EXPIRE_SEC) - 1.0}}
        self.assertEqual(active_blacklist_cells(state), set())
        self.assertNotIn((1, 2), state["blacklist"])  # pruned, not just filtered on the way out

    def test_mixed_fresh_and_expired_entries(self):
        from behaviors.route_drive import active_blacklist_cells

        state = {
            "blacklist": {
                (1, 2): monotonic(),
                (3, 4): monotonic() - float(EXPLORE_BLACKLIST_EXPIRE_SEC) - 1.0,
            },
        }
        self.assertEqual(active_blacklist_cells(state), {(1, 2)})
        self.assertIn((1, 2), state["blacklist"])
        self.assertNotIn((3, 4), state["blacklist"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
