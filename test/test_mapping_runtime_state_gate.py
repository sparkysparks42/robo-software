# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""mapping/runtime.py's background poll thread must not paint obstacle cells into the persisted
grid unless mainState is one of the three behaviors actually meant to grow the map -- `robo map`/
`robo explore`/`robo scan`.

Regression test for the 2026-09-22 "ring of phantom obstacles" bug: the poll thread ran
unconditionally in every mainState (proven live -- floor-edge events landed in the journal before
`robo explore` had even been dispatched), so simply picking the robot up and setting it down
elsewhere painted a ring of floor-sensor obstacle hits around the new spot (IMU heading churns
while held, floor sensors see whatever's in front of them). That ring then walled the robot into
its own map, and the next `robo explore` call declared "exploration complete" with 23 real,
unreachable frontiers still on the grid.
"""

import unittest

from config import (
    POSE_FIX_TAG_SIGMA_CM,
    POSE_FIX_TAG_SIGMA_DEG,
    POSE_SIGMA_UNKNOWN_CM,
    POSE_SIGMA_UNKNOWN_DEG,
    STATE_EXPLORE,
    STATE_GOTO,
    STATE_HALLOWEEN,
    STATE_IDLE,
    STATE_MANUAL_MAP,
    STATE_MAP_SPACE,
    STATE_SCAN_SPACE,
    STATE_SECURITY,
)
from mapping.map2d import SimpleMapper
from mapping.runtime import MappingWorker


def _make_worker(get_main_state):
    mapper = SimpleMapper()
    worker = MappingWorker(
        mapper,
        proximity_edge_distance_cm=10.0,
        proximity_stop_distance_cm=10.0,
        proximity_left_forward_cm=0.0,
        proximity_left_lateral_cm=0.0,
        proximity_right_forward_cm=0.0,
        proximity_right_lateral_cm=0.0,
        proximity_sensor_pitch_down_deg=0.0,
        get_main_state=get_main_state,
    )
    # A worker starts unlocalized and writes nothing (REQUIREMENTS LOC-5); the state gate is tested from a fix.
    worker._belief.set(POSE_FIX_TAG_SIGMA_CM, POSE_FIX_TAG_SIGMA_DEG)
    return worker


class _FakeHub:
    def __init__(self, seq, proximity):
        self._snapshot = {"seq": seq, "proximity": proximity}

    def latest_snapshot(self):
        return self._snapshot


def _proximity_snapshot():
    return {
        "sensors": {
            "left": {"valid": True, "distance_cm": 5.0},
            "right": {"valid": True, "distance_cm": 5.0},
        }
    }


class MappingWorkerStateGateTest(unittest.TestCase):
    def test_floor_snapshot_applied_in_explore(self):
        worker = _make_worker(lambda: STATE_EXPLORE)
        worker._sensor_hub = _FakeHub(1, _proximity_snapshot())
        worker._poll_once()
        self.assertEqual(worker._mapper.event_barrier_idx, 2)  # both floor hits applied (one dot: same cell)

    def test_floor_snapshot_applied_in_map_space(self):
        worker = _make_worker(lambda: STATE_MAP_SPACE)
        worker._sensor_hub = _FakeHub(1, _proximity_snapshot())
        worker._poll_once()
        self.assertEqual(worker._mapper.event_barrier_idx, 2)  # both floor hits applied (one dot: same cell)

    def test_floor_snapshot_applied_in_scan_space(self):
        worker = _make_worker(lambda: STATE_SCAN_SPACE)
        worker._sensor_hub = _FakeHub(1, _proximity_snapshot())
        worker._poll_once()
        self.assertEqual(worker._mapper.event_barrier_idx, 2)  # both floor hits applied (one dot: same cell)

    def test_floor_snapshot_applied_in_manual_map(self):
        worker = _make_worker(lambda: STATE_MANUAL_MAP)
        worker._sensor_hub = _FakeHub(1, _proximity_snapshot())
        worker._poll_once()
        self.assertEqual(worker._mapper.event_barrier_idx, 2)  # both floor hits applied (one dot: same cell)

    def test_floor_snapshot_suppressed_when_idle(self):
        worker = _make_worker(lambda: STATE_IDLE)
        worker._sensor_hub = _FakeHub(1, _proximity_snapshot())
        worker._poll_once()
        self.assertEqual(worker._mapper.barrier_points_cm, [])

    def test_floor_snapshot_suppressed_in_goto(self):
        """The robot is genuinely driving here, not idle -- but goto/security/follow/april-tag
        were never meant to grow the persisted map, only explore/map/scan were."""
        worker = _make_worker(lambda: STATE_GOTO)
        worker._sensor_hub = _FakeHub(1, _proximity_snapshot())
        worker._poll_once()
        self.assertEqual(worker._mapper.barrier_points_cm, [])

    def test_floor_snapshot_applied_when_get_main_state_unset(self):
        """No get_main_state wired (e.g. a caller that doesn't track mainState) must not silently
        start dropping every floor-sensor update -- only robotmain's own wiring opts in."""
        worker = _make_worker(None)
        worker._sensor_hub = _FakeHub(1, _proximity_snapshot())
        worker._poll_once()
        self.assertEqual(worker._mapper.event_barrier_idx, 2)  # both floor hits applied (one dot: same cell)


class _FakeEstimator:
    def consume_motion_delta(self, consumer):
        return {
            "travel_inches": 12.0,
            "progress_inches": 12.0,
            "heading_delta_deg": 0.0,
            "heading_source": "encoder",
        }


class MappingWorkerOdometryPathGateTest(unittest.TestCase):
    """Direct driving (idle jog) moves the pose but must not paint the traversed path as free
    cells -- only map/explore/scan may change the grid. 2026-09-30 regression: the odometry path
    (apply_odometry_delta_inches) marked free space in every state."""

    def _known_cells_after_drive(self, get_main_state):
        worker = _make_worker(get_main_state)
        worker._motion_estimator = _FakeEstimator()
        worker._apply_motion_estimate()
        return int((worker._mapper.grid != 0).sum()), worker._mapper.pose.x_cm

    def test_path_painted_in_map_explore_scan(self):
        for state in (STATE_MAP_SPACE, STATE_EXPLORE, STATE_SCAN_SPACE):
            cells, _ = self._known_cells_after_drive(lambda s=state: s)
            self.assertGreater(cells, 0, state)

    def test_path_not_painted_when_idle_or_goto_but_pose_still_moves(self):
        for state in (STATE_IDLE, STATE_GOTO):
            cells, x_cm = self._known_cells_after_drive(lambda s=state: s)
            self.assertEqual(cells, 0, state)
            self.assertNotEqual(x_cm, 0.0, state)

    def test_path_painted_when_get_main_state_unset(self):
        cells, _ = self._known_cells_after_drive(None)
        self.assertGreater(cells, 0)


class MappingWorkerDirectFloorWriteGateTest(unittest.TestCase):
    """2026-10-15: the shared roam loop (navigation/runtime.py) calls update_from_floor_sensor
    DIRECTLY every tick, so gating only the background poll still let security/apriltag search --
    and the new halloween mode, which must just roam -- paint floor hits into the grid."""

    def _barriers_after_direct_write(self, state):
        worker = _make_worker(lambda: state)
        worker.update_from_floor_sensor(
            distance_cm=5.0, sensor_forward_cm=0.0, sensor_lateral_cm=0.0, pitch_down_deg=0.0,
            hit_obstacle=True, max_distance_cm=34.0, sensor_name="left",
        )
        return len(worker._mapper.barrier_points_cm)

    def test_direct_write_suppressed_in_roaming_modes_that_must_not_map(self):
        for state in (STATE_HALLOWEEN, STATE_SECURITY, STATE_IDLE):
            self.assertEqual(self._barriers_after_direct_write(state), 0, state)

    def test_direct_write_applied_in_scan(self):
        self.assertEqual(self._barriers_after_direct_write(STATE_SCAN_SPACE), 1)


class MappingWorkerInvalidReadingTest(unittest.TestCase):
    """2026-09-25, operator hardware finding: a communication-error (I2C bus fault) floor reading
    carries no real information about the floor -- it must not burn a permanent occupied mark into
    the persisted map. Confirmed live on robot1: one cell took 226 hits from a known-recurring
    left-sensor I2C fault (errno 121/5) and stayed pinned at the occupied clamp, since the sensor
    never once returned a valid reading there to vote otherwise. This does NOT touch the live
    motion safety gate (drivers/hazard.py/navigation/*), which reads the sensor hub directly and
    stays fail-safe-conservative on an invalid reading -- only what gets written to the map."""

    def test_invalid_reading_does_not_mark_the_map(self):
        worker = _make_worker(lambda: STATE_EXPLORE)
        worker._sensor_hub = _FakeHub(1, {
            "sensors": {
                "left": {"valid": False, "distance_cm": -1.0, "status": -1},
                "right": {"valid": False, "distance_cm": -1.0, "status": -1},
            }
        })
        worker._poll_once()
        self.assertEqual(worker._mapper.barrier_points_cm, [])

    def test_negative_distance_with_valid_flag_does_not_mark_the_map(self):
        # Defensive: a valid=True reading should never carry a negative distance, but if it did,
        # there is still no real floor measurement to record.
        worker = _make_worker(lambda: STATE_EXPLORE)
        worker._sensor_hub = _FakeHub(1, {
            "sensors": {"left": {"valid": True, "distance_cm": -1.0}},
        })
        worker._poll_once()
        self.assertEqual(worker._mapper.barrier_points_cm, [])

    def test_one_invalid_one_valid_only_marks_the_valid_sensor(self):
        worker = _make_worker(lambda: STATE_EXPLORE)
        worker._sensor_hub = _FakeHub(1, {
            "sensors": {
                "left": {"valid": False, "distance_cm": -1.0, "status": -1},
                "right": {"valid": True, "distance_cm": 5.0},
            }
        })
        worker._poll_once()
        self.assertEqual(len(worker._mapper.barrier_points_cm), 1)

    def test_valid_edge_reading_still_marks_the_map(self):
        # A genuinely valid, far reading (a real detected edge) is real evidence and must still
        # be recorded -- this fix is scoped to invalid/communication-error reads only.
        worker = _make_worker(lambda: STATE_EXPLORE)
        worker._sensor_hub = _FakeHub(1, {
            "sensors": {"left": {"valid": True, "distance_cm": 50.0}},
        })
        worker._poll_once()
        self.assertEqual(len(worker._mapper.barrier_points_cm), 1)

    def test_no_return_reading_marks_an_edge(self):
        # A working sensor over a drop-off reads invalid with a range status (no return). That is
        # what the motion gate stops on as a cliff, so the map records it as one.
        worker = _make_worker(lambda: STATE_EXPLORE)
        worker._sensor_hub = _FakeHub(1, {
            "sensors": {"left": {"valid": False, "distance_cm": 23.0, "status": 4}},
        })
        worker._poll_once()
        self.assertEqual(len(worker._mapper.edge_points_cm), 1)


if __name__ == "__main__":
    unittest.main()


class MappingWorkerLocalizedGateTest(unittest.TestCase):
    """REQUIREMENTS LOC-5: nothing is written to the map while the robot is not localized -- 2026-11-09, robot2, an
    explore after a map load drove ~4.5 m toward a far tag from the saved pose and drew a line off the map."""

    def setUp(self):
        self.w = _make_worker(lambda: STATE_EXPLORE)
        self.w._belief.set(POSE_SIGMA_UNKNOWN_CM, POSE_SIGMA_UNKNOWN_DEG)  # as after startup or a map load
        self.mapper = self.w._mapper

    def _known_cells(self):
        return int((self.mapper.grid != 0).sum())

    def test_nothing_written_until_a_fix(self):
        self.assertFalse(self.w.localized)
        before = self._known_cells()
        self.w.apply_odometry_delta_inches(20.0, 0.0)
        self.w.update_from_point_cloud([{"x_cm": 80.0, "y_cm": 0.0}])
        self.w.add_tag_mark(7, 1.0, 2.0, 3.0)
        self.assertEqual(self._known_cells(), before)
        self.assertNotIn(7, self.mapper.tag_marks)
        self.assertFalse(self.w._map_writes_allowed())

    def test_the_pose_still_moves_while_not_localized(self):
        self.w.apply_odometry_delta_inches(10.0, 0.0)
        self.assertAlmostEqual(self.w.pose.x_cm, 25.4, places=1)

    def test_writes_resume_after_a_tag_fix(self):
        self.w.set_pose(0.0, 0.0, 0.0)
        self.assertTrue(self.w.localized)
        self.w.add_tag_mark(7, 1.0, 2.0, 3.0)
        self.assertIn(7, self.mapper.tag_marks)
        before = self._known_cells()
        self.w.apply_odometry_delta_inches(20.0, 0.0)
        self.assertGreater(self._known_cells(), before)

    def test_a_map_load_makes_it_unlocalized_again(self):
        self.w._belief.set(POSE_FIX_TAG_SIGMA_CM, POSE_FIX_TAG_SIGMA_DEG)
        self.assertTrue(self.w.localized)
        self.w._belief.set(POSE_SIGMA_UNKNOWN_CM, POSE_SIGMA_UNKNOWN_DEG)  # what load() sets
        self.assertFalse(self.w.localized)

