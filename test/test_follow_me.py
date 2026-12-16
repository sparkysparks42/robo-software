# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""behaviors/follow_me.py (`robo follow-me`, `robo come-here`) and the shared steering in
behaviors/person_chase.py, operator-requested 2026-10-27.

Follow steers after the person on every new detector frame, holds FOLLOW_DISTANCE_CM back, and
searches (stop-and-look spins, one full turn at most) when it loses them; come-here stops at
COME_ARRIVE_CM, says so and goes idle. Motors, servo, 8x8 hold, search spin, speech and clock are
patched.
"""

import math
import unittest
from unittest.mock import MagicMock, patch

from behaviors import follow_me, person_chase
from config import (
    CAMERA_CAPTURE_SIZE,
    CAMERA_CX,
    CAMERA_FX,
    COME_ARRIVE_CM,
    COME_TIMEOUT_SEC,
    FOLLOW_AVOID_SPEED,
    FOLLOW_DISTANCE_CM,
    FOLLOW_FULL_SPEED_RANGE_CM,
    FOLLOW_LOST_SEC,
    FOLLOW_MAX_SPEED,
    FOLLOW_MIN_DRIVE_SPEED,
    FOLLOW_RESUME_CM,
    FOLLOW_SEARCH_DWELL_SEC,
    FOLLOW_SEARCH_MAX_DEG,
    FOLLOW_SEARCH_STEP_DEG,
    FOLLOW_SPIN_ENTER_DEG,
    FOLLOW_SPIN_EXIT_DEG,
    FOLLOW_STALL_MIN_IN,
    FOLLOW_STALL_SEC,
    FOLLOW_UNRANGED_SPEED,
    OWW_COMMAND_STOP,
    PERSON_APPEARANCE_MATCH_MAX,
    PERSON_LOCK_GATE_DEG,
    PERSON_LOCK_REACQUIRE_SEC,
    STATE_FOLLOW_ME,
    STATE_IDLE,
)

_H = CAMERA_CAPTURE_SIZE[1]


def _person(center_x=CAMERA_CX, score=0.9):
    return {"label": "person", "score": score, "box": [center_x - 40, _H * 0.4, center_x + 40, _H - 1]}


def _at(bearing_deg, score=0.7, sig=None, range_cm=None):
    """A person detection at a camera bearing (+ = right); `sig` a fake fingerprint, `range_cm` read back by
    LockTest.range_fn."""
    cx = CAMERA_CX + CAMERA_FX * math.tan(math.radians(bearing_deg))
    d = {"label": "person", "score": score, "box": [cx - 40, _H * 0.4, cx + 40, _H - 1], "range": range_cm}
    if sig is not None:
        d["sig"] = sig
    return d


# Fake fingerprints (vision/appearance.py layout): A and B are far apart, A2 is A with a little noise.
_A = ([1.0] + [0.0] * 15 + [1.0] + [0.0] * 7) * 3
_B = ([0.0] * 15 + [1.0] + [0.0] * 7 + [1.0]) * 3
_A2 = ([0.9, 0.1] + [0.0] * 14 + [1.0] + [0.0] * 7) * 3


class LockTest(unittest.TestCase):
    def setUp(self):
        self.lock = person_chase.new_lock()
        self.now = 100.0
        self.heading = 0.0

    @staticmethod
    def range_fn(box):
        return None

    def select(self, people, dt=0.12):
        self.now += dt
        by_box = {tuple(p["box"]): p.get("range") for p in people}
        return person_chase.select_person(
            self.lock, people, heading_deg=self.heading, range_fn=lambda box: by_box[tuple(box)], now=self.now
        )

    def test_acquires_the_highest_score_then_ignores_a_higher_scoring_stranger(self):
        target, _ = self.select([_at(0.0, score=0.66), _at(-25.0, score=0.58)])
        self.assertAlmostEqual(target["bearing_deg"], 0.0, places=3)
        target, why = self.select([_at(2.0, score=0.58), _at(-25.0, score=0.9)])
        self.assertAlmostEqual(target["bearing_deg"], 2.0, places=3)
        self.assertEqual(why, "locked")

    def test_a_frame_with_only_the_stranger_gives_no_target(self):
        self.select([_at(0.0)])
        target, why = self.select([_at(PERSON_LOCK_GATE_DEG + 10.0, score=0.9)])
        self.assertIsNone(target)
        self.assertIn("lock gate", why)

    def test_the_robots_own_turn_does_not_move_the_lock(self):
        self.select([_at(15.0)])  # locked 15 deg right
        self.heading = -15.0  # the robot turned 15 deg CW to face them (math convention: CW lowers heading)
        # They are now dead ahead; a stranger stands where they used to be in the image.
        target, _ = self.select([_at(15.0, score=0.9), _at(0.0, score=0.58)])
        self.assertAlmostEqual(target["bearing_deg"], 0.0, places=3)

    def test_two_in_the_gate_the_better_appearance_wins(self):
        self.select([_at(0.0, sig=_A)])
        target, why = self.select([_at(-3.0, score=0.9, sig=_B), _at(3.0, score=0.58, sig=_A2)])
        self.assertAlmostEqual(target["bearing_deg"], 3.0, places=3)
        self.assertIn("closest of 2", why)

    def test_lost_person_is_re_found_by_appearance_only(self):
        self.select([_at(0.0, sig=_A)])
        target, why = self.select([_at(30.0, score=0.9, sig=_B)], dt=FOLLOW_LOST_SEC + 1.0)
        self.assertIsNone(target)  # someone else: keep looking
        self.assertIn("waiting for the lost person", why)
        target, why = self.select([_at(30.0, score=0.9, sig=_B), _at(-20.0, score=0.58, sig=_A2)])
        self.assertAlmostEqual(target["bearing_deg"], -20.0, places=3)
        self.assertIn("re-found by appearance", why)

    def test_after_the_reacquire_window_the_highest_score_again(self):
        self.select([_at(0.0, sig=_A)])
        target, why = self.select([_at(30.0, score=0.9, sig=_B)], dt=PERSON_LOCK_REACQUIRE_SEC + 0.5)
        self.assertAlmostEqual(target["bearing_deg"], 30.0, places=3)
        self.assertIn("highest score", why)
        self.assertEqual(self.lock["sig"], _B)  # the new person's fingerprint, not a blend

    def test_no_fingerprint_falls_back_to_the_highest_score_after_a_loss(self):
        self.select([_at(0.0)])
        target, _ = self.select([_at(30.0, score=0.9)], dt=FOLLOW_LOST_SEC + 1.0)
        self.assertAlmostEqual(target["bearing_deg"], 30.0, places=3)

    def test_fingerprint_blends_only_toward_a_close_lone_match(self):
        self.select([_at(0.0, sig=_A)])
        self.select([_at(1.0, sig=_A2)])
        self.assertNotEqual(self.lock["sig"], _A)
        moved = list(self.lock["sig"])
        self.select([_at(2.0, sig=_B)])  # in the gate, but nothing like them: tracked, not learned
        self.assertEqual(self.lock["sig"], moved)

    def test_a_one_frame_range_jump_barely_moves_the_lock(self):
        self.select([_at(0.0, range_cm=180.0)])
        self.select([_at(0.0, range_cm=416.0)])
        self.assertLess(self.lock["range_cm"], 200.0)
        for _ in range(30):
            self.select([_at(0.0, range_cm=416.0)])  # really that far: walked off at the rate cap
        self.assertAlmostEqual(self.lock["range_cm"], 416.0, delta=1.0)

    def test_match_threshold_is_between_the_fake_fingerprints(self):
        from vision import appearance

        self.assertLess(appearance.distance(_A, _A2), PERSON_APPEARANCE_MATCH_MAX)
        self.assertGreater(appearance.distance(_A, _B), PERSON_APPEARANCE_MATCH_MAX)


def _hit(x, y):
    return (x, y, 20.0, 3, 0)


class ObstaclePlanTest(unittest.TestCase):
    """2026-10-28: a hallway wall ~1 in off the right side held follow-me still with the operator 2-3 m away."""

    def test_wall_beside_the_robot_is_driven_past_not_stopped_for(self):
        action, side, _ = person_chase.obstacle_plan([_hit(40.0, -14.0), _hit(42.0, -16.0)], 250.0)
        self.assertEqual((action, side), ("pass", -1))  # wall on the right: free side left

    def test_something_in_the_path_with_the_left_free_is_arced_round(self):
        action, side, _ = person_chase.obstacle_plan([_hit(40.0, -5.0), _hit(41.0, -12.0)], 250.0)
        self.assertEqual((action, side), ("arc", -1))
        action, side, _ = person_chase.obstacle_plan([_hit(22.0, 4.0), _hit(23.0, 12.0)], 250.0)
        self.assertEqual((action, side), ("spin", 1))  # too close to arc; left taken: turn right

    def test_both_sides_or_maybe_the_person_holds(self):
        self.assertEqual(person_chase.obstacle_plan([_hit(40.0, -3.0), _hit(40.0, 3.0)], 250.0)[0], "hold")
        self.assertEqual(person_chase.obstacle_plan([_hit(40.0, -3.0), _hit(40.0, -6.0)], 60.0)[0], "hold")
        self.assertEqual(person_chase.obstacle_plan([_hit(40.0, -3.0), _hit(40.0, -6.0)], None)[0], "hold")

    def test_a_hallway_is_clear(self):
        self.assertEqual(person_chase.obstacle_plan([_hit(40.0, -15.0), _hit(40.0, 15.0)], 250.0)[0], "clear")

    def test_avoid_commands(self):
        (left, right), _ = person_chase.avoid_command("arc", -1, 0.0, 1.0, False)
        self.assertLess(left, right)  # arcing left: right track outer
        self.assertGreater(left, 0.0)
        (left, right), spinning = person_chase.avoid_command("spin", 1, 0.0, 1.0, False)
        self.assertTrue(spinning)
        self.assertGreater(left, 0.0)
        self.assertLess(right, 0.0)
        (left, right), _ = person_chase.avoid_command("pass", -1, 0.0, 1.0, False)
        self.assertEqual((left, right), (FOLLOW_AVOID_SPEED, FOLLOW_AVOID_SPEED))  # straight on, slower
        (left, right), _ = person_chase.avoid_command("pass", -1, 12.0, 1.0, False)
        self.assertEqual(left, right)  # person to the right, wall on the right: not turning into it
        (left, right), _ = person_chase.avoid_command("pass", -1, -12.0, 1.0, False)
        self.assertLess(left, right)  # person to the left: free to turn that way


class ForwardSpeedTest(unittest.TestCase):
    def test_stops_inside_the_distance_and_ramps_to_full(self):
        stop = FOLLOW_DISTANCE_CM
        self.assertEqual(person_chase.forward_speed(stop, stop_cm=stop, holding=False), 0.0)
        just_out = person_chase.forward_speed(stop + 1, stop_cm=stop, holding=False)
        self.assertAlmostEqual(just_out, FOLLOW_MIN_DRIVE_SPEED, places=1)
        full = person_chase.forward_speed(FOLLOW_FULL_SPEED_RANGE_CM + 50, stop_cm=stop, holding=False)
        self.assertEqual(full, FOLLOW_MAX_SPEED)

    def test_holding_waits_for_the_resume_distance(self):
        mid = (FOLLOW_DISTANCE_CM + FOLLOW_RESUME_CM) / 2
        kw = {"stop_cm": FOLLOW_DISTANCE_CM, "resume_cm": FOLLOW_RESUME_CM}
        self.assertEqual(person_chase.forward_speed(mid, holding=True, **kw), 0.0)
        self.assertGreater(person_chase.forward_speed(mid, holding=False, **kw), 0.0)
        self.assertGreater(person_chase.forward_speed(FOLLOW_RESUME_CM + 1, holding=True, **kw), 0.0)

    def test_unknown_range_is_cautious_and_max_speed_caps_everything(self):
        self.assertEqual(person_chase.forward_speed(None, stop_cm=100, holding=False), FOLLOW_UNRANGED_SPEED)
        self.assertEqual(person_chase.forward_speed(500, stop_cm=100, holding=False, max_speed=0.5), 0.5)
        self.assertEqual(person_chase.forward_speed(None, stop_cm=100, holding=False, max_speed=0.5), 0.5)


class SteerCommandTest(unittest.TestCase):
    def test_straight_ahead_drives_both_tracks_equally(self):
        self.assertEqual(person_chase.steer_command(0.0, 0.8, False), ((0.8, 0.8), False))

    def test_small_bearing_slows_the_inside_track(self):
        (left, right), spinning = person_chase.steer_command(8.0, 1.0, False)  # + = right
        self.assertFalse(spinning)
        self.assertEqual(left, 1.0)
        self.assertLess(right, left)
        self.assertGreater(right, 0.0)
        (left, right), _ = person_chase.steer_command(-8.0, 1.0, False)
        self.assertLess(left, right)

    def test_large_bearing_spins_in_place_until_inside_the_exit_angle(self):
        (left, right), spinning = person_chase.steer_command(FOLLOW_SPIN_ENTER_DEG + 1, 1.0, False)
        self.assertTrue(spinning)
        self.assertGreater(left, 0.0)
        self.assertLess(right, 0.0)
        between = (FOLLOW_SPIN_ENTER_DEG + FOLLOW_SPIN_EXIT_DEG) / 2
        self.assertTrue(person_chase.steer_command(between, 1.0, True)[1])  # keeps spinning
        self.assertFalse(person_chase.steer_command(between, 1.0, False)[1])  # but would not start
        self.assertFalse(person_chase.steer_command(FOLLOW_SPIN_EXIT_DEG - 1, 1.0, True)[1])

    def test_stopped_and_facing_them_sends_nothing(self):
        self.assertEqual(person_chase.steer_command(2.0, 0.0, False), ((0.0, 0.0), False))

    def test_never_reverses_while_driving(self):
        for bearing in (-17.0, -5.0, 0.0, 5.0, 17.0):
            (left, right), spinning = person_chase.steer_command(bearing, 0.6, False)
            self.assertFalse(spinning)
            self.assertGreaterEqual(min(left, right), 0.0)


class PickTargetTest(unittest.TestCase):
    def test_highest_score_wins_whether_or_not_tracking(self):
        small_centre = {"box": [300, 300, 340, 400], "score": 0.74}
        big_right = {"box": [450, 100, 550, 470], "score": 0.66}
        bearing = person_chase.person_bearing_deg(big_right["box"])
        for tracking in (False, True):
            self.assertIs(person_chase.pick_target([big_right, small_centre], bearing, tracking=tracking), small_centre)

    def test_on_a_tied_score_largest_first_then_the_one_nearest_the_last_bearing(self):
        small_centre = {"box": [300, 300, 340, 400], "score": 0.66}
        big_right = {"box": [450, 100, 550, 470], "score": 0.66}
        self.assertIs(person_chase.pick_target([small_centre, big_right], 0.0, tracking=False), big_right)
        bearing = person_chase.person_bearing_deg(small_centre["box"])
        self.assertIs(person_chase.pick_target([small_centre, big_right], bearing, tracking=True), small_centre)


class StalledTest(unittest.TestCase):
    def test_forward_demand_without_travel_is_a_stall(self):
        hub = MagicMock()
        hub.latest_encoder.return_value = {"left_inches": 10.0, "right_inches": 10.0}
        state = {"stall_ref": None}
        self.assertFalse(person_chase.stalled(state, hub, 0.0, driving_forward=True))
        self.assertFalse(person_chase.stalled(state, hub, FOLLOW_STALL_SEC / 2, driving_forward=True))
        self.assertTrue(person_chase.stalled(state, hub, FOLLOW_STALL_SEC + 0.1, driving_forward=True))

    def test_travel_or_a_non_forward_tick_resets_the_window(self):
        hub = MagicMock()
        hub.latest_encoder.return_value = {"left_inches": 0.0, "right_inches": 0.0}
        state = {"stall_ref": None}
        person_chase.stalled(state, hub, 0.0, driving_forward=True)
        hub.latest_encoder.return_value = {"left_inches": FOLLOW_STALL_MIN_IN, "right_inches": FOLLOW_STALL_MIN_IN}
        self.assertFalse(person_chase.stalled(state, hub, FOLLOW_STALL_SEC + 0.1, driving_forward=True))
        self.assertFalse(person_chase.stalled(state, hub, 2 * FOLLOW_STALL_SEC, driving_forward=False))
        self.assertIsNone(state["stall_ref"])


class _Vision:
    def __init__(self):
        self.detections = []
        self.clues = []
        self.meta_ts = None

    def set_mode(self, mode):
        pass

    def latest_detections(self):
        return list(self.detections)

    def latest_person_clues(self):
        return list(self.clues)

    def latest_detections_age_sec(self):
        return 0.05

    def latest_meta_ts(self):
        return self.meta_ts


class FollowMeModeTest(unittest.TestCase):
    def setUp(self):
        self.now = 1000.0
        self.vision = _Vision()
        self.mocks = {}
        for name in ("navigation", "servo", "sleep", "_close_ahead", "_turn_toward", "speak_status", "stalled"):
            patcher = patch(f"behaviors.follow_me.{name}")
            self.mocks[name] = patcher.start()
            self.addCleanup(patcher.stop)
        for name, value in (("monotonic", lambda: self.now), ("require_mode_hardware", lambda *a, **k: True)):
            patcher = patch(f"behaviors.follow_me.{name}", side_effect=value)
            patcher.start()
            self.addCleanup(patcher.stop)
        self.close = False
        self.mocks["_close_ahead"].side_effect = lambda hub: (self.close, {"min_x_cm": 40.0})
        self.mocks["stalled"].return_value = False
        self.range_cm = 200.0
        patcher = patch("behaviors.person_chase.person_range_now", side_effect=lambda *a: self.range_cm)
        patcher.start()
        self.addCleanup(patcher.stop)
        # The shared drive decision speaks through person_chase; one mock for both modules' speech.
        patcher = patch("behaviors.person_chase.speak_status", new=self.mocks["speak_status"])
        patcher.start()
        self.addCleanup(patcher.stop)
        self.state = follow_me.new_follow_state(follow_me.FOLLOW_KIND_FOLLOW)

    def tick(self, people=False, command=0, frame_ts=None, clues=()):
        if people is True:
            people = [_person()]
        self.vision.detections = list(people or [])
        self.vision.clues = list(clues)
        self.vision.meta_ts = self.now if frame_ts is None else frame_ts
        hub = MagicMock()
        hub.latest_imu.return_value = None  # no IMU: the facing is the search turns commanded
        hub.latest_battery.return_value = None  # no battery reading: a stall says "I am stuck"
        return follow_me.run_follow_me_mode(
            picam=None, sensorHub=hub, mapper=MagicMock(), imuReader=None, encoderTracker=None,
            servokit=None, verbalCommand=command, follow_state=self.state, vision_proxy=self.vision,
        )

    def steer(self):
        call = self.mocks["navigation"].steerDrive.call_args
        return None if call is None else (call.args[0], call.args[1])

    def test_a_wall_beside_it_does_not_stop_the_follow(self):
        self.close = True
        self.mocks["_close_ahead"].side_effect = lambda hub: (
            self.close, {"min_x_cm": 40.0, "hits": [_hit(40.0, -14.0), _hit(41.0, -15.0)]})
        self.range_cm = 250.0
        self.tick(people=True)
        left, right = self.steer()
        self.assertGreater(left, 0.0)
        self.assertAlmostEqual(left, right)  # driving on straight past the wall on the right
        self.mocks["speak_status"].assert_not_called()

    def test_blocked_on_both_sides_holds_and_says_so_once(self):
        self.mocks["_close_ahead"].side_effect = lambda hub: (
            True, {"min_x_cm": 40.0, "hits": [_hit(40.0, -3.0), _hit(40.0, 3.0)]})
        self.range_cm = 250.0
        self.tick(people=True)
        self.now += 0.15
        self.tick(people=True)
        self.mocks["navigation"].steerDrive.assert_not_called()
        self.mocks["speak_status"].assert_called_once_with("Something is in my way")

    def test_a_higher_scoring_stranger_does_not_steal_the_follow(self):
        self.tick(people=[_at(0.0, score=0.66)])  # found
        self.now += 0.15
        self.tick(people=[_at(1.0, score=0.58), _at(-26.0, score=0.9)])
        self.assertAlmostEqual(self.state["bearing_deg"], 1.0, places=3)
        left, right = self.steer()
        self.assertGreater(left, 0.0)
        self.assertGreater(right, 0.0)  # still driving at them, not spinning left after the stranger

    def test_drives_after_a_person_ahead_with_a_deadman(self):
        self.assertEqual(self.tick(people=True), STATE_FOLLOW_ME)  # found
        self.now += 0.05
        self.tick(people=True)
        left, right = self.steer()
        self.assertGreater(left, FOLLOW_MIN_DRIVE_SPEED)
        self.assertAlmostEqual(left, right)
        self.assertIn("ttl_sec", self.mocks["navigation"].steerDrive.call_args.kwargs)
        self.mocks["_turn_toward"].assert_not_called()

    def test_holds_at_the_follow_distance_and_at_the_8x8(self):
        self.tick(people=True)
        self.now += 0.05
        self.tick(people=True)
        self.mocks["navigation"].steerDrive.reset_mock()
        self.range_cm = FOLLOW_DISTANCE_CM - 5
        self.now += 0.05
        self.tick(people=True)
        self.assertTrue(self.state["drive"]["holding"])
        self.mocks["navigation"].allStop.assert_called()
        self.mocks["navigation"].steerDrive.assert_not_called()
        self.range_cm = 300.0
        self.close = True  # something right in front, whatever the camera range says
        self.now += 0.05
        self.tick(people=True)
        self.mocks["navigation"].steerDrive.assert_not_called()

    def test_searches_with_bounded_stop_and_look_spins_then_gives_up(self):
        turns = 0
        for _ in range(100):
            self.now += FOLLOW_SEARCH_DWELL_SEC + 0.01
            if self.tick() == STATE_IDLE:
                break
            turns = self.mocks["_turn_toward"].call_count
        self.assertEqual(turns, int(FOLLOW_SEARCH_MAX_DEG / FOLLOW_SEARCH_STEP_DEG))
        self.mocks["speak_status"].assert_called_with("I lost you")
        self.mocks["navigation"].steerDrive.assert_not_called()

    def test_losing_the_person_stops_then_searches_toward_where_they_went(self):
        self.tick(people=[_person(center_x=CAMERA_CX - 100)])  # left
        self.now += FOLLOW_LOST_SEC + 0.1
        self.tick()
        self.assertEqual(self.state["phase"], "search")
        self.mocks["navigation"].allStop.assert_called()
        self.now += FOLLOW_SEARCH_DWELL_SEC + 0.01
        self.tick()
        self.assertLess(self.mocks["_turn_toward"].call_args.args[0], 0.0)  # - = CCW = left

    def test_only_a_frame_after_the_search_spin_counts(self):
        self.tick()  # first look
        self.now += FOLLOW_SEARCH_DWELL_SEC + 0.01
        self.tick()  # nobody: spins
        self.mocks["_turn_toward"].assert_called_once()
        settled = self.state["settled_ts"]
        self.tick(people=True, frame_ts=settled - 0.1)  # captured mid-spin
        self.assertEqual(self.state["phase"], "search")

    def test_stall_gives_up(self):
        self.tick(people=True)
        self.mocks["stalled"].return_value = True
        self.now += 0.05
        self.assertEqual(self.tick(people=True), STATE_IDLE)
        self.mocks["speak_status"].assert_called_with("I am stuck")

    def test_stop_exits(self):
        self.tick(people=True)
        self.assertEqual(self.tick(people=True, command=OWW_COMMAND_STOP), STATE_IDLE)
        self.mocks["navigation"].allStop.assert_called()

    def test_come_here_arrives_and_goes_idle(self):
        self.state = follow_me.new_follow_state(follow_me.FOLLOW_KIND_COME)
        self.tick(people=True)
        self.now += 0.05
        self.assertEqual(self.tick(people=True), STATE_FOLLOW_ME)
        self.range_cm = COME_ARRIVE_CM - 5
        self.now += 0.05
        self.assertEqual(self.tick(people=True), STATE_IDLE)
        self.mocks["speak_status"].assert_called_with("Here I am")

    def test_come_here_says_so_when_nobody_is_found_and_has_a_timeout(self):
        self.state = follow_me.new_follow_state(follow_me.FOLLOW_KIND_COME)
        for _ in range(100):
            self.now += FOLLOW_SEARCH_DWELL_SEC + 0.01
            if self.tick() == STATE_IDLE:
                break
        self.mocks["speak_status"].assert_called_with("I can't see anyone")
        self.state = follow_me.new_follow_state(follow_me.FOLLOW_KIND_COME)
        self.tick(people=True)
        self.now += COME_TIMEOUT_SEC + 1
        self.assertEqual(self.tick(people=True), STATE_IDLE)


if __name__ == "__main__":
    unittest.main()
