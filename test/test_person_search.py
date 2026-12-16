# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""behaviors/person_search.py: finding a lost person from clues (operator, 2026-10-28), and follow-me's search
phase driving it."""

import math
import unittest
from unittest.mock import MagicMock, patch

from behaviors import follow_me, person_chase, person_search
from config import (
    CAMERA_CAPTURE_SIZE,
    CAMERA_CX,
    CAMERA_FX,
    FOLLOW_LOST_SEC,
    FOLLOW_SEARCH_DWELL_SEC,
    FOLLOW_SEARCH_STEP_DEG,
    PERSON_APPEARANCE_LONE_MAX,
    PERSON_APPEARANCE_MATCH_MAX,
    PERSON_SEARCH_CLUE_DWELL_SEC,
    PERSON_SEARCH_CONFIRM_HITS,
    PERSON_SEARCH_MAX_SEC,
    PERSON_SEARCH_MIN_EVIDENCE,
    STATE_FOLLOW_ME,
    STATE_IDLE,
)

_H = CAMERA_CAPTURE_SIZE[1]


def _at(bearing_deg, score=0.7):
    cx = CAMERA_CX + CAMERA_FX * math.tan(math.radians(bearing_deg))
    return {"label": "person", "score": score, "box": [cx - 40, _H * 0.4, cx + 40, _H - 1]}


def _none(_d):
    return None


class EvidenceTest(unittest.TestCase):
    def test_strongest_clue_wins_and_a_checked_direction_is_damped(self):
        s = person_search.new_search(person_chase.new_lock(), 0.0)
        person_search.add_clue(s, 60.0, 0.5, 0.0, "weak")
        person_search.add_clue(s, -90.0, 0.8, 0.0, "turn")
        kind, room, _ = person_search.next_look(s, 0.0, 0.1)
        self.assertEqual((kind, room), ("clue", -90.0))
        person_search.mark_checked(s, -90.0, 1.0)  # looked: nobody
        kind, room, _ = person_search.next_look(s, -90.0, 1.1)
        self.assertEqual((kind, room), ("clue", 60.0))

    def test_a_clue_newer_than_the_look_counts_in_full(self):
        s = person_search.new_search(person_chase.new_lock(), 0.0)
        person_search.mark_checked(s, 30.0, 1.0)
        person_search.add_clue(s, 30.0, 0.5, 2.0, "weak")
        self.assertAlmostEqual(person_search.evidence(s, 30.0, 2.0), 0.5, places=3)

    def test_clues_fade_then_it_sweeps_the_way_they_went(self):
        lock = person_chase.new_lock()
        lock.update(ts=0.0, room_deg=20.0, rate_dps=-30.0)  # walking off to the left
        s = person_search.new_search(lock, 0.5)
        self.assertEqual(s["sweep_dir"], -1.0)
        kind, room, note = person_search.next_look(s, 0.0, 0.6)
        self.assertEqual(kind, "clue")
        self.assertIn("last seen", note)
        kind, room, _ = person_search.next_look(s, 0.0, 40.0)  # every clue has faded
        self.assertEqual((kind, room), ("sweep", -FOLLOW_SEARCH_STEP_DEG))

    def test_gives_up_after_the_time_cap(self):
        s = person_search.new_search(person_chase.new_lock(), 0.0)
        person_search.add_clue(s, 10.0, 5.0, PERSON_SEARCH_MAX_SEC, "weak")
        self.assertIsNone(person_search.next_look(s, 0.0, PERSON_SEARCH_MAX_SEC + 0.1))

    def test_someone_clearly_else_is_not_a_clue(self):
        s = person_search.new_search(person_chase.new_lock(), 0.0)
        person_search.note_frame(s, people=[_at(10.0)], clues=[_at(-10.0, 0.4)], heading_deg=0.0, now=1.0,
                                 settled=True, lock_sig_distance=lambda d: PERSON_APPEARANCE_LONE_MAX + 0.1)
        self.assertEqual(s["clues"], [])

    def test_room_bearing_takes_out_the_robot_heading(self):
        s = person_search.new_search(person_chase.new_lock(), 0.0)
        # Robot turned 30 deg CW (heading -30): a clue 10 deg right in the image is 40 deg right in the room.
        person_search.note_frame(s, people=[], clues=[_at(10.0, 0.4)], heading_deg=-30.0, now=1.0, settled=True,
                                 lock_sig_distance=_none)
        self.assertAlmostEqual(s["clues"][0][0], 40.0, places=3)

    def test_weak_hits_confirm_only_in_one_spot_within_one_look(self):
        s = person_search.new_search(person_chase.new_lock(), 0.0)
        for i in range(PERSON_SEARCH_CONFIRM_HITS - 1):
            person_search.note_frame(s, people=[], clues=[_at(5.0, 0.4)], heading_deg=0.0, now=1.0 + i,
                                     settled=True, lock_sig_distance=_none)
        self.assertIsNone(person_search.confirmed(s))
        person_search.note_frame(s, people=[], clues=[_at(-25.0, 0.4)], heading_deg=0.0, now=5.0, settled=True,
                                 lock_sig_distance=_none)
        self.assertIsNone(person_search.confirmed(s))  # elsewhere: the latest spot has one hit
        person_search.note_frame(s, people=[], clues=[_at(5.5, 0.4)], heading_deg=0.0, now=6.0, settled=True,
                                 lock_sig_distance=_none)
        self.assertIsNotNone(person_search.confirmed(s))
        person_search.start_look(s)
        self.assertIsNone(person_search.confirmed(s))

    def test_wrap(self):
        self.assertEqual(person_search.wrap_deg(190.0), -170.0)
        self.assertEqual(person_search.wrap_deg(-180.0), 180.0)


class LoneReacquireTest(unittest.TestCase):
    def test_a_lone_near_miss_is_taken_but_not_with_company(self):
        lock = person_chase.new_lock()
        lock.update(ts=0.0, sig=[0.0])
        near_miss = (PERSON_APPEARANCE_MATCH_MAX + PERSON_APPEARANCE_LONE_MAX) / 2  # the operator's 0.41-0.43
        with patch.object(person_chase, "_appearance_distance", return_value=near_miss):
            target, why = person_chase.select_person(lock, [_at(0.0, 0.66), _at(30.0, 0.66)], heading_deg=0.0,
                                                     range_fn=None, now=FOLLOW_LOST_SEC + 1.0)
            self.assertIsNone(target)
            target, why = person_chase.select_person(lock, [_at(0.0, 0.66)], heading_deg=0.0, range_fn=None,
                                                     now=FOLLOW_LOST_SEC + 1.2)
        self.assertIsNotNone(target)
        self.assertIn("alone in view", why)


class _Vision:
    def __init__(self):
        self.detections, self.clues, self.meta_ts = [], [], None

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


class FollowMeSearchTest(unittest.TestCase):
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
        self.mocks["_close_ahead"].return_value = (False, {})
        self.mocks["stalled"].return_value = False
        patcher = patch("behaviors.person_chase.person_range_now", return_value=200.0)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.state = follow_me.new_follow_state(follow_me.FOLLOW_KIND_FOLLOW)

    def tick(self, people=(), clues=(), frame_ts=None):
        self.vision.detections, self.vision.clues = list(people), list(clues)
        self.vision.meta_ts = self.now if frame_ts is None else frame_ts
        hub = MagicMock()
        hub.latest_imu.return_value = None  # facing = the search turns commanded
        return follow_me.run_follow_me_mode(
            picam=None, sensorHub=hub, mapper=MagicMock(), imuReader=None, encoderTracker=None,
            servokit=None, verbalCommand=0, follow_state=self.state, vision_proxy=self.vision,
        )

    def turns(self):
        return [c.args[0] for c in self.mocks["_turn_toward"].call_args_list]

    def test_a_weak_sighting_off_to_the_side_is_where_it_looks_next(self):
        self.tick()  # first look, nobody
        self.now += 0.2
        self.tick(clues=[_at(-24.0, 0.42)])  # a grey "?" box on the left
        self.now += FOLLOW_SEARCH_DWELL_SEC
        self.tick()
        self.assertAlmostEqual(self.turns()[-1], -24.0, places=1)
        self.assertEqual(self.state["look_kind"], "clue")

    def test_a_weak_sighting_that_keeps_showing_up_is_followed(self):
        self.tick()
        for _ in range(PERSON_SEARCH_CONFIRM_HITS):
            self.now += 0.12
            result = self.tick(clues=[_at(3.0, 0.42)])
        self.assertEqual(result, STATE_FOLLOW_ME)
        self.assertEqual(self.state["phase"], "track")
        self.assertAlmostEqual(self.state["bearing_deg"], 3.0, places=1)

    def test_a_person_in_a_mid_turn_frame_becomes_the_next_look(self):
        def turn(*_a, **_k):
            self.now += 0.5  # a search turn takes time

        self.mocks["_turn_toward"].side_effect = turn
        self.tick()
        self.now += FOLLOW_SEARCH_DWELL_SEC + 0.01
        look_end = self.now
        self.tick()  # nobody: one sweep step
        self.assertEqual(len(self.turns()), 1)
        facing = self.turns()[0]
        # Taken just as the turn began (the camera still near the old facing, 0): someone 20 deg left of it,
        # outside the new view.
        self.tick(people=[_at(-20.0)], frame_ts=look_end + 0.01)
        self.assertEqual(self.state["phase"], "search")  # never acted on directly
        self.now += FOLLOW_SEARCH_DWELL_SEC + 0.01
        self.tick()
        self.assertAlmostEqual(facing + self.turns()[-1], -20.0, delta=1.5)

    def test_losing_them_looks_where_they_were_heading_first(self):
        self.tick(people=[_at(0.0)])
        for b in (-5.0, -10.0, -15.0, -20.0):  # walking off to the left
            self.now += 0.15
            self.tick(people=[_at(b)])
        self.now += FOLLOW_LOST_SEC + 0.1
        self.tick()
        self.now += FOLLOW_SEARCH_DWELL_SEC + 0.01
        self.tick()
        self.assertLess(self.turns()[-1], -20.0)  # past the last sighting, the way they went

    def test_gives_up_when_nothing_turns_up(self):
        for _ in range(200):
            self.now += max(FOLLOW_SEARCH_DWELL_SEC, PERSON_SEARCH_CLUE_DWELL_SEC) + 0.01
            if self.tick() == STATE_IDLE:
                break
        else:
            self.fail("never gave up")
        self.mocks["speak_status"].assert_called_with("I lost you")

    def test_min_evidence_is_below_one_weak_clue(self):
        # One fresh grey box must be enough to go and look (else weak clues would never be followed up).
        from config import PERSON_SEARCH_WEAK_WEIGHT

        self.assertLess(PERSON_SEARCH_MIN_EVIDENCE, PERSON_SEARCH_WEAK_WEIGHT)


if __name__ == "__main__":
    unittest.main()
