# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""behaviors/halloween.py (`robo halloween`), operator-specified 2026-10-15, chase added 2026-10-21.

Roams from the start; a sighting plays the scary clip and starts the ghost loop; the robot steers after
the person continuously (behaviors/person_chase.py, same as follow-me: spins in place toward an
off-centre one, drives at a centred one) and holds once the 8x8 sees them close; a
person reappearing after a gap re-announces at most once per cooldown; the ghost loop keeps playing
while it drives and stops only when it parks, after HALLOWEEN_PARK_AFTER_SEC with nobody seen; the
next sighting unparks; STOP exits. The head stays at its home tilt. The patrol (scan's patrol_tick), the
route driver for the blind chase, motors, servo, 8x8 hold check, audio and clock are all patched;
"roam" counts the driving either of them does.
"""

import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from behaviors import halloween
from config import (
    CAM_HOME_TILT_DEG,
    CAMERA_CAPTURE_SIZE,
    CAMERA_CX,
    FOLLOW_LOST_SEC,
    HALLOWEEN_ANNOUNCE_CLIP,
    HALLOWEEN_ANNOUNCE_CLIPS,
    HALLOWEEN_ANNOUNCE_COOLDOWN_SEC,
    HALLOWEEN_CHASE_MEMORY_SEC,
    HALLOWEEN_OBSTACLE_STOP_DISTANCE_CM,
    HALLOWEEN_OVERHANG_MAX_TURNS,
    HALLOWEEN_PARK_AFTER_SEC,
    HALLOWEEN_REAPPEAR_GAP_SEC,
    OWW_COMMAND_STOP,
    SERVO_TILT,
    STATE_HALLOWEEN,
    STATE_IDLE,
)

_H = CAMERA_CAPTURE_SIZE[1]


def _person(center_x=CAMERA_CX, height_frac=0.4, score=0.9):
    half_w, h = 40, height_frac * _H
    return {"label": "person", "score": score, "box": [center_x - half_w, _H - h, center_x + half_w, _H - 1]}


_PERSON = _person()


class _Vision:
    def __init__(self):
        self.detections = []
        self.age = 0.1
        self.mode = None
        self.meta_ts = None

    def set_mode(self, mode):
        self.mode = mode

    def latest_detections(self):
        return list(self.detections)

    def latest_detections_age_sec(self):
        return self.age

    def latest_meta_ts(self):
        return self.meta_ts


class HalloweenModeTest(unittest.TestCase):
    def setUp(self):
        self.now = 1000.0
        self.vision = _Vision()
        self.stuck_state = {}
        self.mocks = {}
        for name in (
            "navigation", "patrol_tick", "drive_route_step", "apply_measured_motion_odometry", "play_clip",
            "_sound", "servo", "sleep", "_close_ahead", "_live_overhang_points", "stalled", "hold_for_gyro_recal",
        ):
            patcher = patch(f"behaviors.halloween.{name}")
            self.mocks[name] = patcher.start()
            self.addCleanup(patcher.stop)
        for name, value in (("monotonic", lambda: self.now), ("require_mode_hardware", lambda *a, **k: True)):
            patcher = patch(f"behaviors.halloween.{name}", side_effect=value)
            patcher.start()
            self.addCleanup(patcher.stop)
        patcher = patch("behaviors.person_chase.speak_status")  # the shared drive's "Something is in my way"
        self.mocks["chase_speak"] = patcher.start()
        self.addCleanup(patcher.stop)
        self.mocks["roam"] = MagicMock()
        self.patrol_ok = True

        def patrol(*args, **kwargs):
            self.mocks["roam"](*args, **kwargs)
            return self.patrol_ok

        def route(*args, **kwargs):
            self.mocks["roam"](*args, **kwargs)
            return "moved", 0.0

        self.mocks["patrol_tick"].side_effect = patrol
        self.mocks["drive_route_step"].side_effect = route
        self.mocks["stalled"].return_value = False
        self.mocks["hold_for_gyro_recal"].return_value = False
        self.mocks["_sound"].playing.return_value = False
        self.close = False
        self.mocks["_close_ahead"].side_effect = lambda hub: (self.close, {"min_x_cm": 20.0 if self.close else None})
        self.overhang = []
        self.mocks["_live_overhang_points"].side_effect = lambda hub: list(self.overhang)
        self.mapper = MagicMock()
        self.mapper.pose = SimpleNamespace(x_cm=0.0, y_cm=0.0, theta_deg=0.0)
        self.state = halloween.new_halloween_state()

    def tick(self, people=False, command=0, frame_ts=None):
        if people is True:
            people = [_PERSON]
        self.vision.detections = list(people or [])
        self.vision.meta_ts = self.now if frame_ts is None else frame_ts  # a new frame every tick by default
        return halloween.run_halloween_mode(
            picam=None, sensorHub=MagicMock(), mapper=self.mapper, imuReader=None,
            encoderTracker=None, servokit=None, verbalCommand=command, stuck_state=self.stuck_state,
            halloween_state=self.state, servo_pan_channel=1, vision_proxy=self.vision,
        )

    def steer(self):
        """(left, right) of the last steering command, or None if none was sent."""
        call = self.mocks["navigation"].steerDrive.call_args
        return None if call is None else (call.args[0], call.args[1])

    def test_roams_silently_with_nobody_in_view(self):
        for _ in range(3):
            self.now += 1.0
            self.assertEqual(self.tick(), STATE_HALLOWEEN)
        self.assertEqual(self.mocks["roam"].call_count, 3)
        kwargs = self.mocks["roam"].call_args.kwargs
        self.assertEqual(kwargs["overhead_stop_cm"], HALLOWEEN_OBSTACLE_STOP_DISTANCE_CM)
        self.assertFalse(kwargs["map_writes"])
        self.mocks["play_clip"].assert_not_called()
        self.mocks["_sound"].start.assert_not_called()

    def test_first_sighting_announces_starts_sound_and_drives_at_a_centred_person(self):
        self.assertEqual(self.tick(people=True), STATE_HALLOWEEN)
        self.mocks["navigation"].allStop.assert_called()  # tracks stopped before the blocking clip
        self.mocks["play_clip"].assert_called_once()
        self.mocks["_sound"].start.assert_called_once()
        left, right = self.steer()
        self.assertGreater(left, 0.0)
        self.assertAlmostEqual(left, right)  # straight at them
        self.mocks["roam"].assert_not_called()
        self.mocks["navigation"].robotSpin.assert_not_called()

    def _far_person_with_hits(self, hits):
        self.mocks["_close_ahead"].side_effect = lambda hub: (True, {"min_x_cm": hits[0][0], "hits": hits})
        patcher = patch("behaviors.person_chase.person_range_now", return_value=250.0)
        patcher.start()
        self.addCleanup(patcher.stop)

    def test_a_wall_beside_it_does_not_stop_the_chase(self):
        # Same as follow-me (2026-10-28 hallway): a wall ~1 in off the right side is driven past, not held for.
        self._far_person_with_hits([(40.0, -14.0, 20.0, 3, 0), (41.0, -15.0, 20.0, 3, 0)])
        self.tick(people=True)
        left, right = self.steer()
        self.assertGreater(left, 0.0)
        self.assertAlmostEqual(left, right)
        self.mocks["chase_speak"].assert_not_called()

    def test_blocked_on_both_sides_holds_and_says_so_once(self):
        self._far_person_with_hits([(40.0, -3.0, 20.0, 3, 3), (40.0, 3.0, 20.0, 3, 4)])
        self.tick(people=True)
        self.now += 0.15
        self.tick(people=True)
        self.assertTrue(self.state["drive"]["holding"])
        self.mocks["chase_speak"].assert_called_once_with("Something is in my way")

    def test_a_higher_scoring_stranger_does_not_steal_the_chase(self):
        self.tick(people=[_person(score=0.66)])  # locked on, dead ahead
        self.now += 0.15
        self.tick(people=[_person(center_x=CAMERA_CX + 10, score=0.58), _person(center_x=CAMERA_CX - 280, score=0.9)])
        self.assertLess(abs(self.state["bearing_deg"]), 2.0)  # still the one ahead, not the stranger ~25 deg left
        left, right = self.steer()
        self.assertGreater(left, 0.0)
        self.assertGreater(right, 0.0)  # driving on, not spinning off after the stranger

    def test_spins_toward_an_off_centre_person_without_stopping_to_turn(self):
        self.tick(people=[_person(center_x=CAMERA_CX + 260)])  # ~21 deg right, past FOLLOW_SPIN_ENTER_DEG
        self.mocks["roam"].assert_not_called()
        self.mocks["navigation"].robotSpin.assert_not_called()
        left, right = self.steer()
        self.assertGreater(left, 0.0)  # CW = right: left track forward, right back
        self.assertLess(right, 0.0)
        # 42 deg away 0.1 s later would be someone else to the lock: a new sighting once it has expired.
        self.now += FOLLOW_LOST_SEC + 0.1
        self.tick(people=[_person(center_x=CAMERA_CX - 260)])
        left, right = self.steer()
        self.assertLess(left, 0.0)
        self.assertGreater(right, 0.0)

    def test_steers_a_slightly_off_centre_person_with_a_track_ratio(self):
        self.tick(people=[_person(center_x=CAMERA_CX + 60)])
        left, right = self.steer()
        self.assertGreater(left, right)
        self.assertGreater(right, 0.0)

    def test_stops_steering_on_a_frame_that_stopped_updating(self):
        self.tick(people=True, frame_ts=self.now)
        frame = self.now
        self.mocks["navigation"].steerDrive.reset_mock()
        self.now += FOLLOW_LOST_SEC + 0.1  # same frame still published (inside the 1.5 s age limit)
        self.tick(people=True, frame_ts=frame)
        self.mocks["navigation"].steerDrive.assert_not_called()
        self.mocks["navigation"].allStop.assert_called()

    def test_a_steering_stall_hands_over_to_the_roam_loop(self):
        self.mocks["stalled"].return_value = True
        self.tick(people=True)
        self.mocks["navigation"].steerDrive.assert_not_called()
        self.mocks["roam"].assert_called_once()

    def test_holds_once_the_8x8_sees_the_person_close_then_roams_when_they_leave(self):
        self.close = True
        self.tick(people=True)
        self.assertTrue(self.state["drive"]["holding"])
        self.mocks["navigation"].steerDrive.assert_not_called()
        self.mocks["roam"].assert_not_called()
        self.mocks["navigation"].robotSpin.assert_not_called()
        self.now += 1.0
        self.close = False
        self.tick()
        self.assertFalse(self.state["drive"]["holding"])
        self.assertFalse(self.state["holding"])
        self.mocks["roam"].assert_called_once()

    def test_keeps_holding_while_close_after_the_detector_drops_them_but_not_forever(self):
        self.close = True
        self.tick(people=True)
        self.now += HALLOWEEN_CHASE_MEMORY_SEC / 2
        self.tick()  # only legs in frame: no detection, 8x8 still close
        self.assertTrue(self.state["holding"])
        self.mocks["roam"].assert_not_called()
        self.now += HALLOWEEN_CHASE_MEMORY_SEC
        self.tick()
        self.assertFalse(self.state["holding"])
        self.mocks["roam"].assert_called_once()

    def test_holds_when_the_8x8_closes_in_after_the_detector_already_dropped_them(self):
        self.tick(people=True)
        self.now += 1.0
        self.tick()  # lost them up close: keeps driving toward where they were
        self.assertFalse(self.state["holding"])
        self.close = True
        self.now += 0.5
        self.mocks["roam"].reset_mock()
        self.tick()
        self.assertTrue(self.state["holding"])
        self.mocks["roam"].assert_not_called()

    def test_roaming_without_a_recent_person_ignores_the_hold_check(self):
        self.close = True  # a wall ahead while roaming is the scan loop's business, not a hold
        self.tick()
        self.assertFalse(self.state["holding"])
        self.mocks["roam"].assert_called_once()

    def test_turns_toward_an_off_centre_person_even_when_close(self):
        self.close = True
        self.tick(people=[_person(center_x=CAMERA_CX + 200)])
        left, right = self.steer()
        self.assertGreater(left, 0.0)
        self.assertLess(right, 0.0)

    def test_chases_the_nearest_person(self):
        far_left = _person(center_x=CAMERA_CX - 200, height_frac=0.2)
        near_centre = _person(height_frac=0.6)
        self.tick(people=[far_left, near_centre])
        left, right = self.steer()
        self.assertAlmostEqual(left, right)
        self.mocks["navigation"].robotSpin.assert_not_called()

    def test_person_staying_in_view_is_announced_once(self):
        for _ in range(20):
            self.tick(people=True)
            self.now += 1.0
        self.assertEqual(self.mocks["play_clip"].call_count, 1)

    def test_reappearance_reannounces_only_after_gap_and_cooldown(self):
        self.tick(people=True)
        self.now += HALLOWEEN_REAPPEAR_GAP_SEC + 0.5  # gone long enough, but inside the cooldown
        self.tick(people=False)
        self.tick(people=True)
        self.assertEqual(self.mocks["play_clip"].call_count, 1)
        self.now += HALLOWEEN_ANNOUNCE_COOLDOWN_SEC + HALLOWEEN_REAPPEAR_GAP_SEC  # gone again, cooldown over
        self.tick(people=True)
        self.assertEqual(self.mocks["play_clip"].call_count, 2)

    def test_detector_dropout_shorter_than_gap_is_not_a_new_person(self):
        self.tick(people=True)
        for _ in range(int(HALLOWEEN_ANNOUNCE_COOLDOWN_SEC) + 2):  # in view past the cooldown
            self.now += 1.0
            self.tick(people=True)
        self.now += HALLOWEEN_REAPPEAR_GAP_SEC / 2
        self.tick(people=False)
        self.tick(people=True)
        self.assertEqual(self.mocks["play_clip"].call_count, 1)

    def test_sound_keeps_playing_while_roaming_and_stops_only_when_parked(self):
        self.tick(people=True)
        for _ in range(int(HALLOWEEN_PARK_AFTER_SEC) - 1):  # roaming with nobody in view
            self.now += 1.0
            self.tick()
        self.mocks["_sound"].stop.assert_not_called()
        self.assertFalse(self.state["parked"])
        self.now += 1.0
        self.mocks["roam"].reset_mock()
        self.assertEqual(self.tick(), STATE_HALLOWEEN)
        self.assertTrue(self.state["parked"])
        self.mocks["_sound"].stop.assert_called_once()
        self.mocks["navigation"].allStop.assert_called()
        self.mocks["roam"].assert_not_called()

    def test_parked_waits_without_driving_then_a_sighting_resumes(self):
        self.tick()  # starts roaming
        self.mocks["roam"].assert_called_once()
        self.now += HALLOWEEN_PARK_AFTER_SEC  # nobody ever seen: parks too
        self.tick()
        self.assertTrue(self.state["parked"])
        self.mocks["roam"].reset_mock()
        for _ in range(5):
            self.now += 10.0
            self.tick()
        self.mocks["roam"].assert_not_called()
        self.mocks["_sound"].start.assert_not_called()
        self.tick(people=True)
        self.assertFalse(self.state["parked"])
        self.mocks["play_clip"].assert_called_once()
        self.mocks["_sound"].start.assert_called_once()
        self.mocks["navigation"].steerDrive.assert_called()

    def test_announcements_cycle_through_the_clips(self):
        played = []
        self.mocks["play_clip"].side_effect = lambda path, fallback_text: played.append(path.name)
        with patch("behaviors.halloween.HALLOWEEN_ANNOUNCE_CLIPS", ("a.wav", "b.wav", "c.wav")), patch(
            "pathlib.Path.is_file", return_value=True
        ):
            for _ in range(4):
                self.tick(people=True)
                self.now += HALLOWEEN_ANNOUNCE_COOLDOWN_SEC + HALLOWEEN_REAPPEAR_GAP_SEC
        self.assertEqual(played, ["a.wav", "b.wav", "c.wav", "a.wav"])

    def test_missing_rotation_clip_falls_back_to_the_boo_clip(self):
        with patch("behaviors.halloween.HALLOWEEN_ANNOUNCE_CLIPS", ("no_such_clip.wav",)):
            path = halloween.next_announce_clip(self.state)
        self.assertEqual(path, halloween._repo_path(HALLOWEEN_ANNOUNCE_CLIP))

    def test_configured_clips_exist(self):
        for name in HALLOWEEN_ANNOUNCE_CLIPS:
            self.assertTrue(halloween._repo_path(name).is_file(), name)

    def test_roaming_turns_away_from_an_overhang_instead_of_driving_under_it(self):
        self.overhang = [(150.0, 15.0), (150.0, 8.0)]  # ahead, a bit to the left
        self.tick()
        self.mocks["roam"].assert_not_called()
        deg = self.mocks["navigation"].robotSpin.call_args[0][0]
        self.assertGreaterEqual(deg, 90.0)  # + = CW = right, away from the left
        self.overhang = []
        self.tick()
        self.mocks["roam"].assert_called_once()

    def test_chasing_stops_at_an_overhang_instead_of_following_under_it(self):
        self.overhang = [(150.0, 0.0)]
        self.tick(people=True)
        self.mocks["navigation"].steerDrive.assert_not_called()
        self.mocks["navigation"].robotSpin.assert_not_called()
        self.mocks["roam"].assert_not_called()

    def test_remembered_overhang_is_avoided_once_out_of_the_8x8_view(self):
        self.overhang = [(200.0, 0.0)]
        self.tick()  # seen far off: turns away
        self.mocks["navigation"].robotSpin.reset_mock()
        self.overhang = []  # now above the 8x8's view
        self.mapper.pose = SimpleNamespace(x_cm=130.0, y_cm=0.0, theta_deg=0.0)  # 70 cm short of it, facing it
        self.now += 5.0
        self.tick()
        self.mocks["navigation"].robotSpin.assert_called_once()
        self.mocks["roam"].assert_not_called()
        self.mapper.pose = SimpleNamespace(x_cm=130.0, y_cm=0.0, theta_deg=180.0)  # turned away from it
        self.tick()
        self.mocks["roam"].assert_called_once()

    def test_parks_when_every_heading_has_an_overhang(self):
        self.overhang = [(150.0, 0.0)]
        for _ in range(HALLOWEEN_OVERHANG_MAX_TURNS):
            self.tick()
        self.assertFalse(self.state["parked"])
        self.tick()
        self.assertTrue(self.state["parked"])
        self.mocks["roam"].assert_not_called()

    def test_stale_detections_count_as_nobody(self):
        self.vision.age = 10.0
        self.tick(people=True)
        self.mocks["play_clip"].assert_not_called()
        self.mocks["navigation"].robotSpin.assert_not_called()
        self.mocks["navigation"].steerDrive.assert_not_called()

    def test_stop_exits_and_silences(self):
        self.tick(people=True)
        self.assertEqual(self.tick(people=True, command=OWW_COMMAND_STOP), STATE_IDLE)
        self.mocks["_sound"].stop.assert_called()
        self.mocks["navigation"].allStop.assert_called()

    def test_patrol_giving_up_exits(self):
        self.patrol_ok = False  # e.g. its corner escape gave up, or there is nowhere to go
        self.assertEqual(self.tick(), STATE_IDLE)
        self.mocks["_sound"].stop.assert_called()

    def test_losing_the_person_drives_on_to_where_they_were(self):
        self.tick(people=True)
        self.now += FOLLOW_LOST_SEC + 0.2
        self.tick()
        self.mocks["drive_route_step"].assert_called_once()
        route = self.mocks["drive_route_step"].call_args.args[1]
        (x, y), = route["path"]
        self.assertGreater(x, 0.0)  # ahead: the person was dead ahead
        self.assertAlmostEqual(y, 0.0, places=3)
        self.mocks["patrol_tick"].assert_not_called()

    def test_head_held_at_home_tilt_every_tick(self):
        self.tick()
        self.mocks["servo"].servoMove.assert_called_with(None, SERVO_TILT, CAM_HOME_TILT_DEG)


class OverhangPointsTest(unittest.TestCase):
    def test_bar_height_hits_with_open_space_below_are_an_overhang(self):
        high = [(120.0, 2.0, 75.0, 0, 3), (121.0, -3.0, 76.0, 0, 4)]
        self.assertEqual(halloween.overhang_points(high, []), [(120.0, 2.0), (121.0, -3.0)])
        self.assertEqual(len(halloween.overhang_points(high, [(250.0, 0.0, 20.0, 5, 3)])), 2)  # wall far behind

    def test_a_wall_or_person_filling_both_bands_is_not(self):
        high = [(120.0, 2.0, 75.0, 0, 3)]
        self.assertEqual(halloween.overhang_points(high, [(118.0, 0.0, 30.0, 4, 3)]), [])


class LoopingSoundTest(unittest.TestCase):
    def test_failed_paplay_does_not_respawn_in_a_loop(self):
        sound = halloween._LoopingSound()
        proc = MagicMock(returncode=1)
        proc.communicate.return_value = (b"", b"no such file")
        with patch("behaviors.halloween.subprocess.Popen", return_value=proc) as popen:
            sound.start("missing.wav", 1.0)
            sound._thread.join(timeout=2.0)
        self.assertEqual(popen.call_count, 1)
        self.assertFalse(sound.playing())
        sound.stop()


if __name__ == "__main__":
    unittest.main()
