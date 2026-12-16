# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Halloween mode (`robo halloween`): patrol the map, and chase anyone the camera sees.

Patrols from the start with scan's patrol (behaviors/scan.py `patrol_tick`, without map writes) and its
lines-and-arcs route driver. Once a person is in view it steers after the nearest one (largest box) with
follow-me's chase functions (behaviors/person_chase.py); once the 8x8 sees them within
HALLOWEEN_APPROACH_STOP_DISTANCE_CM it holds still in front of them. When they drop out of view it drives
on to where they were last seen (a one-waypoint route, same driver), then patrols again. The head stays
at its normal home aim while driving, so the 8x8 overhead guard and this stop both measure what they were
calibrated for; the patrol's lines and arcs stop at HALLOWEEN_OBSTACLE_STOP_DISTANCE_CM. A NEW sighting
plays the next of HALLOWEEN_ANNOUNCE_CLIPS in turn and starts the ghost sound (HALLOWEEN_SOUND_FILE)
looping; with nobody in view it goes back to patrolling, sound still on. Once nobody has been seen for
HALLOWEEN_PARK_AFTER_SEC it PARKS: stops driving, sound off, still watching; the next sighting resumes the
chase and the sound. It never drives under anything (the costume puts a bar up to
HALLOWEEN_ROBOT_HEIGHT_CM): an overhang seen by the 8x8, or remembered from earlier because up close it is
above the 8x8's view, turns it away (dropping that patrol stop) while patrolling and stops it while
chasing; it is checked between moves, so a patrol line or arc already under way finishes first. No cell of
the map grid is ever written (STATE_HALLOWEEN is not in mapping/runtime.py's _MAP_WRITE_STATES). It needs
a saved map: robotmain's dispatch explores first when there is none. Only STOP (or STOP-equivalents:
battery return-home, the patrol giving up, an exception) leaves the mode. robotmain also calls
`stop_halloween_sound()` every loop it is not in STATE_HALLOWEEN, so no exit path can leave the sound
running.
"""

from __future__ import annotations

import math
import random
import subprocess
import threading
from pathlib import Path
from time import monotonic, sleep

import navigation
from behaviors.person_chase import (
    choose_target,
    imu_heading_deg,
    new_drive,
    new_lock,
    person_bearing_deg,
    plan_drive,
    stalled,
)
from behaviors.route_drive import MOVED, STOP, drive_route_step
from behaviors.scan import new_scan_state, patrol_tick
from config import (
    CAM_HOME_TILT_DEG,
    CAMERA_CAPTURE_SIZE,
    FOLLOW_CMD_TTL_SEC,
    FOLLOW_LOST_SEC,
    HALLOWEEN_ANNOUNCE_CLIP,
    HALLOWEEN_ANNOUNCE_CLIPS,
    HALLOWEEN_ANNOUNCE_COOLDOWN_SEC,
    HALLOWEEN_ANNOUNCE_TEXT,
    HALLOWEEN_APPROACH_HALF_WIDTH_CM,
    HALLOWEEN_APPROACH_MIN_ZONES,
    HALLOWEEN_APPROACH_STOP_DISTANCE_CM,
    HALLOWEEN_BLIND_CHASE_CM,
    HALLOWEEN_CHASE_MAX_SPEED,
    HALLOWEEN_CHASE_MEMORY_SEC,
    HALLOWEEN_CHASE_RESUME_CM,
    HALLOWEEN_CHASE_STOP_CM,
    HALLOWEEN_DETECTION_MAX_AGE_SEC,
    HALLOWEEN_OBSTACLE_STOP_DISTANCE_CM,
    HALLOWEEN_OVERHANG_HALF_WIDTH_CM,
    HALLOWEEN_OVERHANG_LOW_GAP_CM,
    HALLOWEEN_OVERHANG_MAX_TURNS,
    HALLOWEEN_OVERHANG_MEMORY_REACH_CM,
    HALLOWEEN_OVERHANG_MEMORY_SEC,
    HALLOWEEN_OVERHANG_REACH_CM,
    HALLOWEEN_PARK_AFTER_SEC,
    HALLOWEEN_REAPPEAR_GAP_SEC,
    HALLOWEEN_ROBOT_HEIGHT_CM,
    HALLOWEEN_SOUND_FILE,
    HALLOWEEN_SOUND_VOLUME,
    OWW_COMMAND_SLEEP,
    OWW_COMMAND_STOP,
    SCAN_CLEAR_SPIN_SPEED,
    SCAN_FORWARD_SPEED,
    SCAN_OVERHEAD_MAX_HEIGHT_CM,
    SCAN_OVERHEAD_MIN_HEIGHT_CM,
    SCAN_PATROL_SPEED,
    SERVO_TILT,
    STATE_HALLOWEEN,
    STATE_IDLE,
)
from drivers import servo
from mapping.sweep import detect_forward_overhead_hazard, sensor_elevation_deg
from navigation.runtime import (
    apply_measured_motion_odometry,
    command_spin_deg_to_map_heading_deg,
    hold_for_gyro_recal,
    recover_from_tilt_stop,
    tie_break_turn_sign,
)
from robot_logging import get_logger
from robot_speech import play_clip
from robot_support import capture_image_bundle, require_mode_hardware
from vision import appearance, persondetect
from vision.vision_proc import MODE_PERSON

logger = get_logger("behaviors/halloween")

_REPO_ROOT = Path(__file__).resolve().parent.parent


class _LoopingSound:
    """Loops one WAV through paplay (PipeWire default sink, same path as Piper speech) on a
    background thread until stop(). start()/stop() are idempotent and safe from any thread."""

    def __init__(self):
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._proc = None

    def playing(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self, path: Path, volume: float):
        with self._lock:
            if self.playing():
                return
            self._stop.clear()
            self._thread = threading.Thread(
                target=self._run, args=(path, volume), name="halloween-sound", daemon=True
            )
            self._thread.start()

    def stop(self):
        with self._lock:
            thread = self._thread
            if thread is None:
                return
            self._stop.set()
            proc = self._proc
            if proc is not None and proc.poll() is None:
                proc.terminate()
            self._thread = None
        thread.join(timeout=2.0)

    def _run(self, path: Path, volume: float):
        # paplay's --volume is linear, 65536 = 100% (see robot_speech.py's Piper playback).
        cmd = ["paplay", "--volume={}".format(int(max(0.0, volume) * 65536)), str(path)]
        while not self._stop.is_set():
            try:
                with self._lock:
                    if self._stop.is_set():
                        return
                    self._proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
                proc = self._proc
                _, err = proc.communicate()
            except Exception:
                logger.error("halloween: sound playback failed", exc_info=True)
                return
            if proc.returncode != 0 and not self._stop.is_set():
                # A bad file or missing sink fails instantly; don't respawn paplay in a hot loop.
                detail = (err or b"").decode(errors="replace").strip()
                logger.error("halloween: paplay exited %s: %s", proc.returncode, detail)
                return


_sound = _LoopingSound()


def _repo_path(name: str) -> Path:
    path = Path(name)
    return path if path.is_absolute() else _REPO_ROOT / path


def next_announce_clip(halloween_state) -> Path:
    """The next of HALLOWEEN_ANNOUNCE_CLIPS in rotation (HALLOWEEN_ANNOUNCE_CLIP if the list is empty or
    that file is missing), advancing the rotation."""
    clips = HALLOWEEN_ANNOUNCE_CLIPS
    if not clips:
        return _repo_path(HALLOWEEN_ANNOUNCE_CLIP)
    count = halloween_state.get("announce_count", 0)
    halloween_state["announce_count"] = count + 1
    path = _repo_path(clips[count % len(clips)])
    if not path.is_file():
        logger.warning("halloween: announce clip missing: %s, playing %s", path, HALLOWEEN_ANNOUNCE_CLIP)
        return _repo_path(HALLOWEEN_ANNOUNCE_CLIP)
    return path


def stop_halloween_sound():
    _sound.stop()


def new_halloween_state() -> dict:
    """Fresh per-session state; robotmain builds one on every `robo halloween` entry.
    `settled_ts`: when the last turn toward a person finished; only detections from frames captured
    after it are steered on (the same freshness gate face follow uses), so one stale box is never
    turned toward twice. `holding`: stopped in front of a person. `announce_count`: announcements so far,
    picks the next of HALLOWEEN_ANNOUNCE_CLIPS. `parked`: stopped and silent, waiting for a person.
    `started_ts`: first tick, the park timer's reference until anyone has been seen. Starts patrolling.
    `overhangs`: [(world x_cm, world y_cm, ts)] overhang points seen this session. `overhang_turns`:
    consecutive turns away from overhangs without driving in between. `patrol`: scan's patrol state
    (behaviors/scan.py); `blind`: the route to where a person was last seen, or None."""
    return {
        "last_person_ts": None, "last_announce_ts": None, "settled_ts": 0.0, "holding": False,
        "announce_count": 0, "parked": False, "started_ts": None, "overhangs": [], "overhang_turns": 0,
        "overhang_log_ts": 0.0,
        # Steering chase (behaviors/person_chase.py, same as follow-me): see _steer_chase.
        "frame_ts": None, "bearing_deg": 0.0, "range_cm": None, "cmd": (0.0, 0.0), "drive": new_drive(),
        "moving": False, "stall_ref": None, "steer_log_ts": 0.0, "fresh_ts": None,
        "lock": new_lock(), "lock_note": "",  # person_chase.select_person: stay on the person being chased
        "patrol": new_scan_state(), "blind": None,
    }


def _people_in_view(picam, vision_proxy, frame_buffer, max_age_sec=HALLOWEEN_DETECTION_MAX_AGE_SEC):
    """(person detections, capture ts of the frame they came from or None if unknown); detections are None
    if the camera is gone. Scores are already held to config.PERSON_MIN_SCORE by the detector, the same bar
    as the stream's boxes. Shared with behaviors/follow_me.py."""
    frame_ts = None
    if vision_proxy is not None:
        vision_proxy.set_mode(MODE_PERSON)
        age = vision_proxy.latest_detections_age_sec()
        if age is None or age > max_age_sec:
            return [], None
        detections = vision_proxy.latest_detections()
        frame_ts = vision_proxy.latest_meta_ts()
    else:
        bundle = capture_image_bundle(picam, "Halloween mode vision unavailable without camera")
        if bundle is None:
            return None, None
        if frame_buffer is not None:
            frame_buffer.put(bundle.bgr)
        detections = persondetect.detect_targets(
            bundle.rgb, targets=("person",)
        )
        appearance.add_signatures(bundle.gray, detections)
    people = [d for d in detections if d["label"] == "person"]
    return people, frame_ts


def _box_height_frac(box) -> float:
    return (box[3] - box[1]) / float(CAMERA_CAPTURE_SIZE[1])


def _close_ahead(sensorHub):
    """(something within HALLOWEEN_APPROACH_STOP_DISTANCE_CM of the spin centre straight ahead per the
    8x8, info).
    Same projection and height band as the scan loop's overhead guard, at the live tilt, but a wider
    corridor (a person's legs need not be dead centre) and a longer reach, so the hold trips before
    that guard's backup-and-turn does."""
    distance_array = sensorHub.latest_distance_array() if sensorHub is not None else None
    return detect_forward_overhead_hazard(
        distance_array,
        tilt_sensor_deg=sensor_elevation_deg(servo.last_requested_angle(SERVO_TILT)),
        stop_distance_cm=float(HALLOWEEN_APPROACH_STOP_DISTANCE_CM),
        min_height_cm=float(SCAN_OVERHEAD_MIN_HEIGHT_CM),
        max_height_cm=float(SCAN_OVERHEAD_MAX_HEIGHT_CM),
        half_width_cm=float(HALLOWEEN_APPROACH_HALF_WIDTH_CM),
        min_zones=int(HALLOWEEN_APPROACH_MIN_ZONES),
    )


def overhang_points(high_hits, low_hits):
    """(x, y) of the 8x8 hits that are an OVERHANG: something at bar height (high_hits) with nothing at
    body height (low_hits) within HALLOWEEN_OVERHANG_LOW_GAP_CM in front of or behind it, i.e. open
    space underneath. A wall or a standing person fills both bands at the same range, so is left to the
    normal obstacle stop and the person hold. Hits are detect_forward_overhead_hazard() tuples."""
    low_x = [h[0] for h in low_hits]
    return [
        (h[0], h[1]) for h in high_hits
        if not any(abs(x - h[0]) <= HALLOWEEN_OVERHANG_LOW_GAP_CM for x in low_x)
    ]


def _live_overhang_points(sensorHub):
    """Robot-frame overhang points the 8x8 sees ahead right now (see overhang_points). The 8x8 sits
    VL53L5CX_HEIGHT_CM up and its top row looks ~20 deg above level, so a 75 cm table edge appears only
    ~1.2 m out and bar height only ~2.5 m out; closer than that they are above its view, which is why points are also
    remembered (_overhang_ahead)."""
    distance_array = sensorHub.latest_distance_array() if sensorHub is not None else None
    tilt = sensor_elevation_deg(servo.last_requested_angle(SERVO_TILT))
    half_width = float(HALLOWEEN_OVERHANG_HALF_WIDTH_CM)
    _, high = detect_forward_overhead_hazard(
        distance_array, stop_distance_cm=float(HALLOWEEN_OVERHANG_REACH_CM),
        min_height_cm=float(SCAN_OVERHEAD_MAX_HEIGHT_CM), max_height_cm=float(HALLOWEEN_ROBOT_HEIGHT_CM),
        tilt_sensor_deg=tilt, half_width_cm=half_width, min_zones=1,
    )
    if len(high["hits"]) < 2:  # one flickering zone is not an overhang
        return []
    _, low = detect_forward_overhead_hazard(
        distance_array, stop_distance_cm=float(HALLOWEEN_OVERHANG_REACH_CM + HALLOWEEN_OVERHANG_LOW_GAP_CM),
        min_height_cm=float(SCAN_OVERHEAD_MIN_HEIGHT_CM), max_height_cm=float(SCAN_OVERHEAD_MAX_HEIGHT_CM),
        tilt_sensor_deg=tilt, half_width_cm=half_width, min_zones=1,
    )
    return overhang_points(high["hits"], low["hits"])


def _overhang_ahead(halloween_state, sensorHub, mapper, now):
    """Robot-frame overhang points in the bar's path: seen live within HALLOWEEN_OVERHANG_REACH_CM, or
    remembered (map pose, this session, < HALLOWEEN_OVERHANG_MEMORY_SEC old) within
    HALLOWEEN_OVERHANG_MEMORY_REACH_CM, where the 8x8 can no longer see them."""
    pose = mapper.pose
    px, py, th = float(pose.x_cm), float(pose.y_cm), math.radians(float(pose.theta_deg))
    cos_t, sin_t = math.cos(th), math.sin(th)
    live = _live_overhang_points(sensorHub)
    memory = [m for m in halloween_state["overhangs"] if now - m[2] < HALLOWEEN_OVERHANG_MEMORY_SEC]
    for x, y in live:
        wx, wy = px + x * cos_t - y * sin_t, py + x * sin_t + y * cos_t
        if not any(math.hypot(wx - m[0], wy - m[1]) < 10.0 for m in memory):
            memory.append((wx, wy, now))
    halloween_state["overhangs"] = memory[-200:]
    ahead = list(live)
    for wx, wy, _ in memory:
        dx, dy = wx - px, wy - py
        x, y = dx * cos_t + dy * sin_t, -dx * sin_t + dy * cos_t
        if 0.0 < x <= HALLOWEEN_OVERHANG_MEMORY_REACH_CM and abs(y) <= HALLOWEEN_OVERHANG_HALF_WIDTH_CM:
            ahead.append((x, y))
    return ahead


def _turn_toward(bearing_deg, *, mapper, imuReader, encoderTracker, sensorHub, label="halloween-turn"):
    """Stop and spin in place (toward a person, or away from an overhang); same spin + odometry sequence
    as apriltag's search spin. Shared with behaviors/follow_me.py's search."""
    navigation.allStop()
    if sensorHub is not None:
        sensorHub.reset_encoder_zero()
    elif encoderTracker is not None:
        encoderTracker.zero()
    if imuReader is not None:
        imuReader.pop_heading_delta_deg(max_abs_deg=1e9)
    navigation.robotSpin(bearing_deg, speed=SCAN_CLEAR_SPIN_SPEED)
    apply_measured_motion_odometry(
        label,
        mapper,
        imuReader,
        encoderTracker,
        sensorHub=sensorHub,
        fallback_inches=0.0,
        fallback_heading_deg=command_spin_deg_to_map_heading_deg(bearing_deg),
    )


def _steer_chase(halloween_state, people, frame_ts, sensorHub, mapper, now) -> bool:
    """One tick of the steering chase: re-plan on a new detector frame with follow-me's own functions
    (person_chase.choose_target, then plan_drive with HALLOWEEN_CHASE_STOP_CM / _RESUME_CM / _MAX_SPEED and
    the costume's overhang stop: never under anything), else re-send the last command. Drives past a wall
    beside it and round an obstacle in its path like follow-me; never reverses. False (tracks stopped) after
    a forward stall, so the caller can hand over to the patrol."""
    hs = halloween_state
    fresh = frame_ts is None or frame_ts != hs["frame_ts"]
    target = None
    if fresh and people:
        hs["frame_ts"] = frame_ts
        target, _why = choose_target(hs, people, sensorHub=sensorHub, heading_deg=imu_heading_deg(sensorHub),
                                     label="halloween", now=now)
    if target is not None:
        hs["fresh_ts"] = now
        hs["bearing_deg"] = target["bearing_deg"]
        hs["range_cm"] = target["range_cm"]
        close, close_info = _close_ahead(sensorHub)

        def overhang_stop():
            # The costume: never under anything, even after a person -- stop and wait for them to come out.
            overhang = _overhang_ahead(hs, sensorHub, mapper, now)
            if not overhang:
                return None
            if now - hs["overhang_log_ts"] >= 5.0:
                logger.info("halloween: overhang %.0f cm ahead, not chasing under it -> waiting", overhang[0][0])
                hs["overhang_log_ts"] = now
            return "overhang %.0f cm ahead" % overhang[0][0]

        cmd = plan_drive(
            hs["drive"], label="halloween", bearing_deg=hs["bearing_deg"], range_cm=hs["range_cm"],
            stop_cm=HALLOWEEN_CHASE_STOP_CM, resume_cm=HALLOWEEN_CHASE_RESUME_CM, max_speed=HALLOWEEN_CHASE_MAX_SPEED,
            close=close, close_info=close_info, extra_stop=overhang_stop,
        )
        hs["cmd"] = cmd
        spinning = hs["drive"]["spinning"]
        if now - hs["steer_log_ts"] >= 1.0:
            hs["steer_log_ts"] = now
            logger.info(
                "halloween: chase bearing %+.1f deg range %s cm -> L %.2f R %.2f%s", hs["bearing_deg"],
                "?" if hs["range_cm"] is None else "%.0f" % hs["range_cm"], cmd[0], cmd[1],
                " (spin)" if spinning else "",
            )
    if hs["fresh_ts"] is None or now - hs["fresh_ts"] > FOLLOW_LOST_SEC:
        # HALLOWEEN_DETECTION_MAX_AGE_SEC lets one stale frame keep "someone in view" alive for 1.5 s;
        # never steer on it for longer than follow-me would.
        hs["cmd"] = (0.0, 0.0)
    left, right = hs["cmd"]
    if stalled(hs, sensorHub, now, driving_forward=(left + right) > 0.0 and left * right >= 0.0):
        logger.warning("halloween: chase stalled -> handing over to the patrol")
        navigation.allStop()
        hs.update(cmd=(0.0, 0.0), moving=False, drive=new_drive(), stall_ref=None)
        return False
    if left == 0.0 and right == 0.0:
        if hs["moving"]:
            navigation.allStop()
            hs["moving"] = False
    elif hold_for_gyro_recal("halloween", sensorHub):
        hs.update(moving=False, stall_ref=None)  # held still on purpose: not a stall
    else:
        navigation.steerDrive(left, right, ttl_sec=FOLLOW_CMD_TTL_SEC)
        hs["moving"] = True
    sleep(0.03)
    return True


def _blind_chase_route(halloween_state, mapper):
    """A one-waypoint route (behaviors/route_drive.py state) to where the person was last seen: their
    last bearing from the current heading, at their last range (HALLOWEEN_BLIND_CHASE_CM when unknown)."""
    pose = mapper.pose
    range_cm = halloween_state["range_cm"]
    dist = min(float(range_cm) if range_cm is not None else HALLOWEEN_BLIND_CHASE_CM, HALLOWEEN_BLIND_CHASE_CM)
    heading = math.radians(pose.theta_deg - halloween_state["bearing_deg"])  # bearing + = CW, theta CCW
    route = new_scan_state(localized=True)
    route["path"] = [(pose.x_cm + dist * math.cos(heading), pose.y_cm + dist * math.sin(heading))]
    route["leg_start"] = (pose.x_cm, pose.y_cm)
    return route


def _exit_to_idle(reason):
    logger.info("halloween: exiting (%s)", reason)
    _sound.stop()
    navigation.allStop()
    return STATE_IDLE


def run_halloween_mode(
    *,
    picam,
    sensorHub,
    mapper,
    imuReader,
    encoderTracker,
    servokit,
    verbalCommand,
    stuck_state,
    halloween_state,
    servo_pan_channel,
    frame_buffer=None,
    vision_proxy=None,
):
    if verbalCommand in (OWW_COMMAND_STOP, OWW_COMMAND_SLEEP):
        return _exit_to_idle("stop")
    if not require_mode_hardware(
        "halloween",
        picam=picam,
        sensorHub=sensorHub,
        vision_proxy=vision_proxy,
        require_camera_hw=True,
        require_proximity_hw=True,
    ):
        return _exit_to_idle("hardware unavailable")

    people, frame_ts = _people_in_view(picam, vision_proxy, frame_buffer)
    if people is None:
        return _exit_to_idle("camera unavailable")

    # Every tick, not once: something else may have moved the head (servoMove is a no-op once it is
    # already there), and the 8x8 hold below must measure at the home aim.
    servo.servoMove(servokit, SERVO_TILT, CAM_HOME_TILT_DEG)

    # The controller braked a forward drive for a tilt (TILT_STOP_*; the 2026-10 sneaker climb). Back
    # off and turn away before the chase or the patrol drives straight back up; covers both.
    if recover_from_tilt_stop(
        "halloween", mapper, imuReader, encoderTracker, sensorHub, stuck_state,
        backup_speed=SCAN_FORWARD_SPEED, turn_speed=SCAN_CLEAR_SPIN_SPEED,
    ) is not None:
        halloween_state.update(cmd=(0.0, 0.0), moving=False, drive=new_drive(), stall_ref=None)
        return STATE_HALLOWEEN

    now = monotonic()
    if people and frame_ts is not None and frame_ts <= halloween_state["settled_ts"]:
        # Just turned: these boxes are from before the turn. Wait (stopped) for a newer frame.
        sleep(0.02)
        return STATE_HALLOWEEN
    if halloween_state["started_ts"] is None:
        halloween_state["started_ts"] = now

    if halloween_state["parked"]:
        if not people:
            sleep(0.10)
            return STATE_HALLOWEEN
        logger.info("halloween: person seen while parked -> sound on, chasing")
        halloween_state["parked"] = False

    drive = True
    if people:
        last_seen = halloween_state["last_person_ts"]
        last_announce = halloween_state["last_announce_ts"]
        appeared = last_seen is None or now - last_seen >= HALLOWEEN_REAPPEAR_GAP_SEC
        target = max(people, key=lambda d: _box_height_frac(d["box"]))
        bearing = person_bearing_deg(target["box"])
        height_frac = _box_height_frac(target["box"])
        if appeared:
            logger.info(
                "halloween: person appeared (score %.2f, bearing %+.1f deg, height %.2f of frame) -> chasing",
                target["score"], bearing, height_frac,
            )
        if appeared and (last_announce is None or now - last_announce >= HALLOWEEN_ANNOUNCE_COOLDOWN_SEC):
            # play_clip() blocks, so stop the tracks first, same as security's "Alert intruder!". Keyed on
            # session state, not _sound.playing(): a failed paplay must not re-announce every tick.
            navigation.allStop()
            play_clip(next_announce_clip(halloween_state), fallback_text=HALLOWEEN_ANNOUNCE_TEXT)
            halloween_state["last_announce_ts"] = now
            # The clip blocked with the tracks stopped: the next steer command starts from rest.
            halloween_state["moving"] = False
        halloween_state["last_person_ts"] = now
        _sound.start(_repo_path(HALLOWEEN_SOUND_FILE), HALLOWEEN_SOUND_VOLUME)

    last_seen = halloween_state["last_person_ts"]
    chasing = last_seen is not None and now - last_seen < HALLOWEEN_CHASE_MEMORY_SEC
    patrol = halloween_state["patrol"]
    if drive and last_seen is not None and now - last_seen < FOLLOW_LOST_SEC:
        # Someone in view (or just dropped out): steer after them continuously, like follow-me.
        patrol["path"] = []  # the chase leaves the patrol route: plan afresh from wherever it ends
        if _steer_chase(halloween_state, people, frame_ts, sensorHub, mapper, now):
            return STATE_HALLOWEEN
        # Stalled while steering: fall through to the patrol, whose move-failure ladder (hazard
        # backoff, spin-stall nudge, corner escape) takes over.
        chasing = False
    elif halloween_state["moving"] or halloween_state["drive"]["holding"]:
        logger.info("halloween: person out of view for %.1fs -> chasing blind", FOLLOW_LOST_SEC)
        halloween_state.update(moving=False, drive=new_drive(), stall_ref=None, fresh_ts=None)
        halloween_state["blind"] = _blind_chase_route(halloween_state, mapper)
    if drive and chasing:
        # Blind part of a chase (nobody in view for FOLLOW_LOST_SEC, inside HALLOWEEN_CHASE_MEMORY_SEC).
        # Checked on every tick of a chase, not only while the person is detected: up close with the
        # head level only their legs are in frame and the detector often drops them, and driving on
        # blind is how it ran onto someone's feet (2026-10-21).
        close, close_info = _close_ahead(sensorHub)
        if close:
            if not halloween_state["holding"]:
                logger.info(
                    "halloween: reached person (8x8 %.0f cm ahead of the spin centre) -> holding",
                    close_info["min_x_cm"],
                )
                navigation.allStop()
            halloween_state["holding"] = True
            halloween_state["blind"] = None
            drive = False
    if drive and halloween_state["holding"]:
        # They walked off (or nobody seen for HALLOWEEN_CHASE_MEMORY_SEC); patrol from a standstill.
        logger.info("halloween: person gone from in front -> patrolling")
        halloween_state["holding"] = False
    if drive:
        overhang = _overhang_ahead(halloween_state, sensorHub, mapper, now)
        if not overhang:
            halloween_state["overhang_turns"] = 0
        elif chasing:
            # Never under anything, even after a person: stop and wait for them to come out.
            if now - halloween_state["overhang_log_ts"] >= 5.0:
                logger.info("halloween: overhang %.0f cm ahead, not chasing under it -> waiting", overhang[0][0])
                halloween_state["overhang_log_ts"] = now
            navigation.allStop()
            drive = False
        elif halloween_state["overhang_turns"] >= HALLOWEEN_OVERHANG_MAX_TURNS:
            # Every way out turned up another overhang: stop rather than spin in place forever.
            logger.warning("halloween: overhangs all around after %d turns -> parked", HALLOWEEN_OVERHANG_MAX_TURNS)
            halloween_state["overhang_turns"] = 0
            halloween_state["parked"] = True
            _sound.stop()
            navigation.allStop()
            drive = False
        else:
            mean_y = sum(p[1] for p in overhang) / len(overhang)
            # robo spin + = CW = right: overhang on the left (+y) -> turn right, and vice versa.
            sign = (1 if mean_y > 0 else -1) if abs(mean_y) >= 5.0 else tie_break_turn_sign(stuck_state)
            turn_deg = sign * (90.0 + random.uniform(0.0, 45.0))
            logger.info(
                "halloween: overhang %.0f cm ahead (bar height %.0f cm) -> turning %+.0f deg away",
                min(p[0] for p in overhang), HALLOWEEN_ROBOT_HEIGHT_CM, turn_deg,
            )
            _turn_toward(
                turn_deg, mapper=mapper, imuReader=imuReader, encoderTracker=encoderTracker, sensorHub=sensorHub
            )
            halloween_state["overhang_turns"] += 1
            # The patrol stop lies past the overhang: give it up and pick another from the new heading.
            if patrol["target_cell"] is not None:
                patrol["blacklist"][patrol["target_cell"]] = monotonic()
            patrol.update(path=[], target_cell=None)
            drive = False

    quiet_since = last_seen if last_seen is not None else halloween_state["started_ts"]
    if drive and now - quiet_since >= HALLOWEEN_PARK_AFTER_SEC:
        logger.info("halloween: nobody seen for %.0fs -> parked, sound off, still watching", now - quiet_since)
        halloween_state["parked"] = True
        _sound.stop()
        navigation.allStop()
        drive = False

    if drive and chasing and halloween_state["blind"] is not None:
        # Drive on to where they were last seen, with the same route driver as the patrol.
        outcome, _travelled_cm = drive_route_step(
            "halloween", halloween_state["blind"], mapper, servokit=servokit, imuReader=imuReader,
            encoderTracker=encoderTracker, sensorHub=sensorHub, servo_pan_channel=servo_pan_channel,
            speed=SCAN_PATROL_SPEED, overhead_stop_cm=HALLOWEEN_OBSTACLE_STOP_DISTANCE_CM,
        )
        if outcome == STOP:
            return _exit_to_idle("stopped during the blind chase")
        if outcome != MOVED or not halloween_state["blind"]["path"]:
            halloween_state["blind"] = None
            patrol["path"] = []
        drive = False
    if drive:
        halloween_state["blind"] = None
        if not patrol_tick(
            "halloween", patrol, mapper=mapper, servokit=servokit, imuReader=imuReader,
            encoderTracker=encoderTracker, sensorHub=sensorHub, servo_pan_channel=servo_pan_channel,
            vision_proxy=vision_proxy, marked_tag_ids=set(), map_writes=False, vision_mode=MODE_PERSON,
            overhead_stop_cm=HALLOWEEN_OBSTACLE_STOP_DISTANCE_CM,
        ):
            return _exit_to_idle("patrol ended")
        halloween_state["overhang_turns"] = 0
        return STATE_HALLOWEEN
    sleep(0.10)
    return STATE_HALLOWEEN
