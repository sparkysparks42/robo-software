# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

from time import monotonic, sleep

import cv2

import navigation
from behaviors.face_follow import face_bearing_deg, face_range_cm
from behaviors.face_lock import FaceLock
from behaviors.halloween import _close_ahead, _turn_toward
from behaviors.person_chase import new_drive, plan_drive, stalled
from config import (
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    FACE_FOLLOW_SEARCH_STEP_DEG,
    FACE_LOCK_LOST_SEC,
    FACE_LOCK_MATCH_DIST,
    FACE_LOCK_TEMPLATE_ALPHA,
    FACE_LOCK_TRACK_DIST,
    FACE_LOCK_TRACK_SEC,
    FOLLOW_CMD_TTL_SEC,
    FOLLOW_DETECTION_MAX_AGE_SEC,
    FOLLOW_DISTANCE_CM,
    FOLLOW_LOST_SEC,
    FOLLOW_MAX_SPEED,
    FOLLOW_RESUME_CM,
    FOLLOW_SEARCH_DWELL_SEC,
    OWW_COMMAND_SLEEP,
    OWW_COMMAND_STOP,
    SERVO_PAN,
    SERVO_TILT,
    STATE_FOLLOW_FACE,
    STATE_FOLLOW_LINE,
    STATE_IDLE,
)
from drivers import servo
from navigation.runtime import apply_shared_proximity_safety, hold_for_gyro_recal
from robot_logging import get_logger
from robot_support import require_mode_hardware, speak_status
from vision import robotcamera
from vision.pipeline import capture_bundle
from vision.vision_proc import MODE_FACE, MODE_LINE

# Sentinel matching findLineBW()'s "no line found" convention (vision/robotcamera.py) -- used when
# the vision process hasn't published a line_result yet (e.g. right after a mode switch).
_NO_LINE_RESULT = [1000.0, 1000.0]
logger = get_logger("behaviors/tracking")

_PHASE_SEARCH = "search"
_PHASE_TRACK = "track"
# Follow-face's lock on the first face it sees (behaviors/face_lock.py).
_face_lock = FaceLock(
    match_dist=FACE_LOCK_MATCH_DIST,
    track_dist=FACE_LOCK_TRACK_DIST,
    track_sec=FACE_LOCK_TRACK_SEC,
    lost_sec=FACE_LOCK_LOST_SEC,
    template_alpha=FACE_LOCK_TEMPLATE_ALPHA,
)
_face_state: dict = {}


def run_line_follow_mode(
    *,
    picam,
    sensorHub,
    mapper,
    imuReader,
    imu_age,
    metrics,
    servokit,
    telemetry,
    tof_state,
    verbalCommand,
    stuck_state,
    headless_test,
    follow_line_fn,
    servo_pan_channel,
    proximity_left_forward_cm,
    proximity_left_lateral_cm,
    proximity_right_forward_cm,
    proximity_right_lateral_cm,
    proximity_sensor_pitch_down_deg,
    publish_tof_telemetry_fn,
    frame_buffer=None,
    vision_proxy=None,
):
    if not require_mode_hardware(
        "line follow",
        picam=picam,
        sensorHub=sensorHub,
        vision_proxy=vision_proxy,
        require_camera_hw=True,
        require_proximity_hw=True,
    ):
        navigation.allStop()
        sleep(0.2)
        return STATE_IDLE

    imageNew = None
    if vision_proxy is not None:
        vision_proxy.set_mode(MODE_LINE)
        lineResult = vision_proxy.latest_line_result() or _NO_LINE_RESULT
    else:
        image = robotcamera.takePicture(picam)
        lineResult, imageNew = robotcamera.findLineBW(image)
        if frame_buffer is not None:
            frame_buffer.put(imageNew)
    if not hold_for_gyro_recal("line", sensorHub):
        follow_line_fn(lineResult)
    apply_shared_proximity_safety(
        mode_label="line",
        servokit=servokit,
        mapper=mapper,
        imuReader=imuReader,
        imu_age=imu_age,
        metrics=metrics,
        stuck_state=stuck_state,
        sensorHub=sensorHub,
        servo_pan_channel=servo_pan_channel,
        proximity_left_forward_cm=proximity_left_forward_cm,
        proximity_left_lateral_cm=proximity_left_lateral_cm,
        proximity_right_forward_cm=proximity_right_forward_cm,
        proximity_right_lateral_cm=proximity_right_lateral_cm,
        proximity_sensor_pitch_down_deg=proximity_sensor_pitch_down_deg,
        publish_tof_telemetry_fn=publish_tof_telemetry_fn,
        telemetry_service=telemetry,
        tof_state=tof_state,
    )
    if stuck_state.get("escape_gave_up"):
        # Corner escape (requested by the spin-bind streak) exhausted: stop rather than grind on.
        stuck_state["escape_gave_up"] = False
        logger.warning("line follow: corner escape gave up -> idle")
        speak_status("I cannot get out")
        navigation.allStop()
        return STATE_IDLE
    if not headless_test and imageNew is not None:
        cv2.imshow("Image", imageNew)
        cv2.waitKey(1)
    if verbalCommand == OWW_COMMAND_STOP:
        if not headless_test:
            cv2.destroyAllWindows()
        navigation.allStop()
        return STATE_IDLE
    return STATE_FOLLOW_LINE


def reset_face_follow():
    """Fresh follow-face session (robotmain, on every follow-face entry): no lock, searching from here.
    `settled_ts`: when the last search spin finished; only frames captured after it count. `frame_ts`: the
    capture ts of the last face result acted on. `bearing_deg` (+ = right) / `range_cm`: the locked face's
    last; `cmd`: the (left, right) velocity being re-sent. `drive`: person_chase.new_drive()."""
    _face_lock.reset()
    _face_state.clear()
    _face_state.update(
        phase=_PHASE_SEARCH, settled_ts=0.0, frame_ts=None, look_since=monotonic(), last_seen_ts=None,
        bearing_deg=0.0, range_cm=None, range_source="", cmd=(0.0, 0.0), drive=new_drive(), stall_ref=None,
        moving=False, log_ts=0.0,
    )


def _faces_now(picam, vision_proxy, frame_buffer, follow_face_fn):
    """(boxes, embeddings, embedder, frame_ts, annotated image or None), or None with no camera. A vision
    result older than FOLLOW_DETECTION_MAX_AGE_SEC reads as no faces (a stalled vision process stops it).
    frame_ts is None on the legacy in-process path, where every call is a fresh capture."""
    if vision_proxy is not None:
        vision_proxy.set_mode(MODE_FACE)
        frame_ts = vision_proxy.latest_meta_ts()
        age = vision_proxy.latest_faces_age_sec()
        if frame_ts is None or age is None or age > FOLLOW_DETECTION_MAX_AGE_SEC:
            return [], [], False, frame_ts, None
        boxes, _names, embeddings, embedder = vision_proxy.latest_faces_embedded()
        return boxes, embeddings, embedder, frame_ts, None
    if picam is None:
        return None
    # COLOUR, full frame: capture_bundle().bgr, not robotcamera.takePicture(), which returns the
    # line-follow crop in grey (it fed the recogniser a grey, bottom-cropped image once).
    image = capture_bundle(picam).bgr
    annotated, boxes, embeddings, embedder = follow_face_fn(image)
    if frame_buffer is not None:
        frame_buffer.put(annotated)
    return boxes, embeddings, embedder, None, annotated


def _enter_search(state, now, reason):
    if state["phase"] != _PHASE_SEARCH:
        logger.info("follow-face: %s -> searching", reason)
    navigation.allStop()
    state.update(phase=_PHASE_SEARCH, look_since=now, drive=new_drive(), cmd=(0.0, 0.0), stall_ref=None,
                 moving=False)


def _exit_face_follow(headless_test, reason, say=None):
    logger.info("follow-face: exiting (%s)", reason)
    if not headless_test:
        cv2.destroyAllWindows()
    navigation.allStop()
    if say:
        speak_status(say)
    return STATE_IDLE


def run_face_follow_mode(
    *,
    picam,
    sensorHub,
    mapper,
    imuReader,
    servokit,
    verbalCommand,
    headless_test,
    follow_face_fn,
    frame_buffer=None,
    vision_proxy=None,
):
    """One tick of follow-face: follow-me's closed-loop steering after the locked face.

    TRACK re-plans on every new face result with person_chase.plan_drive (differential steering from the
    face's bearing, speed from its range, FOLLOW_DISTANCE_CM / FOLLOW_RESUME_CM, the 8x8 hold) and re-sends
    the command in between through navigation.steerDrive (forward gated, FOLLOW_CMD_TTL_SEC deadman). The
    locked face out of view for FOLLOW_LOST_SEC -> stop and SEARCH: spin FACE_FOLLOW_SEARCH_STEP_DEG toward
    where it was last seen, look FOLLOW_SEARCH_DWELL_SEC, repeat. The lock itself is released after
    FACE_LOCK_LOST_SEC, and then the next face seen is locked. A forward stall gives up to idle. The head
    stays where robotmain aimed it (up at faces); no map writes.
    """
    if verbalCommand in (OWW_COMMAND_STOP, OWW_COMMAND_SLEEP):
        return _exit_face_follow(headless_test, "stop")
    if not require_mode_hardware(
        "face follow",
        picam=picam,
        sensorHub=sensorHub,
        vision_proxy=vision_proxy,
        require_camera_hw=True,
        require_proximity_hw=True,
    ):
        navigation.allStop()
        sleep(0.2)
        return STATE_IDLE
    state = _face_state
    if not state:
        reset_face_follow()

    faces = _faces_now(picam, vision_proxy, frame_buffer, follow_face_fn)
    if faces is None:
        return _exit_face_follow(headless_test, "camera unavailable")
    boxes, embeddings, embedder, frame_ts, annotated = faces
    now = monotonic()

    # Only a face result from a frame captured after the last search spin, and not one already acted on.
    fresh = frame_ts is None or (frame_ts > state["settled_ts"] and frame_ts != state["frame_ts"])
    box = None
    if fresh:
        state["frame_ts"] = frame_ts
        box, event = _face_lock.update(boxes, embeddings, now, embedder=embedder)
        if event == "locked":
            logger.info("follow-face: locked on a face%s", "" if embedder else " (no embedder: largest face)")
        elif event == "released":
            logger.info("follow-face: lost the face for %.0f s -- the next face seen is locked", FACE_LOCK_LOST_SEC)
    if box is not None:
        distance_array = sensorHub.latest_distance_array() if sensorHub is not None else None
        tilt = servo.last_requested_angle(SERVO_TILT) or CAM_HOME_TILT_DEG
        pan = servo.last_requested_angle(SERVO_PAN) or CAM_HOME_PAN_DEG
        state["bearing_deg"] = face_bearing_deg(box)
        state["range_cm"], state["range_source"] = face_range_cm(box, distance_array, tilt, pan)
        state["last_seen_ts"] = now
        if state["phase"] == _PHASE_SEARCH:
            state["phase"] = _PHASE_TRACK
            logger.info("follow-face: face found (bearing %+.1f deg) -> tracking", state["bearing_deg"])

    if state["phase"] == _PHASE_SEARCH:
        if now - state["look_since"] >= FOLLOW_SEARCH_DWELL_SEC:
            turn = FACE_FOLLOW_SEARCH_STEP_DEG if state["bearing_deg"] >= 0.0 else -FACE_FOLLOW_SEARCH_STEP_DEG
            logger.info("follow-face: searching -> turning %+.0f deg", turn)
            _turn_toward(turn, mapper=mapper, imuReader=imuReader, encoderTracker=None, sensorHub=sensorHub,
                         label="follow-face-search")
            state["settled_ts"] = state["look_since"] = monotonic()
        else:
            sleep(0.03)
        return STATE_FOLLOW_FACE

    # ---- TRACK ----
    if box is None and (state["last_seen_ts"] is None or now - state["last_seen_ts"] > FOLLOW_LOST_SEC):
        _enter_search(state, now, "face out of view for %.1fs" % FOLLOW_LOST_SEC)
        return STATE_FOLLOW_FACE
    if box is not None:
        # Re-plan on news only; between results the last command is re-sent (renewing its TTL).
        close, close_info = _close_ahead(sensorHub)
        cmd = plan_drive(
            state["drive"], label="follow-face", bearing_deg=state["bearing_deg"], range_cm=state["range_cm"],
            stop_cm=FOLLOW_DISTANCE_CM, resume_cm=FOLLOW_RESUME_CM, max_speed=FOLLOW_MAX_SPEED,
            close=close, close_info=close_info,
        )
        state["cmd"] = cmd
        if now - state["log_ts"] >= 1.0:
            state["log_ts"] = now
            logger.info(
                "follow-face: bearing %+.1f deg range %s cm (%s) -> L %.2f R %.2f%s", state["bearing_deg"],
                "?" if state["range_cm"] is None else "%.0f" % state["range_cm"], state["range_source"],
                cmd[0], cmd[1], " (spin)" if state["drive"]["spinning"] else "",
            )

    left, right = state["cmd"]
    if stalled(state, sensorHub, now, driving_forward=(left + right) > 0.0 and left * right >= 0.0):
        return _exit_face_follow(headless_test, "forward stall", say="I am stuck")
    if left == 0.0 and right == 0.0:
        if state["moving"]:
            navigation.allStop()
            state["moving"] = False
    elif hold_for_gyro_recal("follow-face", sensorHub):
        state.update(moving=False, stall_ref=None)  # held still on purpose: not a stall
    else:
        navigation.steerDrive(left, right, ttl_sec=FOLLOW_CMD_TTL_SEC)
        state["moving"] = True
    if not headless_test and annotated is not None:
        cv2.imshow("Image", annotated)
        cv2.waitKey(1)
    sleep(0.03)
    return STATE_FOLLOW_FACE
