# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Security mode (`robo security`): patrol the map with scan's patrol and react to people.

The movement is behaviors/scan.py's `patrol_tick` (map stops, lines and arcs, a look around at each
stop), run without map writes. Every detector frame is watched for a person, including those taken
during the patrol's blocking moves (behaviors/security_watch.py). After the move the robot turns to
face the newest sighting and holds there, stopped, until nobody has been seen for
SECURITY_HOLD_LOST_SEC, then patrols on. A hold lasts at most SECURITY_HOLD_MAX_SEC; after that
sightings are ignored for SECURITY_HOLD_REST_SEC. Separately, a face or a person/dog in view raises an
alert at most once per SECURITY_FACE_ALERT_COOLDOWN_SEC: the picture is always saved; an unknown face,
or a person unless every face in view is recognised, is also sent to ntfy and stops the robot to say
"Alert intruder!". The look at each stop runs the AprilTag detector (for tag fixes) instead of the
person detector, for its few seconds.
"""

from __future__ import annotations

from time import monotonic, sleep

import cv2
import numpy as np

import navigation
from behaviors.halloween import _turn_toward
from behaviors.person_chase import imu_heading_deg
from behaviors.scan import new_scan_state, patrol_tick
from behaviors.security_watch import PersonWatch, plan_reaction
from config import (
    OWW_COMMAND_SLEEP,
    OWW_COMMAND_STOP,
    SECURITY_FACE_ALERT_COOLDOWN_SEC,
    SECURITY_FACE_CHECK_EVERY_LOOPS,
    SECURITY_HOLD_MAX_SEC,
    SECURITY_HOLD_REST_SEC,
    SECURITY_OBJECT_CHECK_EVERY_LOOPS,
    STATE_IDLE,
    STATE_SECURITY,
)
from robot_logging import get_logger
from robot_speech import speak
from robot_support import (
    capture_image_bundle,
    known_faces_only,
    object_alert_sends,
    require_mode_hardware,
    security_face_alert,
    security_object_alert,
)
from vision import facedetect, persondetect
from vision.vision_proc import MODE_SECURITY

logger = get_logger("behaviors/security")


def init_security_mode():
    persondetect.init()


def run_security_mode(
    *,
    picam,
    sensorHub,
    mapper,
    imuReader,
    encoderTracker,
    metrics,
    servokit,
    verbalCommand,
    security_last_alert_ts,
    security_loop_count,
    security_state,
    servo_pan_channel,
    frame_buffer=None,
    vision_proxy=None,
    marked_tag_ids=None,
):
    if not require_mode_hardware(
        "security",
        picam=picam,
        sensorHub=sensorHub,
        vision_proxy=vision_proxy,
        require_camera_hw=True,
        require_proximity_hw=True,
    ):
        navigation.allStop()
        sleep(0.2)
        return STATE_IDLE, security_last_alert_ts, security_loop_count

    image_rgb = None
    proxy_boxes = proxy_names = proxy_detections = None
    if vision_proxy is not None:
        # Stage 4: face + person/object detection already ran in the vision process (MODE_SECURITY
        # runs both -- see vision_proc.py). No per-loop camera round-trip here at all.
        vision_proxy.set_mode(MODE_SECURITY)
        proxy_boxes, proxy_names = vision_proxy.latest_faces()
        proxy_detections = vision_proxy.latest_detections()
    else:
        bundle = capture_image_bundle(picam, "Security mode vision unavailable without camera")
        if bundle is None:
            navigation.allStop()
            sleep(0.2)
            return STATE_IDLE, security_last_alert_ts, security_loop_count
        if frame_buffer is not None:
            frame_buffer.put(bundle.bgr)
        image_rgb = bundle.rgb

    def _alert_snapshot():
        """Lazily materialize an RGB frame for alert snapshots. The in-process path already has
        one; the vision-process path decodes the latest streamed JPEG -- no extra camera round-trip,
        since that frame was already captured for the stream."""
        nonlocal image_rgb
        if image_rgb is not None:
            return image_rgb
        if vision_proxy is None:
            return None
        jpeg = vision_proxy.latest_frame_jpeg()
        if not jpeg:
            return None
        bgr = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            return None
        image_rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        return image_rgb

    now = monotonic()
    security_loop_count += 1

    if (security_loop_count % SECURITY_FACE_CHECK_EVERY_LOOPS) == 0:
        if vision_proxy is not None:
            boxes, names = (proxy_boxes or []), (proxy_names or [])
        else:
            boxes, names = facedetect.detectFaces(image_rgb)
        if len(boxes) > 0 and (now - security_last_alert_ts) >= SECURITY_FACE_ALERT_COOLDOWN_SEC:
            snapshot = _alert_snapshot()
            if snapshot is not None:
                security_face_alert(snapshot, names)
            else:
                logger.warning("security: face alert triggered but no frame available to save")
            if not known_faces_only(names):
                navigation.allStop()
                speak("Alert intruder!")
            security_last_alert_ts = now

    if (security_loop_count % SECURITY_OBJECT_CHECK_EVERY_LOOPS) == 0:
        if vision_proxy is not None:
            detections = proxy_detections or []
        else:
            detections = persondetect.detect_targets(image_rgb, targets=("person", "dog"))
        # Already held to config.DETECT_MIN_SCORES, the same bar as the stream's boxes.
        detections = [d for d in detections if d["label"] in ("person", "dog")]
        if len(detections) > 0 and (now - security_last_alert_ts) >= SECURITY_FACE_ALERT_COOLDOWN_SEC:
            # Faces in view decide whether the alert is sent and spoken (object_alert_sends).
            if vision_proxy is not None:
                face_names = proxy_names or []
            else:
                _, face_names = facedetect.detectFaces(image_rgb)
            snapshot = _alert_snapshot()
            if snapshot is not None:
                security_object_alert(snapshot, detections, face_names)
            else:
                logger.warning("security: object alert triggered but no frame available to save")
            if object_alert_sends(detections, face_names):
                navigation.allStop()
                speak("Alert intruder!")
            security_last_alert_ts = now

    # Face a person seen in any frame since the last tick, mid-turn ones included, and hold there.
    holding = False
    if vision_proxy is not None:
        if security_state["watch"] is None:
            security_state["watch"] = PersonWatch(vision_proxy, sensorHub)
            security_state["watch"].start()
            security_state["handled_ts"] = now
        was_holding = security_state["holding_since"] is not None
        sighting = security_state["watch"].latest()
        action, turn = plan_reaction(security_state, sighting, imu_heading_deg(sensorHub), now)
        if action == "turn":
            logger.info(
                "security: person at %+.0f deg -> turning to face them%s", turn, "" if was_holding else ", holding"
            )
            _turn_toward(turn, mapper=mapper, imuReader=imuReader, encoderTracker=encoderTracker,
                         sensorHub=sensorHub, label="security-face")
        elif action == "hold":
            if not was_holding:
                logger.info("security: person ahead -> holding")
            navigation.allStop()
        elif action == "lost":
            logger.info("security: nobody seen for %.0fs -> patrolling", now - security_state["last_seen_ts"])
        elif action == "timeout":
            logger.info("security: held %.0fs -> patrolling, ignoring sightings for %.0fs",
                        SECURITY_HOLD_MAX_SEC, SECURITY_HOLD_REST_SEC)
        holding = action in ("turn", "hold")

    if not holding:
        if security_state.get("patrol") is None:
            security_state["patrol"] = new_scan_state()
        keep_going = patrol_tick(
            "security", security_state["patrol"], mapper=mapper, servokit=servokit, imuReader=imuReader,
            encoderTracker=encoderTracker, sensorHub=sensorHub, servo_pan_channel=servo_pan_channel,
            vision_proxy=vision_proxy, marked_tag_ids=marked_tag_ids if marked_tag_ids is not None else set(),
            map_writes=False, vision_mode=MODE_SECURITY,
        )
        if not keep_going:
            logger.info("security: patrol ended -> idle")
            mapper.save()
            mapper.set_current_path([])
            navigation.allStop()
            return STATE_IDLE, security_last_alert_ts, security_loop_count
    if (metrics.loop_count % 25) == 0:
        mapper.save()
    sleep(0.10)
    if verbalCommand in (OWW_COMMAND_STOP, OWW_COMMAND_SLEEP):
        logger.info("stopping security")
        mapper.save()
        mapper.set_current_path([])
        navigation.allStop()
        return STATE_IDLE, security_last_alert_ts, security_loop_count
    return STATE_SECURITY, security_last_alert_ts, security_loop_count
