# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Manual-drive mapping (`robo manual-map`, web "Manual Map").

The operator drives with the ordinary hold-to-move jog (web pad / arrow keys / `robo jog`; WASD aims
the camera); this state's only jobs are to let the mapping worker write the grid while they do (see
`mapping.runtime._MAP_WRITE_STATES`), keep the map saved, and run a 360-degree 8x8 scan on request.

Jog, its deadman and its forward cliff/obstacle gate are all untouched -- robotmain still owns them.
The scan is explore's own full-surround look (`_viewpoint_surround_sweep`: 4 x pan sweep + 90deg CW
spin), minus the autonomous drive toward a spotted tag. It blocks this tick for ~10-15 s.

Tags are marked continuously, but only while the robot is stationary (`_stationary_for_marking`),
through the same quality-gated `auto_mark_visible_tags` explore uses: a better sighting replaces a
worse one, so parking in front of a tag improves it.
"""

from __future__ import annotations

from time import monotonic

import navigation
from behaviors.explore import _viewpoint_surround_sweep
from behaviors.localize import auto_mark_visible_tags
from config import (
    CAM_HOME_PAN_DEG,
    EXPLORE_MAP_SAVE_EVERY_SEC,
    MANUAL_MAP_MARK_EVERY_SEC,
    MANUAL_MAP_MARK_MOVE_DEG,
    MANUAL_MAP_MARK_MOVE_IN,
    MANUAL_MAP_MARK_STILL_SEC,
    OWW_COMMAND_SCAN360,
    RELOC_FIX_MAX_PAN_OFFSET_DEG,
    SERVO_PAN,
    STATE_IDLE,
    STATE_MANUAL_MAP,
)
from drivers.servo import head_moved_at, last_requested_angle
from robot_logging import get_logger
from robot_support import require_mode_hardware, require_motion_ok, speak_status
from vision.vision_proc import MODE_APRILTAG

logger = get_logger("behaviors/manual_map")


def _measured_motion(state, sensor_hub, now) -> bool:
    """True if the wheels or gyro heading moved (or can't be read) since the reference sample.
    Fails closed: no encoder/IMU data counts as moving. Updates state["motion_ref"] and
    state["last_motion_ts"]."""
    enc = sensor_hub.latest_encoder() if sensor_hub is not None else None
    imu = sensor_hub.latest_imu() if sensor_hub is not None else None
    if not enc or not imu:
        state["motion_ref"] = None
        state["last_motion_ts"] = now
        return True
    cur = (
        float(enc.get("left_inches", 0.0)),
        float(enc.get("right_inches", 0.0)),
        float(imu.get("heading_deg_total", imu.get("heading_deg", 0.0))),
    )
    ref = state.get("motion_ref")
    moved = (
        ref is None
        or abs(cur[0] - ref[0]) + abs(cur[1] - ref[1]) > float(MANUAL_MAP_MARK_MOVE_IN)
        or abs(cur[2] - ref[2]) > float(MANUAL_MAP_MARK_MOVE_DEG)
    )
    if moved:
        state["motion_ref"] = cur
        state["last_motion_ts"] = now
    return moved


def _stationary_for_marking(state, moving, now, sensor_hub=None) -> bool:
    """True once the wheels, gyro and head have all been still for MANUAL_MAP_MARK_STILL_SEC and the
    pan is centred. Stillness is measured (`_measured_motion`), so coasting after key release delays
    marking until the chassis has really stopped. The window exceeds MARK_TAG_STALE_SEC, so a tags
    frame the marker accepts was captured after the settle. The pan check mirrors
    auto_mark_visible_tags's own refusal (which logs on every call), so a camera jog doesn't spam
    the journal."""
    measured = _measured_motion(state, sensor_hub, now)
    if moving or measured or (now - head_moved_at()) < MANUAL_MAP_MARK_STILL_SEC:
        return False
    if (now - state.get("last_motion_ts", now)) < MANUAL_MAP_MARK_STILL_SEC:
        return False
    pan = last_requested_angle(SERVO_PAN)
    return pan is not None and abs(CAM_HOME_PAN_DEG - pan) <= float(RELOC_FIX_MAX_PAN_OFFSET_DEG)


def run_manual_map_mode(
    *,
    sensorHub,
    mapper,
    servokit,
    verbalCommand,
    servo_pan_channel,
    vision_proxy=None,
    marked_tag_ids=None,
    moving_fn=lambda: False,
    mark_state=None,
):
    """Called every main-loop tick while `mainState == STATE_MANUAL_MAP`. STOP never reaches here
    (robotmain handles it first, saves the map and returns to idle)."""
    if marked_tag_ids is None:
        marked_tag_ids = set()
    if mark_state is None:
        mark_state = {}
    if vision_proxy is not None:
        vision_proxy.set_mode(MODE_APRILTAG)  # deduped; the marker below and the 360 scan both need it
    if verbalCommand == OWW_COMMAND_SCAN360:
        if not (
            require_motion_ok("360 scan", sensorHub)
            and require_mode_hardware("360 scan", sensorHub=sensorHub, require_proximity_hw=True)
        ):
            return STATE_MANUAL_MAP
        logger.info("manual map: 360 scan start")
        speak_status("Scanning")
        completed = _viewpoint_surround_sweep(
            mapper, servokit, sensorHub, servo_pan_channel, vision_proxy, marked_tag_ids,
            approach_new_tags=False,
        )
        mark_state.clear()
        mapper.save()
        if not completed:
            navigation.allStop()
            logger.info("manual map: 360 scan cut short")
            return STATE_IDLE
        logger.info("manual map: 360 scan done")
        return STATE_MANUAL_MAP
    now = monotonic()
    if (
        _stationary_for_marking(mark_state, moving_fn(), now, sensorHub)
        and (now - mark_state.get("last_mark_ts", 0.0)) >= MANUAL_MAP_MARK_EVERY_SEC
    ):
        mark_state["last_mark_ts"] = now
        auto_mark_visible_tags(mapper, vision_proxy, marked_tag_ids)
    mapper.maybe_save(EXPLORE_MAP_SAVE_EVERY_SEC)
    return STATE_MANUAL_MAP
