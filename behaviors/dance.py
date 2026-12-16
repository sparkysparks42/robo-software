# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Cancellation-aware dance ticks; each randomized swing has bounded IMU feedback."""
import math
import random
from time import monotonic

import config as cfg
import navigation
from drivers import servo
from mapping.head_geometry import (
    camera_yaw_deg,
    pan_for_camera_yaw_deg,
    sensor_elevation_deg,
    tilt_for_sensor_elevation_deg,
)
from navigation.dance_sway import DanceSway
from robot_logging import get_logger

logger = get_logger("behaviors/dance")


def new_dance_state():
    return {"active": False}


def stop_dance(state, outputs=None):
    if not state.get("active"):
        return
    # Clear ownership only after cleanup succeeds, allowing the guarded exit to retry.
    navigation.allStop(brake=True)
    if outputs is not None and "laser" in outputs.names():
        outputs.set("laser", False)
    state["active"] = False
    logger.info("dance ended; motors stopped and laser off")


def run_dance_mode(*, state, servokit, outputs=None, sensor_hub=None, now=None):
    now = monotonic() if now is None else now
    if navigation.abort_requested():
        stop_dance(state, outputs)
        return cfg.STATE_IDLE
    if not state["active"]:
        state.update(active=True, started=now, last=now, phase=0.0, head_at=now, source=None,
                     sway=DanceSway(), swing_sign=1, swing_pending=True, next_swing_phase=0.0,
                     head_yaw=camera_yaw_deg(cfg.CAM_HOME_PAN_DEG),
                     head_elevation=sensor_elevation_deg(cfg.CAM_HOME_TILT_DEG))
        if outputs is not None and "laser" in outputs.names():
            outputs.set("laser", True)
        else:
            logger.warning("dance: laser output unavailable; continuing without laser")
        logger.info("dance started: limit=%s, swings %.1f–%.1f deg, full-spin chance %.0f%%, fixed %.1f BPM",
                    f"{cfg.DANCE_DURATION_SEC:.1f}s" if cfg.DANCE_DURATION_SEC > 0 else "until STOP",
                    cfg.DANCE_SWING_MIN_DEG, cfg.DANCE_SWING_MAX_DEG,
                    cfg.DANCE_FULL_SPIN_PROBABILITY * 100, cfg.DANCE_BPM)
    if cfg.DANCE_DURATION_SEC > 0 and now - state["started"] >= cfg.DANCE_DURATION_SEC:
        stop_dance(state, outputs)
        return cfg.STATE_IDLE
    bpm = cfg.DANCE_BPM
    dt = max(0.0, now - state["last"])
    # A late tick expires the motion lease; end instead of resuming a missed sequence.
    if dt > 0.5:
        stop_dance(state, outputs)
        return cfg.STATE_IDLE
    state["last"] = now
    state["phase"] += dt * bpm / 60.0
    if state["source"] is None:
        logger.info("dance rhythm: fixed %.1f BPM; head bob alternates at 60 BPM", bpm)
        state["source"] = "fixed"
    phase = state["phase"]
    # Larger turns span several beats. Once an endpoint is reached, brake and wait
    # for the next beat before starting a new randomly sized swing on the other side.
    target = None
    if state["swing_pending"] and phase >= state["next_swing_phase"]:
        if random.random() < cfg.DANCE_FULL_SPIN_PROBABILITY:
            target = state["sway"].offset(sensor_hub) + random.choice((-360.0, 360.0))
            logger.info("dance move: full 360-degree spin")
        else:
            target = state["swing_sign"] * random.uniform(cfg.DANCE_SWING_MIN_DEG, cfg.DANCE_SWING_MAX_DEG)
            state["swing_sign"] *= -1
        state["swing_pending"] = False
    try:
        reached = state["sway"].tick(sensor_hub, now, target_offset=target)
    except Exception as err:
        logger.warning("dance motion update failed; ending dance safely: %s", err)
        stop_dance(state, outputs)
        return cfg.STATE_IDLE
    if reached and not state["swing_pending"]:
        state["swing_pending"] = True
        state["next_swing_phase"] = math.floor(phase) + 1.0
    if now >= state["head_at"]:
        head_dt = max(0.0, now - state["head_at"] + 1.0 / max(1.0, cfg.DANCE_HEAD_HZ))
        state["head_at"] = now + 1.0 / max(1.0, cfg.DANCE_HEAD_HZ)
        yaw = camera_yaw_deg(cfg.CAM_HOME_PAN_DEG) + cfg.DANCE_HEAD_YAW_DEG * math.sin(
            2 * math.pi * phase / cfg.DANCE_HEAD_SWAY_BEATS)
        elevation = (sensor_elevation_deg(cfg.CAM_HOME_TILT_DEG) + cfg.DANCE_HEAD_ELEVATION_OFFSET_DEG
                     + cfg.DANCE_HEAD_BOB_DEG * math.sin(2 * math.pi * phase / cfg.DANCE_HEAD_BOB_BEATS))
        # Bound physical slew as well as position; wider amplitudes must not snap the head.
        step = cfg.DANCE_HEAD_MAX_RATE_DEG_SEC * head_dt
        yaw = state["head_yaw"] + max(-step, min(step, yaw - state["head_yaw"]))
        elevation = state["head_elevation"] + max(-step, min(step, elevation - state["head_elevation"]))
        pan = max(cfg.CAM_PAN_MIN_DEG, min(cfg.CAM_PAN_MAX_DEG, pan_for_camera_yaw_deg(yaw)))
        tilt = max(cfg.CAM_TILT_MIN_DEG, min(cfg.CAM_TILT_MAX_DEG, cfg.AUTONOMOUS_TILT_MAX_DEG,
                                         tilt_for_sensor_elevation_deg(elevation)))
        state["head_yaw"], state["head_elevation"] = camera_yaw_deg(pan), sensor_elevation_deg(tilt)
        servo.servoJump(servokit, cfg.SERVO_PAN, pan)
        servo.servoJump(servokit, cfg.SERVO_TILT, tilt)
    return cfg.STATE_DANCE
