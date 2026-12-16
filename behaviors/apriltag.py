# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import cv2

from vision import apriltag
import navigation

from behaviors.common import followAprilTag
from behaviors.scan import new_scan_state, patrol_tick
from config import OWW_COMMAND_STOP, SCAN_CLEAR_SPIN_SPEED, STATE_APRIL_TAG, STATE_IDLE
from navigation.runtime import (
    apply_measured_motion_odometry,
    apply_shared_proximity_safety,
    command_spin_deg_to_map_heading_deg,
    hold_for_gyro_recal,
)
from robot_logging import get_logger
from robot_support import capture_image_bundle, require_mode_hardware, speak_status
from vision.vision_proc import MODE_APRILTAG
from vision.vision_proxy import tags_as_objects

logger = get_logger("behaviors/apriltag")


def run_apriltag_mode(
    *,
    picam,
    at_detector,
    sensorHub,
    encoderTracker,
    mapper,
    imuReader,
    imu_age,
    metrics,
    servokit,
    telemetry,
    tof_state,
    verbalCommand,
    headless_test,
    search_mode,
    spin_accum_deg,
    stuck_state,
    servo_pan_channel,
    proximity_left_forward_cm,
    proximity_left_lateral_cm,
    proximity_right_forward_cm,
    proximity_right_lateral_cm,
    proximity_sensor_pitch_down_deg,
    publish_tof_telemetry_fn,
    frame_buffer=None,
    vision_proxy=None,
    last_tags_ts=0.0,
    patrol_state=None,
):
    """AprilTag search (`robo apriltag`): spin in place a full turn looking for a tag, then patrol the map
    with scan's patrol (behaviors/scan.py, no map writes) until one comes into view; then approach it.
    `search_mode` is "spin", "patrol" or "approach"; `patrol_state` is the caller's patrol dict, reset
    when the spin hands over."""
    if patrol_state is None:
        patrol_state = {}
    if not require_mode_hardware(
        "apriltag",
        picam=picam,
        sensorHub=sensorHub,
        vision_proxy=vision_proxy,
        require_camera_hw=True,
        require_proximity_hw=True,
    ):
        navigation.allStop()
        return STATE_IDLE, "spin", 0.0, last_tags_ts

    imageNew = None
    current_tags_ts = None
    if vision_proxy is not None:
        # Stage 4: the vision process already detected AND annotated (its own frame_slot carries
        # the overlay) -- this path only needs the tag metadata to steer with.
        vision_proxy.set_mode(MODE_APRILTAG)
        tags = tags_as_objects(vision_proxy.latest_tags())
        current_tags_ts = vision_proxy.latest_meta_ts()
    else:
        bundle = capture_image_bundle(picam, "April tag follow unavailable without camera")
        if bundle is None:
            navigation.allStop()
            return STATE_IDLE, "spin", 0.0, last_tags_ts
        tags = apriltag.Find(at_detector, bundle.gray)
        imageNew = apriltag.Overlay(tags, bundle.rgb.copy())
        if frame_buffer is not None:
            frame_buffer.put(cv2.cvtColor(imageNew, cv2.COLOR_RGB2BGR))
    april_tag_reached = False
    patrol_ended = False

    if len(tags) > 0:
        if search_mode != "approach":
            logger.info("apriltag search: tag found -> switching to approach mode")
            # Brake, not coast, before the graduated approach begins (2026-08-09). A tag can be
            # spotted mid-patrol (search_mode == "patrol"), where the patrol may already have the
            # chassis moving. Switching straight
            # into followAprilTag()'s much slower commanded speed does not cancel that momentum --
            # it just changes the TARGET velocity, and the chassis coasts down to it over a beat.
            # Observed on hardware: a tag found mid-ramp-up (already at ~0.73 commanded speed) kept
            # closing distance fast enough after the switch to "approach speed=0.35" that it covered
            # 4.58 in in one report interval and lost the tag before the next fresh reading could
            # react. A short brake here kills that carried-over momentum before the approach's own
            # speed ramp takes over, so the first graduated-speed command starts from near-zero
            # instead of from whatever the prior behavior had already spun the chassis up to.
            navigation.allStop(brake=True)
        search_mode = "approach"
        # Freshness gate, vision_proxy path only (2026-08-09): the legacy in-process path captures
        # a fresh frame every call, so it needs no gating -- one call is already one fresh sample.
        # But once nothing blocks the main loop (unlike the spin/scan search sub-modes above, which
        # are self-throttled by their own blocking primitives), it free-runs far faster than the
        # vision process's ~10 Hz publish rate. Without this gate, followAprilTag() re-evaluates and
        # re-issues a steering decision against the SAME stale reading several times before a new
        # one arrives -- observed on hardware: tag diameter jumped 151->217 (44%) between two
        # consecutive FRESH readings while ~8 stale reissues held a constant "far away, full speed"
        # assessment in between, which is the mechanism behind a real, observed overshoot. Gating
        # here restores the old synchronous design's invariant: exactly one steering decision per
        # fresh detection.
        if vision_proxy is None or current_tags_ts != last_tags_ts:
            hold_for_gyro_recal("apriltag", sensorHub)
            april_tag_reached = followAprilTag(tags)
            if current_tags_ts is not None:
                last_tags_ts = current_tags_ts
        # The proximity/overhead safety check is NOT gated on freshness -- it must keep running
        # every main-loop iteration regardless of whether the tag reading is new, exactly as before
        # (and now MORE often than the old synchronous design did, since nothing throttles this main
        # loop to vision's cadence any more).
        if not april_tag_reached:
            apply_shared_proximity_safety(
                mode_label="apriltag",
                servokit=servokit,
                mapper=mapper,
                imuReader=imuReader,
                imu_age=imu_age,
                metrics=metrics,
                encoderTracker=encoderTracker,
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
    elif search_mode == "spin":
        search_spin_deg = -15.0
        if sensorHub is not None:
            sensorHub.reset_encoder_zero()
        elif encoderTracker is not None:
            encoderTracker.zero()
        if imuReader is not None:
            imuReader.pop_heading_delta_deg(max_abs_deg=1e9)
        navigation.robotSpin(search_spin_deg, speed=SCAN_CLEAR_SPIN_SPEED)
        apply_measured_motion_odometry(
            "apriltag-search-spin",
            mapper,
            imuReader,
            encoderTracker,
            sensorHub=sensorHub,
            fallback_inches=0.0,
            fallback_heading_deg=command_spin_deg_to_map_heading_deg(search_spin_deg),
        )
        spin_accum_deg += abs(search_spin_deg)
        logger.debug("apriltag search spin accumulated_deg=%.1f", spin_accum_deg)
        if spin_accum_deg >= 360.0:
            search_mode = "patrol"
            # The full turn just looked everywhere from here: no in-place localize search first.
            patrol_state.clear()
            patrol_state.update(new_scan_state(localized=True))
            logger.info("apriltag search: full spin complete -> patrolling the map")
    else:
        if not patrol_state:
            patrol_state.update(new_scan_state(localized=True))
        patrol_ok = patrol_tick(
            "apriltag-search", patrol_state, mapper=mapper, servokit=servokit, imuReader=imuReader,
            encoderTracker=encoderTracker, sensorHub=sensorHub, servo_pan_channel=servo_pan_channel,
            vision_proxy=vision_proxy, marked_tag_ids=set(), map_writes=False,
        )
        patrol_ended = not patrol_ok

    next_state = STATE_APRIL_TAG
    if april_tag_reached:
        search_mode = "spin"
        spin_accum_deg = 0.0
        last_tags_ts = 0.0
        next_state = STATE_IDLE
    elif patrol_ended:
        # The patrol said why (no map, nowhere to go, stuck) and has stopped; end the search.
        logger.warning("apriltag search: patrol ended -> idle")
        search_mode = "spin"
        spin_accum_deg = 0.0
        last_tags_ts = 0.0
        next_state = STATE_IDLE
        navigation.allStop()
    elif stuck_state.get("escape_gave_up"):
        # Corner-escape exhausted: abandon the search rather than grind against a wall unattended.
        stuck_state["escape_gave_up"] = False
        logger.warning("apriltag search: corner escape gave up -> idle")
        speak_status("I cannot get out")
        search_mode = "spin"
        spin_accum_deg = 0.0
        last_tags_ts = 0.0
        next_state = STATE_IDLE
        navigation.allStop()

    if not headless_test and imageNew is not None:
        cv2.imshow("Image", imageNew)
        cv2.waitKey(1)

    if verbalCommand == OWW_COMMAND_STOP:
        search_mode = "spin"
        spin_accum_deg = 0.0
        last_tags_ts = 0.0
        next_state = STATE_IDLE
        if not headless_test:
            cv2.destroyAllWindows()
        navigation.allStop()

    return next_state, search_mode, spin_accum_deg, last_tags_ts
