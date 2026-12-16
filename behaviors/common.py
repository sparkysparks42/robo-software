# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import math
from time import sleep

import navigation
from config import (
    APRILTAG_APPROACH_SPEED_CLOSER,
    APRILTAG_APPROACH_SPEED_CLOSER_DIAMETER_PX,
    APRILTAG_APPROACH_SPEED_FAR,
    APRILTAG_APPROACH_SPEED_FINAL,
    APRILTAG_APPROACH_SPEED_FINAL_DIAMETER_PX,
    APRILTAG_APPROACH_SPEED_NEAR,
    APRILTAG_APPROACH_SPEED_NEAR_DIAMETER_PX,
    APRILTAG_SUCCESS_DIAMETER_PX,
    CAMERA_CX,
    CAMERA_PX_SCALE,
    OWW_COMMAND_TEST_MOVE_BOX,
    OWW_COMMAND_TEST_MOVE_CROSS,
)
from robot_logging import get_logger
from robot_speech import speak
from vision import facedetect

logger = get_logger("behaviors/common")

prevDirection = navigation.CW
tagLost = 0
prevTag = 0

def followCamLine(lineResult):
    global prevDirection
    controlP = 0.005
    offsetP = 0.001
    angle = lineResult[0]
    offset = lineResult[1]
    if (abs(angle) > 999):
        if (prevDirection == navigation.CW):
            navigation.robotSpin(-10)
        else:
            navigation.robotSpin(10)
        sleep(0.1)
    else:
        turnCorrect = (angle*controlP)+(-offset*offsetP)
        turnCorrect = 1 / turnCorrect
        if (angle > 0):
            prevDirection = navigation.CW
        else:
            prevDirection = navigation.CCW
        navigation.robotMove(turnCorrect)


def followAprilTag(tags):
    global tagLost, prevTag
    p = .5
    # The diameter thresholds are pixels in the 640x480 image (config.CAMERA_PX_REF_FX_BY_MODEL); scaled
    # so they keep their range at the current image scale.
    success_diameter = APRILTAG_SUCCESS_DIAMETER_PX * CAMERA_PX_SCALE
    if len(tags) > 0:
        tag = tags[0]
        tagLost = 0
        prevTag = tag
    else:
        if prevTag == 0:
            logger.debug("no tag")
            return False
        elif tagLost <= 2 and prevTag != 0:
            tagLost = tagLost + 1
            tag = prevTag
        else:
            logger.debug("no tag")
            tagLost = 0
            prevTag = 0
            return False

    if isinstance(tag, int):
        logger.warning("no usable tag")
        return False

    a = tag.corners[0]
    c = tag.corners[2]
    d = math.sqrt((a[0] - c[0])**2 + (a[1] - c[1])**2)
    logger.debug("tag diameter = %s", d)
    x = tag.center[0]
    # Steer toward the optical axis (CAMERA_CX), not the frame midpoint: on the OV9281 the principal
    # point is ~34px right of centre. Normalised by the 640x480 image's half-width (320px), scaled to
    # the current image, so the gain p per degree of bearing is unchanged.
    delta = (x - CAMERA_CX) / (320.0 * CAMERA_PX_SCALE)
    turnCorrect = p * delta
    logger.debug("delta = %s", delta)
    logger.debug("turn correct = %s", turnCorrect)

    if d >= success_diameter:
        navigation.allStop()
        logger.info("apriltag success: reached tag diameter=%.1f threshold=%.1f", d, success_diameter)
        tagLost = 0
        prevTag = 0
        return True

    approach_speed = APRILTAG_APPROACH_SPEED_FAR
    if d >= APRILTAG_APPROACH_SPEED_FINAL_DIAMETER_PX * CAMERA_PX_SCALE:
        approach_speed = APRILTAG_APPROACH_SPEED_FINAL
    elif d >= APRILTAG_APPROACH_SPEED_CLOSER_DIAMETER_PX * CAMERA_PX_SCALE:
        approach_speed = APRILTAG_APPROACH_SPEED_CLOSER
    elif d >= APRILTAG_APPROACH_SPEED_NEAR_DIAMETER_PX * CAMERA_PX_SCALE:
        approach_speed = APRILTAG_APPROACH_SPEED_NEAR
    logger.debug("apriltag approach speed=%.2f", approach_speed)

    if abs(turnCorrect) < 1e-6:
        navigation.forwardDrive(approach_speed, approach_speed)
    else:
        navigation.robotMove((1/turnCorrect), speed=approach_speed)
    return False


def followFace(image):
    """Legacy in-process path (PROC_VISION_PROCESS=0): detect + annotate inline, for follow-face's steering
    (behaviors/tracking.py). Returns (annotated image, boxes, embeddings, embedder loaded)."""
    boxes, names, embeddings = facedetect.detect_faces_embedded(image)
    image = facedetect.overlayBoxesNames(image, boxes, names)
    return image, boxes, embeddings, facedetect.has_embedder()


TEST_MOVE_BOX_STEPS = [
    ('drive', 24.0), ('spin', -90.0), ('drive', 24.0), ('spin', -90.0),
    ('drive', 24.0), ('spin', -90.0), ('drive', 24.0), ('spin', -90.0),
]

# 2026-08-05: lowered from MAX_SPEED (1.0 drive/spin) and 0.7/0.9 -- track accelerations were
# still too aggressive for this wood floor even after softening the ramp itself (SPIN_RAMP_UP_IN).
# Operator call; not a hardware-measured calibration value.
TEST_MOVE_BOX_DRIVE_SPEED = 0.8
TEST_MOVE_BOX_SPIN_SPEED = 0.8

# 2026-08-06: steps used to run back-to-back with no pause. A spin immediately following a braked
# drive starts with the chassis still carrying residual momentum from that drive -- several
# move_box SPINCONSIST lines show unusually large L/R imbalance (e.g. +1.33in) consistent with a
# still-settling chassis at spin-start. SPIN_COAST_COMP_DEG (config.py) was calibrated from
# standalone spins starting at rest, so a spin that starts already moving likely coasts further
# than that fixed compensation assumes -- a plausible explanation for move_box's turns visually
# over-rotating while `robo spin -90 .8` (always from rest) lands accurately on the same surface.
# This pause is diagnostic, to test that theory by removing the variable, not yet a proven fix.
TEST_STEP_SETTLE_SEC = 2.0
TEST_MOVE_CROSS_DRIVE_SPEED = 0.8
TEST_MOVE_CROSS_SPIN_SPEED = 0.8

TEST_MOVE_CROSS_STEPS = [
    ('drive', 12.0), ('drive', -12.0), ('spin', -90.0),
    ('drive', 12.0), ('drive', -12.0), ('spin', -90.0),
    ('drive', 12.0), ('drive', -12.0), ('spin', -90.0),
    ('drive', 12.0), ('drive', -12.0), ('spin', -90.0),
]


def _reset_motion_odometry_baseline(imuReader, encoderTracker, sensorHub=None):
    if imuReader is not None:
        try:
            imuReader.pop_heading_delta_deg(max_abs_deg=1e9)
        except Exception as imu_err:
            logger.warning("test odom imu reset failed: %s", imu_err)
    if sensorHub is not None:
        try:
            sensorHub.reset_encoder_zero()
            return
        except Exception as encoder_err:
            logger.warning("test odom sensor hub encoder reset failed: %s", encoder_err)
    if encoderTracker is not None:
        try:
            encoderTracker.zero()
        except Exception as encoder_err:
            logger.warning("test odom encoder reset failed: %s", encoder_err)


def _apply_test_motion_odometry(step_label, mapper, imuReader, encoderTracker, sensorHub=None, apply_odometry_fn=None):
    if mapper is None or apply_odometry_fn is None:
        return None
    imu_age = imuReader.latest_age_sec() if imuReader is not None else None
    odom = apply_odometry_fn(
        mode_label=step_label,
        mapper=mapper,
        imuReader=imuReader,
        imu_age=imu_age,
        encoderTracker=encoderTracker,
        sensorHub=sensorHub,
    )
    mapper.save()
    return odom


def _run_test_steps(
    steps,
    step_label,
    spoken_label,
    mapper=None,
    imuReader=None,
    encoderTracker=None,
    sensorHub=None,
    speed=None,
    drive_speed=None,
    spin_speed=None,
    apply_odometry_fn=None,
):
    actual_drive_speed = navigation.MAX_SPEED if speed is None else speed
    if drive_speed is not None:
        actual_drive_speed = drive_speed
    actual_spin_speed = actual_drive_speed if spin_speed is None else spin_speed
    speak(f"Running {spoken_label}")
    if mapper is not None:
        mapper.reset_map()
        mapper.save()
    logger.info("test mode: starting %s routine (fused odometry)", spoken_label)
    total_steps = len(steps)
    for idx, (kind, value) in enumerate(steps, start=1):
        if kind == 'drive':
            logger.info("test mode: step %d/%d drive %+.1f in", idx, total_steps, value)
            _reset_motion_odometry_baseline(imuReader, encoderTracker, sensorHub=sensorHub)
            navigation.robotDriveDistance(value, speed=actual_drive_speed)
            _apply_test_motion_odometry(
                step_label,
                mapper,
                imuReader,
                encoderTracker,
                sensorHub=sensorHub,
                apply_odometry_fn=apply_odometry_fn,
            )
        else:
            logger.info("test mode: step %d/%d spin %+.1f deg", idx, total_steps, value)
            _reset_motion_odometry_baseline(imuReader, encoderTracker, sensorHub=sensorHub)
            navigation.robotSpin(value, speed=actual_spin_speed)
            _apply_test_motion_odometry(
                step_label,
                mapper,
                imuReader,
                encoderTracker,
                sensorHub=sensorHub,
                apply_odometry_fn=apply_odometry_fn,
            )
        # Diagnostic settle pause (2026-08-06) -- see TEST_STEP_SETTLE_SEC above. Skipped after the
        # last step: nothing follows it, so there is nothing to settle for.
        if idx < total_steps and TEST_STEP_SETTLE_SEC > 0.0:
            sleep(TEST_STEP_SETTLE_SEC)
    navigation.allStop()
    logger.info("test mode: %s routine complete", spoken_label)
    speak(f"{spoken_label.title()} complete")


def run_selected_test_routine(
    test_cmd,
    mapper=None,
    imuReader=None,
    encoderTracker=None,
    sensorHub=None,
    speed=None,
    apply_odometry_fn=None,
):
    if test_cmd == OWW_COMMAND_TEST_MOVE_BOX:
        _run_test_steps(
            TEST_MOVE_BOX_STEPS,
            'test-box',
            'test move box',
            mapper=mapper,
            imuReader=imuReader,
            encoderTracker=encoderTracker,
            sensorHub=sensorHub,
            drive_speed=(TEST_MOVE_BOX_DRIVE_SPEED if speed is None else speed),
            spin_speed=TEST_MOVE_BOX_SPIN_SPEED,
            apply_odometry_fn=apply_odometry_fn,
        )
        return True
    if test_cmd == OWW_COMMAND_TEST_MOVE_CROSS:
        _run_test_steps(
            TEST_MOVE_CROSS_STEPS,
            'test-cross',
            'test move cross',
            mapper=mapper,
            imuReader=imuReader,
            encoderTracker=encoderTracker,
            sensorHub=sensorHub,
            drive_speed=(TEST_MOVE_CROSS_DRIVE_SPEED if speed is None else speed),
            spin_speed=TEST_MOVE_CROSS_SPIN_SPEED,
            apply_odometry_fn=apply_odometry_fn,
        )
        return True
    return False
