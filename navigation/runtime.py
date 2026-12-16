# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import random
from time import monotonic, sleep

import config
import navigation
from config import (
    CAM_HOME_PAN_DEG,
    CAMERA_OBSTACLE_STOP_ENABLE,
    ENCODER_ODOMETRY_TRACK_WIDTH_CM,
    ESCAPE_COOLDOWN_SEC,
    ESCAPE_ENABLE,
    ESCAPE_MAX_CONSECUTIVE_FAILURES,
    ESCAPE_REBIND_TRAVEL_RESET_IN,
    ESCAPE_SPIN_BIND_STREAK,
    FLOOR_SENSOR_GLITCH_SEC,
    IMU_MAX_SAMPLE_AGE_SEC,
    IMU_STATIONARY_ACTIVE_RECAL_ENABLE,
    IMU_STATIONARY_RECAL_HOLD_SEC,
    IMU_USE_FOR_DEAD_RECKONING,
    MOTION_MIN_SPEED_MANUAL,
    PRIMITIVE_DRIVE_SPEED,
    PROXIMITY_EDGE_BACKUP_IN,
    PROXIMITY_EDGE_DISTANCE_CM,
    PROXIMITY_EDGE_TURN_DEG,
    PROXIMITY_EDGE_TURN_RANDOM_DEG,
    SCAN_CLEAR_SPIN_SPEED,
    SCAN_FORWARD_SPEED,
    SCAN_OVERHEAD_ENABLE,
    SCAN_OVERHEAD_HALF_WIDTH_CM,
    SCAN_OVERHEAD_MAX_HEIGHT_CM,
    SCAN_OVERHEAD_MIN_HEIGHT_CM,
    SCAN_OVERHEAD_MIN_ZONES,
    SCAN_OVERHEAD_STOP_DISTANCE_CM,
    SCAN_OVERHEAD_STOP_ENABLE,
    SCAN_STOP_DISTANCE_IN,
    SCAN_TURN_AWAY_MIN_DIFF_CM,
    SERVO_TILT,
    SPIN_CLOSED_LOOP_CORRECTION_GAIN,
    SPIN_CLOSED_LOOP_DEADBAND_DEG,
    SPIN_CLOSED_LOOP_ENABLE,
    SPIN_CLOSED_LOOP_MAX_ITERS,
    SPIN_CLOSED_LOOP_MIN_CORRECTION_DEG,
    TILT_STOP_BACKUP_IN,
    TILT_STOP_PENDING_MAX_SEC,
)
from drivers import servo
from drivers.hazard import FloorGlitchFilter
from drivers.imu_stationary import bias_needs_recal
from mapping.motion_estimator import apply_fused_roam_odometry, latest_sensor_snapshot
from mapping.sweep import detect_forward_overhead_hazard, sensor_elevation_deg
from robot_cancellation import wait_cancelled
from robot_logging import get_logger

logger = get_logger("navigation/runtime")

_INVALID_PROXIMITY_READING = {"valid": False, "distance_cm": -1.0, "status": -1}
# The roam loop's own floor-dropout filter (config.py FLOOR_SENSOR_*): short dropouts ride on the
# last good reading, longer ones pause driving here.
_floor_filter = FloorGlitchFilter(FLOOR_SENSOR_GLITCH_SEC)


_PROXIMITY_SETTLE_POLL_SEC = 0.005

# The cliff/obstacle gate for manual forward drive (jog fwd, robo drive, robo arc). On unless a
# robot's config_local.py sets MANUAL_DRIVE_SAFETY = False. config.py deliberately has no entry, so a
# missing or misspelled setting leaves the gate on.
MANUAL_DRIVE_SAFETY = bool(getattr(config, "MANUAL_DRIVE_SAFETY", True))


def read_settled_proximity(sensorHub, settle_sec=0.50, min_fresh_samples=8, max_wait_sec=1.0):
    """Wait for the ALREADY-RUNNING ~20Hz proximity poll loop to produce `min_fresh_samples`
    genuinely new readings (distinct by their own timestamp), then return the best of them.

    2026-08-28: this used to force `samples` separate synchronous `refresh_proximity_now()` IPC
    calls -- each one a real round trip through the i2c-commands thread, competing for the shared
    bus lock, and (before the 2026-08-27 fix below) a crash risk if the proxy returned None
    mid-hazard-recovery. There was never a good reason to force those reads: `_run_proximity`
    (see AGENTS.md's sensor/I2C architecture section) is already sampling at ~20Hz on its own
    thread and publishing every sample to the same shared snapshot this function can just read
    for free. This instead watches that already-flowing stream for `min_fresh_samples` distinct
    new timestamps -- the exact same "wait for real fresh data, not one lucky sample" guarantee
    the old forced-read version was going for, at zero extra bus cost and with no i2c-commands
    round trip at all. `max_wait_sec` bounds the wait so a genuinely stalled proximity thread
    fails closed (synthetic invalid reading) instead of hanging hazard recovery forever.

    `sensorHub.latest_proximity()` can legitimately return `None` (the proxy's snapshot payload
    may not have a `proximity` key yet -- see `proximity_diagnose_missing()`'s existence, which
    exists to explain exactly this); those reads are simply skipped rather than trusted, same
    fail-closed discipline as the crash fix below.
    """
    if sensorHub is None:
        raise RuntimeError("sensor hub required for settled proximity read")
    sleep(max(0.0, float(settle_sec)))
    seen_ts = set()
    fresh_readings = []
    target = max(1, int(min_fresh_samples))
    deadline = monotonic() + max(0.0, float(max_wait_sec))
    while len(fresh_readings) < target and monotonic() < deadline:
        reading = sensorHub.latest_proximity()
        if reading is not None:
            ts = reading.get("ts")
            if ts is not None and ts not in seen_ts:
                seen_ts.add(ts)
                fresh_readings.append(reading)
        sleep(_PROXIMITY_SETTLE_POLL_SEC)
    if len(fresh_readings) < target:
        # Timed out short of the required distinct-sample count -- e.g. the poll thread stalled
        # and kept republishing one stale timestamp. Trusting whatever partial data we did see
        # would defeat the reason for requiring several fresh samples in the first place, so this
        # fails closed exactly like the all-None case below rather than accepting a near-miss.
        return dict(_INVALID_PROXIMITY_READING)
    valid_readings = [r for r in fresh_readings if bool(r.get("valid"))]
    if valid_readings:
        return max(valid_readings, key=lambda r: float(r.get("distance_cm", -1.0)))
    if fresh_readings:
        return fresh_readings[-1]
    return dict(_INVALID_PROXIMITY_READING)


def apply_test_motion_odometry(mode_label, mapper, imuReader, imu_age=None, encoderTracker=None, sensorHub=None):
    odom = apply_fused_roam_odometry(
        mode_label=mode_label,
        mapper=mapper,
        imuReader=imuReader,
        imu_age=imu_age,
        encoderTracker=encoderTracker,
        sensorHub=sensorHub,
        imu_use_for_dead_reckoning=IMU_USE_FOR_DEAD_RECKONING,
        imu_max_sample_age_sec=IMU_MAX_SAMPLE_AGE_SEC,
        encoder_track_width_cm=ENCODER_ODOMETRY_TRACK_WIDTH_CM,
        consumer="robotmain",
    )
    mapper.save()
    return odom


def command_spin_deg_to_map_heading_deg(command_deg):
    return -float(command_deg)


def apply_measured_motion_odometry(
    mode_label,
    mapper,
    imuReader,
    encoderTracker,
    *,
    sensorHub=None,
    fallback_inches=0.0,
    fallback_heading_deg=0.0,
    encoder_track_width_cm=0.0,
):
    imu_age = imuReader.latest_age_sec() if imuReader is not None else None
    odom = apply_fused_roam_odometry(
        mode_label=mode_label,
        mapper=mapper,
        imuReader=imuReader,
        imu_age=imu_age,
        encoderTracker=encoderTracker,
        sensorHub=sensorHub,
        imu_use_for_dead_reckoning=IMU_USE_FOR_DEAD_RECKONING,
        imu_max_sample_age_sec=IMU_MAX_SAMPLE_AGE_SEC,
        encoder_track_width_cm=encoder_track_width_cm,
        consumer="robotmain",
    )
    # `flush_motion_estimate` (MappingWorker, mapping/runtime.py) drains the estimator's "mapping"
    # consumer AND applies whatever it reads directly to mapper.pose as a side effect -- it is not a
    # passive peek. A background thread inside the SAME MappingWorker drains that identical "mapping"
    # consumer on its own periodic tick (mode_label="mapping" by default), applying it too. The two
    # share one cursor by construction (mapping/runtime.py hardcodes consumer="mapping" regardless of
    # mode_label), so between them nothing is ever lost -- whichever runs first gets the delta and
    # applies it; the other legitimately reads zero, not "nothing happened".
    #
    # The bug (found 2026-08-06, operator reproduced with a plain `robo drive 50`): the fallback
    # below could NOT tell "zero because the background poll just won the race" from "zero because
    # nothing happened", and treated both as license to apply an ADDITIONAL, independent
    # fallback_inches on top of whatever the background poll had already applied moments earlier --
    # doubling a real move's distance on the map. Confirmed on a `robo drive 50`: the background
    # thread's incremental "mapping odom fused" ticks had already carried ~42in of the pose delta
    # DURING the drive, then the fallback added the full 49.35in measured distance again, landing
    # the mapped pose at ~99.6in for a commanded 50in drive.
    #
    # Fix: the fallback is only safe when there is NO racing background consumer to be fooled by --
    # i.e. only for a mapper that lacks flush_motion_estimate (a bare/legacy mapper with no
    # MappingWorker background thread). Whenever flush_motion_estimate exists, trust it completely;
    # it is the same single-writer cursor the background thread uses, so nothing needs a backstop.
    has_background_flush = hasattr(mapper, "flush_motion_estimate")
    mapped_odom = mapper.flush_motion_estimate(mode_label=mode_label) if has_background_flush else odom
    if (
        not has_background_flush
        and abs(float(mapped_odom.get("travel_inches", 0.0))) <= 1e-6
        and abs(float(mapped_odom.get("heading_delta_deg", 0.0))) <= 1e-6
        and (abs(float(fallback_inches)) > 0.0 or abs(float(fallback_heading_deg)) > 0.0)
    ):
        mapper.apply_odometry_delta_inches(inches=float(fallback_inches), heading_delta_deg=float(fallback_heading_deg))
        logger.debug(
            "%s odom fallback travel_in=%.3f heading_delta_deg=%.2f",
            mode_label, float(fallback_inches), float(fallback_heading_deg),
        )
    mapper.save()
    return odom


def turn_away_sign(left_reading, right_reading, min_diff_cm: float):
    """Which way to turn to face AWAY from the nearer side. +1 = CW/right, -1 = CCW/left, 0 = unsure.

    Uses the RELATIVE difference between the two floor sensors, not their absolute distance. That is
    the point: an obstacle met at an angle can sit above both downward beams and trip neither
    threshold, while still making one sensor read consistently nearer than the other. Without this
    the roam loop turned a fixed direction and would sometimes turn INTO the thing it had just
    stopped for (operator, 2026-08-04).

    Returns 0 when either reading is invalid or the two are within min_diff_cm -- a coin-flip
    difference is worse than the caller's existing default, so abstain and let it stand.
    """
    if not left_reading or not right_reading:
        return 0
    if not bool(left_reading.get("valid", False)) or not bool(right_reading.get("valid", False)):
        return 0
    left_cm = float(left_reading.get("distance_cm", -1.0))
    right_cm = float(right_reading.get("distance_cm", -1.0))
    if left_cm < 0.0 or right_cm < 0.0:
        return 0
    if abs(left_cm - right_cm) < float(min_diff_cm):
        return 0
    return 1 if left_cm < right_cm else -1


def tie_break_turn_sign(stuck_state):
    """Alternate the turn direction when the floor sensors cannot pick one. +1 = CW/right.

    A tie used to default to right every time, so a robot nosed squarely into something turned
    right, hit it again, and turned right again -- the random turn AMOUNT varied the angle but never
    the side, so it could grind against the same obstacle indefinitely. Alternating cannot loop that
    way and, unlike a coin flip, is still predictable from the journal.
    """
    last = int(stuck_state.get("tie_turn_sign", -1) or -1)
    sign = -last
    stuck_state["tie_turn_sign"] = sign
    return sign


def init_escape_state(stuck_state):
    """Corner-escape bookkeeping, carried in the same dict as the encoder stuck counters."""
    stuck_state.setdefault("escape_direction", 0)
    stuck_state.setdefault("last_escape_ts", 0.0)
    stuck_state.setdefault("escape_requested", None)
    stuck_state.setdefault("escape_gave_up", False)
    stuck_state.setdefault("escape_fail_streak", 0)
    stuck_state.setdefault("escape_aborted", False)
    stuck_state.setdefault("escape_relocated", False)
    stuck_state.setdefault("tie_turn_sign", -1)
    stuck_state.setdefault("spin_bind_streak", 0)
    stuck_state.setdefault("escape_end_pose", None)
    return stuck_state


def escape_on_cooldown(stuck_state):
    last_ts = float(stuck_state.get("last_escape_ts", 0.0))
    return last_ts > 0.0 and (monotonic() - last_ts) < float(ESCAPE_COOLDOWN_SEC)


def _map_pose_xy(mapper):
    """Map pose as (x_cm, y_cm), or None when the mapper cannot report one.

    MUST return None rather than a default. Until 2026-08-03 the caller below did
    `getattr(mapper, "pose", None)` and then `getattr(pose, "x_cm", 0.0)` -- and MappingWorker, the
    object every behavior actually holds, did not forward `pose`. So every hazard event recorded the
    origin, `spread_cm` was identically 0.0, and the displacement half of the thrash test could
    never fail. A missing pose must DISABLE the test, never silently pass it.
    """
    pose = getattr(mapper, "pose", None) if mapper is not None else None
    if pose is None:
        return None
    try:
        return float(pose.x_cm), float(pose.y_cm)
    except (AttributeError, TypeError, ValueError):
        return None


def _clear_escape_streak(stuck_state):
    """Wipe the re-bind streak once it has been spent on a give-up.

    robotmain builds ONE `shared_scan_stuck_state` at startup and hands the same dict to scan,
    security and apriltag search for the life of the process, so nothing resets on its own when a
    behavior ends. Without this, an exhausted streak would still be sitting there when the operator
    repositions robo and re-issues the behavior, and the next bind would give up immediately.
    Clearing `last_escape_ts` too means that fresh start is a plain request, not another re-bind.
    """
    stuck_state["escape_fail_streak"] = 0
    stuck_state["last_escape_ts"] = 0.0


def _travelled_since_last_escape_in(stuck_state, mapper):
    """Inches between where the last escape ended and where robo is now, or None if unknown.

    This is what distinguishes "the escape did not work" from "the escape worked, robo drove off,
    and got stuck somewhere else". Only the second is a new problem; treating it as a repeat is
    what made robo give up while it was winning (2026-08-03).
    """
    start = stuck_state.get("escape_end_pose")
    if start is None:
        return None
    xy = _map_pose_xy(mapper)
    if xy is None:
        return None
    return (((xy[0] - start[0]) ** 2 + (xy[1] - start[1]) ** 2) ** 0.5) / 2.54


def request_escape(mode_label, stuck_state, reason, mapper=None):
    """Flag that the corner-escape ladder should run.

    A request arriving INSIDE the cooldown means the previous escape did not hold. That used to be
    dropped on the floor with an "escape suppressed (cooldown)" line, so a false success could loop
    indefinitely with nothing counting the failures. It is now counted, and after
    ESCAPE_MAX_CONSECUTIVE_FAILURES robo stops and asks for help -- per safety rule 6 that is
    frequently the correct outcome rather than a bug to tune away.

    ...but only when robo is genuinely still in the same place. Measured 2026-08-03: an escape freed
    itself into 105 cm of open space, robo drove off, bound again 11 s later somewhere else, and the
    counter charged that to the previous escape and forced a give-up while it was winning. A bind
    after real travel is a NEW wedge, so the streak resets.
    """
    if not ESCAPE_ENABLE:
        return False
    if escape_on_cooldown(stuck_state):
        travelled_in = _travelled_since_last_escape_in(stuck_state, mapper)
        if travelled_in is not None and travelled_in >= float(ESCAPE_REBIND_TRAVEL_RESET_IN):
            logger.info(
                "%s escape bind after %.1f in of travel (>= %.1f) -- new wedge, not a "
                "repeat; streak reset reason=%s",
                mode_label, travelled_in, float(ESCAPE_REBIND_TRAVEL_RESET_IN), reason,
            )
            _clear_escape_streak(stuck_state)
            stuck_state["escape_requested"] = str(reason)
            return True
        streak = int(stuck_state.get("escape_fail_streak", 0)) + 1
        stuck_state["escape_fail_streak"] = streak
        if streak > int(ESCAPE_MAX_CONSECUTIVE_FAILURES):
            logger.warning(
                "%s escape FAILED %s times in the same place reason=%s -- giving up",
                mode_label, streak - 1, reason,
            )
            stuck_state["escape_gave_up"] = True
            _clear_escape_streak(stuck_state)
            return False
        logger.info(
            "%s escape re-try #%s reason=%s -- last escape did not hold", mode_label, streak, reason,
        )
        stuck_state["escape_requested"] = str(reason)
        return True
    stuck_state["escape_fail_streak"] = 0
    stuck_state["escape_requested"] = str(reason)
    return True


def maybe_run_escape(
    mode_label,
    stuck_state,
    *,
    servokit,
    mapper,
    imuReader,
    encoderTracker,
    sensorHub,
    servo_pan_channel,
):
    """Run the escape ladder if one was requested. Sets escape_gave_up when it is hopeless."""
    reason = stuck_state.get("escape_requested")
    if not reason:
        return
    stuck_state["escape_requested"] = None
    # Deferred import: navigation.escape imports this module at load time, so importing it here
    # (rather than at the top) keeps the dependency one-way.
    from navigation.escape import run_corner_escape

    escape_state = {
        "last_direction": int(stuck_state.get("escape_direction", 0)),
        "last_escape_ts": float(stuck_state.get("last_escape_ts", 0.0)),
    }
    freed = run_corner_escape(
        mode_label,
        servokit=servokit,
        mapper=mapper,
        imuReader=imuReader,
        encoderTracker=encoderTracker,
        sensorHub=sensorHub,
        servo_pan_channel=servo_pan_channel,
        escape_state=escape_state,
        trigger=str(reason),
    )
    stuck_state["escape_direction"] = int(escape_state.get("last_direction", 0))
    stuck_state["last_escape_ts"] = float(escape_state.get("last_escape_ts", monotonic()))
    # Where this escape left robo. The next bind is judged against it: if robo has travelled since,
    # that bind is a NEW wedge and must not be charged to this escape as a failure.
    stuck_state["escape_end_pose"] = _map_pose_xy(mapper)
    stuck_state["spin_bind_streak"] = 0
    if escape_state.get("aborted"):
        # An operator stop, not a failed escape. Do NOT set escape_gave_up: that path announces
        # "I cannot get out", which would be a lie about why robo stopped. The queued STOP token is
        # what returns the behavior to idle on the next main-loop tick; this just makes sure nothing
        # else drives in the meantime and that the next run starts clean.
        stuck_state["escape_aborted"] = True
        _clear_escape_streak(stuck_state)
        navigation.allStop()
    elif escape_state.get("relocated"):
        # Not free, but robo drove somewhere before meeting the next obstacle. That is a NEW problem,
        # not a robot beyond help: do not set escape_gave_up (which idles the behavior and announces
        # "I cannot get out"), and clear the streak so the next bind is judged on its own merits.
        stuck_state["escape_relocated"] = True
        _clear_escape_streak(stuck_state)
    elif not freed:
        stuck_state["escape_gave_up"] = True
        _clear_escape_streak(stuck_state)


def drain_navigation_events():
    while True:
        nav_event = navigation.poll_event()
        if nav_event is None:
            break
        logger.debug(
            "navigation event kind=%s reason=%s command_id=%s command_kind=%s detail=%s",
            nav_event.kind, nav_event.reason, nav_event.command_id, nav_event.command_kind, nav_event.detail,
        )


def run_primitive_spin(target_deg, spin_speed_arg, mapper, imuReader, encoderTracker, *, sensorHub=None):
    navigation.allStop()
    spin_speed = (
        navigation.MAX_SPEED
        if spin_speed_arg is None
        else max(MOTION_MIN_SPEED_MANUAL, min(abs(float(spin_speed_arg)), navigation.MAX_SPEED))
    )

    executed_total_deg = 0.0
    imu_total_deg = 0.0
    remaining_deg = float(target_deg)
    use_imu_spin_correction = bool(SPIN_CLOSED_LOOP_ENABLE and imuReader is not None and encoderTracker is None)
    if use_imu_spin_correction:
        max_iters = SPIN_CLOSED_LOOP_MAX_ITERS
    else:
        max_iters = 1
        if encoderTracker is not None:
            logger.debug("primitive spin: encoder-guided mode, skipping IMU correction loop")

    for i in range(max_iters):
        cmd_deg = remaining_deg if i > 0 else float(target_deg)
        if abs(cmd_deg) < SPIN_CLOSED_LOOP_MIN_CORRECTION_DEG and i > 0:
            logger.debug("primitive spin loop stop: tiny correction cmd_deg=%.2f", cmd_deg)
            break

        if use_imu_spin_correction and imuReader is not None:
            imuReader.pop_heading_delta_deg(max_abs_deg=1e9)

        navigation.robotSpin(cmd_deg, speed=spin_speed, min_speed=MOTION_MIN_SPEED_MANUAL)
        executed_total_deg += cmd_deg

        if use_imu_spin_correction and imuReader is not None:
            imu_step_deg = imuReader.pop_heading_delta_deg(max_abs_deg=1e9)
            imu_total_deg += imu_step_deg
            err_deg = float(target_deg) - imu_total_deg
            logger.debug(
                "primitive spin loop=%s imu_step_deg=%.2f imu_total_deg=%.2f "
                "cmd_deg=%.2f target_deg=%.2f remaining_err_deg=%.2f",
                i + 1, imu_step_deg, imu_total_deg, cmd_deg, float(target_deg), err_deg,
            )
            if abs(err_deg) <= SPIN_CLOSED_LOOP_DEADBAND_DEG:
                break
            remaining_deg = err_deg * SPIN_CLOSED_LOOP_CORRECTION_GAIN
        else:
            break

    apply_measured_motion_odometry(
        "primitive-spin",
        mapper,
        imuReader,
        encoderTracker,
        sensorHub=sensorHub,
        fallback_inches=0.0,
        fallback_heading_deg=command_spin_deg_to_map_heading_deg(executed_total_deg),
    )


def run_primitive_drive(inches, drive_speed_arg, mapper, imuReader, encoderTracker, *, sensorHub=None):
    navigation.allStop()
    primitive_drive_speed = max(
        MOTION_MIN_SPEED_MANUAL,
        min(float(PRIMITIVE_DRIVE_SPEED if drive_speed_arg is None else drive_speed_arg), navigation.MAX_SPEED),
    )
    logger.info("primitive drive start inches=%.3f speed=%.3f", float(inches), primitive_drive_speed)
    result = navigation.robotDriveDistance(
        float(inches), speed=primitive_drive_speed, min_speed=MOTION_MIN_SPEED_MANUAL,
        safety=MANUAL_DRIVE_SAFETY)
    measured_inches = float(result.detail.get("measured_inches", 0.0)) if result.detail else 0.0
    logger.info(
        "primitive drive result status=%s reason=%s measured_inches=%.3f",
        result.status, result.reason, measured_inches,
    )
    apply_measured_motion_odometry(
        "primitive-drive",
        mapper,
        imuReader,
        encoderTracker,
        sensorHub=sensorHub,
        fallback_inches=measured_inches,
        fallback_heading_deg=0.0,
    )
    return result


def run_primitive_arc(inches, turn_bias, arc_speed_arg, mapper, imuReader, encoderTracker, *, sensorHub=None):
    """`robo arc` — drive one encoder-terminated arc and report what the IMU says it did.

    This is the calibration instrument for the corner escape: the printed imu_deg per inch of arc,
    per bias, is what sets the escape's expectations (and confirms the reverse-arc sign convention
    in navigation/escape.py).
    """
    from navigation.escape import imu_heading_delta

    navigation.allStop()
    arc_speed = max(
        MOTION_MIN_SPEED_MANUAL,
        min(float(navigation.MAX_SPEED if arc_speed_arg is None else arc_speed_arg), navigation.MAX_SPEED),
    )
    logger.info(
        "primitive arc start inches=%+.3f bias=%+.3f speed=%.3f", float(inches), float(turn_bias), arc_speed,
    )
    if sensorHub is not None:
        sensorHub.reset_encoder_zero()
    elif encoderTracker is not None:
        encoderTracker.zero()
    imu_heading_delta(imuReader)
    # ARM THE FORWARD GATE (2026-08-03). This call omitted `safety`, whose default is False, so
    # `robo arc` was the ONE forward path on the robot that drove completely ungated -- it would
    # happily drive into an obstacle either floor sensor could see. Every other forward path is
    # gated: robotDriveDistance and forwardDrive default to safety=True (manual drive and jog pass
    # MANUAL_DRIVE_SAFETY), and the escape ladder's own arcs pass safety=(inches > 0.0). This now
    # matches the escape rule exactly, including leaving REVERSE arcs ungated -- both proximity sensors face forward and
    # pitch down, so gating a reverse arc on them would be theatre (see drivers/hazard.py).
    # Calibration in open space is unaffected: the gate only fires on a real hazard ahead.
    result = navigation.robotArcDistance(
        float(inches),
        float(turn_bias),
        speed=arc_speed,
        safety=(float(inches) > 0.0) and MANUAL_DRIVE_SAFETY,
        min_speed=MOTION_MIN_SPEED_MANUAL,
    )
    imu_deg, enc_deg, trusted = imu_heading_delta(imuReader)
    measured_inches = float(result.detail.get("measured_inches", 0.0)) if result.detail else 0.0
    logger.info(
        "primitive arc result status=%s reason=%s measured_inches=%.3f outer_inches=%.3f "
        "imu_deg=%+.2f enc_deg=%+.2f imu_trusted=%s",
        result.status,
        result.reason,
        measured_inches,
        float(result.detail.get("outer_inches", 0.0)) if result.detail else 0.0,
        imu_deg,
        enc_deg,
        trusted,
    )
    apply_measured_motion_odometry(
        "primitive-arc",
        mapper,
        imuReader,
        encoderTracker,
        sensorHub=sensorHub,
        fallback_inches=measured_inches,
        fallback_heading_deg=0.0,
    )
    return result


def hazard_turn_deg(mode_label, hazard_kind, hazard_sensor, left_reading, right_reading, stuck_state):
    """The turn-away spin after a hazard stop, in robotSpin sense (+ = CW/right).

    PROXIMITY_EDGE_TURN_DEG plus up to PROXIMITY_EDGE_TURN_RANDOM_DEG, away from `hazard_sensor`:
    "left" turns right, "right" turns left, "both" asks the floor sensors which side is nearer.
    """
    turn_deg = abs(float(PROXIMITY_EDGE_TURN_DEG)) + random.uniform(0.0, float(PROXIMITY_EDGE_TURN_RANDOM_DEG))
    if hazard_sensor == "right":
        return -turn_deg
    if hazard_sensor == "both":
        # Nothing in `hazard_sensor` says which way is clearer here -- "both" covers the overhead
        # guard and a two-sided cliff -- so it used to just turn right. Ask the floor sensors
        # which side is nearer and turn away from it; keep the old default when they disagree by
        # too little to trust.
        away = turn_away_sign(left_reading, right_reading, SCAN_TURN_AWAY_MIN_DIFF_CM)
        turn_deg = turn_deg * (away or tie_break_turn_sign(stuck_state))
        logger.info(
            "%s %s turn-away sign=%s left_cm=%s right_cm=%s turn_deg=%+.1f",
            mode_label,
            hazard_kind,
            away,
            (left_reading or {}).get("distance_cm"),
            (right_reading or {}).get("distance_cm"),
            turn_deg,
        )
    return turn_deg


def hazard_backup_and_turn(
    mode_label,
    hazard_kind,
    hazard_sensor,
    left_reading,
    right_reading,
    mapper,
    imuReader,
    encoderTracker,
    sensorHub,
    stuck_state,
    *,
    trigger_distance_cm=-1.0,
    trigger_threshold_cm=0.0,
    backup_speed,
    turn_speed,
    on_hazard_stop=None,
    backup_in=None,
):
    """Back up PROXIMITY_EDGE_BACKUP_IN (or `backup_in`), then spin away from the side that stopped us.

    The hazard response of every behavior (behaviors/route_drive.py, apply_shared_proximity_safety). The
    caller has already stopped the motors. Returns whether the IMU says the spin bound
    (`spin_bind_check`), or None when an operator stop landed between the two moves.
    """
    backup_in = abs(float(PROXIMITY_EDGE_BACKUP_IN if backup_in is None else backup_in))
    turn_deg = hazard_turn_deg(mode_label, hazard_kind, hazard_sensor, left_reading, right_reading, stuck_state)
    logger.info(
        "%s %s stop sensor=%s distance_cm=%.2f threshold_cm=%.2f backup_in=%.2f turn_deg=%.2f",
        mode_label,
        hazard_kind,
        hazard_sensor,
        float(trigger_distance_cm),
        float(trigger_threshold_cm),
        backup_in,
        turn_deg,
    )
    if sensorHub is not None:
        sensorHub.reset_encoder_zero()
    elif encoderTracker is not None:
        encoderTracker.zero()
    if imuReader is not None:
        imuReader.pop_heading_delta_deg(max_abs_deg=1e9)
    navigation.robotDriveDistance(-backup_in, speed=backup_speed)
    apply_measured_motion_odometry(
        f"{mode_label}-{hazard_kind}-backup",
        mapper,
        imuReader,
        encoderTracker,
        sensorHub=sensorHub,
        fallback_inches=-backup_in,
        fallback_heading_deg=0.0,
    )
    if sensorHub is not None:
        sensorHub.reset_encoder_zero()
    elif encoderTracker is not None:
        encoderTracker.zero()
    if imuReader is not None:
        imuReader.pop_heading_delta_deg(max_abs_deg=1e9)
    if navigation.abort_requested():
        logger.warning("%s %s hazard turn ABORTED by operator stop", mode_label, hazard_kind)
        navigation.allStop()
        return None
    # Optional caller-supplied hook: fires here, stopped and backed off but still facing
    # roughly the obstacle that triggered the stop, before the turn-away spin points the head
    # somewhere else. Only `behaviors/map_space.py` passes one -- scan/security/apriltag search
    # are unaffected (default None, no-op) so this cannot change their behavior or timing.
    if on_hazard_stop is not None:
        try:
            on_hazard_stop()
        except Exception as err:
            logger.error("%s %s on_hazard_stop callback failed: %s", mode_label, hazard_kind, err)
    # Zero the escape's private heading cursor so the bind check below measures only this spin.
    from navigation.escape import imu_heading_delta, spin_bind_check

    imu_heading_delta(imuReader)
    spin_result = navigation.robotSpin(turn_deg, speed=turn_speed)
    # Fast path: the spin reports success on encoder travel alone, so a wedged robot whose
    # tracks merely slipped looks fine here. Ask the IMU whether the chassis really turned.
    spin_bound = spin_bind_check(mode_label, turn_deg, imuReader, spin_result=spin_result)
    apply_measured_motion_odometry(
        f"{mode_label}-{hazard_kind}-turn",
        mapper,
        imuReader,
        encoderTracker,
        sensorHub=sensorHub,
        fallback_inches=0.0,
        fallback_heading_deg=command_spin_deg_to_map_heading_deg(turn_deg),
    )
    return bool(spin_bound)


def recover_from_tilt_stop(
    mode_label,
    mapper,
    imuReader,
    encoderTracker,
    sensorHub,
    stuck_state,
    *,
    backup_speed,
    turn_speed,
    on_hazard_stop=None,
):
    """After the controller's tilt safety stop (TILT_STOP_*): back off and turn away. None if no stop.

    Takes the pending stop from `navigation.pop_tilt_stop` (so one stop is handled once, whichever
    behavior sees it), then runs the shared hazard recovery with TILT_STOP_BACKUP_IN and the raised
    side as the hazard side: a raised left track turns right. The retry cap lives in the controller:
    the stop that reaches TILT_STOP_MAX_STOPS is never pending here, it ends the behavior instead.
    Returns hazard_backup_and_turn's result (None also when an operator stop cut it short).
    """
    detail = navigation.pop_tilt_stop(TILT_STOP_PENDING_MAX_SEC)
    if detail is None:
        return None
    navigation.allStop()
    if navigation.abort_requested():
        return None
    sensors = {}
    if sensorHub is not None:
        try:
            sensors = sensorHub.latest_proximities() or {}
        except Exception as err:
            logger.error("%s tilt turn-away read failed: %s", mode_label, err)
    logger.warning(
        "%s tilt stop %.1f deg (side %s, stop %s): backing off %.1f in and turning away",
        mode_label, float(detail.get("tilt_deg", 0.0)), detail.get("side"), detail.get("count_in_window"),
        float(TILT_STOP_BACKUP_IN),
    )
    return hazard_backup_and_turn(
        mode_label,
        "tilt",
        str(detail.get("side", "both")),
        sensors.get("left"),
        sensors.get("right"),
        mapper,
        imuReader,
        encoderTracker,
        sensorHub,
        stuck_state if stuck_state is not None else {},
        trigger_distance_cm=-1.0,
        trigger_threshold_cm=float(detail.get("threshold_deg", 0.0)),
        backup_speed=backup_speed,
        turn_speed=turn_speed,
        on_hazard_stop=on_hazard_stop,
        backup_in=TILT_STOP_BACKUP_IN,
    )


def hold_for_gyro_recal(mode_label, sensorHub) -> bool:
    """Every driving behavior calls this before it starts a move (audits/2026-09-20-heading.md option 1,
    wiring B): once the gyro bias is stale (bias_needs_recal), stop and hold still for
    IMU_STATIONARY_RECAL_HOLD_SEC so the stationary gate gets a clean window to re-estimate it. Continuous
    driving has no natural still moment otherwise. True if it held; a `robo stop` cuts the hold short."""
    latest_imu = getattr(sensorHub, "latest_imu", None)
    if not IMU_STATIONARY_ACTIVE_RECAL_ENABLE or latest_imu is None:
        return False
    if not bias_needs_recal(latest_imu()):
        return False
    navigation.allStop()
    logger.info("%s: gyro bias stale, holding %.1fs before the next move", mode_label, IMU_STATIONARY_RECAL_HOLD_SEC)
    wait_cancelled(float(IMU_STATIONARY_RECAL_HOLD_SEC), navigation.abort_requested, sleep)
    return True


def apply_shared_proximity_safety(
    mode_label,
    servokit,
    mapper,
    imuReader,
    imu_age,
    metrics,
    *,
    encoderTracker=None,
    stuck_state=None,
    sensorHub=None,
    servo_pan_channel=None,
    proximity_left_forward_cm=0.0,
    proximity_left_lateral_cm=0.0,
    proximity_right_forward_cm=0.0,
    proximity_right_lateral_cm=0.0,
    proximity_sensor_pitch_down_deg=0.0,
    publish_tof_telemetry_fn=None,
    telemetry_service=None,
    tof_state=None,
    on_hazard_stop=None,
    forward_speed=None,
    turn_speed=None,
    overhead_stop_distance_cm=None,
):
    # None -> the shared SCAN_* defaults every existing caller (scan/security/apriltag search) has
    # always used; only a caller that explicitly passes a value (`robo map`, see MAP_ROAM_SPEED)
    # sees any change -- same "optional override, default preserves prior behavior" shape as
    # `on_hazard_stop` above.
    hazard_backup_speed = SCAN_FORWARD_SPEED if forward_speed is None else forward_speed
    hazard_turn_speed = SCAN_CLEAR_SPIN_SPEED if turn_speed is None else turn_speed
    # Same shape again: None -> SCAN_OVERHEAD_STOP_DISTANCE_CM; only halloween passes a longer reach.
    overhead_stop_cm = float(
        SCAN_OVERHEAD_STOP_DISTANCE_CM if overhead_stop_distance_cm is None else overhead_stop_distance_cm
    )
    if sensorHub is None:
        raise RuntimeError("sensor hub required for shared proximity safety")
    snapshot = latest_sensor_snapshot(sensorHub)
    scan_reading = snapshot.get("proximity") if snapshot is not None else None
    if scan_reading is None:
        # 2026-08-28: this used to force a synchronous refresh_proximity_now() IPC call here.
        # Removed -- trust the already-running ~20Hz proximity poll loop the same way
        # read_settled_proximity() now does (see its docstring): if the passive snapshot has no
        # proximity sample yet, that IS the current ground truth, not a reason to force an extra
        # bus transaction. Fail closed with a synthetic invalid reading instead.
        scan_reading = dict(_INVALID_PROXIMITY_READING)
    distance = float(scan_reading["distance_cm"])
    range_status = int(scan_reading["status"])
    range_valid = bool(scan_reading["valid"])

    # CAM_HOME_PAN_DEG (93.0), not a hardcoded 90 -- same stale-hardcode bug already found and
    # fixed in behaviors/localize.py::pan_sweep_for_fix and behaviors/map_space.py's fresh-map
    # anchor sweep (both 2026-09-16/-18). This one mattered more: `robo map`'s roam loop calls
    # this every tick, so the pan servo was chronically parked 3deg off true home during ALL
    # normal map-mode roaming -- just outside RELOC_FIX_MAX_PAN_OFFSET_DEG's 2deg tolerance, so
    # auto_mark_visible_tags's own off-center refusal (2026-09-18) would otherwise have silently
    # refused to mark ANY tag seen during ordinary roaming, not just during a sweep. Camera-only
    # change -- does not touch drive/motor safety logic or proximity sensor readings at all.
    servo.servoMove(servokit, servo_pan_channel, CAM_HOME_PAN_DEG)

    # A floor sensor that failed to read is not a cliff: backing up and turning away would move the
    # robot with one eye shut. A short dropout rides on the last good reading; a longer one pauses
    # driving here (nothing on the map either) until the sensor reads again, and if it does not
    # come back the floor-sensor watchdog (robotmain) ends the behavior.
    filtered_reading, floor_fault = _floor_filter.filter(scan_reading, monotonic())
    if filtered_reading is not None:
        scan_reading = filtered_reading
    sensors = scan_reading.get("sensors") or {str(scan_reading.get("sensor", "front")): scan_reading}
    if floor_fault is not None:
        navigation.allStop()
        if (metrics.loop_count % 25) == 0:
            logger.warning("%s floor sensor error (%s): paused, no hazard turn", mode_label, floor_fault)
        if stuck_state is None:
            stuck_state = {}
        return True, False, stuck_state

    def is_edge_sensor(reading):
        if reading is None:
            return False
        if not bool(reading.get("valid", False)):
            return True
        reading_distance = float(reading.get("distance_cm", -1.0))
        return reading_distance < 0.0 or reading_distance >= float(PROXIMITY_EDGE_DISTANCE_CM)

    left_reading = sensors.get("left")
    right_reading = sensors.get("right")
    stop_distance_cm = float(SCAN_STOP_DISTANCE_IN) * 2.54

    def is_obstacle_sensor(reading):
        if reading is None or not bool(reading.get("valid", False)):
            return False
        reading_distance = float(reading.get("distance_cm", -1.0))
        return reading_distance >= 0.0 and reading_distance <= stop_distance_cm

    left_edge = is_edge_sensor(left_reading)
    right_edge = is_edge_sensor(right_reading)
    left_obstacle = is_obstacle_sensor(left_reading)
    right_obstacle = is_obstacle_sensor(right_reading)
    edge_detected = bool(left_edge or right_edge)
    obstacle_detected = bool(left_obstacle or right_obstacle)

    # Forward overhead-obstacle guard (top-mounted 8x8 ToF, already panned forward above).
    # Catches overhangs the low, floor-pitched proximity sensors pass under — a chair seat,
    # a table edge — at the robot's own height. STOP_ENABLE gates whether it actually stops
    # the robot; while False it only logs telemetry so we can watch it against a real
    # obstacle before arming it. See config SCAN_OVERHEAD_*. (2026-07-22)
    overhead_hazard = False
    overhead_info = {"zone_count": 0, "min_x_cm": None, "closest": None}
    if SCAN_OVERHEAD_ENABLE:
        distance_array = snapshot.get("distance_array") if snapshot is not None else None
        if distance_array is None and sensorHub is not None:
            distance_array = sensorHub.latest_distance_array()
        overhead_hazard, overhead_info = detect_forward_overhead_hazard(
            distance_array,
            # LIVE tilt, not the fixed constant. The height band that decides whether a return is an
            # overhang or the floor is computed from the projected z, and z depends on elevation --
            # so a head left tilted down by another behavior (line follow parks it at 145) made this
            # safety gate misjudge by ~40 deg. config.py flagged exactly this. No-op at home tilt.
            tilt_sensor_deg=sensor_elevation_deg(servo.last_requested_angle(SERVO_TILT)),
            stop_distance_cm=overhead_stop_cm,
            min_height_cm=float(SCAN_OVERHEAD_MIN_HEIGHT_CM),
            max_height_cm=float(SCAN_OVERHEAD_MAX_HEIGHT_CM),
            half_width_cm=float(SCAN_OVERHEAD_HALF_WIDTH_CM),
            min_zones=int(SCAN_OVERHEAD_MIN_ZONES),
        )
        if (metrics.loop_count % 5) == 0 or int(overhead_info.get("zone_count", 0)) > 0:
            min_x = overhead_info.get("min_x_cm")
            logger.debug(
                "%s overhead-check hazard=%s armed=%s zones=%s min_x_cm=%s closest=%s",
                mode_label,
                overhead_hazard,
                bool(SCAN_OVERHEAD_STOP_ENABLE),
                overhead_info.get("zone_count"),
                ("{:.1f}".format(min_x) if min_x is not None else "-"),
                overhead_info.get("closest"),
            )
    overhead_stop = bool(overhead_hazard and SCAN_OVERHEAD_STOP_ENABLE)
    # Camera obstacles (navigation/camera_obstacles.py; PER-3): asked every tick so the log-only mode still records
    # what it would have stopped for, and only ever ADDED to the 8x8's verdict, never instead of it.
    camera_hit = navigation.camera_obstacle_hazard()
    if camera_hit is not None and CAMERA_OBSTACLE_STOP_ENABLE and not overhead_stop:
        overhead_stop = True
        logger.warning("%s camera obstacle stop: %.0f cm ahead", mode_label, camera_hit["distance_cm"])

    was_clear = not edge_detected and not obstacle_detected and not overhead_stop

    if left_reading is not None:
        mapper.update_from_floor_sensor(
            distance_cm=float(left_reading.get("distance_cm", -1.0)),
            sensor_forward_cm=float(proximity_left_forward_cm),
            sensor_lateral_cm=float(proximity_left_lateral_cm),
            pitch_down_deg=float(proximity_sensor_pitch_down_deg),
            sensor_yaw_deg=0.0,
            hit_edge=left_edge,
            hit_obstacle=left_obstacle,
            max_distance_cm=float(PROXIMITY_EDGE_DISTANCE_CM),
            sensor_name="left",
        )
    if right_reading is not None:
        mapper.update_from_floor_sensor(
            distance_cm=float(right_reading.get("distance_cm", -1.0)),
            sensor_forward_cm=float(proximity_right_forward_cm),
            sensor_lateral_cm=float(proximity_right_lateral_cm),
            pitch_down_deg=float(proximity_sensor_pitch_down_deg),
            sensor_yaw_deg=0.0,
            hit_edge=right_edge,
            hit_obstacle=right_obstacle,
            max_distance_cm=float(PROXIMITY_EDGE_DISTANCE_CM),
            sensor_name="right",
        )

    if stuck_state is None:
        stuck_state = {}
    init_escape_state(stuck_state)

    if (metrics.loop_count % 10) == 0:
        left_distance = float(left_reading.get("distance_cm", -1.0)) if left_reading is not None else -1.0
        right_distance = float(right_reading.get("distance_cm", -1.0)) if right_reading is not None else -1.0
        left_valid = bool(left_reading.get("valid", False)) if left_reading is not None else False
        right_valid = bool(right_reading.get("valid", False)) if right_reading is not None else False
        logger.debug(
            "%s floor left_cm=%.2f left_valid=%s left_obstacle=%s left_edge=%s right_cm=%.2f "
            "right_valid=%s right_obstacle=%s right_edge=%s stop_threshold_cm=%.2f edge_threshold_cm=%.2f",
            mode_label,
            left_distance,
            left_valid,
            left_obstacle,
            left_edge,
            right_distance,
            right_valid,
            right_obstacle,
            right_edge,
            stop_distance_cm,
            float(PROXIMITY_EDGE_DISTANCE_CM),
        )
        # Proximity telemetry is published centrally from robotmain so it continues in idle
        # and avoids duplicate per-mode writes here.

    hazard_kind = None
    hazard_sensor = None
    trigger_reading = None
    trigger_threshold_cm = None

    if edge_detected:
        hazard_kind = "edge"
        hazard_sensor = "both" if (left_edge and right_edge) else ("left" if left_edge else "right")
        trigger_reading = left_reading if left_edge else right_reading
        trigger_threshold_cm = float(PROXIMITY_EDGE_DISTANCE_CM)
    elif obstacle_detected:
        hazard_kind = "obstacle"
        if left_obstacle and right_obstacle:
            left_distance = float(left_reading.get("distance_cm", 1e9)) if left_reading is not None else 1e9
            right_distance = float(right_reading.get("distance_cm", 1e9)) if right_reading is not None else 1e9
            hazard_sensor = "left" if left_distance <= right_distance else "right"
            trigger_reading = left_reading if hazard_sensor == "left" else right_reading
        else:
            hazard_sensor = "left" if left_obstacle else "right"
            trigger_reading = left_reading if left_obstacle else right_reading
        trigger_threshold_cm = stop_distance_cm
    elif overhead_stop:
        # Overhead obstacle dead ahead (proximity sensors can't see it): stop and turn.
        hazard_kind = "overhead"
        hazard_sensor = "both"
        trigger_reading = None
        trigger_threshold_cm = overhead_stop_cm

    if hazard_kind is not None:
        navigation.allStop()
        if navigation.abort_requested():
            # Same class of bug as the escape ladder, shorter exposure: this backup+turn sequence
            # blocks the main loop for a couple of seconds, so without this check an operator stop
            # would be followed by two more commanded moves before it was ever seen.
            logger.warning("%s %s hazard sequence ABORTED by operator stop", mode_label, hazard_kind)
            return True, was_clear, stuck_state
        trigger_distance = float(trigger_reading.get("distance_cm", -1.0)) if trigger_reading is not None else -1.0
        spin_bound = hazard_backup_and_turn(
            mode_label,
            hazard_kind,
            hazard_sensor,
            left_reading,
            right_reading,
            mapper,
            imuReader,
            encoderTracker,
            sensorHub,
            stuck_state,
            trigger_distance_cm=trigger_distance,
            trigger_threshold_cm=float(trigger_threshold_cm or 0.0),
            backup_speed=hazard_backup_speed,
            turn_speed=hazard_turn_speed,
            on_hazard_stop=on_hazard_stop,
        )
        if spin_bound is None:
            return True, was_clear, stuck_state
        # The hazard-thrash detector was removed 2026-08-03 (operator decision): escapes now fire
        # only on DIRECT evidence of a wedge -- this IMU bind check, or the encoder stuck-repeat
        # escalation below -- not on a pattern of hazard stops. Expect far fewer escapes; thrash was
        # 3 of the last 4 triggers.
        # ONE bind is not a wedge. Robo driving into a wall reads exactly like one, and so does a
        # turn the motors could not complete on carpet -- both fired false escapes on 2026-08-04.
        # A wedge is what REPEATS: a stall is a one-off, a held chassis binds every time. Requiring
        # a streak separates them without needing to tell them apart in a single reading, which the
        # encoder cannot do (the tracks are held, not slipping, so travel is tiny either way).
        if spin_bound:
            streak = int(stuck_state.get("spin_bind_streak", 0)) + 1
            stuck_state["spin_bind_streak"] = streak
            logger.warning(
                "%s spin bind streak=%s of %s", mode_label, streak, int(ESCAPE_SPIN_BIND_STREAK),
            )
            if streak >= int(ESCAPE_SPIN_BIND_STREAK):
                stuck_state["spin_bind_streak"] = 0
                request_escape(mode_label, stuck_state, "spin-bind", mapper=mapper)
        else:
            # Any spin that really turned the chassis clears it -- an isolated bind while roaming
            # must never accumulate toward an escape.
            stuck_state["spin_bind_streak"] = 0
        scan_reading = read_settled_proximity(sensorHub, settle_sec=0.30, min_fresh_samples=8)
        distance = float(scan_reading["distance_cm"])
        range_status = int(scan_reading["status"])
        range_valid = bool(scan_reading["valid"])
        logger.info(
            "%s %s-post distance_cm=%.2f status=%s valid=%s threshold_cm=%.2f",
            mode_label, hazard_kind, distance, range_status, range_valid, trigger_threshold_cm,
        )
        navigation.allStop()
        # Run the escape ladder here if the spin-bind streak above asked for it; escape_gave_up tells
        # the caller to stop.
        maybe_run_escape(
            mode_label, stuck_state, servokit=servokit, mapper=mapper, imuReader=imuReader,
            encoderTracker=encoderTracker, sensorHub=sensorHub, servo_pan_channel=servo_pan_channel,
        )
        if stuck_state.get("escape_gave_up") or stuck_state.get("escape_aborted"):
            navigation.allStop()
        return True, was_clear, stuck_state

    return False, was_clear, stuck_state
