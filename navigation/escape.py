# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Corner escape: get a rectangular chassis out of a corner an in-place spin cannot turn in.

WHY. The chassis is a 7.5 x 11.5 in rectangle, so an in-place spin sweeps its corners through a
circle of radius half-diagonal = 6.86 in while the body is only 3.75 in half-width. A free spin
needs ~3.1 in of spare clearance on EVERY side (see the geometry note in config.py). The pre-existing
escape -- back up 2-3 in, then spin -- cannot deliver that, because straight reverse creates zero
LATERAL clearance: a side flush to a wall stays flush and the spin binds on the corner that swings
into it. Worse, the bound spin still slips the tracks, so the encoder-terminated spin in
controller._handle_spin reports success having never rotated the chassis, and robo drives straight
back into the same corner forever.

The escape here is an ARC sequence: alternating reverse and forward near-pivot arcs, i.e. a literal
3-point turn. An arc puts the instantaneous centre of rotation outside the chassis, so the swept
envelope is far smaller than the spin's 6.86 in circle and the body translates away from the wall as
it rotates. Every stage is verified against the IMU, because the IMU is the only sensor that can
tell "the chassis rotated" from "the wheels turned". (2026-07-30)
"""

from __future__ import annotations

from time import monotonic, sleep

import navigation
from config import (
    AUTONOMOUS_TILT_MAX_DEG,
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    ESCAPE_ARC_CLEAR_FRACTION,
    ESCAPE_ARC_DEG_PER_IN,
    ESCAPE_ARC_MAX_IN,
    ESCAPE_ARC_MIN_IN,
    ESCAPE_ARC_SETTLE_SEC,
    ESCAPE_ARC_SPEED,
    ESCAPE_ARC_TURN_BIAS,
    ESCAPE_BACKUP_IN,
    ESCAPE_BACKUP_SPEED,
    ESCAPE_FREE_SPIN_MAX_IMU_DEG,
    ESCAPE_FREE_SPIN_MIN_ENC_DEG,
    ESCAPE_GIVE_UP_SPEAK,
    ESCAPE_IMU_MAX_AGE_SEC,
    ESCAPE_RELOCATED_IN,
    ESCAPE_RETRY_FORWARD_IN,
    ESCAPE_SECTOR_MAX_HEIGHT_CM,
    ESCAPE_SECTOR_MIN_CLEAR_CM,
    ESCAPE_SECTOR_MIN_HEIGHT_CM,
    ESCAPE_SECTOR_OPEN_SENTINEL_CM,
    ESCAPE_SECTOR_PAN_DEG,
    ESCAPE_SECTOR_SERVO_SETTLE_SEC,
    ESCAPE_SECTOR_TILT_DEG,
    ESCAPE_SPIN_BIND_FRACTION,
    ESCAPE_SPIN_BIND_MIN_CMD_DEG,
    ESCAPE_SUCCESS_TURN_FRACTION,
    ESCAPE_TARGET_TURN_DEG,
    SERVO_TILT,
)
from drivers import servo
from drivers.sensor_freshness import fresh_distance_array
from drivers.tof_status import VALID_TARGET_STATUSES
from mapping.sweep import sensor_elevation_deg, zone_to_robot_xyz
from navigation.runtime import apply_measured_motion_odometry
from robot_logging import get_logger
from robot_speech import speak

logger = get_logger("navigation/escape")

# Bearing convention (mapping/sweep.py): pan 90 = straight ahead, pan > 90 = left, pan < 90 = right.
# Command convention (`robo spin`): +deg = CW = right. Map/IMU heading: +deg = CCW = left.
_PAN_FORWARD_DEG = 90.0


def imu_heading_delta(imuReader, consumer: str = "escape"):
    """Return (imu_deg, encoder_deg, imu_trusted) since this consumer last asked.

    Deliberately NOT imuReader.pop_heading_delta_deg(): that silently falls back to the
    ENCODER-derived heading when the IMU sample is stale, and the encoder heading is exactly the
    signal that lies when the tracks slip -- it would report a bound spin as a real rotation.
    consume_motion_delta returns both sources separately and keeps a private cursor per consumer,
    so reading it here cannot disturb the robotmain/mapping consumers.
    """
    if imuReader is None or not hasattr(imuReader, "consume_motion_delta"):
        return 0.0, 0.0, False
    try:
        delta = imuReader.consume_motion_delta(consumer=consumer)
    except Exception as err:
        logger.error("escape imu delta failed: %s", err)
        return 0.0, 0.0, False
    age = None
    try:
        age = imuReader.latest_age_sec()
    except Exception:
        age = None
    trusted = age is not None and float(age) <= float(ESCAPE_IMU_MAX_AGE_SEC)
    return (
        float(delta.get("imu_heading_delta_deg", 0.0)),
        float(delta.get("encoder_heading_delta_deg", 0.0)),
        bool(trusted),
    )


def spin_bind_check(mode_label, commanded_deg: float, imuReader, spin_result=None) -> bool:
    """Did that spin rotate the chassis as much as it was told to? True means BOUND.

    The original and deliberately simple test: commanded degrees versus what the IMU actually saw.
    Nothing about encoder travel enters into it, and that is the point -- the encoder is the signal
    that lies when the tracks slip, which is the whole reason this check exists.

    ONE bind is not a wedge. Robo driving into a wall produces exactly this reading, and so does a
    turn the motors could not complete on carpet. The caller requires ESCAPE_SPIN_BIND_STREAK
    consecutive binds before escalating -- see apply_shared_proximity_safety. That is where the two are
    separated: a one-off is a stall, a repeat is a wedge.

    Abstains when the evidence is weak: a commanded angle below the noise floor, or an IMU too stale
    to trust. A stale IMU inventing a wedge would send a healthy robot into a manoeuvre for nothing.

    `spin_result` is accepted and unused. It carried a travel-fraction guard for one day on
    2026-08-04; that guard assumed a wedge completes its commanded travel because the tracks slip
    freely, which is false on carpet -- a held chassis produces the same tiny travel a stall does, so
    the guard blocked real wedges. Kept in the signature because the caller has the result to hand
    and the next person will reach for it.
    """
    commanded = abs(float(commanded_deg))
    if commanded < float(ESCAPE_SPIN_BIND_MIN_CMD_DEG):
        return False
    imu_deg, enc_deg, trusted = imu_heading_delta(imuReader)
    if not trusted:
        logger.warning(
            "%s spin-bind check skipped (imu untrusted) cmd_deg=%+.1f enc_deg=%+.1f",
            mode_label, float(commanded_deg), enc_deg,
        )
        return False
    ratio = abs(imu_deg) / commanded if commanded > 1e-6 else 1.0
    bound = ratio < float(ESCAPE_SPIN_BIND_FRACTION)
    if bound:
        logger.warning(
            "%s SPIN BIND detected cmd_deg=%+.1f imu_deg=%+.1f enc_deg=%+.1f "
            "ratio=%.2f threshold=%.2f -- wheels turned, chassis did not",
            mode_label,
            float(commanded_deg),
            imu_deg,
            enc_deg,
            ratio,
            float(ESCAPE_SPIN_BIND_FRACTION),
        )
    return bound


def _aborted(mode_label, where: str) -> bool:
    """True if the operator pressed stop. Poll at EVERY leg boundary in this module.

    The ladder blocks robotmain's main loop for its whole duration, so `robo stop` cannot be seen
    the normal way (the main loop is what drains the command queue, and it is stuck in here). The
    FIFO thread stops the motors immediately via navigation.request_abort, but without this poll the
    next leg would just command motion again -- so the latch is what actually ends the manoeuvre.

    ⚠️ A stop completes the in-flight primitive with ok=True/status="stopped", so this CANNOT be
    inferred from a leg's result. It has to be asked explicitly.
    """
    if not navigation.abort_requested():
        return False
    logger.warning("%s escape ABORTED by operator stop at %s", mode_label, where)
    navigation.allStop()
    return True


def _reset_baselines(imuReader, encoderTracker, sensorHub):
    """Zero the encoder and drain the escape heading cursor before a measured move."""
    if sensorHub is not None:
        try:
            sensorHub.reset_encoder_zero()
        except Exception as err:
            logger.error("escape encoder zero failed: %s", err)
    elif encoderTracker is not None:
        try:
            encoderTracker.zero()
        except Exception as err:
            logger.error("escape encoder tracker zero failed: %s", err)
    imu_heading_delta(imuReader)


def _apply_odometry(label, mapper, imuReader, encoderTracker, sensorHub, *, inches=0.0, heading_deg=0.0):
    """Fold one escape leg's measured motion into the map pose.

    Deliberately passes NO commanded fallback. apply_measured_motion_odometry applies the fused
    odometry first and then adds the fallback whenever its flush_motion_estimate consumer reads
    zero -- which it routinely does while the background MappingWorker is draining that consumer.
    On the hazard path that costs one double-counted move; an escape runs ~9 legs, so the error
    would compound badly. Every escape leg produces real fused odometry (source=imu, confirmed on
    hardware 2026-07-30), so the fallback buys nothing here and only double-counts. The `inches`
    and `heading_deg` arguments are kept for logging symmetry with the hazard path.
    """
    if mapper is None:
        return None
    try:
        return apply_measured_motion_odometry(
            label,
            mapper,
            imuReader,
            encoderTracker,
            sensorHub=sensorHub,
            fallback_inches=0.0,
            fallback_heading_deg=0.0,
        )
    except Exception as err:
        logger.error("escape odometry %s failed: %s", label, err)
        return None


def _fresh_distance_array(sensorHub, timeout_sec: float = 1.2):
    """Wait for a frame captured after this call. None (no frame) scores the sector as blocked."""
    return fresh_distance_array(sensorHub, timeout_sec, label="escape")


def _score_sector(distance_array, pan_deg: float, tilt_sensor_deg: float):
    """How far can robo see in this direction? Returns (clear_cm, valid_zone_count).

    Only zones in the height band that could actually strike the body count -- floor and ceiling
    returns are not obstacles. The score is the 20th-percentile range rather than the minimum, so a
    single spurious near-return can't veto an otherwise open sector. Few valid zones means nothing
    is in range at all, which is the most open case there is.
    """
    if not distance_array:
        return 0.0, 0
    distances = distance_array.get("distance_mm") or []
    statuses = distance_array.get("target_status") or []
    ranges_cm = []
    for idx, (d, s) in enumerate(zip(distances, statuses)):
        if int(s) not in VALID_TARGET_STATUSES or float(d) <= 0.0:
            continue
        row, col = divmod(idx, 8)
        xyz = zone_to_robot_xyz(row, col, float(d), pan_deg, tilt_sensor_deg=tilt_sensor_deg)
        if xyz is None:
            continue
        _x, _y, z = xyz
        if float(ESCAPE_SECTOR_MIN_HEIGHT_CM) <= z <= float(ESCAPE_SECTOR_MAX_HEIGHT_CM):
            ranges_cm.append(float(d) / 10.0)
    if len(ranges_cm) < 4:
        return float(ESCAPE_SECTOR_OPEN_SENTINEL_CM), len(ranges_cm)
    ranges_cm.sort()
    return ranges_cm[len(ranges_cm) // 5], len(ranges_cm)


def scan_sectors(mode_label, servokit, sensorHub, servo_pan_channel):
    """Step 2: pan the 8x8 across ESCAPE_SECTOR_PAN_DEG and score each direction's open space.

    TILTS THE HEAD DOWN for the sweep (2026-08-04). At the home tilt the 8x8 is aimed forward and,
    per the measured table in config.py, "the floor is not usefully in frame" -- nearest return
    68 cm. A low box right in front of the chassis simply is not seen. At ESCAPE_SECTOR_TILT_DEG the
    floor is in frame from ~34 cm out, which is the range that matters when robo is boxed in.

    ⚠️ Tilting is only safe because the live angle is now threaded into the projection. The height
    band that separates a low obstacle from the floor is computed from the projected z, and z depends
    on the elevation: with the head down and the projection still assuming the home angle, every hit
    lands ~40 deg out and the band keeps the wrong zones. That is the state the operator caught on
    2026-08-04 -- two boxes on the floor scoring the same as the floor.

    ⚠️ The tilt is ALWAYS restored, in a finally. Leaving the head down would silently break the
    forward overhead guard for whatever runs next, and that is a safety gate.

    2026-08-28: all four moves here use servoJump(), not servoMove(). Nobody is watching this
    sweep for smooth motion -- it is an autonomous diagnostic scan -- and servoMove()'s 1deg/20ms
    stepping was measured issuing 200+ individual real I2C bus commands for one scan_sectors()
    call (tilt down + 3 pans + tilt/pan restore), sustained bus contention that showed up directly
    as elevated IMU read time during `robo scan`. Same fix shape as servoJump()'s own docstring
    (the `robo cam center` case) and the exact problem MAP_HAZARD_SWEEP_STEP_DEG's 2026-08-26
    comment in config.py already names for this file specifically. See
    ESCAPE_SECTOR_SERVO_SETTLE_SEC's comment for why the settle time had to grow to match.
    """
    # Clamped, not overwritten -- see AUTONOMOUS_TILT_MAX_DEG's comment in config.py. Keeps
    # ESCAPE_SECTOR_TILT_DEG on record as the value to try again once the mount is reworked.
    tilt_deg = min(float(ESCAPE_SECTOR_TILT_DEG), float(AUTONOMOUS_TILT_MAX_DEG))
    sectors = []
    try:
        servo.servoJump(servokit, SERVO_TILT, tilt_deg)
        sleep(float(ESCAPE_SECTOR_SERVO_SETTLE_SEC))
        elevation_deg = sensor_elevation_deg(tilt_deg)
        for pan_deg in ESCAPE_SECTOR_PAN_DEG:
            servo.servoJump(servokit, servo_pan_channel, float(pan_deg))
            sleep(float(ESCAPE_SECTOR_SERVO_SETTLE_SEC))
            frame = _fresh_distance_array(sensorHub)
            clear_cm, zones = _score_sector(frame, float(pan_deg), elevation_deg)
            sectors.append({"pan_deg": float(pan_deg), "clear_cm": clear_cm, "zones": zones})
            logger.info(
                "%s escape sector pan=%.0f tilt=%.0f elev=%+.0f clear_cm=%.1f zones=%s",
                mode_label, pan_deg, tilt_deg, elevation_deg, clear_cm, zones,
            )
    finally:
        # Home: the head is home whenever the chassis drives.
        servo.servoJump(servokit, servo_pan_channel, CAM_HOME_PAN_DEG)
        servo.servoJump(servokit, SERVO_TILT, float(CAM_HOME_TILT_DEG))
    return sectors


def choose_direction(mode_label, sectors, last_direction: int = 0) -> tuple[int, float]:
    """Pick a turn direction from the sector scan. Returns (direction, clear_cm).

    direction: +1 = CW/right (toward pan < 90), -1 = CCW/left (toward pan > 90). Forward (pan 90)
    is never chosen -- robo is wedged, so ahead is the one place it must not go. On a tie, turn
    away from the previous escape direction so repeated escapes can't oscillate in place.
    """
    turning = [s for s in sectors if abs(s["pan_deg"] - _PAN_FORWARD_DEG) > 1e-6]
    if not turning:
        direction = -last_direction if last_direction else 1
        logger.info("%s escape direction fallback dir=%s (no sector data)", mode_label, direction)
        return direction, 0.0
    best = max(turning, key=lambda s: s["clear_cm"])
    rivals = [s for s in turning if abs(s["clear_cm"] - best["clear_cm"]) < 5.0]
    if len(rivals) > 1 and last_direction:
        # Genuine tie: prefer the side we did NOT go last time. Derive the offset from the configured
        # sector angles rather than hardcoding it, so this keeps working if they are re-tuned.
        offset = max((abs(s["pan_deg"] - _PAN_FORWARD_DEG) for s in turning), default=45.0)
        preferred_pan = _PAN_FORWARD_DEG + (offset * last_direction)
        best = min(rivals, key=lambda s: abs(s["pan_deg"] - preferred_pan))
    direction = 1 if best["pan_deg"] < _PAN_FORWARD_DEG else -1
    logger.info(
        "%s escape direction dir=%s (%s) pan=%.0f clear_cm=%.1f open=%s",
        mode_label,
        direction,
        "CW/right" if direction > 0 else "CCW/left",
        best["pan_deg"],
        best["clear_cm"],
        best["clear_cm"] >= float(ESCAPE_SECTOR_MIN_CLEAR_CM),
    )
    return direction, float(best["clear_cm"])

def _clearance_reverse(mode_label, mapper, imuReader, encoderTracker, sensorHub) -> float:
    """Step 1: one continuous straight reverse. Returns the inches actually moved.

    ONE move, not chunks. The old version split ESCAPE_BACKUP_IN into ESCAPE_BACKUP_CHUNK_IN pieces
    so the drive stall guard would catch a blocked reverse within one chunk -- but the stall guard
    already covers the whole move, so the chunking bought granularity nobody read and made a single
    logical action look like three.

    ⚠️ This is the UNGUARDED leg: both proximity sensors face forward and pitch down, so all of it is
    driven blind, and ESCAPE_BACKUP_IN is the only thing bounding it.
    """
    if _aborted(mode_label, "clearance-reverse"):
        return 0.0
    target_in = abs(float(ESCAPE_BACKUP_IN))
    _reset_baselines(imuReader, encoderTracker, sensorHub)
    result = navigation.robotDriveDistance(-target_in, speed=float(ESCAPE_BACKUP_SPEED))
    moved_in = abs(float(result.detail.get("measured_inches", 0.0))) if result.detail else 0.0
    _apply_odometry(
        f"{mode_label}-escape-reverse", mapper, imuReader, encoderTracker, sensorHub, inches=-moved_in
    )
    logger.info(
        "%s escape reverse target_in=%.1f moved_in=%.2f status=%s reason=%s",
        mode_label, target_in, moved_in, result.status, result.reason,
    )
    return moved_in


def _forward_until_blocked(mode_label, mapper, imuReader, encoderTracker, sensorHub) -> float:
    """Retry repositioning: drive forward until something stops us. Returns inches moved.

    Replaces a SECOND 12 in reverse on the retry (operator, 2026-08-04). Backing up twice just digs
    further out of the room robo already made, and after the first arc it is pointed somewhere new --
    so the useful move is to take whatever space that arc opened up.

    "Until it hits an obstacle" is literal: robotDriveDistance arms the forward proximity and
    overhead gates, so this drives until the gate stops it. ESCAPE_RETRY_FORWARD_IN is the cap, not
    the expectation -- a short move ending in stopped_for_safety is the normal outcome and is not a
    failure. Forward is the GUARDED direction, unlike the reverse it replaces.
    """
    target_in = abs(float(ESCAPE_RETRY_FORWARD_IN))
    _reset_baselines(imuReader, encoderTracker, sensorHub)
    result = navigation.robotDriveDistance(target_in, speed=float(ESCAPE_BACKUP_SPEED))
    moved_in = abs(float(result.detail.get("measured_inches", 0.0))) if result.detail else 0.0
    _apply_odometry(
        f"{mode_label}-escape-retry-forward", mapper, imuReader, encoderTracker, sensorHub, inches=moved_in
    )
    logger.info(
        "%s escape retry-forward cap_in=%.1f moved_in=%.2f status=%s reason=%s",
        mode_label, target_in, moved_in, result.status, result.reason,
    )
    return moved_in


def _arc_inches_for_turn(clear_cm) -> float:
    """How long an arc to command, to buy ESCAPE_TARGET_TURN_DEG of rotation.

    Derived from ESCAPE_ARC_DEG_PER_IN (measured, 4.6-4.9 deg/in across six legs on carpet) rather
    than fixed, so retuning the turn target cannot silently under-drive the arc. Clamped to
    [ESCAPE_ARC_MIN_IN, ESCAPE_ARC_MAX_IN] and never further than the fraction of measured clearance
    the 8x8 reported for that direction -- an arc longer than the room it has just safety-stops.
    """
    wanted_in = float(ESCAPE_TARGET_TURN_DEG) / max(0.1, float(ESCAPE_ARC_DEG_PER_IN))
    limit_in = float(ESCAPE_ARC_MAX_IN)
    if clear_cm is not None and float(clear_cm) > 0.0:
        limit_in = min(limit_in, (float(clear_cm) * float(ESCAPE_ARC_CLEAR_FRACTION)) / 2.54)
    return max(float(ESCAPE_ARC_MIN_IN), min(wanted_in, limit_in))


def _forward_arc(mode_label, direction, clear_cm, mapper, imuReader, encoderTracker, sensorHub, observed=None):
    """Step 3: ONE forward near-pivot arc toward `direction`. Returns (escaped, gained_deg, completed).

    Rotation sense = (travel direction) x (inner track). Driving FORWARD, a positive bias makes the
    right track inner and curves right/CW, so the bias simply takes the sign of `direction`
    (+1 = CW/right). The reverse-arc sign flip that the old ladder needed is gone with the reverse
    legs -- there is only one travel direction here now.

    `safety=True` because this is forward motion: the proximity and overhead gates are armed, so an
    arc that noses into something stops rather than hits it. A stopped arc is a FAILED escape, which
    is the correct reading -- that direction is not drivable.

    `observed` (optional dict): set observed["free_spin"] = True when the tracks turned freely, see
    ESCAPE_FREE_SPIN_MIN_ENC_DEG.
    """
    arc_in = _arc_inches_for_turn(clear_cm)
    bias = abs(float(ESCAPE_ARC_TURN_BIAS)) * float(direction)
    # Let the proximity stream catch up before asking the forward gate for permission. The sector
    # sweep just moved the pan/tilt servo, which sits on the SAME I2C bus as the proximity sensors
    # and is the known scan-time blocker, so the newest sample can be older than PROXIMITY_MAX_AGE_SEC
    # at this instant. The gate then fails closed with reason=proximity_stale and the arc never runs.
    # Observed on hardware 2026-08-04 -- twice in one escape, with proximity itself perfectly healthy
    # (19.8 Hz, age 0.037, 0 late). Nothing was wrong with the sensor; the arc simply asked too soon.
    sleep(float(ESCAPE_ARC_SETTLE_SEC))
    _reset_baselines(imuReader, encoderTracker, sensorHub)
    result = navigation.robotArcDistance(arc_in, bias, speed=float(ESCAPE_ARC_SPEED), safety=True)
    if str(result.reason) == "proximity_stale" and not navigation.abort_requested():
        # A stale sample says nothing about whether the way is clear, so this is not a failed arc --
        # it is a question that was never asked. Settle and ask once more. (The equivalent retry used
        # to live in the verify leg and was lost when that leg was removed in the rewrite.)
        logger.warning("%s escape arc retrying after proximity_stale", mode_label)
        sleep(float(ESCAPE_ARC_SETTLE_SEC) * 2.0)
        _reset_baselines(imuReader, encoderTracker, sensorHub)
        result = navigation.robotArcDistance(arc_in, bias, speed=float(ESCAPE_ARC_SPEED), safety=True)
    imu_deg, enc_deg, trusted = imu_heading_delta(imuReader)
    _apply_odometry(
        f"{mode_label}-escape-arc", mapper, imuReader, encoderTracker, sensorHub, inches=arc_in
    )
    # Scale the requirement to the arc robo was ALLOWED to drive, not the arc we wanted. The length
    # is clamped to the clearance the 8x8 measured, so in a tight corner a full-length arc is not on
    # offer -- and judging a shortened arc against the full-length target makes the escape
    # unwinnable before it starts. Observed 2026-08-04: a clearance-limited 10.2 in arc completed
    # cleanly with reason=target-reached, turned 31.3 deg, and was failed against a fixed 63 deg.
    # A full-length arc still needs the same angle as before, so nothing changes in open space.
    expected_deg = arc_in * float(ESCAPE_ARC_DEG_PER_IN)
    need_deg = expected_deg * float(ESCAPE_SUCCESS_TURN_FRACTION)
    # ⚠️ Score on the IMU ONLY. enc_deg is the signal that lies when tracks slip -- it is why
    # spin_bind_check exists -- so an untrusted IMU means we CANNOT say robo turned, and the honest
    # answer is "no", not "fall back to the encoder". The previous version's aim step fell back and
    # reported success off a stalled spin's encoder travel.
    gained_deg = abs(imu_deg) if trusted else 0.0
    completed = bool(result.ok)
    escaped = completed and gained_deg >= need_deg
    free_spin = (
        completed and trusted
        and abs(enc_deg) >= float(ESCAPE_FREE_SPIN_MIN_ENC_DEG)
        and abs(imu_deg) < float(ESCAPE_FREE_SPIN_MAX_IMU_DEG)
    )
    if free_spin and observed is not None:
        observed["free_spin"] = True
    logger.info(
        "%s escape arc dir=%s (%s) in=%.1f bias=%+.2f status=%s reason=%s "
        "imu_deg=%+.1f enc_deg=%+.1f imu_trusted=%s gained_deg=%.1f need_deg=%.1f "
        "completed=%s escaped=%s",
        mode_label,
        direction,
        "CW/right" if direction > 0 else "CCW/left",
        arc_in,
        bias,
        result.status,
        result.reason,
        imu_deg,
        enc_deg,
        trusted,
        gained_deg,
        need_deg,
        completed,
        escaped,
    )
    return escaped, gained_deg, completed


def _sector_clear_cm(sectors, direction) -> float:
    """Clearance the scan measured on ONE side. Needed when the direction is forced.

    choose_direction returns the clearance of the sector IT picked, which is the wrong number the
    moment the caller overrides the direction -- sizing the retry arc from the clearance of the side
    robo is not driving would make it either uselessly short or long enough to safety-stop.
    """
    want_pan = _PAN_FORWARD_DEG - (45.0 * float(direction))  # +1 = CW/right = pan < 90
    match = min(
        (s for s in sectors if abs(s["pan_deg"] - _PAN_FORWARD_DEG) > 1e-6),
        key=lambda s: abs(s["pan_deg"] - want_pan),
        default=None,
    )
    return float(match["clear_cm"]) if match else 0.0


def _attempt(
    mode_label, force_direction, *, servokit, mapper, imuReader, encoderTracker, sensorHub, servo_pan_channel,
    observed=None,
):
    """One attempt: make room -> scan -> arc. Returns (escaped, direction_used, moved_in, completed).

    `force_direction` of 0 is the FIRST attempt: back up to make room, and let the 8x8 choose the
    way out. Non-zero is a RETRY -- drive forward into whatever the first arc opened up instead of
    backing up a second time, and use the GIVEN direction regardless of what the scan prefers.
    `run_corner_escape` uses this for two different retries: the SAME direction again (an unblocked
    arc that simply fell short of ESCAPE_SUCCESS_TURN_FRACTION is evidence that side is open, not a
    reason to abandon it) and the OPPOSITE direction (only once that side is confirmed blocked).

    `completed` is `_forward_arc`'s own "the arc ran its full commanded length with no safety
    stop" signal (False on an aborted attempt, before any arc runs) -- the caller uses it to tell
    "this direction is open but needs another arc" apart from "this direction is a dead end."
    """
    moved_in = 0.0
    if force_direction:
        moved_in = _forward_until_blocked(mode_label, mapper, imuReader, encoderTracker, sensorHub)
    else:
        _clearance_reverse(mode_label, mapper, imuReader, encoderTracker, sensorHub)
    if _aborted(mode_label, "after-reposition"):
        return False, force_direction, moved_in, False

    sectors = scan_sectors(mode_label, servokit, sensorHub, servo_pan_channel)
    if _aborted(mode_label, "after-scan"):
        return False, force_direction, moved_in, False

    if force_direction:
        chosen = int(force_direction)
        clear_cm = _sector_clear_cm(sectors, chosen)
        logger.info(
            "%s escape direction FORCED dir=%s (%s) clear_cm=%.1f",
            mode_label, chosen, "CW/right" if chosen > 0 else "CCW/left", clear_cm,
        )
    else:
        chosen, clear_cm = choose_direction(mode_label, sectors)

    escaped, _gained, completed = _forward_arc(
        mode_label, chosen, clear_cm, mapper, imuReader, encoderTracker, sensorHub, observed=observed,
    )
    return escaped, chosen, moved_in, completed


# What may start a corner escape: evidence that the chassis is held, or the operator asking. An escape
# reverses with no rear sensing and arcs out, so it runs only when robo is stuck. A behavior that keeps
# failing to reach a goal in open space is not stuck: it picks another goal (e.g. explore's blacklist).
#   spin-bind     repeated hazard turns where the wheels turned and the chassis did not
#                 (apply_shared_proximity_safety: tag approach, line follow)
#   explore-stuck explore's drive or spin faulted with no chassis motion, and the open-space check failed
#   scan-stuck    the same for scan's patrol (behaviors/route_drive.py)
#   security-stuck the same for security's patrol, which runs scan's
#   manual        `robo escape`
STUCK_TRIGGERS = frozenset({"spin-bind", "explore-stuck", "scan-stuck", "security-stuck", "manual"})


def run_corner_escape(
    mode_label,
    *,
    servokit,
    mapper,
    imuReader,
    encoderTracker,
    sensorHub,
    servo_pan_channel,
    escape_state=None,
    trigger,
):
    """Reverse, look, arc out. Returns True if robo is free, False if it gave up.

    `trigger` must be one of STUCK_TRIGGERS; anything else raises ValueError.

    Rewritten 2026-08-03 (operator decision) from a five-stage ladder to four steps:
      1. reverse ESCAPE_BACKUP_IN in one continuous move
      2. pan the 8x8 and score the open directions
      3. drive ONE forward arc toward the most open side
      4. if that fell short but wasn't BLOCKED, one more arc the SAME way; if it's blocked (or
         that second arc also falls short), one arc the other way; then give up

    2026-09-18 (operator directive, live-observed false give-up): step 4 used to switch direction
    the instant one arc didn't reach ESCAPE_SUCCESS_TURN_FRACTION, even when that arc completed
    with no safety stop at all -- i.e. even when the direction was demonstrably open and just
    needed more of the same. Confirmed on hardware: the sector scan picked CCW, the CCW arc
    completed unblocked and gained real (trusted-IMU) rotation, still short of the bar, and the
    ladder immediately gave up on CCW and tried CW instead -- which the scan had already ranked
    worse and which failed at zero movement, straight into "gave up" and "I am stuck" while CCW
    had genuine room the whole time. `_forward_arc`'s own `completed` (arc ran its full commanded
    length, no safety stop) is exactly the signal for "this direction is open" -- only fall back to
    the OTHER direction once a direction is actually confirmed blocked, not merely under-rotated.
    Bounded to one extra arc either way (same-direction retry, then opposite-direction retry) so
    this cannot loop.

    A False return is terminal: the caller stops the behavior rather than driving back into the
    corner. Giving up and asking for help is frequently the correct outcome, not a bug to tune away.
    """
    if trigger not in STUCK_TRIGGERS:
        raise ValueError(f"corner escape trigger {trigger!r} is not a stuck signal ({sorted(STUCK_TRIGGERS)})")
    if escape_state is None:
        escape_state = {}
    logger.info("%s CORNER ESCAPE start trigger=%s", mode_label, trigger)
    navigation.allStop()
    observed: dict = {}

    escaped, direction, retry_moved_in, completed = _attempt(
        mode_label,
        0,
        servokit=servokit,
        mapper=mapper,
        imuReader=imuReader,
        encoderTracker=encoderTracker,
        sensorHub=sensorHub,
        servo_pan_channel=servo_pan_channel,
        observed=observed,
    )
    if not escaped and completed and not navigation.abort_requested():
        # Unblocked but short of the bar -- that is evidence THIS direction is open, not that it's
        # a dead end. One more arc the same way before giving up on it.
        logger.info("%s escape retrying the same direction again (dir=%s)", mode_label, direction)
        escaped, direction, retry_moved_in, completed = _attempt(
            mode_label,
            direction,
            servokit=servokit,
            mapper=mapper,
            imuReader=imuReader,
            encoderTracker=encoderTracker,
            sensorHub=sensorHub,
            servo_pan_channel=servo_pan_channel,
            observed=observed,
        )
    if not escaped and not navigation.abort_requested():
        # The 8x8 can only see a front arc, so it cannot tell a genuinely open side from one that is
        # open at camera height and blocked at floor level. One retry the other way covers that, and
        # is the cheapest stand-in for the leg-dropping the old ladder used to do.
        logger.info("%s escape retrying the other way (dir=%s)", mode_label, -direction)
        escaped, direction, retry_moved_in, completed = _attempt(
            mode_label,
            -direction,
            servokit=servokit,
            mapper=mapper,
            imuReader=imuReader,
            encoderTracker=encoderTracker,
            sensorHub=sensorHub,
            servo_pan_channel=servo_pan_channel,
            observed=observed,
        )

    escape_state["last_direction"] = int(direction)
    escape_state["last_escape_ts"] = monotonic()
    navigation.allStop()

    if navigation.abort_requested():
        escape_state["aborted"] = True
        logger.warning("%s CORNER ESCAPE aborted by operator stop", mode_label)
        return False
    if escaped:
        logger.info("%s CORNER ESCAPE success dir=%s", mode_label, direction)
        return True

    if observed.get("free_spin"):
        logger.warning(
            "%s CORNER ESCAPE: an arc turned the tracks with no gyro rotation (chassis not moving: wheels in the "
            "air, high-centered or wedged), so the retry's %.1f in of encoder travel is not a relocation",
            mode_label, retry_moved_in,
        )
    elif retry_moved_in >= float(ESCAPE_RELOCATED_IN):
        # Robo DROVE somewhere on the retry before meeting this obstacle, so whatever stopped it now
        # is a different problem from the corner the escape started in -- not proof that robo is
        # beyond help. Announcing "I am stuck" here is simply wrong, and dropping the behavior to
        # idle throws away a robot that just demonstrated it can move. Report it as relocated and
        # let the normal trigger decide, with a clean slate. (Operator, 2026-08-04.)
        escape_state["relocated"] = True
        logger.info(
            "%s CORNER ESCAPE ended after relocating %.1f in -- new obstacle, not a give-up",
            mode_label, retry_moved_in,
        )
        return False

    logger.warning("%s CORNER ESCAPE gave up after both directions", mode_label)
    if ESCAPE_GIVE_UP_SPEAK:
        try:
            from robot_support import stuck_message  # deferred: navigation/ does not load robot_support

            speak(stuck_message(mode_label, sensorHub))
        except Exception as err:
            logger.error("escape give-up speak failed: %s", err)
    return False
