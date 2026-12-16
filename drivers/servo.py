# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from datetime import datetime
from threading import Lock
from time import monotonic, sleep
from typing import Callable

from config import SERVO_PAN_OFFSET_DEG, SERVO_TILT_OFFSET_DEG
from drivers.i2c_errors import classify as classify_i2c_error
from robot_logging import get_logger

logger = get_logger("drivers/servo")

_last_servo_error = {
    'key': None,
    'at': None,
    'count': 0,
}

_servo_lock = Lock()
_head_powered = True


def head_powered():
    """False while PWM is released or wake restoration has not succeeded."""
    return _head_powered


def set_head_power(servos, enabled):
    """Release both head channels, or restore their last applied positions via the bus owner."""
    global _head_powered
    with _servo_lock:
        _head_powered = False
        if enabled:
            for index, state in _last_command.items():
                if state['angle'] is not None:
                    servos.move_servo_position(index, state['angle'])
            _mark_head_moved()
            _head_powered = True
        else:
            # Attempt both channels even if one fails; the policy bounds retries.
            errors = []
            for index in _last_command:
                try:
                    servos.disable_servo(index)
                except Exception as err:
                    errors.append(err)
            if errors:
                raise errors[0]
    logger.info("head power: %s", "awake" if enabled else "PWM off")

# Slow-ramp servo motion settings.
_MIN_SERVO_INTERVAL_SEC = 0.02  # ~25 Hz max per channel while sweeping
_SERVO_STEP_DEG = 1             # smaller step = smoother/slower movement
_last_command = {
    0: {'angle': None, 'at': 0.0},
    1: {'angle': None, 'at': 0.0},
}

# _last_command stores the POST-offset, POST-clamp angle, which is lossy: asking for tilt 60 lands
# at 30 (60-43=17 -> clamped), so you cannot recover the request from it. Track the requested angle
# separately so callers (manual pan/tilt jog) can ask "where is the camera actually pointing" and
# step from there. Purely additive. (2026-07-30)
_last_requested = {0: None, 1: None}


def last_requested_angle(index):
    """Last angle REQUESTED for this channel (pre-offset, pre-clamp), or None if never commanded."""
    return _last_requested.get(index)


# monotonic time of the most recent servo write on EITHER channel (every step of a ramp counts).
_head_moved_at = 0.0


def head_moved_at():
    """Monotonic time of the most recent servo write on either channel (0.0 if none yet)."""
    return _head_moved_at


# The servo hat the head was last commanded through (robotmain's own or the sensor hub's proxy), so
# navigation can home the head before motion without being handed one.
_head_servos = None


def head_servos():
    """The servo hat the head was last commanded through, or None if it never was."""
    return _head_servos


def _mark_head_moved():
    global _head_moved_at
    _head_moved_at = monotonic()


# Pan servo replaced 2026-08-06 (different model, 180deg/500-2500us rated). Recalibrated live on
# hardware. pi_servo_hat.move_servo_position's swing=90 formula has a hardcoded 1.0ms-at-position-0
# baseline, NOT this servo's real 500us minimum, so its "position" units sit shifted +45 from the
# servo's true 0-180deg physical scale (true_physical_deg = position + 45). Both hard stops were
# driven to and operator-confirmed exactly 90deg off center each: position=-45 -> 500us -> physical
# 0deg ("most extreme right"), position=135 -> 2500us -> physical 180deg ("most extreme left"). Their
# midpoint, position=45 (pulse exactly 1500us, the electrical center of 500-2500us), is the center --
# more reliable than an earlier eyeballed "looks centered" reading (position 48), since degree
# estimates by eye were independently shown noisy (+-20-50deg swings on identical repeats).
# offsetPan = requested_home(90) - center_position(45) = 45. Do NOT restore the old value of 15,
# which points far off-center on this servo.
#
# Tilt servo itself is UNCHANGED, but the operator suspected the mount was bumped during the pan
# rework and asked for a recheck (2026-08-06). It was: at the old offsetTilt=43, requested tilt=100
# (CAM_HOME_TILT_DEG, documented as "10deg below horizontal") read as ~10deg ABOVE horizontal instead
# -- a ~20deg shift, consistent with a physical bump, not a fresh full recalibration (unlike pan, no
# reason to suspect the servo's own range/slope changed). Re-centered live: requested=100 now lands
# correctly at raw=82 (operator-confirmed "perfect", 10deg below horizontal), giving
# offsetTilt = 100 - 82 = 18 (was 43).
#
# Those offsets (45 / 18) were in the old numbering, where robot1's home was pan 93 / tilt 100. Since
# 2026-10-31 home is 90/90 on every robot (config.py HEAD ANGLE NUMBERING), so robot1's are 42 / 8:
# same positions (48 / 82), new numbers. They live in config.py (SERVO_PAN_OFFSET_DEG /
# SERVO_TILT_OFFSET_DEG) so each robot sets its own in config_local.py; the raw clamps below are
# servo-hat positions and did not change.
offsetPan = SERVO_PAN_OFFSET_DEG
offsetTilt = SERVO_TILT_OFFSET_DEG

# Raw clamp floor/ceiling per channel, applied AFTER the offset above.
#
# Tilt floor lowered 30 -> 0 (2026-08-06): driven down from 60 (CAM_TILT_MIN_DEG=78's requirement)
# through 30, 10, to 0 in steps, each confirmed hardware-safe (moves freely, no strain, no mechanical
# stop reached even at 0/1.0ms pulse) -- operator chose 0 as the limit to stop at, not a hard stop
# hit. Gives CAM_TILT_MIN_DEG=78 (raw 60) comfortable margin.
#
# Tilt ceiling raised 150 -> 185 (2026-08-06, two passes). First pass: the offsetTilt shift above
# moves every raw requirement +25, so CAM_TILT_MAX_DEG=188 (raw=170) needed a ceiling above the old
# 150 just to stay reachable. Second pass, at the operator's request to find the real downward
# headroom: continued past that in steps (170 -> 190 -> 200), each confirmed hardware-safe, until
# raw=200 produced no further movement -- a clean saturation (no strain/buzzing), i.e. the effective
# mechanical limit sits between 190 and 200. Ceiling set to 185, 5 raw-units inside the last point
# that was still confirmed moving (190) rather than the saturation point itself.
#
# Pan's true rated ends (500us / 2500us pulse -> position -45 / +135 at swing=90) were both driven
# to and confirmed hardware-safe on 2026-08-06 -- moves freely, no strain, and each read back as
# exactly 90deg off center, matching the datasheet. Clamp set to [-40,130], 5 units inside each
# validated hard stop rather than sitting on it (avoid holding current against the end stop under
# vibration/load). This is also why the floor had to move at all: CAM_PAN_MIN_DEG /
# ESCAPE_SECTOR_PAN_DEG / SWEEP_PAN_START_DEG resolve to raw 0-5 under the new offsetPan=45, which
# the old shared floor of 30 (right for tilt, never validated for this pan servo) would have
# silently clamped away -- the same clamp-trap documented in config.py for the old offset, just
# relocated by the recalibration.
_CLAMP_RANGE = {
    0: (0, 185),     # tilt
    1: (-40, 130),   # pan
}


def _apply_index_offset(index, angle):
    if index == 0:
        angle = angle - offsetTilt  # adjust for offset
    if index == 1:
        angle = angle - offsetPan
    return angle


def _clamp_angle(index, angle):
    low, high = _CLAMP_RANGE.get(index, (30, 150))
    if angle < low:
        return low
    if angle > high:
        return high
    return angle


def servo_pulse(servos, index, angle):
    """(servo-hat position, pulse in microseconds) that a request for `angle` on channel `index` sends:
    the offset and clamp above, then pi_servo_hat.move_servo_position's swing=90 line (its minimum
    pulse at position 0, its maximum at 90; 1.0/2.0 ms unless the hat was set otherwise)."""
    position = _clamp_angle(index, _apply_index_offset(index, angle))
    low_ms = float(getattr(servos, 'minimum_pulse_width', 1.0))
    high_ms = float(getattr(servos, 'maximum_pulse_width', 2.0))
    return position, (position / 90.0 * (high_ms - low_ms) + low_ms) * 1000.0


def servoMove(servos, index, angle, *, cancelled: Callable[[], bool] | None = None):
    if cancelled is not None and cancelled():
        return
    global _head_servos
    if not _head_powered:
        return
    _head_servos = servos
    requested_angle = angle
    angle = _clamp_angle(index, _apply_index_offset(index, angle))
    if _last_requested.get(index) != requested_angle:
        _mark_head_moved()
    _last_requested[index] = requested_angle

    try:
        state = _last_command.get(index, {'angle': None, 'at': 0.0})
        current_angle = state['angle']

        # Skip duplicate target commands.
        if current_angle == angle:
            return

        # First command for a channel: move once, then future commands will sweep.
        if current_angle is None:
            with _servo_lock:
                if not _head_powered:
                    return
                servos.move_servo_position(index, angle)
            _last_command[index] = {'angle': angle, 'at': monotonic()}
            _mark_head_moved()
            return

        step = _SERVO_STEP_DEG if angle > current_angle else -_SERVO_STEP_DEG
        next_angle = current_angle

        with _servo_lock:
            while True:
                if not _head_powered:
                    return
                if cancelled is not None and cancelled():
                    return
                remaining = angle - next_angle
                if remaining == 0:
                    break

                if abs(remaining) <= _SERVO_STEP_DEG:
                    next_angle = angle
                else:
                    next_angle += step

                servos.move_servo_position(index, next_angle)
                _last_command[index] = {'angle': next_angle, 'at': monotonic()}
                _mark_head_moved()

                if next_angle == angle:
                    break

                sleep(_MIN_SERVO_INTERVAL_SEC)
    except Exception as e:
        # Rate-limit duplicate logs so journald is usable.
        global _last_servo_error
        now = datetime.now()
        key = (index, requested_angle, angle, str(e))
        # Preserve WHICH kind of failure this was -- see drivers/i2c_errors.py. (2026-09-02)
        error_type, errno = classify_i2c_error(e)

        if _last_servo_error['key'] == key and _last_servo_error['at'] is not None:
            dt = (now - _last_servo_error['at']).total_seconds()
            if dt < 5:
                _last_servo_error['count'] += 1
                return

            # Flush aggregate count when window elapses.
            if _last_servo_error['count'] > 0:
                logger.warning('servo error repeated count=%s index=%s req=%s adj=%s err=%s err_type=%s errno=%s',
                    _last_servo_error['count'], index, requested_angle, angle, e, error_type, errno
                )

        _last_servo_error = {'key': key, 'at': now, 'count': 0}
        logger.error('servo error index=%s req=%s adj=%s err=%s err_type=%s errno=%s',
            index, requested_angle, angle, e, error_type, errno
        )


def servoJump(servos, index, angle):
    """Move directly to `angle` in ONE write -- no 1deg/20ms smoothing.

    For moves that should be instant, not graceful. `robo cam center` (`PanTiltJogger.center()`)
    and robotmain's idle re-centre both used to route "return home" through `servoMove`'s smooth
    sweep, which steps through every intermediate degree between wherever the camera currently is
    and home. Measured live 2026-08-26 (see AGENTS.md's IMU section): a single recenter after an
    8x6deg jog produced 48-83 individual servo commands (up to ~330 real I2C transactions, at up
    to 4 per command -- see `_cache_auto_increment_bit` above) and a real, measured IMU sample-rate
    drop under the shared fair bus lock, worse than typical driving load. A "return to home"
    doesn't need to look smooth, so it should not pay that cost. `servoMove` is still correct for
    jog steps, which are already small (`CAM_JOG_STEP_DEG`) and where smooth motion is the point.
    """
    global _head_servos
    if not _head_powered:
        return
    _head_servos = servos
    requested_angle = angle
    angle = _clamp_angle(index, _apply_index_offset(index, angle))
    if _last_requested.get(index) != requested_angle:
        _mark_head_moved()
    _last_requested[index] = requested_angle

    try:
        state = _last_command.get(index, {'angle': None, 'at': 0.0})
        if state['angle'] == angle:
            return  # already there -- same dedup servoMove does

        with _servo_lock:
            if not _head_powered:
                return
            servos.move_servo_position(index, angle)
        _last_command[index] = {'angle': angle, 'at': monotonic()}
        _mark_head_moved()
    except Exception as e:
        # Rate-limit duplicate logs so journald is usable. Mirrors servoMove's handling.
        global _last_servo_error
        now = datetime.now()
        key = (index, requested_angle, angle, str(e))
        # Preserve WHICH kind of failure this was -- see drivers/i2c_errors.py. (2026-09-02)
        error_type, errno = classify_i2c_error(e)

        if _last_servo_error['key'] == key and _last_servo_error['at'] is not None:
            dt = (now - _last_servo_error['at']).total_seconds()
            if dt < 5:
                _last_servo_error['count'] += 1
                return

            if _last_servo_error['count'] > 0:
                logger.warning('servo error repeated count=%s index=%s req=%s adj=%s err=%s err_type=%s errno=%s',
                    _last_servo_error['count'], index, requested_angle, angle, e, error_type, errno
                )

        _last_servo_error = {'key': key, 'at': now, 'count': 0}
        logger.error('servo error index=%s req=%s adj=%s err=%s err_type=%s errno=%s',
            index, requested_angle, angle, e, error_type, errno
        )
