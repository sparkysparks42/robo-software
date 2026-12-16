# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

from time import monotonic, sleep
from typing import Any

from config import (
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    HEAD_SETTLE_BEFORE_DRIVE_SEC,
    SERVO_PAN,
    SERVO_TILT,
)
from drivers import servo
from navigation.controller import MAX_SPEED, NavigationController
from robot_logging import get_logger

logger = get_logger("navigation")

# Public constants used elsewhere
CCW = 1
CW = 2
spinRate = 208  # deg/sec baseline used by timed spin helper
SPIN_DURATION_GAIN_CW = 1.59
SPIN_DURATION_GAIN_CCW = 1.63


_controller = NavigationController()


def start(sensor_hub=None, encoder_tracker=None, motion_estimator=None):
    return _controller.start(
        sensor_hub=sensor_hub, encoder_tracker=encoder_tracker, motion_estimator=motion_estimator
    )


def configure(sensor_hub=None, encoder_tracker=None, motion_estimator=None, camera_obstacles=None):
    global _camera_obstacles
    if camera_obstacles is not None:
        _camera_obstacles = camera_obstacles
    return _controller.configure(
        sensor_hub=sensor_hub, encoder_tracker=encoder_tracker, motion_estimator=motion_estimator,
        camera_obstacles=camera_obstacles,
    )


_camera_obstacles = None


def camera_obstacle_hazard():
    """The camera obstacle memory's forward hazard (navigation/camera_obstacles.py), or None (off, or clear)."""
    memory = _camera_obstacles
    return None if memory is None else memory.hazard()


def stop_controller(timeout_sec: float = 1.0):
    return _controller.stop(timeout_sec=timeout_sec)


def spin_degrees_per_sec(speed=MAX_SPEED, direction=1):
    gain = SPIN_DURATION_GAIN_CW if direction >= 0 else SPIN_DURATION_GAIN_CCW
    gain = gain if gain > 1e-6 else 1.0
    return (spinRate * abs(float(speed))) / gain


def spin_degrees_from_duration(duration_sec, speed=MAX_SPEED, direction=1):
    sign = 1 if direction >= 0 else -1
    return spin_degrees_per_sec(speed=speed, direction=direction) * max(float(duration_sec), 0.0) * sign


def set_encoder_tracker(tracker):
    _controller.configure(encoder_tracker=tracker)


def get_drive_state():
    return _controller.get_drive_state()


def get_requested_drive_state():
    return _controller.get_requested_drive_state()


def get_balance_state():
    return _controller.get_balance_state()


def is_driving():
    return _controller.is_driving()


def latest_event():
    return _controller.latest_event()


def poll_event():
    return _controller.poll_event()


def pop_tilt_stop(max_age_sec: float):
    """The newest unhandled tilt safety stop (TILT_STOP_*), at most `max_age_sec` old, or None."""
    return _controller.pop_tilt_stop(max_age_sec)


def set_on_tilt_limit(callback):
    """Register what ends the behavior when TILT_STOP_MAX_STOPS land within TILT_STOP_WINDOW_SEC."""
    _controller.set_on_tilt_limit(callback)


def power_save():
    """Release stationary motor bridges on their owner thread, including a safety brake."""
    return _controller.submit_power_save()


def allStop(*, brake: bool = False):
    # brake=False preserves every existing caller's behavior byte-identical (coast, matching
    # _force_stop_motors' own default). brake=True short-brakes instead of coasting -- added
    # 2026-08-09 for behaviors/apriltag.py's search->approach transition, which needs to kill
    # real momentum carried over from a fast roam move before starting the graduated
    # speed-controlled approach; a coast would let that momentum keep closing distance for a beat.
    return _controller.submit_stop(blocking=False, brake=brake)


# --- operator abort latch (2026-08-03) ------------------------------------------------------
# WHY THIS EXISTS. `robo stop` used to be observed in exactly one place: the top of a behavior's
# tick, in robotmain's main loop. Any behavior that blocks the main loop therefore defers the stop
# until it finishes -- and the corner-escape ladder blocks it for TENS OF SECONDS (measured 37 s on
# 2026-08-03, worst case ESCAPE_MAX_ROUNDS x ESCAPE_ARC_MAX_ITERS cycles, i.e. minutes). The
# operator pressed stop mid-escape and the robot kept manoeuvring. A stop that does not stop is the
# most dangerous failure this codebase can have.
#
# Two halves, and BOTH are needed:
#   * Every parent-side command producer uses OperatorCommandQueue. Its STOP hook wakes the
#     motor controller without waiting for a behavior; the existing deceleration starts on
#     the next controller tick. Operator cancellation also rejects queued/subsequent legs.
#   * the LATCH, because stopping the motors once is not enough: a blocking ladder would simply
#     issue its next leg. Long sequences poll `abort_requested()` between legs and unwind.
#
# Operator cancellation returns ok=False/status="canceled". Ordinary allStop() retains its
# existing result and ramp behavior. The latch stays up until the main loop exits the behavior.


def request_abort(reason: str = "stop"):
    """Latch cancellation and wake the motor controller. Safe to call from any parent thread."""
    result = _controller.request_abort(reason)
    logger.warning("navigation ABORT requested reason=%s -- stopping motors", reason)
    return result


def abort_requested() -> bool:
    """True while an operator abort is latched. Poll between legs of any long sequence."""
    return _controller.abort_requested()


def clear_abort():
    """Drop the latch once the stop has been consumed by the main loop."""
    _controller.clear_abort()


# ttl_sec on the velocity wrappers is an opt-in deadman for hold-to-move jog; see
# NavigationController.submit_velocity. Default None keeps every existing caller byte-identical.
def forwardDrive(left, right, *, ttl_sec=None, safety=True):
    left = abs(float(left))
    right = abs(float(right))
    return _controller.submit_velocity(left, right, safety=bool(safety), ttl_sec=ttl_sec)


def reverseDrive(left, right, *, ttl_sec=None):
    left = -abs(float(left))
    right = -abs(float(right))
    return _controller.submit_velocity(left, right, safety=True, ttl_sec=ttl_sec)


def steerDrive(left, right, *, ttl_sec, obstacle_stop=True):
    """Signed per-track velocity for a closed-loop follower (behaviors/follow_me.py), re-sent every
    camera frame. Forward motion stays behind the cliff/obstacle gate (in-place spins are not gated,
    same as everywhere). ttl_sec is mandatory: if the caller stops re-sending, the motors stop. A
    re-steer within the same kind of motion keeps the accel ramp (controller._is_steer_update).
    obstacle_stop=False drops only the obstacle stops for this command (the dock's final leg); cliffs,
    floor faults, stale data and tilt still stop it."""
    return _controller.submit_velocity(
        float(left), float(right), safety=True, ttl_sec=float(ttl_sec), steer=True, obstacle_stop=bool(obstacle_stop)
    )


def set_obstacle_stop_override(off_sec):
    """`robo obstacle-stop off|on`: skip the drive gate's obstacle stops for off_sec seconds (<= 0 re-arms).
    Cliffs, floor-sensor faults, stale data and tilt stay armed."""
    return _controller.set_obstacle_stop_override(float(off_sec))


def obstacle_stop_override_remaining_sec():
    return _controller.obstacle_stop_override_remaining_sec()


def spinLeft(speed, *, ttl_sec=None):
    speed = abs(float(speed))
    return _controller.submit_velocity(-speed, speed, safety=False, ttl_sec=ttl_sec)


def spinRight(speed, *, ttl_sec=None):
    speed = abs(float(speed))
    return _controller.submit_velocity(speed, -speed, safety=False, ttl_sec=ttl_sec)


def robotSpin(deg, speed=MAX_SPEED, *, min_speed=None):
    # min_speed=None -> use the controller default (behavior floor). Manual primitives pass a
    # lower floor so `robo spin` can crawl; behaviors omit it and stay at MOTION_MIN_SPEED.
    kwargs: dict[str, Any] = {} if min_speed is None else {"min_speed": float(min_speed)}
    return _controller.submit_spin(float(deg), speed=float(speed), **kwargs)


def _head_home_for_motion() -> None:
    """Rule: the head is home and still whenever the chassis drives a distance or an arc, so the camera and
    the 8x8 look where the robot is going. A head left off home is put back here, with a warning: the
    behavior that left it should have. Then wait until HEAD_SETTLE_BEFORE_DRIVE_SEC after the last head
    move before the wheels start. Spins and velocity drives (jog, roam) are not covered: line follow
    searches with spins while the camera is tilted at the floor."""
    servos = servo.head_servos()
    if servos is not None:
        off = []
        for index, home in ((SERVO_PAN, CAM_HOME_PAN_DEG), (SERVO_TILT, CAM_HOME_TILT_DEG)):
            angle = servo.last_requested_angle(index)
            if angle is None or abs(angle - home) > 1e-6:
                off.append((index, home))
        if off:
            logger.warning(
                "head off home at motion start (pan=%s tilt=%s): homing it",
                servo.last_requested_angle(SERVO_PAN), servo.last_requested_angle(SERVO_TILT),
            )
            for index, home in off:
                servo.servoJump(servos, index, home)
    remaining = servo.head_moved_at() + float(HEAD_SETTLE_BEFORE_DRIVE_SEC) - monotonic()
    if remaining > 0.0:
        sleep(remaining)


def robotDriveDistance(
    inches, speed=MAX_SPEED, *, min_speed=None, overhead_stop_cm=None, obstacle_stop=True, safety=True,
):
    """obstacle_stop=False drops only the obstacle stops for this move (the dock's steps by the charger);
    cliffs, floor faults, stale data and tilt still stop it."""
    _head_home_for_motion()
    kwargs: dict[str, Any] = {} if min_speed is None else {"min_speed": float(min_speed)}
    if overhead_stop_cm is not None:
        kwargs["overhead_stop_cm"] = float(overhead_stop_cm)
    if not obstacle_stop:
        kwargs["obstacle_stop"] = False
    return _controller.submit_drive_distance(float(inches), speed=float(speed), safety=bool(safety), **kwargs)


def robotArcDistance(inches, turn_bias, speed=MAX_SPEED, *, safety=False, min_speed=None, overhead_stop_cm=None):
    """Encoder-terminated arc of `inches` outer-track travel at inner-track fraction `turn_bias`.

    Negative inches = reverse. turn_bias > 0 curves right (right track inner), < 0 curves left.
    A REVERSE arc is the corner-escape manoeuvre: unlike a straight reverse it moves the chassis
    laterally away from a flush wall, which is the clearance an in-place spin needs and cannot
    make for itself.
    """
    _head_home_for_motion()
    kwargs: dict[str, Any] = {} if min_speed is None else {"min_speed": float(min_speed)}
    if overhead_stop_cm is not None:
        kwargs["overhead_stop_cm"] = float(overhead_stop_cm)
    return _controller.submit_arc_distance(
        float(inches), float(turn_bias), speed=float(speed), safety=bool(safety), **kwargs
    )


def robotTravel(inches):
    inches = float(inches)
    if inches > 0:
        return forwardDrive(MAX_SPEED, MAX_SPEED)
    if inches < 0:
        return reverseDrive(MAX_SPEED, MAX_SPEED)
    return allStop()


def robotMove(turnRadius, speed=MAX_SPEED):
    return _controller.submit_arc(float(turnRadius), speed=float(speed), safety=True)


def robotTurn(turnRadius, angle):
    angle = float(angle)
    if turnRadius == 0:
        return robotSpin(angle)
    raise RuntimeError("robotTurn finite-radius motion not implemented in navigation controller")


def apply_drive_correction(left_speed, right_speed):
    return _controller.apply_drive_correction(float(left_speed), float(right_speed))


def test_motor_channel(motor_id, signed_speed):
    return _controller.submit_test_motor(int(motor_id), float(signed_speed))
