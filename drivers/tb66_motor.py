# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

from time import sleep

from gpiozero import DigitalOutputDevice, PWMOutputDevice

from config import MOTOR_LEFT_SCALE, MOTOR_RIGHT_SCALE
from drivers.motor_driver import DifferentialMotorDriver, L_MTR, R_MTR
from robot_logging import get_logger

logger = get_logger("drivers/tb66_motor")


# How long to hold the TB6612 short-brake before releasing to coast/idle.
# Long enough to arrest the wheels, short enough not to sit with the H-bridge
# energized (battery drain). Tunable; not yet hardware-validated on wood.
BRAKE_HOLD_SEC = 0.25


PWM_DRIVE_LEFT = 12
FORWARD_LEFT_PIN = 5
REVERSE_LEFT_PIN = 6

PWM_DRIVE_RIGHT = 13
FORWARD_RIGHT_PIN = 17
REVERSE_RIGHT_PIN = 27

STANDBY_PIN = 22

DEBUG_MOTOR_LOG = True


def _log(msg):
    if DEBUG_MOTOR_LOG:
        logger.info("motor: %s", msg)


def _clamp_unit_speed(speed):
    return max(0.0, min(1.0, abs(float(speed))))


class Tb66MotorDriver(DifferentialMotorDriver):
    def __init__(self):
        self.drive_left = PWMOutputDevice(PWM_DRIVE_LEFT)
        self.drive_right = PWMOutputDevice(PWM_DRIVE_RIGHT)
        self.forward_left = DigitalOutputDevice(FORWARD_LEFT_PIN)
        self.reverse_left = DigitalOutputDevice(REVERSE_LEFT_PIN)
        self.forward_right = DigitalOutputDevice(FORWARD_RIGHT_PIN)
        self.reverse_right = DigitalOutputDevice(REVERSE_RIGHT_PIN)
        self.standby = DigitalOutputDevice(STANDBY_PIN)
        self._last_signed_speed = {L_MTR: 0.0, R_MTR: 0.0}
        self.standby.value = True
        self.stop()

    def stop(self, brake: bool = False):
        if brake:
            # TB6612 short-brake: both direction pins HIGH shorts the motor
            # windings, arresting the wheels near-instantly (vs. coast). Pulse
            # it for BRAKE_HOLD_SEC, then fall through to the coast/idle release
            # below so we don't sit with the H-bridge energized (battery drain).
            _log(f"stop(brake) -> short-brake pulse {BRAKE_HOLD_SEC:.2f}s, then release")
            self.forward_left.on()
            self.reverse_left.on()
            self.forward_right.on()
            self.reverse_right.on()
            self.drive_left.value = 1.0
            self.drive_right.value = 1.0
            sleep(BRAKE_HOLD_SEC)

        # coast/idle release: pins low, PWM 0 (also the plain brake=False path)
        _log("stop -> both PWM=0 and all direction pins low")
        self.forward_left.off()
        self.reverse_left.off()
        self.forward_right.off()
        self.reverse_right.off()
        self.drive_left.value = 0.0
        self.drive_right.value = 0.0
        self._last_signed_speed[L_MTR] = 0.0
        self._last_signed_speed[R_MTR] = 0.0

    def _write_side(self, *, side, signed_speed, scale):
        signed_speed = float(signed_speed)
        scaled_speed = signed_speed * float(scale)
        pwm = _clamp_unit_speed(scaled_speed)
        forward = scaled_speed >= 0.0

        if side == 'left':
            forward_pin = self.forward_left
            reverse_pin = self.reverse_left
            pwm_out = self.drive_left
            channel = L_MTR
        elif side == 'right':
            forward_pin = self.forward_right
            reverse_pin = self.reverse_right
            pwm_out = self.drive_right
            channel = R_MTR
        else:
            raise ValueError(f"Unknown motor side: {side}")

        forward_pin.value = forward and pwm > 0.0
        reverse_pin.value = (not forward) and pwm > 0.0
        pwm_out.value = pwm
        self._last_signed_speed[channel] = signed_speed
        _log(
            f"set side={side} signed_speed={signed_speed:.3f} scale={float(scale):.3f} "
            f"scaled_speed={scaled_speed:.3f} pwm={pwm:.3f} forward={forward}"
        )

    def set_motor(self, motor_id, signed_speed):
        if int(motor_id) == L_MTR:
            self._write_side(side='left', signed_speed=signed_speed, scale=MOTOR_LEFT_SCALE)
        elif int(motor_id) == R_MTR:
            self._write_side(side='right', signed_speed=signed_speed, scale=MOTOR_RIGHT_SCALE)
        else:
            raise ValueError(f"Unknown motor id: {motor_id}")

    def drive(self, left_speed, right_speed):
        left_speed = float(left_speed)
        right_speed = float(right_speed)
        _log(f"drive left_speed={left_speed:.3f} right_speed={right_speed:.3f}")
        self.set_motor(L_MTR, left_speed)
        self.set_motor(R_MTR, right_speed)
