# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

from gpiozero import DigitalInputDevice, DigitalOutputDevice, PWMOutputDevice

from config import (
    MOTOR_LEFT_DIR_GPIO,
    MOTOR_LEFT_DIR_INVERT,
    MOTOR_LEFT_EN_GPIO,
    MOTOR_LEFT_FAULT_GPIO,
    MOTOR_LEFT_PWM_CHANNEL,
    MOTOR_LEFT_PWM_GPIO,
    MOTOR_LEFT_SCALE,
    MOTOR_MAX14870_HARDWARE_PWM,
    MOTOR_PWM_FREQUENCY_HZ,
    MOTOR_PWM_FREQUENCY_SW_HZ,
    MOTOR_RIGHT_DIR_GPIO,
    MOTOR_RIGHT_DIR_INVERT,
    MOTOR_RIGHT_EN_GPIO,
    MOTOR_RIGHT_FAULT_GPIO,
    MOTOR_RIGHT_PWM_CHANNEL,
    MOTOR_RIGHT_PWM_GPIO,
    MOTOR_RIGHT_SCALE,
)
from drivers.motor_driver import L_MTR, R_MTR, DifferentialMotorDriver
from robot_logging import get_logger

logger = get_logger("drivers/max14870_motor")

DEBUG_MOTOR_LOG = True


def _log(msg):
    if DEBUG_MOTOR_LOG:
        logger.info("motor: %s", msg)


def _clamp_unit_speed(speed):
    return max(0.0, min(1.0, abs(float(speed))))


class _HardwarePwmChannel:
    """RP1/BCM2711 real hardware PWM via `rpi-hardware-pwm` (sysfs)."""

    def __init__(self, *, hw_channel, hz):
        from rpi_hardware_pwm import HardwarePWM  # only needed on this path

        self._pwm = HardwarePWM(pwm_channel=hw_channel, hz=hz, chip=0)
        self._pwm.start(0)

    def change_duty_cycle(self, duty_pct):
        self._pwm.change_duty_cycle(duty_pct)


class _SoftwarePwmChannel:
    """gpiozero software PWM fallback (MOTOR_MAX14870_HARDWARE_PWM = False), for bring-up."""

    def __init__(self, *, gpio, hz):
        # initial_value=0 explicit, not relied on as a default: the pin must
        # come up actively driven low, not floating, from the first instant.
        self._pwm = PWMOutputDevice(gpio, frequency=hz, initial_value=0)

    def change_duty_cycle(self, duty_pct):
        self._pwm.value = duty_pct / 100.0


def _build_pwm_channel(*, hw_channel, gpio):
    if MOTOR_MAX14870_HARDWARE_PWM:
        return _HardwarePwmChannel(hw_channel=hw_channel, hz=MOTOR_PWM_FREQUENCY_HZ)
    return _SoftwarePwmChannel(gpio=gpio, hz=MOTOR_PWM_FREQUENCY_SW_HZ)


def _build_fault_input(side, gpio):
    if gpio is None:
        return None
    # pull_up=None: the PCB pulls ~FAULT up to the Pi's 3V3, so the Pi's own pull stays off and
    # active_state=False makes "low" read as active.
    fault = DigitalInputDevice(gpio, pull_up=None, active_state=False)
    fault.when_activated = lambda: logger.error(
        "motor: %s MAX14870 FAULT asserted (GPIO%s low) -- over-current or over-temperature; "
        "the chip has disabled its outputs", side, gpio
    )
    fault.when_deactivated = lambda: logger.warning(
        "motor: %s MAX14870 FAULT cleared (GPIO%s high)", side, gpio
    )
    if fault.is_active:
        logger.error("motor: %s MAX14870 FAULT already asserted at startup (GPIO%s low)", side, gpio)
    return fault


class Max14870MotorDriver(DifferentialMotorDriver):
    """MAX14870 DIR+PWM driver, one board per side. Replaces the TB6612
    (hardware-failed 2026-07-12 -- no current limiting, motor stall current
    exceeded its continuous rating).

    PWM backend is picked by `config.MOTOR_MAX14870_HARDWARE_PWM`: hardware
    PWM0 on GPIO18/19 (RP1/BCM2711 via `rpi-hardware-pwm`) when True, or
    gpiozero software PWM on the same pins when False. DIR is a plain
    gpiozero digital output.

    EN (active-low, on the custom motor PCB) starts HIGH (driver off) and is
    pulled low only when a side is driven; the PCB's pull-ups keep it high
    whenever this process isn't holding the pin. stop(brake=False) raises EN
    to tri-state the outputs (coast); a brake holds EN low with PWM at 0%,
    which shorts the motor.

    ~FAULT (MOTOR_*_FAULT_GPIO) is watched, not acted on: the chip disables
    its own outputs on a trip, and this logs the edge.
    """

    def __init__(self):
        self.pwm_left = _build_pwm_channel(
            hw_channel=MOTOR_LEFT_PWM_CHANNEL, gpio=MOTOR_LEFT_PWM_GPIO
        )
        self.pwm_right = _build_pwm_channel(
            hw_channel=MOTOR_RIGHT_PWM_CHANNEL, gpio=MOTOR_RIGHT_PWM_GPIO
        )
        self.dir_left = DigitalOutputDevice(MOTOR_LEFT_DIR_GPIO)
        self.dir_right = DigitalOutputDevice(MOTOR_RIGHT_DIR_GPIO)
        # initial_value=True: EN high = driver off. Constructing it low would enable the bridge
        # for the instant before stop() runs.
        self.en_left = DigitalOutputDevice(MOTOR_LEFT_EN_GPIO, initial_value=True)
        self.en_right = DigitalOutputDevice(MOTOR_RIGHT_EN_GPIO, initial_value=True)
        self.fault_left = _build_fault_input('left', MOTOR_LEFT_FAULT_GPIO)
        self.fault_right = _build_fault_input('right', MOTOR_RIGHT_FAULT_GPIO)
        self._last_signed_speed = {L_MTR: 0.0, R_MTR: 0.0}

        self.stop()

    def faults(self):
        """{'left': bool, 'right': bool} -- True while that driver's ~FAULT is asserted. A side
        with no FAULT line wired reads False."""
        return {
            'left': bool(self.fault_left is not None and self.fault_left.is_active),
            'right': bool(self.fault_right is not None and self.fault_right.is_active),
        }

    def stop(self, brake: bool = False):
        if not brake:
            # Genuine coast: tri-state via EN high, independent of PWM duty.
            _log("stop -> PWM=0, EN high (tri-state coast)")
            self.en_left.on()
            self.en_right.on()
        else:
            # Brake: EN low with PWM=0 drives both outputs low, shorting the motor.
            _log("stop -> PWM=0 (brake/short)")
            self.en_left.off()
            self.en_right.off()

        self.pwm_left.change_duty_cycle(0)
        self.pwm_right.change_duty_cycle(0)
        self._last_signed_speed[L_MTR] = 0.0
        self._last_signed_speed[R_MTR] = 0.0

    def _write_side(self, *, side, signed_speed, scale):
        signed_speed = float(signed_speed)
        scaled_speed = signed_speed * float(scale)
        duty_pct = _clamp_unit_speed(scaled_speed) * 100.0
        # DIR HIGH = forward, unless MOTOR_*_DIR_INVERT says that motor's wires
        # are swapped at its connector.
        forward = scaled_speed >= 0.0

        if side == 'left':
            dir_pin = self.dir_left
            pwm_out = self.pwm_left
            en_pin = self.en_left
            channel = L_MTR
            invert = MOTOR_LEFT_DIR_INVERT
        elif side == 'right':
            dir_pin = self.dir_right
            pwm_out = self.pwm_right
            en_pin = self.en_right
            channel = R_MTR
            invert = MOTOR_RIGHT_DIR_INVERT
        else:
            raise ValueError(f"Unknown motor side: {side}")

        en_pin.off()  # driving, not coasting
        dir_pin.value = forward != bool(invert)
        pwm_out.change_duty_cycle(duty_pct)
        self._last_signed_speed[channel] = signed_speed
        _log(
            f"set side={side} signed_speed={signed_speed:.3f} scale={float(scale):.3f} "
            f"scaled_speed={scaled_speed:.3f} duty_pct={duty_pct:.1f} forward={forward}"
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
