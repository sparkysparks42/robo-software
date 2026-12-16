# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

from abc import ABC, abstractmethod


L_MTR = 1
R_MTR = 0


class DifferentialMotorDriver(ABC):
    """Hardware abstraction for left/right differential drive motors."""

    @abstractmethod
    def stop(self, brake: bool = False):
        """Cease motion. brake=False leaves the motors to coast (freewheel);
        brake=True actively short-brakes them (if supported) to arrest the
        wheels and holds the brake until another command releases it."""
        raise NotImplementedError

    @abstractmethod
    def drive(self, left_speed: float, right_speed: float):
        raise NotImplementedError

    @abstractmethod
    def set_motor(self, motor_id: int, signed_speed: float):
        raise NotImplementedError


def build_motor_driver() -> DifferentialMotorDriver:
    from drivers.max14870_motor import Max14870MotorDriver
    return Max14870MotorDriver()
