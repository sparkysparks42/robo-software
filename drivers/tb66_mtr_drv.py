# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from drivers.tb66_motor import Tb66MotorDriver

CCW = 1
CW = 2
MAX_SPEED = 1.0

_driver = None


def _get_driver():
    global _driver
    if _driver is None:
        _driver = Tb66MotorDriver()
    return _driver


def allStop():
    _get_driver().stop()


def forwardDrive(left, right):
    _get_driver().drive(abs(float(left)), abs(float(right)))


def reverseDrive(left, right):
    _get_driver().drive(-abs(float(left)), -abs(float(right)))


def spinLeft(speed):
    speed = abs(float(speed))
    _get_driver().drive(-speed, speed)


def spinRight(speed):
    speed = abs(float(speed))
    _get_driver().drive(speed, -speed)
