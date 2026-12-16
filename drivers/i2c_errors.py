# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Shared helper for classifying I2C read/write failures consistently across every device driver
on this bus (IMU, encoder, proximity, 8x8, battery, servo hat).

Every I2C error path in this codebase used to catch `Exception` broadly and print/log only the
message string, discarding the exception object -- so a clean NACK, a genuine bus/clock-stretch
timeout, a generic transfer failure, and an unrelated software bug were all indistinguishable once
turned into a string. `errno` differentiates them on this hardware (Pi's BCM I2C controller):

    errno 121 (EREMOTEIO)  clean NACK -- nothing answered
    errno 110 (ETIMEDOUT)  genuine bus/clock-stretch timeout -- something was on the
                           bus but never completed
    errno 5   (EIO)        generic transfer failure, least specific of the three
    errno 16  (EBUSY)      device locked elsewhere at the OS level -- notable since
                           drivers/i2c_mutex.py already serializes all Python-side access
    errno None             not an OSError at all -- a real software/driver bug, not a
                           hardware fault

Dependency-free (no hardware imports) so it can be imported and unit-tested off-hardware, same
discipline as drivers/tilt.py and drivers/hazard.py.
"""

from __future__ import annotations

from typing import Optional, Tuple


def classify(err: BaseException) -> Tuple[str, Optional[int]]:
    """Return (exception class name, errno or None) for logging alongside an I2C failure."""
    return type(err).__name__, getattr(err, "errno", None)
