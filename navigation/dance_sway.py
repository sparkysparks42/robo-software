# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Nonblocking, IMU-bounded turns about a dance's original heading."""
import math
from time import monotonic

import config as cfg
import navigation
from robot_logging import get_logger

logger = get_logger("navigation/dance")


class DanceSway:
    def __init__(self):
        self.origin = None
        self.epoch = None
        self.target = None
        self.started = 0.0
        self.direction = 1
        self.report_at = 0.0

    def offset(self, sensor_hub):
        sample = sensor_hub.latest_imu() if sensor_hub is not None else None
        if sample is None:
            return 0.0
        try:
            heading = float(sample["heading_deg_total"])
        except (TypeError, KeyError, ValueError):
            return 0.0
        return heading - self.origin if self.origin is not None else 0.0

    def tick(self, sensor_hub, now, *, target_offset=None):
        """Start/continue a leg. Return True when at its target or after a recoverable timeout.

        The native proxy checks publisher heartbeat; this consumer also checks the exact
        sample timestamp. Never consume heading deltas owned by the pose estimator.
        """
        if navigation.abort_requested():
            navigation.allStop(brake=True)
            return True
        sample = sensor_hub.latest_imu() if sensor_hub is not None else None
        try:
            if sample is None:
                raise TypeError("no IMU sample")
            ts = float(sample["ts"])
            heading = float(sample["heading_deg_total"])
            epoch = int(sample["heading_epoch"])
        except (TypeError, KeyError, ValueError):
            navigation.allStop(brake=True)
            logger.warning("dance: IMU heading unavailable; holding position")
            return False
        # Read the clock after the sample: publication may advance during this tick.
        sample_now = monotonic()
        if not math.isfinite(heading) or not 0 <= sample_now - ts <= cfg.IMU_MAX_SAMPLE_AGE_SEC:
            navigation.allStop(brake=True)
            return False
        if self.origin is None:
            self.origin, self.epoch = heading, epoch
        if epoch != self.epoch:
            navigation.allStop(brake=True)
            self.origin, self.epoch, self.target = heading, epoch, None
            logger.info("dance: IMU heading reset; resetting swing reference")
            return True
        offset = heading - self.origin
        if target_offset is not None:
            if not math.isfinite(target_offset) or abs(target_offset) > 360.0 + cfg.DANCE_SWING_MAX_DEG:
                raise ValueError("dance target outside swing envelope")
            self.target = float(target_offset)
            self.direction = 1 if self.target > offset else -1
            self.started = now
            self.report_at = now
            logger.info("dance swing target %+.1f deg from start (current %+.1f)", self.target, offset)
        if self.target is None:
            navigation.allStop(brake=True)
            return True
        error = self.target - offset
        if self.direction * error <= cfg.DANCE_SWING_TOLERANCE_DEG:
            navigation.allStop(brake=True)
            logger.info("dance swing reached %+.1f deg (target %+.1f)", offset, self.target)
            if abs(self.target) >= 360.0:
                self.origin = heading
            self.target = None
            return True
        if now - self.started > cfg.DANCE_SWING_TIMEOUT_SEC:
            navigation.allStop(brake=True)
            logger.warning("dance swing took too long; pausing and choosing a new target")
            self.target = None
            return True
        # The controller owns acceleration. A low-power endpoint taper can stall the
        # tracks, and changing each velocity request also restarts its launch ramp.
        speed = cfg.DANCE_SPIN_SPEED
        if now >= self.report_at:
            self.report_at = now + 1.0
            logger.info("dance swing progress: measured %+.1f deg, target %+.1f deg, duty %.0f%%",
                        offset, self.target, speed * 100)
        turn = navigation.spinLeft if self.direction > 0 else navigation.spinRight
        turn(speed, ttl_sec=cfg.DANCE_MOTION_TTL_SEC)
        return False
