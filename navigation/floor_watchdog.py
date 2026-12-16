# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Floor-sensor watchdog: a floor sensor that stays down ends the behavior.

A failing floor sensor (a failed read, missing from the sample, or data older than `max_age_sec`)
first only pauses movement: the motion thread holds the active move and the roam loop stops driving
(see config.py FLOOR_SENSOR_*), and both carry on when it reads again. This thread watches the pair
independently of the main loop: a dropout shorter than `glitch_sec` is ignored, a longer one is
logged as a pause, and one that lasts `recover_sec` calls `on_fault(detail)` -- robotmain ends the
behavior and says "floor sensor error" -- and is latched until both have read cleanly for
`clear_sec` (`on_clear()`). `robot_support.require_motion_ok` refuses motion while it is latched.
"""

from __future__ import annotations

from threading import Event, Thread
from time import monotonic
from typing import Callable, Optional

from drivers.hazard import FloorGlitchFilter, floor_sensor_fault
from robot_logging import get_logger

logger = get_logger(__name__)


class FloorSensorWatchdog:
    def __init__(
        self,
        sensor_hub,
        *,
        max_age_sec: float,
        poll_hz: float,
        glitch_sec: float,
        recover_sec: float,
        clear_sec: float,
        startup_grace_sec: float,
        on_fault: Callable[[str], None],
        on_clear: Optional[Callable[[], None]] = None,
    ):
        self._hub = sensor_hub
        self._max_age = float(max_age_sec)
        self._period = 1.0 / max(float(poll_hz), 1.0)
        self._recover_sec = float(recover_sec)
        self._filter = FloorGlitchFilter(glitch_sec)
        self._pause_since: Optional[float] = None
        self._clear_sec = float(clear_sec)
        self._grace_sec = float(startup_grace_sec)
        self._on_fault = on_fault
        self._on_clear = on_clear
        self._fault: Optional[str] = None
        self._healthy_since: Optional[float] = None
        self._armed = False
        self._stop = Event()
        self._thread: Optional[Thread] = None

    @property
    def fault(self) -> Optional[str]:
        """The latched fault's detail, or None."""
        return self._fault

    def motion_fault(self) -> Optional[str]:
        """Why motion must be refused now: the latched fault, or before the watchdog arms (startup), a
        live reading, so a command in the first seconds is not let through on no data."""
        if self._armed:
            return self._fault
        try:
            return floor_sensor_fault(
                self._hub.latest_proximity(), self._hub.latest_proximity_age_sec(), self._max_age
            )
        except Exception as err:
            return f"read failed ({err})"

    def start(self) -> None:
        self._thread = Thread(target=self._run, name="floor-watchdog", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def _read(self, now: float) -> Optional[str]:
        try:
            prox = self._hub.latest_proximity()
            age = self._hub.latest_proximity_age_sec()
        except Exception as err:
            return f"read failed ({err})"
        _, side_fault = self._filter.filter(prox, now)
        if prox is None or age is None:
            return "no data"
        if float(age) > self._max_age:
            return f"stale ({float(age):.2f} s)"
        return side_fault

    def check(self, now: float, started: float) -> None:
        """One poll. Separate from the thread loop so it can be driven directly."""
        detail = self._read(now)
        if not self._armed:
            # At startup the sensors are still coming up: arm on the first clean reading, or after the
            # grace period so a pair that never comes up is still reported.
            if detail is None or now - started >= self._grace_sec:
                self._armed = True
            else:
                return
        if detail is not None:
            self._healthy_since = None
            if self._fault is not None:
                return  # latched
            if self._pause_since is None:
                self._pause_since = now
                logger.warning("floor sensor error (%s): movement paused", detail)
            elif now - self._pause_since >= self._recover_sec:
                self._pause_since = None
                self._fault = detail
                try:
                    self._on_fault(detail)
                except Exception as err:
                    logger.error("floor watchdog: on_fault failed: %s", err)
            return
        if self._pause_since is not None:
            logger.info("floor sensors back after %.2f s: movement resumes", now - self._pause_since)
            self._pause_since = None
        if self._fault is None:
            return
        if self._healthy_since is None:
            self._healthy_since = now
        if now - self._healthy_since >= self._clear_sec:
            self._fault = None
            self._healthy_since = None
            if self._on_clear is not None:
                try:
                    self._on_clear()
                except Exception as err:
                    logger.error("floor watchdog: on_clear failed: %s", err)

    def _run(self) -> None:
        started = monotonic()
        while not self._stop.wait(self._period):
            self.check(monotonic(), started)
