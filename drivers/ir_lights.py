# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

from robot_logging import get_logger

logger = get_logger("drivers/ir_lights")

OFF = "off"
ON = "on"
PROBE = "probe"


class IrLightController:
    """Turns the camera-head IR LEDs on when the camera image goes dark.

    Fed the vision process's frame brightness (mean gray level 0-255) and that frame's capture
    time. Off: the image has to stay below `dark_level` for `hold_sec` before the LEDs come on at
    `duty`. On: the LEDs light the scene, so brightness can't tell whether the room is still dark.
    Every `recheck_sec` they go off for a probe; the first frame captured at least `settle_sec`
    after that is the room's own light. At or above `light_level` they stay off, otherwise they
    come back on. A probe that sees no new frame within `probe_timeout_sec` turns them back on.
    """

    def __init__(
        self,
        outputs,
        names,
        *,
        duty,
        dark_level,
        light_level,
        hold_sec,
        recheck_sec,
        settle_sec,
        probe_timeout_sec,
    ):
        self._outputs = outputs
        self._names = list(names)
        self._duty = float(duty)
        self._dark_level = float(dark_level)
        self._light_level = float(light_level)
        self._hold_sec = float(hold_sec)
        self._recheck_sec = float(recheck_sec)
        self._settle_sec = float(settle_sec)
        self._probe_timeout_sec = float(probe_timeout_sec)
        self.state = OFF
        self._dark_since = None
        self._next_probe = 0.0
        self._probe_start = 0.0

    def _drive(self, duty, log=True):
        for name in self._names:
            self._outputs.set_duty(name, duty, log=log)

    def resume(self, now):
        """Wake with the LEDs off; tick() turns them on once the image has stayed dark for `hold_sec`."""
        self._drive(0.0)
        self.state = OFF
        self._dark_since = None
        self._next_probe = 0.0

    def suspend(self):
        """Reset darkness/probe history and force the front LEDs off."""
        self._drive(0.0)
        self.state = OFF
        self._dark_since = None
        self._next_probe = 0.0

    def tick(self, now, brightness, frame_ts):
        """`brightness`/`frame_ts` are None when vision hasn't published a frame."""
        if self.state == OFF:
            if brightness is None or brightness >= self._dark_level:
                self._dark_since = None
                return
            if self._dark_since is None:
                self._dark_since = now
            if now - self._dark_since >= self._hold_sec:
                logger.info("ir lights: image dark (brightness %.0f) -> on at %.0f%%", brightness, self._duty * 100)
                self._drive(self._duty)
                self.state = ON
                self._next_probe = now + self._recheck_sec
            return

        if self.state == ON:
            if now >= self._next_probe:
                self._drive(0.0, log=False)
                self.state = PROBE
                self._probe_start = now
            return

        # PROBE
        if frame_ts is not None and brightness is not None and frame_ts >= self._probe_start + self._settle_sec:
            if brightness >= self._light_level:
                logger.info("ir lights: room lit (brightness %.0f with LEDs off) -> off", brightness)
                self._drive(0.0)
                self.state = OFF
                self._dark_since = None
            else:
                self._drive(self._duty, log=False)
                self.state = ON
                self._next_probe = now + self._recheck_sec
            return
        if now - self._probe_start >= self._probe_timeout_sec:
            self._drive(self._duty, log=False)
            self.state = ON
            self._next_probe = now + self._recheck_sec
