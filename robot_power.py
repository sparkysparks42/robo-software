# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Robot-wide awake policy, independent of the behavior state machine and hardware imports."""

from functools import partial

from robot_logging import get_logger

logger = get_logger("power")


class AwakePowerState:
    def __init__(self, *, enabled, idle_sec, now, set_head_power, release_motors,
                 outputs=None, off_outputs=(), ir_lights=None):
        self.enabled = bool(enabled)
        self.idle_sec = max(0.0, float(idle_sec))
        self.awake = True
        self._last_activity = now
        self._head = set_head_power
        self._motors = release_motors
        self._outputs = outputs
        self._off_outputs = tuple(off_outputs)
        self._ir = ir_lights
        self._pending = {}
        self._retry_at = 0.0
        logger.info("power state: awake (idle saving %s, timeout %.1fs)",
                    "enabled" if self.enabled else "disabled", self.idle_sec)

    def _apply(self, now):
        for name, (action, attempts) in list(self._pending.items()):
            try:
                result = action()
                if result is False or (hasattr(result, "ok") and not result.ok):
                    raise RuntimeError(f"operation refused: {result}")
            except Exception:
                attempts += 1
                logger.warning("power state: %s failed (attempt %s/3)", name, attempts, exc_info=True)
                if attempts < 3:
                    self._pending[name] = (action, attempts)
                else:
                    del self._pending[name]
            else:
                logger.info("power state: %s applied", name)
                del self._pending[name]
        self._retry_at = now + 5.0

    def tick(self, now, *, command=False, busy=False):
        """Only commands, behavior/conversation execution and motion count as activity."""
        if not self.enabled:
            return
        if command or busy:
            self._last_activity = now
            target = True
        else:
            target = now - self._last_activity < self.idle_sec
        if target != self.awake:
            self.awake = target
            self._pending = {"head awake" if target else "head off": (lambda: self._head(target), 0)}
            if target and self._ir is not None:
                self._pending["IR awake"] = (partial(self._ir.resume, now), 0)
            if not target:
                self._pending["motor coast"] = (self._motors, 0)
                if self._ir is not None:
                    self._pending["IR off"] = (self._ir.suspend, 0)
                if self._outputs is not None:
                    available = self._outputs.names()
                    for name in self._off_outputs:
                        if name in available:
                            self._pending[f"output {name} off"] = (
                                partial(self._outputs.set, name, False), 0)
            logger.info("power state: %s", "awake" if target else "power saving")
            self._apply(now)
        elif self._pending and now >= self._retry_at:
            self._apply(now)
