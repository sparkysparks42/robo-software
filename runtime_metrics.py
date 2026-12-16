# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from dataclasses import dataclass
from time import monotonic


@dataclass
class RuntimeMetrics:
    loop_count: int = 0
    command_count: int = 0
    _last_log_at: float = 0.0

    def tick_loop(self):
        self.loop_count += 1

    def tick_command(self):
        self.command_count += 1

    def maybe_snapshot(self, every_sec: float):
        now = monotonic()
        if self._last_log_at == 0.0:
            self._last_log_at = now
            return None
        dt = now - self._last_log_at
        if dt < every_sec:
            return None
        loops = self.loop_count
        cmds = self.command_count
        self.loop_count = 0
        self.command_count = 0
        self._last_log_at = now
        return {
            'window_sec': round(dt, 2),
            'loops_per_sec': round(loops / dt, 2),
            'commands_per_sec': round(cmds / dt, 2),
        }
