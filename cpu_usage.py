# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Per-core and overall CPU utilization from ``/proc/stat``.

Dependency-free and importable on a dev box (same discipline as ``cpu_health.py`` /
``mem_health.py``): a diagnostic must never be the reason something fails to start.

``/proc/stat`` counters are cumulative jiffies, so utilization is always a delta between two reads.
``CpuUsageSampler.sample()`` returns:

  cores      per-core busy % over the interval since the previous ``sample()`` call (instantaneous)
  avg        all-core busy % over that same interval
  avg_1m     all-core busy % over the trailing ``window_samples`` intervals (~1 minute at 1 Hz)

The first call has no previous read, so it returns None. ``avg_1m`` is over however much history
exists until the window fills, so it is never wildly wrong right after startup.
"""

from __future__ import annotations

from collections import deque
from typing import Deque, Dict, List, Optional, Tuple

STAT_PATH = "/proc/stat"

# (busy+idle total, idle) cumulative jiffies
_Counters = Tuple[int, int]


def read_cpu_counters() -> Optional[Tuple[_Counters, List[_Counters]]]:
    """Return ((total, idle) for all cores, [(total, idle) per core]) or None if unreadable."""
    try:
        overall: Optional[_Counters] = None
        cores: List[_Counters] = []
        with open(STAT_PATH, "r", encoding="utf-8") as fh:
            for line in fh:
                if not line.startswith("cpu"):
                    break
                name, _, rest = line.partition(" ")
                fields = [int(x) for x in rest.split()]
                # user nice system idle iowait irq softirq steal [guest guest_nice]; guest time is
                # already counted inside user/nice, so only the first 8 fields are summed.
                total = sum(fields[:8])
                idle = fields[3] + (fields[4] if len(fields) > 4 else 0)
                if name == "cpu":
                    overall = (total, idle)
                else:
                    cores.append((total, idle))
        if overall is None or not cores:
            return None
        return overall, cores
    except (OSError, ValueError, IndexError):
        return None


def _busy_percent(new: _Counters, old: _Counters) -> float:
    dtotal = new[0] - old[0]
    if dtotal <= 0:
        return 0.0
    didle = new[1] - old[1]
    return max(0.0, min(100.0, 100.0 * (dtotal - didle) / dtotal))


class CpuUsageSampler:
    def __init__(self, window_samples: int = 60):
        self._prev: Optional[Tuple[_Counters, List[_Counters]]] = None
        # window_samples intervals need window_samples + 1 cumulative snapshots.
        self._history: Deque[_Counters] = deque(maxlen=int(window_samples) + 1)

    def sample(self) -> Optional[Dict[str, object]]:
        current = read_cpu_counters()
        if current is None:
            return None
        overall, cores = current
        prev, self._prev = self._prev, current
        self._history.append(overall)
        if prev is None or len(prev[1]) != len(cores):
            return None
        return {
            "cores": [_busy_percent(new, old) for new, old in zip(cores, prev[1])],
            "avg": _busy_percent(overall, prev[0]),
            "avg_1m": _busy_percent(overall, self._history[0]),
        }
