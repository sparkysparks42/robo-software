# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Measure Python garbage-collection pauses.

Dependency-free and importable on a dev box (same discipline as ``drivers/tilt.py``), because it is
a diagnostic and must never be the reason something fails to start.

**Why this exists.** On 2026-08-02 the deterministic sensor loop removed I2C bus contention entirely
(lock wait 0.9 -> 0.1 ms) and the IMU *still* had a 41.9 ms worst gap. So the thing stalling sensor
reads is not the bus. The candidates are GIL handoff, OS scheduling, and GC -- and of those, GC was
the only one with no evidence either way. A gen-2 collection is stop-the-world across all 36 threads
in this process, and the heap is large (camera frames, occupancy grids, face encodings), so a pause
of tens of milliseconds is plausible and would hit every sensor stream simultaneously -- exactly the
signature observed.

``gc.callbacks`` fires on the thread that triggered the collection, before and after. The pause is
therefore measured where it actually happens, with no sampling.
"""

from __future__ import annotations

import gc
from threading import Lock
from time import monotonic
from typing import Dict, List, Optional


class GCProbe:
    """Records per-generation collection counts and pause durations."""

    def __init__(self, *, clock=monotonic):
        self._clock = clock
        self._lock = Lock()
        self._installed = False
        self._start_ts: Optional[float] = None
        self._counts: List[int] = [0, 0, 0]
        self._pause_sum: List[float] = [0.0, 0.0, 0.0]
        self._pause_max: List[float] = [0.0, 0.0, 0.0]
        self._window_ts = clock()

    def _callback(self, phase: str, info: Dict[str, int]) -> None:
        # Runs inside the collector on whichever thread triggered it. Keep it to arithmetic --
        # anything that allocates here would feed the very thing being measured.
        if phase == "start":
            self._start_ts = self._clock()
            return
        started = self._start_ts
        self._start_ts = None
        if started is None:
            return
        pause = self._clock() - started
        gen = int(info.get("generation", 0))
        if gen < 0 or gen > 2:
            return
        with self._lock:
            self._counts[gen] += 1
            self._pause_sum[gen] += pause
            if pause > self._pause_max[gen]:
                self._pause_max[gen] = pause

    def install(self) -> bool:
        if self._installed:
            return False
        gc.callbacks.append(self._callback)
        self._installed = True
        return True

    def uninstall(self) -> bool:
        if not self._installed:
            return False
        try:
            gc.callbacks.remove(self._callback)
        except ValueError:
            pass
        self._installed = False
        return True

    def stats(self, reset: bool = False) -> Dict[str, float]:
        with self._lock:
            elapsed = max(1e-9, self._clock() - self._window_ts)
            total_pause = sum(self._pause_sum)
            out: Dict[str, float] = {
                "elapsed_sec": elapsed,
                "gen0": self._counts[0],
                "gen1": self._counts[1],
                "gen2": self._counts[2],
                "collections": sum(self._counts),
                "pause_total_ms": total_pause * 1000.0,
                "pause_max_ms": max(self._pause_max) * 1000.0,
                "gen2_pause_max_ms": self._pause_max[2] * 1000.0,
                # Share of wall time spent stopped. If this is small but the max pause is large, GC
                # is a rare-but-severe stall rather than a steady tax -- different fix.
                "pause_fraction": (total_pause / elapsed) if elapsed > 0 else 0.0,
            }
            if reset:
                self._counts = [0, 0, 0]
                self._pause_sum = [0.0, 0.0, 0.0]
                self._pause_max = [0.0, 0.0, 0.0]
                self._window_ts = self._clock()
            return out


_PROBE: Optional[GCProbe] = None


def install_gc_probe() -> GCProbe:
    """Install (once) and return the process-wide probe."""
    global _PROBE
    if _PROBE is None:
        _PROBE = GCProbe()
        _PROBE.install()
    return _PROBE


def get_gc_probe() -> Optional[GCProbe]:
    return _PROBE


def format_gc_stats(stats: Optional[Dict[str, float]]) -> str:
    if not stats:
        return ""
    return "gc(n=%d/%d/%d max=%.1f gen2max=%.1f tot=%.1f frac=%.4f)" % (
        int(stats.get("gen0", 0)),
        int(stats.get("gen1", 0)),
        int(stats.get("gen2", 0)),
        float(stats.get("pause_max_ms", 0.0)),
        float(stats.get("gen2_pause_max_ms", 0.0)),
        float(stats.get("pause_total_ms", 0.0)),
        float(stats.get("pause_fraction", 0.0)),
    )
