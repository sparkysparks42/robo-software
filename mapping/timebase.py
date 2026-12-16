# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Cross-process, time-indexed history of the IMU's cumulative heading (TIMEBASE_PLAN.md Step 3,
Gap C). Answers one question -- "what did cumulative heading read at time T, for T in the recent
past" -- for any process, given Steps 1 and 2's now-trustworthy, kernel-sourced timestamps.

Dependency-free and importable without hardware, same discipline as drivers/tilt.py: only stdlib
plus procs/shm_slot.ShmSlot (itself dependency-free -- pickle, struct, multiprocessing.shared_memory).

`TimebaseWriter` is driven by the i2c child's IMU reader on every real sample (see
drivers/ICM20948.py::poll_once). `TimebaseReader` can attach to that writer's slot from ANY
process, mirroring the existing pattern at vision_proc.py's sensor-slot attachment, where the
vision process already attaches to the i2c child's slot as a second, read-only reader.

NOT pose estimation. NOT fused with anything. NOT wired into any live behavior, navigation path, or
the map -- see TIMEBASE_PLAN.md Section 7's scope boundary. This module answers a query and nothing
else; whether/when to build a consumer on top is a separate decision.
"""

from __future__ import annotations

from collections import deque
from typing import Deque, List, Optional, Tuple

from procs.shm_slot import ShmSlot

DEFAULT_HISTORY_SEC = 2.0
DEFAULT_MAX_SAMPLES = 512

_Sample = Tuple[float, float]  # (monotonic_ts, cumulative_heading_deg)


class TimebaseWriter:
    """Owns the ring buffer and republishes it wholesale on every new sample.

    One instance per process, driven from the IMU reader thread. The buffer is a `deque(maxlen=)`
    so eviction of the oldest sample when full is O(1) and needs no manual bookkeeping; `record()`
    is the only mutator, so this class carries no locking of its own -- correctness across the
    process boundary is entirely `ShmSlot`'s seqlock, same as the sensor snapshot slot.
    """

    def __init__(self, slot: ShmSlot, max_samples: int = DEFAULT_MAX_SAMPLES):
        self._slot = slot
        self._buf: Deque[_Sample] = deque(maxlen=max(2, int(max_samples)))

    def record(self, ts: float, cum_heading_deg: float) -> None:
        self._buf.append((float(ts), float(cum_heading_deg)))
        self._slot.publish(list(self._buf))


class TimebaseReader:
    """Attaches to an existing TimebaseWriter's slot from any process, read-only."""

    def __init__(self, slot: ShmSlot):
        self._slot = slot

    def query_at(self, ts: float) -> Optional[float]:
        """Interpolated cumulative heading at `ts`.

        Returns `None` -- never a guess -- if `ts` falls outside the buffered window (older than
        the oldest sample, or newer than the newest one) or if nothing has been published yet.
        Same fail-closed discipline `PROXIMITY_MAX_AGE_SEC` uses elsewhere in this codebase: a
        caller that gets `None` knows to treat this as "no answer," not to silently extrapolate.
        """
        samples = self._slot.read()
        if not samples:
            return None
        return query_at(samples, ts)


def query_at(samples: List[_Sample], ts: float) -> Optional[float]:
    """Pure interpolation over an explicit (already time-ordered) sample list -- split out of
    TimebaseReader so it can be unit-tested against a synthetic buffer with no ShmSlot involved,
    per TIMEBASE_PLAN.md Step 3's own validation instruction."""
    if not samples:
        return None
    oldest_ts, oldest_val = samples[0]
    newest_ts, newest_val = samples[-1]
    if ts < oldest_ts or ts > newest_ts:
        return None
    if ts == oldest_ts:
        return oldest_val
    if ts == newest_ts:
        return newest_val

    # Linear scan: at DEFAULT_MAX_SAMPLES (512) and query rates nowhere near the IMU's own 100Hz,
    # this is not a hot path shared with any real-time sensor loop, so a binary search would be
    # complexity this doesn't need.
    for i in range(1, len(samples)):
        t1, v1 = samples[i]
        if ts <= t1:
            t0, v0 = samples[i - 1]
            if t1 == t0:
                return v0
            frac = (ts - t0) / (t1 - t0)
            return v0 + frac * (v1 - v0)
    return newest_val  # unreachable given the bounds check above; fail safe rather than raise
