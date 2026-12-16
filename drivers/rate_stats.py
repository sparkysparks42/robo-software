# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Inter-sample timing instrumentation for the shared-I2C sensor streams.

Dependency-free on purpose -- same discipline as ``drivers/tilt.py`` and ``drivers/hazard.py``, and
for the same reason: it must be importable and unit-testable on a dev box with no robot attached.

**Two numbers, not one, and they answer different questions.**

- ``dt`` -- the gap between consecutive samples of one stream. This is a SCHEDULING measure: it goes
  up when the thread does not get to run (GIL/CPU contention) *or* when it is queued behind someone
  else's bus transaction. The mean is nearly useless here; the WORST gap is the number that matters,
  because on this robot one long gap is a whole safety window (the forward gate has only ~10 cm of
  standoff) or a missed motion-termination check (spins are encoder-terminated).
- ``dur`` -- how long the sensor's own read call took. This is a BUS-OCCUPANCY measure: it is the
  time this stream held the shared I2C lock and thus the time it could have starved everyone else.

Recording both is what makes the two competing explanations separable. If every stream's ``dt``
degrades together while all the ``dur`` values stay flat, nothing is holding the bus longer than
before and the contention is for CPU/GIL. If one stream's ``dur`` grows and the others' ``dt`` grows
with it, that stream is holding the bus. (See README §9 "IMU rate drops to ~62 Hz under motion",
which is exactly this question and was never instrumented for it.)

Windows are NAMED because two consumers legitimately want different reporting periods over the same
stream: the 1 Hz ``[TELEMETRY][sensors]`` line resets proximity every second (it is a safety
readout), while the I2C rate line reports a longer window. Each window accumulates independently, so
neither consumer's reset truncates the other's.
"""

from __future__ import annotations

from threading import Lock
from time import monotonic
from typing import Callable, Dict, Iterable, Optional

# Histogram bucket edges, expressed as multiples of the stream's nominal period. Percentiles are
# reported as the bucket's upper edge, so the resolution is deliberately fine around 1.0x (is the
# stream holding cadence?) and coarse in the tail (how bad is bad?).
_EDGE_MULTIPLES = (0.5, 0.9, 1.0, 1.1, 1.25, 1.5, 2.0, 3.0, 5.0, 10.0, 20.0)

# A gap at or beyond this multiple of nominal counts as "late". 2x means at least one whole sample
# was missed, which is the point where a consumer notices.
_LATE_MULTIPLE = 2.0


class _Window:
    __slots__ = ("start_ts", "n", "sum_dt", "max_dt", "hist", "late", "dur_n", "sum_dur",
                 "max_dur", "wait_n", "sum_wait", "max_wait", "extra_n", "sum_extra", "max_extra")

    def __init__(self, start_ts: float, n_buckets: int):
        self.start_ts = start_ts
        self.n = 0
        self.sum_dt = 0.0
        self.max_dt = 0.0
        self.hist = [0] * n_buckets
        self.late = 0
        self.dur_n = 0
        self.sum_dur = 0.0
        self.max_dur = 0.0
        self.wait_n = 0
        self.sum_wait = 0.0
        self.max_wait = 0.0
        self.extra_n = 0
        self.sum_extra = 0.0
        self.max_extra = 0.0


class RateTracker:
    """Accumulates inter-sample gaps and read durations for one sensor stream."""

    def __init__(
        self,
        name: str,
        nominal_hz: float,
        *,
        windows: Iterable[str] = ("default",),
        clock: Callable[[], float] = monotonic,
    ):
        self.name = str(name)
        self.nominal_hz = float(nominal_hz)
        self.nominal_period = 1.0 / max(1e-6, self.nominal_hz)
        self._edges = tuple(self.nominal_period * m for m in _EDGE_MULTIPLES)
        self._late_threshold = self.nominal_period * _LATE_MULTIPLE
        self._clock = clock
        self._lock = Lock()
        now = self._clock()
        self._windows: Dict[str, _Window] = {
            str(w): _Window(now, len(self._edges) + 1) for w in windows
        }

    def record(
        self,
        dt: Optional[float] = None,
        dur: Optional[float] = None,
        wait: Optional[float] = None,
        extra: Optional[float] = None,
    ) -> None:
        """Record one sample. ``dt`` may be None for the first sample of a stream (no previous
        timestamp to difference against); ``dur``, ``wait`` and ``extra`` may be None for streams
        whose read time / bus-lock wait / hold time are not measured. ``wait`` is the part of
        ``dur`` spent blocked on the shared bus lock, i.e. queued behind another sensor rather than
        transferring. ``extra`` is a second, caller-defined duration bucket alongside ``wait`` --
        for a sensor read it is the part of ``dur`` spent actually holding the lock (the true
        after-lock transfer time, taken from ``drivers/i2c_mutex.py``'s own wait/call split rather
        than derived as ``dur - wait``, since ``dur`` also covers any non-locked Python in the same
        call); for the i2c-commands thread it is instead used for the complementary "running but
        touching neither queue nor lock" time. Rendered by ``format_stats`` as ``cl=``. (2026-08-26)
        """
        with self._lock:
            for window in self._windows.values():
                if dt is not None:
                    gap = float(dt)
                    window.n += 1
                    window.sum_dt += gap
                    if gap > window.max_dt:
                        window.max_dt = gap
                    if gap >= self._late_threshold:
                        window.late += 1
                    idx = len(self._edges)
                    for i, edge in enumerate(self._edges):
                        if gap < edge:
                            idx = i
                            break
                    window.hist[idx] += 1
                if dur is not None:
                    window.dur_n += 1
                    window.sum_dur += float(dur)
                    if float(dur) > window.max_dur:
                        window.max_dur = float(dur)
                if wait is not None:
                    window.wait_n += 1
                    window.sum_wait += float(wait)
                    if float(wait) > window.max_wait:
                        window.max_wait = float(wait)
                if extra is not None:
                    window.extra_n += 1
                    window.sum_extra += float(extra)
                    if float(extra) > window.max_extra:
                        window.max_extra = float(extra)

    def stats(self, window: str = "default", reset: bool = False) -> Dict[str, float]:
        """Snapshot of one window. ``reset`` starts a fresh window for that consumer only."""
        with self._lock:
            state = self._windows.get(str(window))
            if state is None:
                state = _Window(self._clock(), len(self._edges) + 1)
                self._windows[str(window)] = state
            n = state.n
            elapsed = max(1e-9, self._clock() - state.start_ts)

            def pct(p: float) -> float:
                if n == 0:
                    return 0.0
                target = p * n
                cum = 0
                for i, count in enumerate(state.hist):
                    cum += count
                    if cum >= target:
                        return self._edges[i] if i < len(self._edges) else self._edges[-1]
                return self._edges[-1]

            out: Dict[str, float] = {
                "samples": n,
                "elapsed_sec": elapsed,
                # Rate is derived from the sample COUNT over wall time, not from 1/mean_dt, so a
                # stream that stopped entirely reports 0 Hz rather than a stale healthy-looking mean.
                "hz": (n / elapsed) if n else 0.0,
                "nominal_hz": self.nominal_hz,
                "mean_dt_ms": (state.sum_dt / n * 1000.0) if n else 0.0,
                "p50_dt_ms": pct(0.50) * 1000.0,
                "p95_dt_ms": pct(0.95) * 1000.0,
                "p99_dt_ms": pct(0.99) * 1000.0,
                "max_dt_ms": state.max_dt * 1000.0,
                "late": state.late,
                "reads": state.dur_n,
                "mean_dur_ms": (state.sum_dur / state.dur_n * 1000.0) if state.dur_n else 0.0,
                "max_dur_ms": state.max_dur * 1000.0,
                "waits": state.wait_n,
                "mean_wait_ms": (state.sum_wait / state.wait_n * 1000.0) if state.wait_n else 0.0,
                "max_wait_ms": state.max_wait * 1000.0,
                "extras": state.extra_n,
                "mean_extra_ms": (state.sum_extra / state.extra_n * 1000.0) if state.extra_n else 0.0,
                "max_extra_ms": state.max_extra * 1000.0,
            }
            if reset:
                self._windows[str(window)] = _Window(self._clock(), len(self._edges) + 1)
            return out


def format_stats(stats: Optional[Dict[str, float]]) -> str:
    """Compact one-stream rendering for the journal line.

    ``rd=`` is mean/max read duration (bus hold); everything before it is cadence. Durations are
    omitted when the stream does not measure them, so the field's absence is meaningful.
    """
    if not stats:
        return "n/a"
    text = "hz=%.1f mean=%.1f p95=%.1f max=%.1f late=%d" % (
        float(stats.get("hz", 0.0)),
        float(stats.get("mean_dt_ms", 0.0)),
        float(stats.get("p95_dt_ms", 0.0)),
        float(stats.get("max_dt_ms", 0.0)),
        int(stats.get("late", 0)),
    )
    if int(stats.get("reads", 0)) > 0:
        text += " rd=%.1f/%.1f" % (
            float(stats.get("mean_dur_ms", 0.0)),
            float(stats.get("max_dur_ms", 0.0)),
        )
    if int(stats.get("waits", 0)) > 0:
        # How much of rd= was spent queued behind another sensor on the shared bus lock.
        text += " wt=%.1f/%.1f" % (
            float(stats.get("mean_wait_ms", 0.0)),
            float(stats.get("max_wait_ms", 0.0)),
        )
    if int(stats.get("extras", 0)) > 0:
        # The true after-lock time: rd= is wait + this + any non-locked Python in the same call, so
        # cl= (rather than rd - wt) is exact instead of an approximation across two separate means.
        text += " cl=%.1f/%.1f" % (
            float(stats.get("mean_extra_ms", 0.0)),
            float(stats.get("max_extra_ms", 0.0)),
        )
    return text
