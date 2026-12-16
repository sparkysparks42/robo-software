# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Per-cell observation evidence and freshness state for persistent mapping.

Occupancy belief remains in SimpleMapper's log-odds grid.  This module deliberately keeps
observation quality separate: evidence answers "how well/how recently have we observed this
cell?", not "is this cell occupied?".
"""
from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np

# uint16 leaves headroom if the cap is tuned upward later.  The deliberately-low default cap
# prevents a frequently scanned cell from accumulating effectively-infinite historical authority;
# occupancy itself is still free to change immediately through the existing log-odds fusion path.
DEFAULT_EVIDENCE_CAP = 255


@dataclass
class MapEvidence:
    count: np.ndarray
    last_seen_s: np.ndarray
    cap: int = DEFAULT_EVIDENCE_CAP

    @classmethod
    def empty(cls, shape: tuple[int, int], *, cap: int = DEFAULT_EVIDENCE_CAP) -> "MapEvidence":
        if len(shape) != 2 or shape[0] <= 0 or shape[1] <= 0:
            raise ValueError(f"invalid evidence shape: {shape}")
        return cls(
            count=np.zeros(shape, dtype=np.uint16),
            last_seen_s=np.zeros(shape, dtype=np.float64),
            cap=int(cap),
        )

    @property
    def shape(self) -> tuple[int, int]:
        return self.count.shape

    def validate(self, expected_shape: tuple[int, int]) -> None:
        if self.count.shape != expected_shape or self.last_seen_s.shape != expected_shape:
            raise ValueError(
                f"evidence shape mismatch: count={self.count.shape} "
                f"last_seen={self.last_seen_s.shape} expected={expected_shape}"
            )
        if self.count.ndim != 2 or self.last_seen_s.ndim != 2:
            raise ValueError("evidence arrays must be 2-D")
        if self.cap <= 0 or self.cap > np.iinfo(np.uint16).max:
            raise ValueError(f"invalid evidence cap: {self.cap}")

    def pad(self, pad_top: int, pad_bottom: int, pad_left: int, pad_right: int) -> None:
        padding = ((int(pad_top), int(pad_bottom)), (int(pad_left), int(pad_right)))
        self.count = np.pad(self.count, padding, mode="constant", constant_values=0)
        self.last_seen_s = np.pad(self.last_seen_s, padding, mode="constant", constant_values=0.0)

    def observe_cells(
        self,
        rows: np.ndarray | list[int] | tuple[int, ...],
        cols: np.ndarray | list[int] | tuple[int, ...],
        *,
        observed_at_s: float | None = None,
    ) -> None:
        """Record one independent observation for each unique cell in this call.

        De-duplicating here is important for the 8x8 ToF path: several rays in one sensor update
        can cross the same map cell.  Those are not independent revisits and must not inflate map
        confidence simply because the sensor has many pixels.
        """
        rows_arr = np.asarray(rows, dtype=np.int64).reshape(-1)
        cols_arr = np.asarray(cols, dtype=np.int64).reshape(-1)
        if rows_arr.size != cols_arr.size:
            raise ValueError("rows and cols must have the same length")
        if rows_arr.size == 0:
            return

        in_bounds = (
            (rows_arr >= 0) & (rows_arr < self.count.shape[0]) &
            (cols_arr >= 0) & (cols_arr < self.count.shape[1])
        )
        rows_arr, cols_arr = rows_arr[in_bounds], cols_arr[in_bounds]
        if rows_arr.size == 0:
            return

        flat = np.unique(rows_arr * self.count.shape[1] + cols_arr)
        rr = flat // self.count.shape[1]
        cc = flat % self.count.shape[1]
        current = self.count[rr, cc].astype(np.uint32)
        self.count[rr, cc] = np.minimum(current + 1, int(self.cap)).astype(np.uint16)
        self.last_seen_s[rr, cc] = float(time.time() if observed_at_s is None else observed_at_s)

    def observe_cell(self, row: int, col: int, *, observed_at_s: float | None = None) -> None:
        self.observe_cells([row], [col], observed_at_s=observed_at_s)

    def low_evidence_mask(self, minimum_observations: int) -> np.ndarray:
        return self.count < max(0, int(minimum_observations))

    def stale_mask(self, stale_after_s: float, *, now_s: float | None = None) -> np.ndarray:
        now = float(time.time() if now_s is None else now_s)
        threshold = now - max(0.0, float(stale_after_s))
        # Never-observed cells are handled by frontier/low-evidence selection, not freshness.
        return (self.count > 0) & (self.last_seen_s < threshold)


def evidence_from_npz(data, expected_shape: tuple[int, int], *, cap: int = DEFAULT_EVIDENCE_CAP) -> MapEvidence:
    """Load additive evidence fields, falling back safely only for pre-feature map files.

    A map with neither field predates evidence and legitimately starts with zero evidence.  A map
    with only one field is malformed and must be rejected rather than silently discarding the
    surviving evidence array.
    """
    has_count = "evidence_count" in data.files
    has_last_seen = "evidence_last_seen_s" in data.files
    if not has_count and not has_last_seen:
        return MapEvidence.empty(expected_shape, cap=cap)
    if has_count != has_last_seen:
        raise ValueError("persisted map contains incomplete evidence fields")

    raw_count = np.asarray(data["evidence_count"])
    if raw_count.ndim != 2 or raw_count.shape != expected_shape:
        raise ValueError(f"invalid evidence_count shape: {raw_count.shape}; expected {expected_shape}")
    if not np.issubdtype(raw_count.dtype, np.integer):
        raise ValueError(f"evidence_count must be integer, got {raw_count.dtype}")
    if np.any(raw_count < 0) or np.any(raw_count > int(cap)):
        raise ValueError("evidence_count contains values outside the configured evidence cap")

    raw_last_seen = np.asarray(data["evidence_last_seen_s"])
    if raw_last_seen.ndim != 2 or raw_last_seen.shape != expected_shape:
        raise ValueError(f"invalid evidence_last_seen_s shape: {raw_last_seen.shape}; expected {expected_shape}")
    if not np.issubdtype(raw_last_seen.dtype, np.number):
        raise ValueError(f"evidence_last_seen_s must be numeric, got {raw_last_seen.dtype}")
    if not np.all(np.isfinite(raw_last_seen)) or np.any(raw_last_seen < 0):
        raise ValueError("evidence_last_seen_s contains invalid timestamps")

    evidence = MapEvidence(
        count=raw_count.astype(np.uint16, copy=True),
        last_seen_s=raw_last_seen.astype(np.float64, copy=True),
        cap=int(cap),
    )
    evidence.validate(expected_shape)
    return evidence
