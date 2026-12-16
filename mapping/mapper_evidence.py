# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Lifecycle helpers for keeping mapping evidence aligned with the occupancy grid.

Kept separate from map2d so the invariants can be tested independently: evidence must always
have exactly the occupancy-grid shape, reset to zero with a fresh map, and receive identical
padding whenever the growable grid expands.
"""
from __future__ import annotations

from mapping.evidence import MapEvidence


def new_evidence_for_grid(grid) -> MapEvidence:
    """Create empty evidence with exactly the supplied occupancy-grid shape."""
    if getattr(grid, "ndim", None) != 2:
        raise ValueError("occupancy grid must be 2-D")
    return MapEvidence.empty(tuple(grid.shape))


def pad_evidence_with_grid(
    evidence: MapEvidence,
    *,
    pad_top: int,
    pad_bottom: int,
    pad_left: int,
    pad_right: int,
    expected_shape: tuple[int, int],
) -> None:
    """Apply grid-growth padding and assert that evidence stayed cell-for-cell aligned."""
    evidence.pad(pad_top, pad_bottom, pad_left, pad_right)
    evidence.validate(expected_shape)
