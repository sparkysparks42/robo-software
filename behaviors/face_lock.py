# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Follow-face's lock on one face: the first face it sees, then only that face.

Pure: no hardware, no clock (`now` is passed in). Each frame gives boxes (top, right, bottom, left) and
their unit 512-D Coral embeddings (None for a face cut off by the frame edge, or on dlib).

- Lock: the largest face with an embedding (the nearest person). Without the Coral embedder (dlib)
  the lock has no template and simply follows the largest face.
- Match: the closest face within FACE_LOCK_MATCH_DIST of the template. A small face across a room can
  score up to ~0.83 even for the right person (config.FACE_RECOG_MAX_DIST), so when the locked face
  was matched within FACE_LOCK_TRACK_SEC and it is the only face in view, FACE_LOCK_TRACK_DIST (or no
  embedding at all) is enough.
- Template: the seed embedding plus a running mean of firm matches; the distance is the nearer of
  the two, so the running mean can follow a turning head without drifting off the person.
- Lost: no match for FACE_LOCK_LOST_SEC releases the lock; the next face seen is locked.
"""

from __future__ import annotations

import math
from typing import Any, Optional, Sequence

import numpy as np


def _diameter(box) -> float:
    top, right, bottom, left = box
    return math.hypot(right - left, bottom - top)


def _unit(v) -> np.ndarray:
    v = np.asarray(v, np.float32)
    return v / max(float(np.linalg.norm(v)), 1e-9)


class FaceLock:
    def __init__(
        self,
        *,
        match_dist: float,
        track_dist: float,
        track_sec: float,
        lost_sec: float,
        template_alpha: float,
    ):
        self._match_dist = float(match_dist)
        self._track_dist = float(track_dist)
        self._track_sec = float(track_sec)
        self._lost_sec = float(lost_sec)
        self._alpha = float(template_alpha)
        self.reset()

    def reset(self) -> None:
        self.locked = False
        self._seed: Optional[np.ndarray] = None
        self._mean: Optional[np.ndarray] = None
        self._last_match_ts = 0.0

    def _distance(self, embedding) -> Optional[float]:
        seed, mean = self._seed, self._mean
        if embedding is None or seed is None or mean is None:
            return None
        e = _unit(embedding)
        return min(1.0 - float(seed @ e), 1.0 - float(mean @ e))

    def update(
        self, boxes: Sequence[Any], embeddings: Sequence[Any], now: float, *, embedder: bool = True
    ) -> tuple[Optional[Any], str]:
        """The locked face's box in this frame (or None) and an event for the log:
        "locked", "matched", "tracked" (matched on continuity), "searching" or "released".

        `embedder`: the vision process computes embeddings. Without it (dlib) the lock has no template.
        """
        if self.locked and now - self._last_match_ts > self._lost_sec:
            self.reset()
            return None, "released"
        if not self.locked:
            return self._acquire(boxes, embeddings, now, embedder)

        seed, mean = self._seed, self._mean
        if seed is None or mean is None:
            # No embeddings when locked (dlib): the largest face stands in for the person.
            if not boxes:
                return None, "searching"
            self._last_match_ts = now
            return max(boxes, key=_diameter), "matched"

        scored = [(d, box, e) for box, e in zip(boxes, embeddings) if (d := self._distance(e)) is not None]
        best = min(scored, key=lambda s: s[0], default=None)
        if best is not None and best[0] <= self._match_dist:
            d, box, e = best
            self._mean = _unit((1.0 - self._alpha) * mean + self._alpha * _unit(e))
            self._last_match_ts = now
            return box, "matched"
        recent = now - self._last_match_ts <= self._track_sec
        if recent and len(boxes) == 1:
            d = self._distance(embeddings[0])
            if d is None or d <= self._track_dist:
                self._last_match_ts = now
                return boxes[0], "tracked"
        return None, "searching"

    def _acquire(self, boxes, embeddings, now, embedder):
        embedded = [(box, e) for box, e in zip(boxes, embeddings) if e is not None]
        if embedder and embedded:
            box, e = max(embedded, key=lambda be: _diameter(be[0]))
            seed = _unit(e)
            self._seed, self._mean = seed, seed.copy()
        elif not embedder and boxes:
            box = max(boxes, key=_diameter)
            self._seed = self._mean = None
        else:
            # On the Coral a face cut off by the frame edge has no embedding: wait for a whole one.
            return None, "searching"
        self.locked = True
        self._last_match_ts = now
        return box, "locked"
