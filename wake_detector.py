# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""The "rowbow" wake decision, shared by both voice interfaces.

openwakeword gives one score per mic chunk (~100 ms at CHUNK=1600). This module turns that score
stream into a yes/no, replacing the old single-chunk `score >= 0.75` test. See config.py's WAKE_*
block for the rules and why each exists.

Pure logic plus one thin VAD wrapper, so the decision is unit-testable without a mic or a model.
"""

from __future__ import annotations

from collections import deque
from time import monotonic
from typing import Callable, Optional

from robot_logging import get_logger

logger = get_logger("wake_detector")

STRONG = "strong"
REPEAT = "repeat"


class WakeWordDetector:
    """Feed one score per chunk to `update()`; it returns STRONG / REPEAT when the wake word fires,
    else None. Call `reset()` wherever the model itself is reset (after the robot speaks, after a
    session) so stale peaks and a pending first hit do not carry across."""

    def __init__(
        self,
        threshold: float,
        low_threshold: float,
        patience: int,
        repeat_window_sec: float,
        peak_gap_sec: float,
        log_floor: float,
        name: str = "rowbow",
        clock: Callable[[], float] = monotonic,
    ) -> None:
        if low_threshold > threshold:
            raise ValueError("low_threshold must not exceed threshold")
        self.threshold = threshold
        self.low_threshold = low_threshold
        self.patience = max(1, int(patience))
        self.repeat_window_sec = repeat_window_sec
        self.peak_gap_sec = peak_gap_sec
        self.log_floor = min(log_floor, low_threshold)
        self.name = name
        self._clock = clock
        self._first_hit_at: Optional[float] = None
        self._clear_peak()

    @classmethod
    def from_config(cls, config, clock: Callable[[], float] = monotonic) -> "WakeWordDetector":
        return cls(
            threshold=config.WAKE_THRESHOLD,
            low_threshold=config.WAKE_LOW_THRESHOLD,
            patience=config.WAKE_PATIENCE_FRAMES,
            repeat_window_sec=config.WAKE_REPEAT_WINDOW_SEC,
            peak_gap_sec=config.WAKE_PEAK_GAP_SEC,
            log_floor=config.WAKE_LOG_FLOOR,
            clock=clock,
        )

    def _clear_peak(self) -> None:
        self._in_peak = False
        self._peak_max = 0.0
        self._peak_raw_max = 0.0
        self._peak_vad_blocked = 0
        self._peak_vad_max = 0.0
        self._peak_frames_low = 0
        self._peak_frames_high = 0
        self._peak_outcome = "ignored"
        self._last_above_floor = 0.0
        self._run_low = 0
        self._run_high = 0
        self._low_hit_counted = False
        self._below_low_since: Optional[float] = None

    def reset(self) -> None:
        self._end_peak()
        self._first_hit_at = None

    def _end_peak(self) -> None:
        if self._in_peak:
            logger.info(
                "wake peak: %s max=%.3f raw_max=%.3f chunks>=low=%d chunks>=high=%d vad_blocked=%d vad_max=%.2f -> %s",
                self.name,
                self._peak_max,
                self._peak_raw_max,
                self._peak_frames_low,
                self._peak_frames_high,
                self._peak_vad_blocked,
                self._peak_vad_max,
                self._peak_outcome,
            )
        self._clear_peak()

    def update(self, raw_score: float, speech: bool = True, vad_score: float = 0.0) -> Optional[str]:
        """`speech` is the VAD verdict for this chunk (True when no VAD is in use); `vad_score` is
        that VAD's recent max, for the log only. A score with no recent speech counts as 0 but is
        still logged as raw_max/vad_blocked for tuning."""
        now = self._clock()
        raw_score = float(raw_score)
        score = raw_score if speech else 0.0

        if self._first_hit_at is not None and now - self._first_hit_at > self.repeat_window_sec:
            logger.info("wake: %s first hit expired, no repeat within %.1fs", self.name, self.repeat_window_sec)
            self._first_hit_at = None

        if raw_score >= self.log_floor:
            if not self._in_peak:
                self._in_peak = True
            self._last_above_floor = now
            self._peak_raw_max = max(self._peak_raw_max, raw_score)
            self._peak_max = max(self._peak_max, score)
            self._peak_vad_max = max(self._peak_vad_max, float(vad_score))
            if not speech:
                self._peak_vad_blocked += 1
        elif self._in_peak and now - self._last_above_floor >= self.peak_gap_sec:
            self._end_peak()

        if score >= self.low_threshold:
            self._run_low += 1
            self._peak_frames_low += 1
            self._below_low_since = None
        else:
            self._run_low = 0
            if self._below_low_since is None:
                self._below_low_since = now
            if self._low_hit_counted and now - self._below_low_since >= self.peak_gap_sec:
                self._low_hit_counted = False  # re-armed: the next rise is a distinct utterance
        if score >= self.threshold:
            self._run_high += 1
            self._peak_frames_high += 1
        else:
            self._run_high = 0

        if self._run_high >= self.patience:
            return self._fire(STRONG, score)

        if self._run_low >= self.patience and not self._low_hit_counted:
            self._low_hit_counted = True
            if self._first_hit_at is not None:
                return self._fire(REPEAT, score)
            self._first_hit_at = now
            self._peak_outcome = "first-hit"
            logger.info(
                "wake: %s low hit (%.3f), waiting %.1fs for a repeat", self.name, score, self.repeat_window_sec
            )
        return None

    def _fire(self, kind: str, score: float) -> str:
        self._peak_outcome = "FIRED-" + kind
        logger.info("wake: %s FIRED (%s, score=%.3f)", self.name, kind, score)
        self.reset()
        return kind


class RecentSpeechVad:
    """openwakeword's bundled Silero VAD, reduced to "was there speech in the last N chunks?".

    Constructed lazily by `make_vad()` so importing this module never needs onnxruntime."""

    def __init__(self, score_chunk: Callable, threshold: float, lookback_chunks: int, reset_states=None) -> None:
        self._score_chunk = score_chunk
        self._reset_states = reset_states
        self.threshold = threshold
        self.last_score = 0.0
        self._recent: deque = deque(maxlen=max(1, int(lookback_chunks)))

    def __call__(self, audio_int16) -> bool:
        self.last_score = float(self._score_chunk(audio_int16))
        self._recent.append(self.last_score)
        return self.recent_max >= self.threshold

    @property
    def recent_max(self) -> float:
        return max(self._recent) if self._recent else 0.0

    def reset(self) -> None:
        self._recent.clear()
        if self._reset_states is not None:
            self._reset_states()


def make_vad(config) -> Optional[RecentSpeechVad]:
    """None when WAKE_VAD_THRESHOLD is 0 or the VAD cannot load -- the detector then runs on raw
    scores, which is the pre-2026-11-06 behaviour minus nothing else, rather than losing voice."""
    if not config.WAKE_VAD_THRESHOLD or config.WAKE_VAD_THRESHOLD <= 0:
        logger.info("wake VAD disabled")
        return None
    try:
        from openwakeword.vad import VAD

        # openwakeword 0.6's VAD.predict() requires the input to be a whole multiple of its frame
        # size, and returns the MEAN Silero score over those frames. CHUNK=1600 -> four 400s.
        frame = _vad_frame_size(config.CHUNK)
        silero = VAD()
        lookback = int(round(config.WAKE_VAD_LOOKBACK_SEC * config.RATE / config.CHUNK))
        vad = RecentSpeechVad(
            lambda audio: silero.predict(audio, frame_size=frame),
            config.WAKE_VAD_THRESHOLD,
            lookback,
            reset_states=silero.reset_states,
        )
        logger.info(
            "wake VAD ready (threshold=%.2f, lookback=%d chunks, frame=%d)", config.WAKE_VAD_THRESHOLD, lookback, frame
        )
        return vad
    except Exception:
        logger.warning("wake VAD failed to load -- rowbow runs WITHOUT a speech gate", exc_info=True)
        return None


def _vad_frame_size(chunk: int) -> int:
    """Largest divisor of `chunk` no bigger than 640 (openwakeword's own default VAD frame)."""
    for size in range(min(640, chunk), 0, -1):
        if chunk % size == 0:
            return size
    return chunk
