# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import unittest

from wake_detector import REPEAT, STRONG, RecentSpeechVad, WakeWordDetector, _vad_frame_size

CHUNK_SEC = 0.1


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def _detector(clock, threshold=0.85, low_threshold=0.50, patience=2):
    return WakeWordDetector(
        threshold=threshold,
        low_threshold=low_threshold,
        patience=patience,
        repeat_window_sec=5.0,
        peak_gap_sec=0.5,
        log_floor=0.30,
        clock=clock,
    )


def _feed(det, clock, scores, speech=True):
    """One score per 100 ms chunk; returns the results that were not None."""
    fired = []
    for s in scores:
        r = det.update(s, speech=speech)
        if r is not None:
            fired.append(r)
        clock.t += CHUNK_SEC
    return fired


class TestWakeWordDetector(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.det = _detector(self.clock)

    def test_single_chunk_spike_does_not_fire(self):
        self.assertEqual(_feed(self.det, self.clock, [0.0, 0.99, 0.0, 0.0]), [])

    def test_sustained_high_fires_strong(self):
        self.assertEqual(_feed(self.det, self.clock, [0.2, 0.9, 0.95, 0.3]), [STRONG])

    def test_one_long_low_utterance_counts_once(self):
        self.assertEqual(_feed(self.det, self.clock, [0.6] * 8 + [0.0] * 3), [])

    def test_dip_shorter_than_gap_is_same_utterance(self):
        self.assertEqual(_feed(self.det, self.clock, [0.6, 0.6, 0.1, 0.1, 0.6, 0.6]), [])

    def test_two_distinct_low_peaks_within_window_fire_repeat(self):
        scores = [0.6, 0.6] + [0.0] * 15 + [0.55, 0.6]
        self.assertEqual(_feed(self.det, self.clock, scores), [REPEAT])

    def test_low_peaks_further_apart_than_window_do_not_fire(self):
        scores = [0.6, 0.6] + [0.0] * 60 + [0.6, 0.6]
        self.assertEqual(_feed(self.det, self.clock, scores), [])

    def test_vad_blocks_scores_without_speech(self):
        self.assertEqual(_feed(self.det, self.clock, [0.95] * 5, speech=False), [])

    def test_reset_forgets_pending_first_hit(self):
        _feed(self.det, self.clock, [0.6, 0.6] + [0.0] * 10)
        self.det.reset()
        self.assertEqual(_feed(self.det, self.clock, [0.6, 0.6]), [])

    def test_patience_one_matches_old_single_chunk_behaviour(self):
        det = _detector(self.clock, patience=1, threshold=0.75)
        self.assertEqual(_feed(det, self.clock, [0.0, 0.8, 0.0]), [STRONG])

    def test_rejects_low_above_high(self):
        with self.assertRaises(ValueError):
            _detector(self.clock, threshold=0.5, low_threshold=0.6)


class TestRecentSpeechVad(unittest.TestCase):
    def test_lookback_keeps_speech_for_n_chunks(self):
        scores = [0.9, 0.0, 0.0, 0.0]
        vad = RecentSpeechVad(lambda _audio: scores.pop(0), threshold=0.5, lookback_chunks=3)
        self.assertEqual([vad(None) for _ in range(4)], [True, True, True, False])

    def test_vad_frame_divides_chunk(self):
        self.assertEqual(_vad_frame_size(1600), 400)
        self.assertEqual(_vad_frame_size(1280), 640)


if __name__ == "__main__":
    unittest.main()
