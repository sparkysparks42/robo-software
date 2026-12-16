# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""audio_openai_realtime.apply_gain_soft_limit: the Realtime voice's only software gain stage.

2026-10-14: the voice already peaked at -0.2..-2.3 dBFS, so plain gain would hard-clip. The
limiter must leave quiet samples linearly scaled, round peaks off below int16 full scale, and
never wrap.
"""

import unittest

import numpy as np

from audio_openai_realtime import apply_gain_soft_limit


class TestApplyGainSoftLimit(unittest.TestCase):
    def test_below_knee_is_plain_linear_gain(self):
        samples = np.array([0, 1000, -1000, 17000, -17000], dtype=np.int32)
        out, limited = apply_gain_soft_limit(samples, 1.4, 0.75)
        self.assertEqual(out.tolist(), [0, 1400, -1400, 23800, -23800])
        self.assertEqual(limited, 0)

    def test_peaks_are_rounded_off_below_full_scale_not_clipped(self):
        samples = np.array([24000, 30000, 32767, -32768], dtype=np.int32)
        out, limited = apply_gain_soft_limit(samples, 1.4, 0.75)
        self.assertEqual(limited, 4)
        self.assertTrue(np.all(np.abs(out) < 32767))
        self.assertTrue(np.all(np.sign(out) == np.sign(samples)))  # no wraparound
        self.assertLess(out[0], out[1])  # still monotonic, not flattened to one value

    def test_continuous_at_the_knee(self):
        knee_input = int(32767 * 0.75 / 1.4)
        out, _ = apply_gain_soft_limit(np.array([knee_input, knee_input + 1], dtype=np.int32), 1.4, 0.75)
        self.assertLessEqual(abs(int(out[1]) - int(out[0])), 2)

    def test_raises_average_level_by_about_the_gain(self):
        rng = np.random.default_rng(0)
        speech = rng.laplace(0, 2500, 48000).clip(-32768, 32767).astype(np.int32)
        out, _ = apply_gain_soft_limit(speech, 1.4, 0.75)
        rms_gain_db = 20 * np.log10(
            np.sqrt(np.mean(out.astype(float) ** 2)) / np.sqrt(np.mean(speech.astype(float) ** 2)),
        )
        self.assertGreater(rms_gain_db, 2.5)
        self.assertLess(rms_gain_db, 3.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
