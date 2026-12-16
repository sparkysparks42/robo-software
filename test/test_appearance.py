# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""vision/appearance.py: the person-box fingerprint the chase lock compares (behaviors/person_chase.select_person)."""

from __future__ import annotations

import unittest

import numpy as np

from vision import appearance


def _scene(top: int, legs: int, stripes: bool = False, seed: int = 0):
    """A 400x640 gray frame with one 'person' box at (200, 50)-(320, 390): `top` brightness over `legs`."""
    rng = np.random.default_rng(seed)
    img = rng.integers(100, 140, size=(400, 640), dtype=np.uint8)  # background
    img[50:220, 200:320] = top
    img[220:390, 200:320] = legs
    if stripes:
        img[50:220:8, 200:320] = 255 - top
    noise = rng.integers(-6, 7, size=img.shape)
    return np.clip(img.astype(int) + noise, 0, 255).astype(np.uint8)


BOX = [200, 50, 320, 390]


class SignatureTest(unittest.TestCase):
    def test_same_person_in_another_frame_is_close_and_someone_else_is_not(self):
        a1 = appearance.signature(_scene(40, 200, seed=1), BOX)
        a2 = appearance.signature(_scene(40, 200, seed=2), [204, 54, 318, 388])  # new noise, box jitter
        b = appearance.signature(_scene(200, 40, seed=3), BOX)  # light top, dark legs
        self.assertLess(appearance.distance(a1, a2), 0.15)
        self.assertGreater(appearance.distance(a1, b), 0.5)

    def test_texture_separates_a_striped_top_from_a_plain_one(self):
        plain = appearance.signature(_scene(60, 60, seed=1), BOX)
        plain2 = appearance.signature(_scene(60, 60, seed=2), BOX)
        striped = appearance.signature(_scene(60, 60, stripes=True, seed=3), BOX)
        self.assertGreater(appearance.distance(plain, striped), appearance.distance(plain, plain2) + 0.1)

    def test_distance_is_zero_for_itself_and_at_most_one(self):
        a = appearance.signature(_scene(40, 200), BOX)
        b = appearance.signature(_scene(250, 250), BOX)
        self.assertAlmostEqual(appearance.distance(a, a), 0.0, places=3)
        self.assertLessEqual(appearance.distance(a, b), 1.0)

    def test_tiny_box_has_no_signature(self):
        self.assertIsNone(appearance.signature(_scene(40, 200), [300, 100, 305, 110]))

    def test_blend_moves_part_way_and_stays_normalised(self):
        a = appearance.signature(_scene(40, 200), BOX)
        b = appearance.signature(_scene(200, 40), BOX)
        mixed = appearance.blend(a, b, 0.1)
        self.assertLess(appearance.distance(a, mixed), appearance.distance(a, b))
        band = appearance.INTENSITY_BINS + appearance.TEXTURE_BINS
        self.assertAlmostEqual(sum(mixed[: appearance.INTENSITY_BINS]), 1.0, places=2)
        self.assertAlmostEqual(sum(mixed[band - appearance.TEXTURE_BINS : band]), 1.0, places=2)

    def test_add_signatures_only_on_people(self):
        dets = [{"label": "person", "box": BOX}, {"label": "dog", "box": BOX}]
        appearance.add_signatures(_scene(40, 200), dets)
        self.assertEqual(len(dets[0]["sig"]), 3 * (appearance.INTENSITY_BINS + appearance.TEXTURE_BINS))
        self.assertNotIn("sig", dets[1])


if __name__ == "__main__":
    unittest.main()
