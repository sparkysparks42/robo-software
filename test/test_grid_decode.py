# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""vision/grid_decode.py: letterbox geometry and the YOLOX / YuNet decoders on synthetic output maps.

Outputs are found by shape, whatever order the converter lists them in; a YOLOX cell's score is objectness x class
probability with the best class kept; boxes come back in model-input pixels (grid offset + exp(size) x stride);
overlapping cells are merged. No TFLite needed.
"""

import unittest

import numpy as np

from vision import grid_decode


def _yolox_maps(hw, cells, n_cls=80):
    """Per-level (reg, obj, cls) NHWC maps for strides 8/16/32; cells: [(stride, gy, gx, reg4, obj, cls, p)]."""
    maps = []
    for stride in (8, 16, 32):
        h, w = hw[0] // stride, hw[1] // stride
        reg, obj, cls = np.zeros((h, w, 4), np.float32), np.zeros((h, w, 1), np.float32), np.zeros((h, w, n_cls),
                                                                                                    np.float32)
        for s, gy, gx, r, o, c, p in cells:
            if s == stride:
                reg[gy, gx], obj[gy, gx, 0], cls[gy, gx, c] = r, o, p
        maps += [cls, reg, obj]  # scrambled on purpose
    return maps


class LetterboxTest(unittest.TestCase):
    def test_fits_without_resize_and_pads_bottom(self):
        img = np.full((400, 640, 3), 7, np.uint8)
        out, r = grid_decode.letterbox(img, (416, 640))
        self.assertEqual((out.shape, r), ((416, 640, 3), 1.0))
        self.assertTrue((out[:400] == 7).all() and (out[400:] == grid_decode.LETTERBOX_FILL).all())

    def test_scales_to_fit_keeping_aspect(self):
        out, r = grid_decode.letterbox(np.zeros((400, 640, 3), np.uint8), (256, 416))
        self.assertAlmostEqual(r, 0.64)
        self.assertEqual(out.shape, (256, 416, 3))


class YoloxDecodeTest(unittest.TestCase):
    HW = (256, 416)

    def test_box_score_and_class(self):
        # Stride-16 cell (gy=5, gx=10): centre (10.5, 5.5) x 16, size exp(log 4) x 16 = 64 by exp(log 8) x 16 = 128.
        maps = _yolox_maps(self.HW, [(16, 5, 10, (0.5, 0.5, np.log(4), np.log(8)), 0.9, 0, 0.9)])
        (score, cls, (x, y, w, h)), = grid_decode.yolox(maps, self.HW, 0.25)
        self.assertAlmostEqual(score, 0.81, places=5)
        self.assertEqual(cls, 0)
        np.testing.assert_allclose((x, y, w, h), (168 - 32, 88 - 64, 64, 128), atol=1e-3)

    def test_best_class_wins_and_low_scores_dropped(self):
        maps = _yolox_maps(self.HW, [(8, 2, 2, (0, 0, 0, 0), 1.0, 16, 0.7), (32, 1, 1, (0, 0, 0, 0), 0.4, 0, 0.5)])
        found = grid_decode.yolox(maps, self.HW, 0.25)
        self.assertEqual([(round(s, 2), c) for s, c, _ in found], [(0.7, 16)])

    def test_overlapping_cells_merge(self):
        cell = (0.5, 0.5, np.log(6), np.log(6))
        maps = _yolox_maps(self.HW, [(16, 5, 10, cell, 0.9, 0, 0.9), (16, 5, 11, cell, 0.9, 0, 0.8)])
        self.assertEqual(len(grid_decode.yolox(maps, self.HW, 0.25)), 1)


class YunetDecodeTest(unittest.TestCase):
    HW = (416, 640)

    def _maps(self, stride, gy, gx, cls, obj, bbox, kps):
        out = []
        for s in (8, 16, 32):
            h, w = self.HW[0] // s, self.HW[1] // s
            m = {k: np.zeros((h, w, n), np.float32) for k, n in (("cls", 1), ("obj", 1), ("bbox", 4), ("kps", 10))}
            if s == stride:
                m["cls"][gy, gx], m["obj"][gy, gx], m["bbox"][gy, gx], m["kps"][gy, gx] = cls, obj, bbox, kps
            out += [m["kps"], m["obj"], m["bbox"], m["cls"]]
        return out

    def test_box_landmarks_and_score(self):
        kps = np.array([0, 0, 1, 0, 0.5, 0.5, 0, 1, 1, 1], np.float32)
        maps = self._maps(8, 10, 20, 0.81, 1.0, (0.5, 0.5, np.log(3), np.log(4)), kps)
        (score, (x, y, w, h), pts), = grid_decode.yunet(maps, self.HW, 0.5)
        self.assertAlmostEqual(score, 0.9, places=5)
        np.testing.assert_allclose((x, y, w, h), (164 - 12, 84 - 16, 24, 32), atol=1e-3)
        np.testing.assert_allclose(pts[:2], [(160, 80), (168, 80)], atol=1e-3)

    def test_below_bar_dropped(self):
        maps = self._maps(16, 3, 3, 0.2, 0.9, (0, 0, 0, 0), np.zeros(10, np.float32))
        self.assertEqual(grid_decode.yunet(maps, self.HW, 0.5), [])


if __name__ == "__main__":
    unittest.main()
