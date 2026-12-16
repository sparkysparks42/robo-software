# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""vision/robotcamera.findLineBW gives the same answer at native capture width as at 640 wide."""

import unittest

import cv2
import numpy as np

from vision import robotcamera


def _frame(width):
    h = round(width * 390 / 640)
    img = np.full((h, width), 200, np.uint8)
    x = round(width * 0.4)
    cv2.line(img, (x, h - 1), (x + width // 10, 0), 50, thickness=max(1, width // 16))
    return img


class LineFollowScaleTest(unittest.TestCase):
    def test_native_width_matches_640(self):
        (angle_640, dist_640), _ = robotcamera.findLineBW(_frame(640))
        (angle_1280, dist_1280), _ = robotcamera.findLineBW(_frame(1280))
        self.assertNotEqual(dist_640, 1000)
        self.assertNotEqual(dist_1280, 1000)
        self.assertAlmostEqual(angle_1280, angle_640, delta=1.0)
        self.assertAlmostEqual(dist_1280, dist_640, delta=3)


if __name__ == "__main__":
    unittest.main()
