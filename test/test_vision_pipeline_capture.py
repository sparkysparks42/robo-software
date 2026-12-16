# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Tests for vision/pipeline.py's YUV420 Y-plane extraction (capture_bundle/_y_plane). No
hardware: picamera2 is never imported here, only fake stand-ins for the pieces capture_bundle()
actually calls, same pattern as test_vision_pipeline_ts.py.
"""

import unittest

import numpy as np

from vision import pipeline


class FakeRequest:
    def __init__(self, metadata, array):
        self._metadata = metadata
        self._array = array
        self.released = False

    def get_metadata(self):
        return self._metadata

    def make_array(self, name):
        assert name == "main"
        return self._array

    def release(self):
        self.released = True


class FakePicam:
    def __init__(self, metadata, array):
        self._request = FakeRequest(metadata, array)

    def capture_request(self):
        return self._request


class TestYPlane(unittest.TestCase):
    def test_slices_yuv420_packed_array_to_y_plane(self):
        w, h = pipeline.CAMERA_MAIN_SIZE
        packed = np.zeros((h * 3 // 2, w), dtype=np.uint8)
        packed[:h, :] = 200  # Y plane: distinct value from the U/V rows below it
        packed[h:, :] = 128  # packed U/V rows, must NOT leak into the result

        y = pipeline._y_plane(packed)

        self.assertEqual(y.shape, (h, w))
        self.assertTrue((y == 200).all())

    def test_leaves_non_packed_array_unchanged(self):
        # A plain (h, w) array (not the h*3//2 packed shape) is passed through as-is.
        w, h = pipeline.CAMERA_MAIN_SIZE
        gray = np.full((h, w), 77, dtype=np.uint8)
        self.assertIs(pipeline._y_plane(gray), gray)


class TestCaptureBundleYuv420(unittest.TestCase):
    def test_capture_bundle_returns_y_plane_as_gray(self):
        w, h = pipeline.CAMERA_MAIN_SIZE
        packed = np.zeros((h * 3 // 2, w), dtype=np.uint8)
        packed[:h, :] = 42
        picam = FakePicam(metadata={}, array=packed)

        bundle = pipeline.capture_bundle(picam)

        self.assertEqual(bundle.gray.shape, (h, w))
        self.assertTrue((bundle.gray == 42).all())
        # bgr/rgb are derived from the same Y-plane via GRAY2BGR/GRAY2RGB, not the packed buffer.
        self.assertEqual(bundle.bgr.shape, (h, w, 3))


if __name__ == "__main__":
    unittest.main()
