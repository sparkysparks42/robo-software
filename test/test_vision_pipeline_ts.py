# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Tests for vision/pipeline.py's capture timestamp (TIMEBASE_PLAN.md Step 2, Gap A). No
hardware: cv2 is a real, lightweight dependency already used elsewhere in this test suite, and
picamera2 itself is never imported here -- only fake stand-ins for the pieces capture_bundle()
actually calls (capture_request().get_metadata()/.make_array()/.release()).
"""

import time
import unittest
from unittest.mock import patch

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


def _bgr_image():
    return np.zeros((4, 4, 3), dtype=np.uint8)


class TestCaptureTsFromMetadata(unittest.TestCase):
    def setUp(self):
        # Each test gets a fresh cached offset so one test's monkeypatched clocks can't leak into
        # another via the module-level cache.
        pipeline._boottime_monotonic_offset_sec = None

    def test_uses_sensor_timestamp_when_present(self):
        with patch.object(pipeline.time, "clock_gettime", return_value=1000.0), patch.object(
            pipeline, "monotonic", return_value=1000.0
        ):
            # offset = 1000.0 - 1000.0 = 0.0 for this test
            ts = pipeline._capture_ts_from_metadata({"SensorTimestamp": 5_000_000_000})
        self.assertAlmostEqual(ts, 5.0, places=6)

    def test_applies_a_nonzero_boottime_offset(self):
        with patch.object(pipeline.time, "clock_gettime", return_value=1010.0), patch.object(
            pipeline, "monotonic", return_value=1000.0
        ):
            # offset = 1010.0 - 1000.0 = 10.0s of accumulated suspend time
            ts = pipeline._capture_ts_from_metadata({"SensorTimestamp": 5_000_000_000})
        self.assertAlmostEqual(ts, 5.0 - 10.0, places=6)

    def test_offset_is_measured_once_and_cached(self):
        calls = []

        def fake_boottime():
            calls.append(1)
            return 100.0

        with patch.object(pipeline.time, "clock_gettime", side_effect=lambda *_a: fake_boottime()), patch.object(
            pipeline, "monotonic", return_value=100.0
        ):
            pipeline._capture_ts_from_metadata({"SensorTimestamp": 1_000_000_000})
            pipeline._capture_ts_from_metadata({"SensorTimestamp": 2_000_000_000})
        self.assertEqual(len(calls), 1, "offset must be measured once, not per capture")

    def test_falls_back_to_monotonic_when_key_missing(self):
        with patch.object(pipeline, "monotonic", return_value=42.0):
            ts = pipeline._capture_ts_from_metadata({"ExposureTime": 123})
        self.assertEqual(ts, 42.0)

    def test_falls_back_to_monotonic_when_metadata_is_not_dict_like(self):
        with patch.object(pipeline, "monotonic", return_value=42.0):
            ts = pipeline._capture_ts_from_metadata(object())
        self.assertEqual(ts, 42.0)


class TestBundleFromImage(unittest.TestCase):
    def test_ts_is_required_and_populated(self):
        bundle = pipeline.bundle_from_image(_bgr_image(), ts=123.5)
        self.assertEqual(bundle.ts, 123.5)

    def test_ts_populated_for_every_channel_shape(self):
        gray = np.zeros((4, 4), dtype=np.uint8)
        bgr = np.zeros((4, 4, 3), dtype=np.uint8)
        bgra = np.zeros((4, 4, 4), dtype=np.uint8)
        for image in (gray, bgr, bgra):
            bundle = pipeline.bundle_from_image(image, ts=7.0)
            self.assertEqual(bundle.ts, 7.0)


class TestCaptureBundle(unittest.TestCase):
    def setUp(self):
        pipeline._boottime_monotonic_offset_sec = None

    def test_uses_the_same_request_for_metadata_and_array_then_releases_it(self):
        picam = FakePicam({"SensorTimestamp": 3_000_000_000}, _bgr_image())
        with patch.object(pipeline.time, "clock_gettime", return_value=0.0), patch.object(
            pipeline, "monotonic", return_value=0.0
        ):
            bundle = pipeline.capture_bundle(picam)
        self.assertAlmostEqual(bundle.ts, 3.0, places=6)
        self.assertTrue(picam._request.released)

    def test_request_is_released_even_if_make_array_raises(self):
        picam = FakePicam({"SensorTimestamp": 1_000_000_000}, None)

        def boom(name):
            raise RuntimeError("no buffer")

        picam._request.make_array = boom
        with self.assertRaises(RuntimeError):
            pipeline.capture_bundle(picam)
        self.assertTrue(picam._request.released)

    def test_raises_on_no_camera(self):
        with self.assertRaises(ValueError):
            pipeline.capture_bundle(None)


if __name__ == "__main__":
    unittest.main()
