# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Whole-frame lens undistortion (vision/undistort.py) and its hook in capture_bundle.

No hardware: synthetic images, and the real OV9281 lens block from config.
"""

import unittest
from unittest.mock import patch

import cv2
import numpy as np

import config
from vision import pipeline, undistort
from vision.undistort import Undistorter, smallest_borderless_f, source_extent

OV9281 = config.CAMERA_INTRINSICS_BY_MODEL[config.CAMERA_MODEL_OV9281]
LENS = OV9281["lens"]
PINHOLE = (OV9281["fx"], OV9281["fy"], OV9281["cx"], OV9281["cy"])
W, H = LENS["size"]
# The OV9281's 640x480 calibration: the size vision.pipeline captures at under the default (OV5647) model.


def _k(fx, fy, cx, cy):
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])


def _reset_cache():
    undistort._cached = None
    undistort._resolved = False


class TestUndistorter(unittest.TestCase):
    def test_zero_distortion_matching_pinhole_is_identity(self):
        lens = {"size": (64, 48), "fx": 60.0, "fy": 60.0, "cx": 32.0, "cy": 24.0, "dist": (0, 0, 0, 0, 0)}
        und = Undistorter(lens, (60.0, 60.0, 32.0, 24.0))
        rng = np.random.default_rng(1)
        img = rng.integers(0, 255, (48, 64), dtype=np.uint8)
        out = und.apply(img)
        self.assertEqual(out.shape, img.shape)
        self.assertLessEqual(int(np.abs(out.astype(int) - img.astype(int)).max()), 1)

    def test_a_raw_point_lands_where_opencv_undistortPoints_says(self):
        und = Undistorter(LENS, PINHOLE)
        raw_k = _k(LENS["fx"], LENS["fy"], LENS["cx"], LENS["cy"])
        dist = np.array(LENS["dist"], dtype=np.float64)
        for raw_x, raw_y in ((120, 80), (500, 100), (354, 190), (580, 360)):
            img = np.zeros((H, W), dtype=np.uint8)
            img[raw_y - 2 : raw_y + 3, raw_x - 2 : raw_x + 3] = 255
            out = und.apply(img)
            ys, xs = np.nonzero(out > 40)
            self.assertGreater(len(xs), 0, (raw_x, raw_y))
            expect = cv2.undistortPoints(
                np.array([[[float(raw_x), float(raw_y)]]]), raw_k, dist, P=_k(*PINHOLE)
            )[0, 0]
            self.assertAlmostEqual(float(xs.mean()), float(expect[0]), delta=1.0)
            self.assertAlmostEqual(float(ys.mean()), float(expect[1]), delta=1.0)

    def test_straight_lines_come_out_straight(self):
        """A grid whose lines are straight in the pinhole image, distorted to raw, must be straight
        again after undistortion (the whole point)."""
        raw_k = _k(LENS["fx"], LENS["fy"], LENS["cx"], LENS["cy"])
        dist = np.array(LENS["dist"], dtype=np.float64)
        # raw-pixel positions of points along a straight pinhole line (y = 40, x spanning the frame)
        xs_pin = np.arange(20.0, 620.0, 20.0)
        y_norm = np.full_like(xs_pin, (40.0 - PINHOLE[3]) / PINHOLE[1])
        norm = np.stack([(xs_pin - PINHOLE[2]) / PINHOLE[0], y_norm], 1)
        pts3 = np.concatenate([norm, np.ones((len(xs_pin), 1))], 1)
        raw_pts, _ = cv2.projectPoints(pts3, np.zeros(3), np.zeros(3), raw_k, dist)
        raw_pts = raw_pts[:, 0, :]
        self.assertGreater(float(raw_pts[:, 1].max() - raw_pts[:, 1].min()), 10.0)  # curved in raw
        und_pts = cv2.undistortPoints(raw_pts.reshape(-1, 1, 2), raw_k, dist, P=_k(*PINHOLE))[:, 0, :]
        self.assertLess(float(und_pts[:, 1].max() - und_pts[:, 1].min()), 0.5)

    def test_size_mismatch_raises(self):
        und = Undistorter(LENS, PINHOLE)
        with self.assertRaises(ValueError):
            und.apply(np.zeros((240, 320), dtype=np.uint8))

    def test_colour_frames_are_accepted(self):
        und = Undistorter(LENS, PINHOLE)
        out = und.apply(np.zeros((H, W, 4), dtype=np.uint8))
        self.assertEqual(out.shape, (H, W, 4))


class TestSourceExtent(unittest.TestCase):
    def test_configured_pinhole_samples_only_inside_the_raw_frame(self):
        x0, x1, y0, y1 = source_extent(LENS, PINHOLE)
        self.assertGreaterEqual(x0, 0.0)
        self.assertLessEqual(x1, W - 1.0)
        self.assertGreaterEqual(y0, 0.0)
        self.assertLessEqual(y1, H - 1.0)

    def test_smallest_borderless_f_is_tight(self):
        f = smallest_borderless_f(LENS, PINHOLE[2], PINHOLE[3], margin_px=0.0)
        x0, x1, y0, y1 = source_extent(LENS, (f, f, PINHOLE[2], PINHOLE[3]))
        self.assertTrue(x0 >= -1e-6 and y0 >= -1e-6 and x1 <= W - 1 + 1e-6 and y1 <= H - 1 + 1e-6)
        # a hair smaller f reaches outside the frame
        x0, x1, y0, y1 = source_extent(LENS, (f - 1.0, f - 1.0, PINHOLE[2], PINHOLE[3]))
        self.assertTrue(x0 < 0 or y0 < 0 or x1 > W - 1 or y1 > H - 1)
        # the config's f is the tightest crop that keeps a ~10 px margin inside the raw frame
        f10 = smallest_borderless_f(LENS, PINHOLE[2], PINHOLE[3], margin_px=10.0)
        self.assertAlmostEqual(f10, OV9281["fx"], delta=0.02 * OV9281["fx"])


class TestConfiguredUndistort(unittest.TestCase):
    def setUp(self):
        _reset_cache()
        self.addCleanup(_reset_cache)

    def _patch_ov9281(self):
        return patch.multiple(
            config,
            CAMERA_LENS=LENS,
            CAMERA_FX=PINHOLE[0],
            CAMERA_FY=PINHOLE[1],
            CAMERA_CX=PINHOLE[2],
            CAMERA_CY=PINHOLE[3],
            CAMERA_CAPTURE_SIZE=(W, H),
        )

    def test_no_lens_block_passes_the_frame_through(self):
        with patch.object(config, "CAMERA_LENS", None):
            img = np.arange(480 * 640, dtype=np.uint32).astype(np.uint8).reshape(480, 640)
            self.assertIs(undistort.undistort_image(img), img)
            self.assertFalse(undistort.undistort_active())

    def test_capture_size_other_than_calibrated_disables_undistort(self):
        with self._patch_ov9281(), patch.object(config, "CAMERA_CAPTURE_SIZE", (1280, 800)):
            self.assertIsNone(undistort.get_undistorter())

    def test_undistorter_is_built_once_and_cached(self):
        with self._patch_ov9281():
            first = undistort.get_undistorter()
            self.assertIsNotNone(first)
            self.assertIs(undistort.get_undistorter(), first)

    def test_yuv420_stack_returns_the_luma_plane_undistorted(self):
        with self._patch_ov9281():
            stack = np.zeros((H * 3 // 2, W), dtype=np.uint8)
            stack[:H, :] = 90
            stack[H:, :] = 128
            out = undistort.undistort_image(stack)
            self.assertEqual(out.shape, (H, W))
            self.assertLess(int(out.max()), 129)  # U/V rows never leak in; Y interior stays ~90
            self.assertEqual(int(out[H // 2, 354]), 90)


class FakeRequest:
    def __init__(self, array):
        self._array = array

    def get_metadata(self):
        return {}

    def make_array(self, name):
        return self._array

    def release(self):
        pass


class FakePicam:
    def __init__(self, array):
        self._request = FakeRequest(array)

    def capture_request(self):
        return self._request


class TestCaptureBundleUndistort(unittest.TestCase):
    def setUp(self):
        _reset_cache()
        self.addCleanup(_reset_cache)

    def test_capture_bundle_undistorts_by_default_and_raw_on_request(self):
        w, h = W, H
        lens, pinhole = LENS, PINHOLE
        self.assertEqual(tuple(lens["size"]), (w, h))
        raw = np.zeros((h, w), dtype=np.uint8)
        raw[40:44, 100:140] = 255  # near the corner: moves a lot under barrel undistortion
        with patch.multiple(
            config,
            CAMERA_LENS=lens,
            CAMERA_FX=pinhole[0],
            CAMERA_FY=pinhole[1],
            CAMERA_CX=pinhole[2],
            CAMERA_CY=pinhole[3],
            CAMERA_CAPTURE_SIZE=(w, h),
        ):
            raw_bundle = pipeline.capture_bundle(FakePicam(raw), undistort=False)
            und_bundle = pipeline.capture_bundle(FakePicam(raw))
        self.assertTrue((raw_bundle.gray == raw).all())
        self.assertFalse((und_bundle.gray == raw).all())
        self.assertEqual(und_bundle.gray.shape, (h, w))


if __name__ == "__main__":
    unittest.main()
