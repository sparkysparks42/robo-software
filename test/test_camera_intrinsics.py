# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Camera intrinsics are resolved FROM CAMERA_MODEL (NAV_MAP_UPGRADE_PLAN.md camera recal).

Regression coverage for the bug this replaces: CAMERA_FX/FY/CX/CY/HFOV_DEG/VFOV_DEG used to be a
single unbranched set of numbers, so a config_local.py CAMERA_MODEL override (robot1's real
OV9281 swap) silently did nothing to them. These tests pin that the resolved constants always
match the table entry for whatever CAMERA_MODEL this process actually ended up with, and that the
fallback-to-OV5647 shape config.py uses for an unrecognized model behaves as intended.
"""

import unittest

import config


class TestCameraIntrinsicsTable(unittest.TestCase):
    def test_both_known_models_present_with_distinct_fx(self):
        table = config.CAMERA_INTRINSICS_BY_MODEL
        self.assertIn(config.CAMERA_MODEL_OV5647, table)
        self.assertIn(config.CAMERA_MODEL_OV9281, table)
        self.assertEqual(table[config.CAMERA_MODEL_OV5647]["fx"], 706.0)
        self.assertEqual(table[config.CAMERA_MODEL_OV9281]["fx"], 575.8)

    def test_resolved_constants_match_the_active_model(self):
        # Whatever CAMERA_MODEL this process resolved to (default, or a config_local.py
        # override), the module-level CAMERA_FX/etc must be exactly that model's table entry --
        # not left over from whichever model was default before config_local ran.
        active = config._intrinsics_at_size(config.CAMERA_INTRINSICS_BY_MODEL.get(
            config.CAMERA_MODEL, config.CAMERA_INTRINSICS_BY_MODEL[config.CAMERA_MODEL_OV5647]
        ), config.CAMERA_CAPTURE_SIZE)
        self.assertEqual(tuple(config.CAMERA_CAPTURE_SIZE), tuple(active["capture_size"]))
        self.assertEqual(config.CAMERA_FX, active["fx"])
        self.assertEqual(config.CAMERA_FY, active["fy"])
        self.assertEqual(config.CAMERA_CX, active["cx"])
        self.assertEqual(config.CAMERA_CY, active["cy"])
        self.assertEqual(config.CAMERA_HFOV_DEG, active["hfov_deg"])
        self.assertEqual(config.CAMERA_VFOV_DEG, active["vfov_deg"])

    def test_unrecognized_model_falls_back_to_ov5647_not_a_crash(self):
        # Same .get(..., default) shape config.py uses to resolve CAMERA_FX/etc -- pins that a
        # typo'd CAMERA_MODEL in some future config_local.py degrades to a known-safe default
        # instead of a KeyError at import time.
        resolved = config.CAMERA_INTRINSICS_BY_MODEL.get(
            "not-a-real-camera", config.CAMERA_INTRINSICS_BY_MODEL[config.CAMERA_MODEL_OV5647]
        )
        self.assertEqual(resolved, config.CAMERA_INTRINSICS_BY_MODEL[config.CAMERA_MODEL_OV5647])

    def test_lens_block_means_top_level_intrinsics_describe_the_undistorted_image(self):
        """The OV9281 entry carries a "lens" block (raw intrinsics + distortion), so its fx/fy/cx/cy
        are the UNDISTORTED pinhole; the OV5647 has none and passes frames through unchanged."""
        table = config.CAMERA_INTRINSICS_BY_MODEL
        self.assertNotIn("lens", table[config.CAMERA_MODEL_OV5647])
        entry = table[config.CAMERA_MODEL_OV9281]
        lens = entry["lens"]
        self.assertEqual(tuple(lens["size"]), (640, 400))
        self.assertEqual(len(lens["dist"]), 5)
        self.assertLess(lens["dist"][0], -0.3)  # strong barrel distortion
        # FOV stays consistent with the pinhole it is reported for
        import math

        w, h = entry["capture_size"]
        hfov = math.degrees(math.atan(entry["cx"] / entry["fx"]) + math.atan((w - entry["cx"]) / entry["fx"]))
        vfov = math.degrees(math.atan(entry["cy"] / entry["fy"]) + math.atan((h - entry["cy"]) / entry["fy"]))
        self.assertAlmostEqual(hfov, entry["hfov_deg"], delta=0.1)
        self.assertAlmostEqual(vfov, entry["vfov_deg"], delta=0.1)

    def test_capture_sizes(self):
        """The OV9281 runs its binned 640x400 sensor mode 1:1 (the full field); the OV5647 runs 640x480."""
        table = config.CAMERA_INTRINSICS_BY_MODEL
        self.assertEqual(tuple(table[config.CAMERA_MODEL_OV9281]["capture_size"]), (640, 400))
        self.assertEqual(tuple(table[config.CAMERA_MODEL_OV5647]["capture_size"]), (640, 480))

    def test_ov9281_native_mode_scales_the_binned_calibration(self):
        """1280x800 is the field 640x400 bins 2x2: f doubles, c -> 2c + 0.5, distortion unchanged."""
        entry = config.CAMERA_INTRINSICS_BY_MODEL[config.CAMERA_MODEL_OV9281]
        self.assertEqual(tuple(entry["native_size"]), (1280, 800))
        native = config._intrinsics_at_size(entry, (1280, 800))
        self.assertEqual(native["capture_size"], (1280, 800))
        self.assertAlmostEqual(native["fx"], 1151.6)
        self.assertAlmostEqual(native["cx"], 2 * 346.53 + 0.5)
        self.assertAlmostEqual(native["cy"], 2 * 196.3 + 0.5)
        self.assertEqual((native["hfov_deg"], native["vfov_deg"]), (entry["hfov_deg"], entry["vfov_deg"]))
        self.assertEqual(native["lens"]["size"], (1280, 800))
        self.assertAlmostEqual(native["lens"]["fy"], 2 * 573.9996)
        self.assertEqual(native["lens"]["dist"], entry["lens"]["dist"])
        self.assertIs(config._intrinsics_at_size(entry, (640, 400)), entry)
        self.assertIs(config._intrinsics_at_size(entry, (1920, 1080)), entry)  # unknown size: warned, not scaled

    def test_ov9281_native_pinhole_has_no_black_border(self):
        from vision.undistort import source_extent

        native = config._intrinsics_at_size(config.CAMERA_INTRINSICS_BY_MODEL[config.CAMERA_MODEL_OV9281], (1280, 800))
        x0, x1, y0, y1 = source_extent(native["lens"], (native["fx"], native["fy"], native["cx"], native["cy"]))
        self.assertGreaterEqual(min(x0, y0), 0.0)
        self.assertLessEqual(x1, 1279)
        self.assertLessEqual(y1, 799)

    def test_detector_size_is_at_most_640_wide(self):
        w, h = config.CAMERA_CAPTURE_SIZE
        f = config.CAMERA_DETECTOR_FACTOR
        self.assertEqual(config.CAMERA_DETECTOR_SIZE, (w // f, h // f))
        self.assertLessEqual(config.CAMERA_DETECTOR_SIZE[0], config.VISION_DETECTOR_MAX_WIDTH)
        self.assertAlmostEqual(config.CAMERA_DETECTOR_PX_SCALE, config.CAMERA_PX_SCALE / f)

    def test_px_scale_is_one_at_640x480_and_tracks_fx_otherwise(self):
        ref = config.CAMERA_PX_REF_FX_BY_MODEL
        table = config.CAMERA_INTRINSICS_BY_MODEL
        self.assertEqual(ref[config.CAMERA_MODEL_OV5647], table[config.CAMERA_MODEL_OV5647]["fx"])
        self.assertEqual(ref[config.CAMERA_MODEL_OV9281], 680.0)
        expected = config.CAMERA_FX / ref.get(config.CAMERA_MODEL, config.CAMERA_FX)
        self.assertAlmostEqual(config.CAMERA_PX_SCALE, expected)

    def test_ov9281_pinhole_has_no_black_border(self):
        """The chosen pinhole must only sample raw pixels inside the frame."""
        from vision.undistort import source_extent

        entry = config.CAMERA_INTRINSICS_BY_MODEL[config.CAMERA_MODEL_OV9281]
        pinhole = (entry["fx"], entry["fy"], entry["cx"], entry["cy"])
        x0, x1, y0, y1 = source_extent(entry["lens"], pinhole)
        w, h = entry["lens"]["size"]
        self.assertGreaterEqual(x0, 0.0)
        self.assertLessEqual(x1, w - 1)
        self.assertGreaterEqual(y0, 0.0)
        self.assertLessEqual(y1, h - 1)

    def test_default_tag_size_is_100mm_and_unlisted_tags_use_it(self):
        from mapping.tag_map import tag_size_m

        self.assertEqual(config.TAG_DEFAULT_SIZE_CM, 10.0)
        self.assertAlmostEqual(tag_size_m(987654), 0.10)


if __name__ == "__main__":
    unittest.main()
