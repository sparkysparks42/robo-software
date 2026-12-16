#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""
Camera focal-length calibration tool.

Measures CAMERA_FX/FY the same way config.py's OV5647 numbers were originally derived (see its
"fx/fy calibrated 2026-05-15: VL53 ground truth at 15in from Tag 1" comment): place a physical
AprilTag at a REAL, MEASURED distance from the camera lens, capture several frames, measure the
tag's apparent size in pixels, and solve the pinhole equation `apparent_px = fx * tag_size_cm /
distance_cm` for fx.

Uses plain 2D AprilTag detection (vision/apriltag.py::Find(), corners only, no pose estimate) --
NOT dt_apriltags' pose-estimating detect(), which itself needs a camera_params guess as input.
Measuring apparent pixel size has no such circular dependency on already-correct intrinsics.

Written because robot1's camera was physically swapped from the OV5647 to an OV9281 on
2026-09-08 (config_local.py already sets CAMERA_MODEL="ov9281"), but config.py's
CAMERA_FX/FY/CX/CY are still the OV5647's calibrated values, applied unconditionally --
mapping/tag_map.py::camera_params() does not branch on CAMERA_MODEL at all. There is no datasheet
shortcut: the vendor's FOV spec is for the full sensor before this pipeline's 4:3 crop, and the
module is wide-angle enough that simple rectilinear FOV math does not hold (see README.md's OV9281
entry). This tool does NOT write to config.py -- it only reports numbers; apply them by hand once
you trust them.

Run with robot.service STOPPED (this claims the camera).

Usage:
    systemctl --user stop robot.service
    ~/robot/robotenv/bin/python tools/camera_calibrate.py --distance-cm 100 --tag-id 1

Recommended: run this at two or three different distances and compare the resulting fx. If they
disagree by more than a few percent, that is a real signal (lens distortion away from the image
center, a wrong distance measurement, or the tag not being flat-on to the camera) -- worth
investigating before trusting any single run.
"""

import argparse
import math
import statistics
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))

from config import HOME_TAG_ID, TAG_DEFAULT_SIZE_CM, TAG_SIZES_CM  # noqa: E402
from vision import apriltag  # noqa: E402
from vision.pipeline import CAMERA_MAIN_SIZE, capture_bundle  # noqa: E402
from vision.robotcamera import roboCamInit  # noqa: E402


def _apparent_size_px(corners) -> float:
    """Mean length of the 4 edges of a detected tag's corner quad -- more robust to slight
    rotation/skew than picking a single diagonal or side."""
    total = 0.0
    for i in range(4):
        x0, y0 = corners[i]
        x1, y1 = corners[(i + 1) % 4]
        total += ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5
    return total / 4.0


def main():
    ap = argparse.ArgumentParser(description="Calibrate CAMERA_FX/FY from a tag at a known distance")
    ap.add_argument("--distance-cm", type=float, required=True, help="Measured real distance, camera lens to tag face")
    ap.add_argument("--tag-id", type=int, default=HOME_TAG_ID, help=f"Tag id to measure (default {HOME_TAG_ID})")
    ap.add_argument("--tag-size-cm", type=float, default=None,
                     help="Physical tag size cm; defaults to TAG_SIZES_CM lookup, else TAG_DEFAULT_SIZE_CM")
    ap.add_argument("--samples", type=int, default=10, help="Number of frames to average (default 10)")
    args = ap.parse_args()

    tag_size_cm = args.tag_size_cm
    if tag_size_cm is None:
        tag_size_cm = TAG_SIZES_CM.get(args.tag_id, TAG_DEFAULT_SIZE_CM)

    print("Initializing camera...")
    picam = roboCamInit()
    if picam is None:
        print("ERROR: camera unavailable")
        sys.exit(1)
    at_detector = apriltag.Init()

    sizes_px = []
    try:
        for i in range(args.samples):
            bundle = capture_bundle(picam)
            tags = [t for t in apriltag.Find(at_detector, bundle.gray) if int(t.tag_id) == args.tag_id]
            if len(tags) != 1:
                print(f"  sample {i + 1}/{args.samples}: tag_id={args.tag_id} not seen "
                      f"(found {len(tags)} match(es)), skipping")
                time.sleep(0.1)
                continue
            px = _apparent_size_px(tags[0].corners)
            sizes_px.append(px)
            print(f"  sample {i + 1}/{args.samples}: apparent_size_px={px:.1f}")
            time.sleep(0.1)
    finally:
        picam.stop()
        picam.close()

    if len(sizes_px) < 2:
        print(f"ERROR: only {len(sizes_px)} usable sample(s) -- need at least 2. Check the tag is in "
              f"view, well-lit, and matches --tag-id.")
        sys.exit(1)

    mean_px = statistics.mean(sizes_px)
    stdev_px = statistics.stdev(sizes_px)
    if mean_px > 0 and (stdev_px / mean_px) > 0.05:
        print(f"WARNING: stdev/mean = {stdev_px / mean_px:.1%} -- unusually noisy. Check for motion "
              f"blur, a partially occluded tag, or the wrong --distance-cm.")

    fx = mean_px * args.distance_cm / tag_size_cm
    width_px, height_px = CAMERA_MAIN_SIZE
    hfov_deg = math.degrees(2.0 * math.atan((width_px / 2.0) / fx))
    vfov_deg = math.degrees(2.0 * math.atan((height_px / 2.0) / fx))

    print()
    print(f"n={len(sizes_px)} distance_cm={args.distance_cm} tag_size_cm={tag_size_cm} "
          f"apparent_px mean={mean_px:.1f} stdev={stdev_px:.2f}")
    print("HFOV/VFOV below are a PARAXIAL APPROXIMATION from fx alone (2*atan(width_px/2/fx)) --")
    print("fine for the debug overlay that's their only consumer (mapping/camera_overlay.py), not")
    print("a claim about true edge-to-edge FOV on what may be a wide-angle/distorted lens.")
    print()
    print("Copy into config.py's camera-model section if this looks right (compare against a")
    print("second run at a different distance first):")
    print(f"CAMERA_FX = {fx:.1f}")
    print(f"CAMERA_FY = {fx:.1f}")
    print(f"CAMERA_CX = {width_px / 2.0:.1f}")
    print(f"CAMERA_CY = {height_px / 2.0:.1f}")
    print(f"CAMERA_HFOV_DEG = {hfov_deg:.1f}")
    print(f"CAMERA_VFOV_DEG = {vfov_deg:.1f}")


if __name__ == "__main__":
    main()
