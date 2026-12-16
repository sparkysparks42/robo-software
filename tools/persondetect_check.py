#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""
Person-detector backend check: runs vision/persondetect.py itself (the same backend selection
robot.service uses -- Coral when present, CPU otherwise, PERSON_DETECT_ACCEL honoured) on one image
file and reports the backend, per-frame timing, and detections. No camera, no motion.

Run with robot.service STOPPED: only one process can hold a Coral, and AGENTS.md rule 5 forbids
ad-hoc processes beside the service. The script refuses to run while the service is active.

Usage:
    curl -s -o /tmp/frame.jpg http://localhost:8080/snapshot.jpg   # while the service is still up
    systemctl --user stop robot.service
    ~/robot/robotenv/bin/python tools/persondetect_check.py /tmp/frame.jpg
    PERSON_DETECT_ACCEL=CPU ~/robot/robotenv/bin/python tools/persondetect_check.py /tmp/frame.jpg
    systemctl --user start robot.service
"""

import argparse
import statistics
import subprocess
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))

import cv2  # noqa: E402

from vision import persondetect  # noqa: E402


def _service_active():
    result = subprocess.run(
        ["systemctl", "--user", "is-active", "robot.service"], capture_output=True, text=True, check=False
    )
    return result.stdout.strip() == "active"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("image", help="image file (JPEG/PNG/BMP); grayscale frames are expanded to RGB")
    ap.add_argument("--runs", type=int, default=50, help="timed frames after the first (default 50)")
    ap.add_argument("--seconds", type=float, default=0.0,
                    help="run for this long instead of --runs (e.g. to unplug the Coral mid-run)")
    ap.add_argument("--min-score", type=float, default=0.40)
    args = ap.parse_args()

    if _service_active():
        sys.exit("robot.service is running -- stop it first (systemctl --user stop robot.service)")
    bgr = cv2.imread(args.image, cv2.IMREAD_COLOR)
    if bgr is None:
        sys.exit("could not read %s" % args.image)
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    t0 = time.perf_counter()
    persondetect.init()
    init_ms = (time.perf_counter() - t0) * 1000.0
    targets = ("person", "dog")
    t0 = time.perf_counter()
    detections = persondetect.detect_targets(rgb, targets=targets, min_score=args.min_score)
    first_ms = (time.perf_counter() - t0) * 1000.0
    times = []
    deadline = time.monotonic() + args.seconds
    while (time.monotonic() < deadline) if args.seconds > 0 else (len(times) < args.runs):
        t0 = time.perf_counter()
        detections = persondetect.detect_targets(rgb, targets=targets, min_score=args.min_score)
        times.append((time.perf_counter() - t0) * 1000.0)

    print("backend=%s init=%.0fms first=%.1fms" % (persondetect.backend(), init_ms, first_ms))
    if times:
        times.sort()
        print("median=%.1fms max=%.1fms over %d frames (resize + inference + decode)"
              % (statistics.median(times), times[-1], len(times)))
    for d in detections:
        print("  %s %.2f box=%s" % (d["label"], d["score"], d["box"]))
    if not detections:
        print("  no person/dog at >= %.2f" % args.min_score)


if __name__ == "__main__":
    main()
