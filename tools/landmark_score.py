#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Score the COCO detector's landmark classes on this camera's frames (Documentation/LOCALIZATION_PLAN.md §3).

  collect  read undistorted frames from the robosense frame ring while the robot service runs (a read-only second
           reader; the daemon keeps the camera): one every --every seconds into DIR. Point the robot at furniture.
  score    run the detector on the CPU over DIR/*.png (the vision process keeps the Coral) and write DIR/score/:
           annotated JPEGs and detections.csv, one row per box with an empty `correct` column to fill in y or n.
  report   per class, from the filled-in CSV: boxes, marked right, precision, median score. A class is mapped
           (config.OBJECT_ANCHOR_LABELS / OBJECT_TEMPORARY_LABELS with OBJECT_MAP_ENABLE) only once its
           precision is good enough.

Usage (on the robot, from the repo root):
    PYTHONPATH=$PWD/robosense/build/python ~/robot/robotenv/bin/python tools/landmark_score.py collect --out /tmp/lm
    ~/robot/robotenv/bin/python tools/landmark_score.py score /tmp/lm
    ~/robot/robotenv/bin/python tools/landmark_score.py report /tmp/lm
"""

from __future__ import annotations

import argparse
import csv
import os
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
os.environ.setdefault("PERSON_DETECT_ACCEL", "CPU")

from config import OBJECT_ANCHOR_LABELS, OBJECT_SEEN_LABELS, OBJECT_TEMPORARY_LABELS  # noqa: E402

CANDIDATES = OBJECT_ANCHOR_LABELS + OBJECT_TEMPORARY_LABELS + OBJECT_SEEN_LABELS


def collect(args) -> None:
    import cv2
    from robosense_py.camera import RingCamera

    from vision.undistort import undistort_image

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    cam = RingCamera()
    for i in range(args.count):
        req = cam.capture_request()
        img = undistort_image(req.make_array("main"))
        req.release()
        path = out / f"frame_{time.strftime('%H%M%S')}_{i:03d}.png"
        cv2.imwrite(str(path), img)
        print(path, flush=True)
        time.sleep(args.every)


def score(args) -> None:
    import cv2

    from vision import persondetect

    d = Path(args.dir)
    out = d / "score"
    out.mkdir(exist_ok=True)
    labels = tuple(args.labels.split(",")) if args.labels else CANDIDATES
    rows = []
    for path in sorted(d.glob("*.png")):
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            print(f"{path}: unreadable, skipped")
            continue
        rgb = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB)
        found, _ = persondetect.detect_targets_and_clues(rgb, targets=labels, min_score=args.min_score)
        bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        for n, det in enumerate(found):
            x1, y1, x2, y2 = det["box"]
            cv2.rectangle(bgr, (x1, y1), (x2, y2), (0, 200, 255), 2)
            cv2.putText(bgr, f"{n} {det['label']} {det['score']:.2f}", (x1 + 3, max(14, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)
            rows.append({"file": path.name, "n": n, "label": det["label"], "score": f"{det['score']:.3f}",
                         "box": " ".join(map(str, det["box"])), "correct": ""})
        cv2.imwrite(str(out / (path.stem + ".jpg")), bgr)
    with open(out / "detections.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["file", "n", "label", "score", "box", "correct"])
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} boxes over {len(list(d.glob('*.png')))} frames -> {out}/detections.csv "
          "(fill `correct` with y/n, then run report)")


def report(args) -> None:
    with open(Path(args.dir) / "score" / "detections.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    by = {}
    for r in rows:
        by.setdefault(r["label"], []).append(r)
    print(f"{'class':<14} {'boxes':>5} {'marked':>6} {'right':>5} {'precision':>9} {'median score':>12}")
    for label, rs in sorted(by.items()):
        marked = [r for r in rs if r["correct"].strip().lower() in ("y", "n")]
        right = [r for r in marked if r["correct"].strip().lower() == "y"]
        prec = f"{len(right) / len(marked):.2f}" if marked else "-"
        med = statistics.median(float(r["score"]) for r in rs)
        print(f"{label:<14} {len(rs):>5} {len(marked):>6} {len(right):>5} {prec:>9} {med:>12.2f}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("collect")
    c.add_argument("--out", required=True)
    c.add_argument("--count", type=int, default=60)
    c.add_argument("--every", type=float, default=2.0)
    s = sub.add_parser("score")
    s.add_argument("dir")
    s.add_argument("--labels", default="",
                   help="comma-separated COCO labels (default: every household object class in config)")
    s.add_argument("--min-score", type=float, default=0.3)
    r = sub.add_parser("report")
    r.add_argument("dir")
    args = ap.parse_args()
    {"collect": collect, "score": score, "report": report}[args.cmd](args)


if __name__ == "__main__":
    main()
