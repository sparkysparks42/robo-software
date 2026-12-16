#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Snapshot of what the optical flow sensor sees, taken while the robot service runs.

Asks the robosense daemon for one raw 35x35 frame (7-9 s, paced by the chip). Flow samples pause for that
time and travel falls back to the encoders, so take it with the robot standing still. Writes FILE.pgm (raw
pixels) and FILE.png (the frame enlarged three ways: raw 0-255, contrast stretched, fine texture only) and
prints the pixel range, the fine-texture level and the sensor's squal and shutter around the grab.

Usage (on the robot, from the repo root):
    ~/robot/robotenv/bin/python tools/flow_snapshot.py [-o FILE]   # default: flow_snapshot_<time> here
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "robosense" / "build" / "python"))

import numpy as np  # noqa: E402
from robosense_py import Client, CommandError  # noqa: E402

SCALE = 12  # screen pixels per sensor pixel in the PNG


def sensor_state(client: Client) -> str:
    flow = client.stats().get("optical_flow") or {}
    return f"squal {flow.get('squal')}, shutter {flow.get('shutter')}"


def write_png(frame: np.ndarray, path: Path) -> float:
    """Raw, stretched and fine-texture panes side by side; returns the fine-texture standard deviation."""
    import cv2

    a = frame.astype(np.float64)
    fine = a - cv2.blur(a, (7, 7), borderType=cv2.BORDER_REPLICATE)
    span = max(float(a.max() - a.min()), 1.0)
    fine_sd = float(fine.std())
    panes = [
        a,
        (a - a.min()) / span * 255.0,
        np.clip((fine + 3 * fine_sd) / max(6 * fine_sd, 1e-6) * 255.0, 0, 255),
    ]
    side = frame.shape[0] * SCALE
    big = [cv2.resize(p.astype(np.uint8), (side, side), interpolation=cv2.INTER_NEAREST) for p in panes]
    gap = np.full((side, 12), 255, np.uint8)
    row = np.hstack([big[0], gap, big[1], gap, big[2]])
    label = np.full((30, row.shape[1]), 255, np.uint8)
    for i, text in enumerate(("raw 0-255", "contrast stretched", "fine texture only")):
        cv2.putText(label, text, (8 + i * (side + 12), 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6, 0, 1, cv2.LINE_AA)
    cv2.imwrite(str(path), np.vstack([label, row]))
    return fine_sd


def main() -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    ap.add_argument("-o", "--out", help="output path without extension (default flow_snapshot_<time>)")
    args = ap.parse_args()
    out = Path(args.out or time.strftime("flow_snapshot_%Y%m%d_%H%M%S"))

    client = Client(timeout_sec=5.0)
    before = sensor_state(client)
    print(f"before: {before}; grabbing (flow paused ~8 s)...", flush=True)
    try:
        reply = client.flow_frame()
    except CommandError as err:
        print(f"snapshot failed: {err}", file=sys.stderr)
        return 1
    time.sleep(1.0)  # let a few bursts land after tracking restarts
    after = sensor_state(client)

    w, h = int(reply["width"]), int(reply["height"])
    frame = np.array(reply["pixels"], dtype=np.uint8).reshape(h, w)
    pgm = out.with_suffix(".pgm")
    pgm.write_bytes(f"P5\n{w} {h}\n255\n".encode() + frame.tobytes())
    png = out.with_suffix(".png")
    fine_sd = write_png(frame, png)
    print(f"grab {reply['sec']:.1f} s; after: {after}")
    print(f"pixels min {frame.min()} max {frame.max()} mean {frame.mean():.1f}; fine texture sd {fine_sd:.2f}")
    print(f"wrote {pgm} and {png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
