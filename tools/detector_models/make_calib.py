# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""calib.npy: N x H x W x 3 float32, letterboxed (grey 114) like each model's own preprocessing.

Usage: make_calib.py H W out.npy [--bgr] [--raw255] [--topleft] dir...
  default: RGB in [0, 1], image centred (ultralytics). YOLOX: --bgr --raw255 --topleft.
"""
import sys
from pathlib import Path

import cv2
import numpy as np

args = [a for a in sys.argv[1:] if not a.startswith("--")]
flags = {a for a in sys.argv[1:] if a.startswith("--")}
H, W, out, dirs = int(args[0]), int(args[1]), args[2], args[3:]
imgs = []
for d in dirs:
    for p in sorted(Path(d).glob("*")):
        im = cv2.imread(str(p))
        if im is None:
            continue
        h, w = im.shape[:2]
        r = min(H / h, W / w)
        im = cv2.resize(im, (round(w * r), round(h * r)), interpolation=cv2.INTER_AREA)
        canvas = np.full((H, W, 3), 114, np.uint8)
        y0, x0 = (0, 0) if "--topleft" in flags else ((H - im.shape[0]) // 2, (W - im.shape[1]) // 2)
        canvas[y0:y0 + im.shape[0], x0:x0 + im.shape[1]] = im
        if "--bgr" not in flags:
            canvas = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
        imgs.append(canvas.astype(np.float32) / (1.0 if "--raw255" in flags else 255.0))
np.save(out, np.stack(imgs))
print(out, len(imgs))
