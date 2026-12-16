# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Host-side decoding for the grid detectors (YOLOX person/object, YuNet face) and their input letterbox.

Both models are exported with their heads split per level (box regression, objectness, class scores as
separate outputs): one int8 output tensor shared by unbounded box regressions and 0..1 scores would quantize
every score to a couple of steps. Outputs are told apart by shape (grid size and channel count), never by name
or position, since the TFLite converter reorders them. Build: tools/detector_models/README.md.
"""

import cv2
import numpy as np

LETTERBOX_FILL = 114


def letterbox(image, in_hw):
    """(image scaled to fit in_hw keeping its aspect, placed top-left on grey, scale). No resize when it fits."""
    H, W = in_hw
    h, w = image.shape[:2]
    r = min(H / h, W / w)
    if r != 1.0:
        image = cv2.resize(image, (round(w * r), round(h * r)), interpolation=cv2.INTER_AREA)
    out = np.full((H, W, 3), LETTERBOX_FILL, np.uint8)
    out[:image.shape[0], :image.shape[1]] = image
    return out, r


def dequantize(interpreter):
    """Every output as float32 without the batch dim."""
    out = []
    for d in interpreter.get_output_details():
        y = interpreter.get_tensor(d["index"])[0]
        if d["dtype"] != np.float32:
            scale, zero = d["quantization"]
            y = (y.astype(np.float32) - zero) * scale
        out.append(y)
    return out


def _nms(boxes, scores, iou):
    """Indices kept by greedy NMS over xywh boxes."""
    if not boxes:
        return []
    keep = cv2.dnn.NMSBoxes(boxes, scores, 0.0, iou)
    return [int(i) for i in np.array(keep).flatten()]


def yolox(outputs, in_hw, min_score, iou=0.45):
    """YOLOX per-level maps (NHWC: reg 4, obj 1, cls C) -> [(score, class_index, (x, y, w, h))] in input pixels,
    best class per cell, NMS per class. The score is objectness x class probability."""
    levels: dict = {}
    for y in outputs:
        kind = {4: "reg", 1: "obj"}.get(y.shape[2], "cls")
        levels.setdefault(y.shape[:2], {})[kind] = y
    found = []
    for (h, w), m in levels.items():
        stride = in_hw[0] / h
        cls = m["obj"] * m["cls"]
        best = cls.argmax(axis=2)
        score = np.take_along_axis(cls, best[..., None], axis=2)[..., 0]
        ys, xs = np.nonzero(score >= min_score)
        for gy, gx in zip(ys, xs):
            r = m["reg"][gy, gx]
            bw, bh = float(np.exp(r[2]) * stride), float(np.exp(r[3]) * stride)
            cx, cy = float((r[0] + gx) * stride), float((r[1] + gy) * stride)
            found.append((float(score[gy, gx]), int(best[gy, gx]), (cx - bw / 2, cy - bh / 2, bw, bh)))
    out = []
    for c in {f[1] for f in found}:
        same = [f for f in found if f[1] == c]
        out += [same[i] for i in _nms([list(f[2]) for f in same], [f[0] for f in same], iou)]
    return sorted(out, key=lambda f: f[0], reverse=True)


def yunet(outputs, in_hw, min_score, iou=0.3):
    """YuNet per-level maps (NHWC: cls 1, obj 1, bbox 4, kps 10) -> [(score, (x, y, w, h), landmarks)] in input
    pixels. landmarks: 5 (x, y) points -- right eye, left eye, nose tip, right and left mouth corner (image-left
    eye first). Score = sqrt(cls x obj), as OpenCV's FaceDetectorYN; cls and obj are both 1-channel, and the
    product is symmetric, so which is which does not matter."""
    levels: dict = {}
    for y in outputs:
        lv = levels.setdefault(y.shape[:2], {"one": []})
        if y.shape[2] == 1:
            lv["one"].append(y)
        else:
            lv[{4: "bbox", 10: "kps"}[y.shape[2]]] = y
    found = []
    for (h, w), m in levels.items():
        stride = in_hw[0] / h
        a, b = m["one"]
        score = np.sqrt(np.clip(a[..., 0], 0, 1) * np.clip(b[..., 0], 0, 1))
        ys, xs = np.nonzero(score >= min_score)
        for gy, gx in zip(ys, xs):
            d = m["bbox"][gy, gx]
            bw, bh = float(np.exp(d[2]) * stride), float(np.exp(d[3]) * stride)
            cx, cy = float((gx + d[0]) * stride), float((gy + d[1]) * stride)
            k = m["kps"][gy, gx].reshape(5, 2)
            pts = np.stack([(k[:, 0] + gx) * stride, (k[:, 1] + gy) * stride], axis=1)
            found.append((float(score[gy, gx]), (cx - bw / 2, cy - bh / 2, bw, bh), pts))
    keep = _nms([list(f[1]) for f in found], [f[0] for f in found], iou)
    return sorted([found[i] for i in keep], key=lambda f: f[0], reverse=True)
