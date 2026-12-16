# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Appearance fingerprint of a person box, so a chase can tell the person it locked onto from someone else
(behaviors/person_chase.select_person).

The camera is monochrome, so this is brightness and texture, not colour: the box (trimmed at the sides, where
background shows) is cut into three horizontal bands (head/shoulders, torso, legs) and each band gets a
brightness histogram and a texture histogram (Sobel gradient magnitude: stripes, logos and creases vs plain
cloth). Two fingerprints are compared with the Bhattacharyya distance per histogram: 0 = identical, 1 = no
overlap. Computed in the vision process on the plain (unannotated) gray frame, on a crop resampled to
CROP_SIZE, so a box costs the same near or far.

Limits: two people in similar brightness look alike, and a big lighting change shifts the fingerprint; the
lock's position gate is the primary rule, this only breaks ties and re-finds the person after a loss.
"""

from __future__ import annotations

import cv2
import numpy as np

BANDS = ((0.0, 0.3), (0.3, 0.6), (0.6, 1.0))  # fractions of the box height, top first
SIDE_TRIM = 0.15  # each side: a box is wider than the body
INTENSITY_BINS = 16
TEXTURE_BINS = 8
TEXTURE_MAX = 255.0  # Sobel magnitude above this lands in the last bin
TEXTURE_WEIGHT = 0.3  # share of the distance from texture (the rest is brightness)
CROP_SIZE = (48, 96)  # (w, h) every crop is resampled to: cost per box is fixed, and near/far match in scale
MIN_BAND_PX = 6

_BAND_LEN = INTENSITY_BINS + TEXTURE_BINS


def signature(gray, box) -> list | None:
    """Fingerprint of the person in `box` ([x1, y1, x2, y2] pixels) of a 2D uint8 frame: per band, a
    normalised brightness histogram then a normalised texture histogram, flattened and rounded (it travels
    in the vision metadata). None when the box is too small to say anything."""
    h, w = gray.shape[:2]
    x1, y1, x2, y2 = (int(v) for v in box)
    trim = int(round((x2 - x1) * SIDE_TRIM))
    x1, x2 = max(0, x1 + trim), min(w, x2 - trim)
    y1, y2 = max(0, y1), min(h, y2)
    if x2 - x1 < MIN_BAND_PX or y2 - y1 < MIN_BAND_PX * len(BANDS):
        return None
    crop = cv2.resize(gray[y1:y2, x1:x2], CROP_SIZE, interpolation=cv2.INTER_AREA)
    gx = cv2.Sobel(crop, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(crop, cv2.CV_32F, 0, 1, ksize=3)
    mag = cv2.magnitude(gx, gy)
    out = []
    ch = crop.shape[0]
    for top, bottom in BANDS:
        r0, r1 = int(round(top * ch)), int(round(bottom * ch))
        band, band_mag = crop[r0:r1], mag[r0:r1]
        hi = np.bincount((band >> 4).ravel(), minlength=INTENSITY_BINS)  # 256 / 16 levels per bin
        tbin = np.minimum(band_mag * (TEXTURE_BINS / TEXTURE_MAX), TEXTURE_BINS - 1).astype(np.intp)
        ht = np.bincount(tbin.ravel(), minlength=TEXTURE_BINS)
        out.extend(_normalised(hi))
        out.extend(_normalised(ht))
    return [round(float(v), 4) for v in out]


def add_signatures(gray, detections) -> None:
    """Set d["sig"] on every person detection (None when its box is too small)."""
    for d in detections:
        if d.get("label") == "person":
            d["sig"] = signature(gray, d["box"])


def distance(a, b) -> float:
    """0 (same) .. 1 (nothing alike): per band, (1 - TEXTURE_WEIGHT) * brightness + TEXTURE_WEIGHT * texture
    Bhattacharyya distance, averaged over the bands."""
    a, b = np.asarray(a, dtype=np.float64), np.asarray(b, dtype=np.float64)
    total = 0.0
    for i in range(len(BANDS)):
        base = i * _BAND_LEN
        di = _bhattacharyya(a[base : base + INTENSITY_BINS], b[base : base + INTENSITY_BINS])
        dt = _bhattacharyya(a[base + INTENSITY_BINS : base + _BAND_LEN], b[base + INTENSITY_BINS : base + _BAND_LEN])
        total += (1.0 - TEXTURE_WEIGHT) * di + TEXTURE_WEIGHT * dt
    return total / len(BANDS)


def blend(old, new, alpha: float) -> list:
    """`old` moved `alpha` of the way toward `new` (each histogram stays normalised)."""
    mixed = (1.0 - alpha) * np.asarray(old, dtype=np.float64) + alpha * np.asarray(new, dtype=np.float64)
    return [float(v) for v in mixed]


def _normalised(hist):
    total = float(hist.sum())
    return hist / total if total > 0 else hist.astype(np.float64)


def _bhattacharyya(p, q) -> float:
    return float(np.sqrt(max(0.0, 1.0 - float(np.sum(np.sqrt(p * q))))))
