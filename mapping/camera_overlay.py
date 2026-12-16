# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""
VL53L5CX heatmap overlay renderer for camera frames.

Shared by tools/sweep_camera_viz.py and tools/map_sweep.py.
Import render_overlay() and make_montage() from here.
"""
from __future__ import annotations

import math

import cv2
import numpy as np

from config import (
    CAMERA_CAPTURE_SIZE,
    CAMERA_CX,
    CAMERA_CY,
    CAMERA_FX,
    CAMERA_FY,
    VL53L5CX_CAM_PITCH_DEG,
    VL53L5CX_CAM_YAW_DEG,
    VL53L5CX_ZONE_FOV_H_DEG,
    VL53L5CX_ZONE_FOV_V_DEG,
)

# Camera frame dimensions: config's capture size, the single source every other consumer uses.
CAMERA_W, CAMERA_H = CAMERA_CAPTURE_SIZE

# Blend factor: 0 = camera only, 1 = heatmap only
OVERLAY_ALPHA = 0.50

# Contact sheet layout
MONTAGE_THUMB_W = 320
MONTAGE_COLS = 6


# ── Zone → pixel ──────────────────────────────────────────────────────────────

def _zone_pixel_rect(row: int, col: int) -> tuple[int, int, int, int]:
    """
    Return (x1, y1, x2, y2) pixel rectangle for VL53L5CX zone (row, col).

    Hardware-confirmed axis convention (2026-05-14):
      col 0 = right side of image  (mirrored from ST datasheet)
      row 0 = bottom of image      (mirrored from ST datasheet)

    Zone edges are projected through the pinhole model (fx/fy), offset by the measured ToF->camera
    boresight alignment (VL53L5CX_CAM_* in config, tools/tof_cam_edge_cal.py).
    """
    half_h = VL53L5CX_ZONE_FOV_H_DEG / 2.0
    half_v = VL53L5CX_ZONE_FOV_V_DEG / 2.0
    h_angle = VL53L5CX_CAM_YAW_DEG + (3.5 - col) * VL53L5CX_ZONE_FOV_H_DEG   # + = image right
    v_angle = VL53L5CX_CAM_PITCH_DEG + (row - 3.5) * VL53L5CX_ZONE_FOV_V_DEG  # + = image top

    def _x(deg: float) -> float:
        return CAMERA_CX + CAMERA_FX * math.tan(math.radians(deg))

    def _y(deg: float) -> float:
        return CAMERA_CY - CAMERA_FY * math.tan(math.radians(deg))

    return (
        max(0, int(_x(h_angle - half_h))),
        max(0, int(_y(v_angle + half_v))),
        min(CAMERA_W - 1, int(_x(h_angle + half_h))),
        min(CAMERA_H - 1, int(_y(v_angle - half_v))),
    )


def pixel_zone_index(pts: np.ndarray) -> np.ndarray:
    """Inverse of `_zone_pixel_rect`: the flat 8x8 zone index (row * 8 + col) under each (x, y) pixel of an
    (N, 2) array, or -1 where the pixel is outside the 8x8's view."""
    h_deg = np.degrees(np.arctan((pts[:, 0] - CAMERA_CX) / CAMERA_FX))  # + = image right
    v_deg = np.degrees(np.arctan((CAMERA_CY - pts[:, 1]) / CAMERA_FY))  # + = image top
    col = np.rint(3.5 - (h_deg - VL53L5CX_CAM_YAW_DEG) / VL53L5CX_ZONE_FOV_H_DEG).astype(int)
    row = np.rint(3.5 + (v_deg - VL53L5CX_CAM_PITCH_DEG) / VL53L5CX_ZONE_FOV_V_DEG).astype(int)
    inside = (col >= 0) & (col < 8) & (row >= 0) & (row < 8)
    return np.where(inside, row * 8 + col, -1)


def _range_to_bgr(range_cm: float, max_range_cm: float) -> tuple[int, int, int]:
    """
    Map distance to BGR color.
    Red (close) → orange → yellow → green → violet (far).
    OpenCV HSV hue is 0–179; we use 0–150 to avoid wrapping back to red.
    """
    norm = float(np.clip(range_cm / max_range_cm, 0.0, 1.0))
    hue = int(norm * 150)
    bgr = cv2.cvtColor(np.uint8([[[hue, 210, 255]]]), cv2.COLOR_HSV2BGR)[0][0]
    return int(bgr[0]), int(bgr[1]), int(bgr[2])


# ── Frame rendering ───────────────────────────────────────────────────────────

def render_overlay(
    frame_xrgb: np.ndarray,
    zones: dict[tuple[int, int], float],
    pan_deg: float,
    max_range_cm: float,
) -> np.ndarray:
    """
    Blend VL53L5CX zone heatmap onto a camera frame.

    frame_xrgb: XRGB8888 array from PiCamera2
    zones: {(row, col): range_cm} — valid zones only
    Returns BGR image ready for cv2.imwrite.
    """
    bgr = cv2.cvtColor(frame_xrgb, cv2.COLOR_RGB2BGR)
    overlay = bgr.copy()

    for (row, col), range_cm in zones.items():
        x1, y1, x2, y2 = _zone_pixel_rect(row, col)
        if x2 <= x1 or y2 <= y1:
            continue
        color = _range_to_bgr(range_cm, max_range_cm)
        cv2.rectangle(overlay, (x1, y1), (x2, y2), color, -1)
        label = f"{range_cm:.0f}"
        tx, ty = x1 + 2, (y1 + y2) // 2
        cv2.putText(overlay, label, (tx, ty),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.32, (0, 0, 0), 2)
        cv2.putText(overlay, label, (tx, ty),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.32, (255, 255, 255), 1)

    result = cv2.addWeighted(overlay, OVERLAY_ALPHA, bgr, 1.0 - OVERLAY_ALPHA, 0)

    # Pan angle + zone count labels
    cv2.putText(result, f"pan={pan_deg:.1f}\xb0", (8, 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
    cv2.putText(result, f"pan={pan_deg:.1f}\xb0", (8, 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
    cv2.putText(result, f"{len(zones)} zones", (8, 44),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
    cv2.putText(result, f"{len(zones)} zones", (8, 44),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)

    # Color scale bar (right edge): red=near → violet=far
    bar_x, bar_y, bar_h = CAMERA_W - 28, 20, CAMERA_H - 50
    for i in range(bar_h):
        hue = int((i / bar_h) * 150)
        px = cv2.cvtColor(np.uint8([[[hue, 210, 255]]]), cv2.COLOR_HSV2BGR)[0][0]
        cv2.rectangle(result, (bar_x, bar_y + i), (bar_x + 18, bar_y + i + 1),
                      (int(px[0]), int(px[1]), int(px[2])), -1)
    cv2.putText(result, "near", (bar_x - 2, bar_y + 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.33, (255, 255, 255), 1)
    cv2.putText(result, f"{max_range_cm:.0f}cm", (bar_x - 8, bar_y + bar_h + 12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.33, (255, 255, 255), 1)

    return result


def make_montage(frames: list[tuple[float, np.ndarray]]) -> np.ndarray:
    """Tile annotated frames into a contact sheet."""
    thumb_h = int(MONTAGE_THUMB_W * CAMERA_H / CAMERA_W)
    cols = min(len(frames), MONTAGE_COLS)
    rows = math.ceil(len(frames) / cols)
    sheet = np.zeros((rows * thumb_h, cols * MONTAGE_THUMB_W, 3), dtype=np.uint8)
    for i, (_, img) in enumerate(frames):
        r, c = divmod(i, cols)
        thumb = cv2.resize(img, (MONTAGE_THUMB_W, thumb_h))
        sheet[r * thumb_h:(r + 1) * thumb_h,
              c * MONTAGE_THUMB_W:(c + 1) * MONTAGE_THUMB_W] = thumb
    return sheet


# ── Live-stream overlay (BGR in, BGR out) ─────────────────────────────────────

# VL53L5CX target_status values that indicate a trustworthy range (ST ULD).
_VALID_TARGET_STATUSES = {5, 6, 9}


def draw_distance_array_overlay(bgr, distance_array, max_range_cm: float = 150.0):
    """Blend the VL53L5CX 8x8 heatmap onto an already-BGR frame (for the live MJPEG
    stream). `distance_array` is a latest_distance_array() dict (distance_mm +
    target_status per zone). Scales the fixed 640x480 zone geometry to the frame's
    actual size. Returns the blended BGR frame (unchanged if no valid zones)."""
    if not distance_array:
        return bgr
    distances = distance_array.get("distance_mm") or []
    statuses = distance_array.get("target_status") or []
    if not distances or not statuses:
        return bgr
    h, w = bgr.shape[:2]
    sx, sy = w / float(CAMERA_W), h / float(CAMERA_H)
    overlay = bgr.copy()
    n = 0
    for idx, (d, s) in enumerate(zip(distances, statuses)):
        if int(s) not in _VALID_TARGET_STATUSES or float(d) <= 0.0:
            continue
        range_cm = float(d) / 10.0
        if range_cm > max_range_cm:
            continue
        row, col = divmod(idx, 8)
        rx1, ry1, rx2, ry2 = _zone_pixel_rect(row, col)
        x1, y1, x2, y2 = int(rx1 * sx), int(ry1 * sy), int(rx2 * sx), int(ry2 * sy)
        if x2 <= x1 or y2 <= y1:
            continue
        color = _range_to_bgr(range_cm, max_range_cm)
        cv2.rectangle(overlay, (x1, y1), (x2, y2), color, -1)
        label = f"{range_cm:.0f}"
        tx, ty = x1 + 2, (y1 + y2) // 2
        cv2.putText(overlay, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (0, 0, 0), 2)
        cv2.putText(overlay, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (255, 255, 255), 1)
        n += 1
    if n == 0:
        return bgr
    return cv2.addWeighted(overlay, OVERLAY_ALPHA, bgr, 1.0 - OVERLAY_ALPHA, 0)


def draw_camera_status_overlay(bgr, fps, exposure_us, analogue_gain):
    """Small bottom-right readout: stream frame rate, exposure time and analogue gain."""
    parts = [f"{fps:.1f} fps" if fps is not None else "- fps"]
    parts.append(f"{exposure_us / 1000.0:.1f} ms" if exposure_us else "- ms")
    parts.append(f"gain {analogue_gain:.1f}" if analogue_gain else "gain -")
    text = "  ".join(parts)
    font, scale, thick = cv2.FONT_HERSHEY_SIMPLEX, 0.4, 1
    (tw, th), base = cv2.getTextSize(text, font, scale, thick)
    h, w = bgr.shape[:2]
    x0, y0 = w - tw - 10, h - th - base - 8
    cv2.rectangle(bgr, (x0 - 4, y0 - 3), (w - 4, h - 4), (0, 0, 0), -1)
    cv2.putText(bgr, text, (x0, y0 + th + 1), font, scale, (255, 255, 255), thick, cv2.LINE_AA)
    return bgr

