# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Encode web video without changing the frames used for perception."""

from config import VIDEO_STREAM_JPEG_QUALITY, VIDEO_STREAM_MAX_WIDTH


def encode_stream_jpeg(frame) -> bytes | None:
    import cv2

    height, width = frame.shape[:2]
    max_width = max(0, int(VIDEO_STREAM_MAX_WIDTH))
    if max_width and width > max_width:
        height = max(1, round(height * max_width / width))
        frame = cv2.resize(frame, (max_width, height), interpolation=cv2.INTER_AREA)
    quality = max(1, min(100, int(VIDEO_STREAM_JPEG_QUALITY)))
    ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return jpeg.tobytes() if ok else None
