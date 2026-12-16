# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""The ToF overlay is a DISPLAY artifact and must never reach a behavior's image.

Why this file exists: on 2026-08-03 a debugging session measured a vision algorithm using frames
pulled from the MJPEG stream, which has the 8x8 heatmap burned into it. The conclusion drawn was
that the line had no usable contrast and the line-follow threshold was mis-tuned. Both were wrong --
the overlay was destroying the contrast being measured, and the real detector (which never sees the
overlay) finds the line cleanly.

That was a human reading the wrong picture, and it cost most of a session. The same mistake made in
CODE would be far worse and completely silent: a behavior steering the robot from an image with a
translucent heatmap painted over it.

The isolation currently holds for a specific, fragile reason -- `draw_distance_array_overlay` draws
onto `bgr.copy()` and returns a NEW array from `cv2.addWeighted` rather than compositing in place.
That is one `dst=bgr` away from silently contaminating every behavior that shares its frame, and
nothing else in the codebase would notice. These tests pin the invariant so that change fails loudly.
"""

from __future__ import annotations

import unittest

import cv2
import numpy as np

from mapping.camera_overlay import draw_distance_array_overlay
from web.server import VideoFrameBuffer


def _distance_array(range_mm: int = 400):
    """A fully-valid 8x8 frame, so the overlay actually draws something."""
    return {
        "distance_mm": [range_mm] * 64,
        "target_status": [5] * 64,
        "valid": True,
        "valid_zones": 64,
    }


class TestOverlayDoesNotMutateCallerFrame(unittest.TestCase):
    def test_overlay_returns_a_new_array_and_leaves_the_input_untouched(self):
        frame = np.full((480, 640, 3), 120, dtype=np.uint8)
        before = frame.copy()

        out = draw_distance_array_overlay(frame, _distance_array())

        self.assertIsNot(out, frame, "overlay must not composite into the caller's array")
        np.testing.assert_array_equal(
            frame, before, "draw_distance_array_overlay mutated the frame it was given"
        )
        self.assertFalse(
            np.array_equal(out, before), "overlay produced no visible change; test would be vacuous"
        )

    def test_overlay_is_a_noop_when_there_are_no_valid_zones(self):
        frame = np.full((480, 640, 3), 120, dtype=np.uint8)
        before = frame.copy()
        out = draw_distance_array_overlay(frame, {"distance_mm": [0] * 64, "target_status": [0] * 64})
        np.testing.assert_array_equal(out, before)


class TestFrameBufferDoesNotMutateBehaviorImages(unittest.TestCase):
    """`frame_buffer.put(...)` is called by line follow, face follow, security and apriltag with
    images those behaviors are still holding. It must be a pure consumer."""

    def test_put_does_not_modify_the_callers_frame_even_with_an_annotator(self):
        buf = VideoFrameBuffer()
        buf.annotate = lambda bgr: draw_distance_array_overlay(bgr, _distance_array())

        frame = np.full((480, 640, 3), 120, dtype=np.uint8)
        before = frame.copy()

        buf.put(frame)

        np.testing.assert_array_equal(
            frame, before, "VideoFrameBuffer.put() mutated the behavior's image"
        )

    def test_the_served_jpeg_DOES_carry_the_overlay(self):
        """The other half of the contract: the web front end must still get the overlay.

        Without this, 'behaviors see raw frames' could be satisfied by accidentally disabling the
        overlay everywhere, which is not the requirement.
        """
        plain = VideoFrameBuffer()
        overlaid = VideoFrameBuffer()
        overlaid.annotate = lambda bgr: draw_distance_array_overlay(bgr, _distance_array())

        frame = np.full((480, 640, 3), 120, dtype=np.uint8)
        plain.put(frame)
        overlaid.put(frame)

        a = cv2.imdecode(np.frombuffer(plain.get_jpeg(), np.uint8), cv2.IMREAD_COLOR)
        b = cv2.imdecode(np.frombuffer(overlaid.get_jpeg(), np.uint8), cv2.IMREAD_COLOR)
        self.assertFalse(
            np.array_equal(a, b), "the streamed frame lost its overlay; the web view needs it"
        )

    def test_behaviors_never_read_frames_back_out_of_the_buffer(self):
        """Structural check: the buffer is write-only from the behavior side.

        `put()` is a one-way hand-off. If a behavior ever starts reading frames back, it would be
        reading a DISPLAY frame -- overlay included -- and the tests above would no longer be
        sufficient to protect it.
        """
        import pathlib

        root = pathlib.Path(__file__).resolve().parents[1]
        offenders = []
        for rel in ("behaviors", "navigation"):
            for path in (root / rel).rglob("*.py"):
                text = path.read_text()
                for reader in ("frame_buffer.get_jpeg", "frame_buffer.get(", "frame_buffer.latest"):
                    if reader in text:
                        offenders.append("{}: {}".format(path.name, reader))
        self.assertEqual(
            offenders,
            [],
            "a behavior reads frames back from the display buffer: {}".format(offenders),
        )


if __name__ == "__main__":
    unittest.main()
