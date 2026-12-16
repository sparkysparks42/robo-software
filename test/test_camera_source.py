# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""vision/robotcamera.roboCamInit() takes frames from the
robosense daemon's frame ring (robosense_py.RingCamera) and never touches picamera2. A fake
robosense_py stands in for the native module."""

import sys
import types
import unittest
from unittest import mock

from vision import robotcamera


class _FakeRequest:
    def __init__(self):
        self.released = False

    def release(self):
        self.released = True


class _FakeRingCamera:
    fail = False

    def capture_request(self):
        if self.fail:
            raise RuntimeError("no new frame from the robosense frame ring in 2.0 s")
        return _FakeRequest()


def _fake_module(fail=False):
    mod = types.ModuleType("robosense_py")
    cls = type("RingCamera", (_FakeRingCamera,), {"fail": fail})
    mod.RingCamera = cls  # type: ignore[attr-defined]
    return mod


class TestCameraSource(unittest.TestCase):
    def test_robosense_source_returns_the_ring_camera(self):
        with mock.patch.dict(sys.modules, {"robosense_py": _fake_module()}):
            cam = robotcamera.roboCamInit()
        self.assertIsInstance(cam, _FakeRingCamera)

    def test_no_frames_reads_as_camera_unavailable(self):
        with mock.patch.dict(sys.modules, {"robosense_py": _fake_module(fail=True)}):
            self.assertIsNone(robotcamera.roboCamInit())

    def test_missing_module_reads_as_camera_unavailable(self):
        with mock.patch.dict(sys.modules, {"robosense_py": None}):
            self.assertIsNone(robotcamera.roboCamInit())


if __name__ == "__main__":
    unittest.main()
