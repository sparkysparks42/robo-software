# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""HTTP-level coverage for web/server.py's /status endpoint, which feeds the web page's video status
overlay (CPU busy %, temperature, RAM, Coral on/off). Same real-server-on-an-ephemeral-port pattern as
test_web_server_map_buttons.py; the vision child is a stub reporting which accelerator each detector got."""

import json
import socket
import time
import unittest
import urllib.request
from unittest.mock import patch

from web.server import MjpegStreamServer, VideoFrameBuffer


def _free_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class _FakeVisionProxy:
    def __init__(self):
        self.accel = {}

    def latest_accel(self):
        return dict(self.accel)

    def latest_frame_jpeg(self):
        return None


class TestStatusEndpoint(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.port = _free_port()
        cls.base_url = f"http://127.0.0.1:{cls.port}"
        cls.vision = _FakeVisionProxy()
        cls.server = MjpegStreamServer(VideoFrameBuffer(), cls.port, fps=1.0, vision_proxy=cls.vision)
        cls.server.start()
        deadline = time.monotonic() + 3.0
        last_err = None
        while time.monotonic() < deadline:
            try:
                urllib.request.urlopen(f"{cls.base_url}/status", timeout=0.5)
                return
            except Exception as exc:  # noqa: BLE001 -- just polling for the socket to come up
                last_err = exc
                time.sleep(0.05)
        raise AssertionError(f"server never came up: {last_err}")

    def _get_json(self, path):
        with urllib.request.urlopen(f"{self.base_url}{path}", timeout=2.0) as resp:
            return json.loads(resp.read())

    def test_coral_on_when_either_detector_uses_it(self):
        self.vision.accel = {"person": "cpu", "face": "coral"}
        with patch("web.server.coral_present", return_value=True):
            coral = self._get_json("/status")["coral"]
        self.assertTrue(coral["on"])
        self.assertTrue(coral["present"])

    def test_coral_off_when_present_but_both_fell_back(self):
        self.vision.accel = {"person": "cpu", "face": "hog"}
        with patch("web.server.coral_present", return_value=True):
            coral = self._get_json("/status")["coral"]
        self.assertFalse(coral["on"])
        self.assertTrue(coral["present"])

    def test_coral_off_before_vision_child_publishes(self):
        self.vision.accel = {}
        with patch("web.server.coral_present", return_value=False):
            coral = self._get_json("/status")["coral"]
        self.assertFalse(coral["on"])
        self.assertFalse(coral["present"])

    def test_reports_cpu_and_ram_keys(self):
        data = self._get_json("/status")
        for key in ("cpu_percent", "cpu", "ram_percent", "coral"):
            self.assertIn(key, data)
        if data["ram_percent"] is not None:
            self.assertTrue(0.0 <= data["ram_percent"] <= 100.0)

    def test_cpu_percent_is_a_percentage_after_a_second_sample(self):
        self.server._cpu_sample_mono = 0.0  # force a fresh /proc/stat delta
        data = self._get_json("/status")
        if data["cpu_percent"] is None:  # very first sample has no previous read
            self.server._cpu_sample_mono = 0.0
            data = self._get_json("/status")
        self.assertIsNotNone(data["cpu_percent"])
        self.assertTrue(0.0 <= data["cpu_percent"] <= 100.0)


class TestPageHasStatusOverlay(unittest.TestCase):
    def test_overlay_and_toggle_replace_the_status_column_boxes(self):
        from web.server import _HTML

        for marker in (b'id="statusovl"', b'id="statusbtn"', b'id="ovCoral"', b'id="ovRam"', b'id="hdgovl"'):
            self.assertIn(marker, _HTML)
        for gone in (b'<div id="tip">', b'<div id="batt">', b'<div id="cpu">'):
            self.assertNotIn(gone, _HTML)


if __name__ == "__main__":
    unittest.main()
