# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""HTTP-level coverage for web/server.py's /stop and /explore/start endpoints. STOP is a
command_catalog.py group-2 (unconditional/primitive) token -- sent directly, no WAKEUP, same shape
as /imu/reset -- it must never be gated. EXPLORE is a group-3 token, idle-only, entered only via
WAKEUP -- same WAKEUP-then-token shape as /relocalize and /map/start. Same
real-server-on-an-ephemeral-port pattern as the other web server tests, with _send_fifo_token
mocked so no real FIFO is touched."""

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


class TestStopExploreEndpoints(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.port = _free_port()
        cls.base_url = f"http://127.0.0.1:{cls.port}"
        cls.server = MjpegStreamServer(VideoFrameBuffer(), cls.port, fps=1.0)
        cls.server.start()
        deadline = time.monotonic() + 3.0
        last_err = None
        while time.monotonic() < deadline:
            try:
                urllib.request.urlopen(f"{cls.base_url}/stop", timeout=0.5)
                return
            except Exception as exc:  # noqa: BLE001 -- just polling for the socket to come up
                last_err = exc
                time.sleep(0.05)
        raise AssertionError(f"server never came up: {last_err}")

    def _get_json(self, path):
        with urllib.request.urlopen(f"{self.base_url}{path}", timeout=2.0) as resp:
            return json.loads(resp.read())

    def test_stop_sends_token_directly_no_wakeup(self):
        calls = []
        with patch("web.server._send_fifo_token", side_effect=lambda t: calls.append(t) or True):
            data = self._get_json("/stop")
        self.assertTrue(data["ok"])
        self.assertEqual(calls, ["STOP"])

    def test_stop_reports_failure_if_fifo_write_fails(self):
        with patch("web.server._send_fifo_token", return_value=False):
            data = self._get_json("/stop")
        self.assertFalse(data["ok"])

    def test_explore_start_sends_wakeup_then_explore_in_order(self):
        calls = []

        def fake_send(token):
            calls.append(token)
            return True

        with patch("web.server._send_fifo_token", side_effect=fake_send), \
             patch("web.server.time.sleep"):
            data = self._get_json("/explore/start")

        self.assertTrue(data["ok"])
        self.assertEqual(calls, ["WAKEUP", "EXPLORE"])

    def test_explore_start_does_not_send_explore_if_wakeup_fails(self):
        calls = []

        def fake_send(token):
            calls.append(token)
            return False

        with patch("web.server._send_fifo_token", side_effect=fake_send), \
             patch("web.server.time.sleep"):
            data = self._get_json("/explore/start")

        self.assertFalse(data["ok"])
        self.assertEqual(calls, ["WAKEUP"])


if __name__ == "__main__":
    unittest.main()
