# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""HTTP-level coverage for web/server.py's /relocalize endpoint. `relocalize` is one of
command_catalog.py's group-3 tokens -- it only dispatches while the robot is in the idle "waiting
for a command" state, which only WAKEUP enters. The `robo relocalize` CLI sends WAKEUP, sleeps
0.25s, then sends RELOCALIZE; the web button must do the same or it would silently no-op against a
robot that isn't already in that window. Uses the same real-server-on-an-ephemeral-port pattern as
test_web_server_map.py, with `_send_fifo_token` mocked so no real FIFO is touched."""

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


class TestRelocalizeEndpoint(unittest.TestCase):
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
                urllib.request.urlopen(f"{cls.base_url}/relocalize", timeout=0.5)
                return
            except Exception as exc:  # noqa: BLE001 -- just polling for the socket to come up
                last_err = exc
                time.sleep(0.05)
        raise AssertionError(f"server never came up: {last_err}")

    def test_sends_wakeup_then_relocalize_in_order(self):
        calls = []

        def fake_send(token):
            calls.append(token)
            return True

        with patch("web.server._send_fifo_token", side_effect=fake_send), \
             patch("web.server.time.sleep"):
            resp = urllib.request.urlopen(f"{self.base_url}/relocalize", timeout=1.0)
            body = resp.read()

        self.assertIn(b'"ok": true', body)
        self.assertEqual(calls, ["WAKEUP", "RELOCALIZE"])

    def test_does_not_send_relocalize_if_wakeup_fails(self):
        calls = []

        def fake_send(token):
            calls.append(token)
            return False

        with patch("web.server._send_fifo_token", side_effect=fake_send), \
             patch("web.server.time.sleep"):
            resp = urllib.request.urlopen(f"{self.base_url}/relocalize", timeout=1.0)
            body = resp.read()

        self.assertIn(b'"ok": false', body)
        self.assertEqual(calls, ["WAKEUP"])


if __name__ == "__main__":
    unittest.main()
