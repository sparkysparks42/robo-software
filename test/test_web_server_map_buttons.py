# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""HTTP-level coverage for web/server.py's new map-button endpoints (/map/start, /map/clear,
/map/save, /map/load, /map/list). /map/start mirrors /relocalize's WAKEUP-then-token shape since
MAP is also one of command_catalog.py's group-3 tokens; /map/clear, /map/save and /map/load are
group-2 (unconditional) so they fire the FIFO token directly, same as /imu/reset. Same
real-server-on-an-ephemeral-port pattern as test_web_server_map.py and
test_web_server_relocalize.py, with _send_fifo_token mocked so no real FIFO is touched."""

import json
import os
import socket
import tempfile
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


class TestMapButtonEndpoints(unittest.TestCase):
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
                urllib.request.urlopen(f"{cls.base_url}/map/list", timeout=0.5)
                return
            except Exception as exc:  # noqa: BLE001 -- just polling for the socket to come up
                last_err = exc
                time.sleep(0.05)
        raise AssertionError(f"server never came up: {last_err}")

    def _get_json(self, path):
        with urllib.request.urlopen(f"{self.base_url}{path}", timeout=2.0) as resp:
            return json.loads(resp.read())

    def test_map_start_sends_wakeup_then_map_in_order(self):
        calls = []

        def fake_send(token):
            calls.append(token)
            return True

        with patch("web.server._send_fifo_token", side_effect=fake_send), \
             patch("web.server.time.sleep"):
            data = self._get_json("/map/start")

        self.assertTrue(data["ok"])
        self.assertEqual(calls, ["WAKEUP", "MAP"])

    def test_follow_buttons_send_wakeup_then_their_token(self):
        for path, token in (("/follow-me/start", "FOLLOW_ME"), ("/come-here/start", "COME_HERE"),
                            ("/dance/start", "DANCE"), ("/dock/start", "DOCK")):
            calls = []

            def fake_send(t, calls=calls):
                calls.append(t)
                return True

            with patch("web.server._send_fifo_token", side_effect=fake_send), \
                 patch("web.server.time.sleep"):
                data = self._get_json(path)
            self.assertTrue(data["ok"])
            self.assertEqual(calls, ["WAKEUP", token])

    def test_map_start_does_not_send_map_if_wakeup_fails(self):
        calls = []

        def fake_send(token):
            calls.append(token)
            return False

        with patch("web.server._send_fifo_token", side_effect=fake_send), \
             patch("web.server.time.sleep"):
            data = self._get_json("/map/start")

        self.assertFalse(data["ok"])
        self.assertEqual(calls, ["WAKEUP"])

    def test_map_clear_sends_token_directly_no_wakeup(self):
        calls = []
        with patch("web.server._send_fifo_token", side_effect=lambda t: calls.append(t) or True):
            data = self._get_json("/map/clear")
        self.assertTrue(data["ok"])
        self.assertEqual(calls, ["MAP_CLEAR"])

    def test_map_save_sends_name_in_token(self):
        calls = []
        with patch("web.server._send_fifo_token", side_effect=lambda t: calls.append(t) or True):
            data = self._get_json("/map/save?name=kitchen")
        self.assertTrue(data["ok"])
        self.assertEqual(calls, ["MAP_SAVE kitchen"])

    def test_map_load_sends_name_in_token(self):
        calls = []
        with patch("web.server._send_fifo_token", side_effect=lambda t: calls.append(t) or True):
            data = self._get_json("/map/load?name=kitchen")
        self.assertTrue(data["ok"])
        self.assertEqual(calls, ["MAP_LOAD kitchen"])

    def test_map_save_rejects_bad_name_without_touching_fifo(self):
        calls = []
        with patch("web.server._send_fifo_token", side_effect=lambda t: calls.append(t) or True):
            data = self._get_json("/map/save?name=" + "../escape")
        self.assertFalse(data["ok"])
        self.assertEqual(data["reason"], "bad_name")
        self.assertEqual(calls, [])

    def test_map_load_rejects_missing_name(self):
        data = self._get_json("/map/load?name=")
        self.assertFalse(data["ok"])
        self.assertEqual(data["reason"], "bad_name")

    def test_map_list_empty_when_dir_missing(self):
        with tempfile.TemporaryDirectory() as tmp:
            missing_dir = os.path.join(tmp, "does-not-exist")
            with patch("web.server.MAP_SAVED_DIR", missing_dir):
                data = self._get_json("/map/list")
        self.assertEqual(data, {"ok": True, "maps": []})

    def test_map_list_returns_only_dirs_with_map_npz(self):
        with tempfile.TemporaryDirectory() as tmp:
            good = os.path.join(tmp, "kitchen")
            os.makedirs(good)
            with open(os.path.join(good, "map.npz"), "wb") as f:
                f.write(b"x")
            # A directory with no map.npz (e.g. a half-written snapshot) must not show up as a
            # loadable slot.
            os.makedirs(os.path.join(tmp, "incomplete"))
            with patch("web.server.MAP_SAVED_DIR", tmp):
                data = self._get_json("/map/list")
        self.assertEqual(data, {"ok": True, "maps": ["kitchen"]})


if __name__ == "__main__":
    unittest.main()
