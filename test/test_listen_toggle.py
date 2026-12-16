# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Wake-word listening on/off: the LISTEN FIFO token, the shared ListeningFlag, and the web UI's
/listen and /listen/set endpoints (the Mic button). Same real-server-on-an-ephemeral-port pattern
as the other web server tests, with _send_fifo_token mocked so no real FIFO is touched."""

import json
import socket
import time
import unittest
import urllib.request
from unittest.mock import patch

import robot_speech
from config import OWW_COMMAND_LISTEN
from robot_speech import ListeningFlag
from test_injector import _parse_fifo_command
from web.server import MjpegStreamServer, VideoFrameBuffer


def _free_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class TestListenParsing(unittest.TestCase):
    def test_on_off_any_case(self):
        self.assertEqual(_parse_fifo_command("LISTEN ON"), (OWW_COMMAND_LISTEN, (True,)))
        self.assertEqual(_parse_fifo_command("listen off"), (OWW_COMMAND_LISTEN, (False,)))
        self.assertEqual(_parse_fifo_command("Listen:Off"), (OWW_COMMAND_LISTEN, (False,)))

    def test_bad_state_is_not_a_listen_command(self):
        result = _parse_fifo_command("LISTEN MAYBE")
        self.assertFalse(isinstance(result, tuple) and result[0] == OWW_COMMAND_LISTEN)


class TestListeningFlag(unittest.TestCase):
    def test_local_defaults_on_and_toggles(self):
        flag = ListeningFlag()
        self.assertTrue(flag.enabled())
        flag.set(False)
        self.assertFalse(flag.enabled())
        flag.set(True)
        self.assertTrue(flag.enabled())

    def test_shared_value(self):
        import multiprocessing as mp

        value = mp.get_context("spawn").Value("b", 1)
        a, b = ListeningFlag(shared=value), ListeningFlag(shared=value)
        a.set(False)
        self.assertFalse(b.enabled())


class TestListenEndpoints(unittest.TestCase):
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
                urllib.request.urlopen(f"{cls.base_url}/listen", timeout=0.5)
                return
            except Exception as exc:  # noqa: BLE001 -- just polling for the socket to come up
                last_err = exc
                time.sleep(0.05)
        raise AssertionError(f"server never came up: {last_err}")

    def _get_json(self, path):
        with urllib.request.urlopen(f"{self.base_url}{path}", timeout=2.0) as resp:
            return json.loads(resp.read())

    def test_status_reflects_installed_flag(self):
        flag = ListeningFlag()
        with patch.object(robot_speech, "_LISTENING", flag):
            self.assertEqual(self._get_json("/listen"), {"ok": True, "listening": True})
            flag.set(False)
            self.assertEqual(self._get_json("/listen"), {"ok": True, "listening": False})

    def test_status_without_flag_is_not_ok(self):
        with patch.object(robot_speech, "_LISTENING", None):
            self.assertFalse(self._get_json("/listen")["ok"])

    def test_set_sends_fifo_token(self):
        for query, token in (("1", "LISTEN ON"), ("0", "LISTEN OFF"), ("off", "LISTEN OFF")):
            calls = []
            with patch("web.server._send_fifo_token", side_effect=lambda t: calls.append(t) or True):
                data = self._get_json(f"/listen/set?on={query}")
            self.assertTrue(data["ok"])
            self.assertEqual(calls, [token])

    def test_set_rejects_bad_value(self):
        calls = []
        with patch("web.server._send_fifo_token", side_effect=lambda t: calls.append(t) or True):
            data = self._get_json("/listen/set?on=maybe")
        self.assertEqual(data, {"ok": False, "reason": "bad_value"})
        self.assertEqual(calls, [])


if __name__ == "__main__":
    unittest.main()
