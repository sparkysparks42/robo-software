# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""HTTP-level coverage for web/server.py's /restart endpoint and the version label in the page.
Same real-server-on-an-ephemeral-port pattern as test_web_server_relocalize.py, with subprocess
mocked so no real systemctl or git call is made."""

import socket
import subprocess
import time
import unittest
import urllib.request
from unittest.mock import patch

from web.server import MjpegStreamServer, VideoFrameBuffer, _git_version


def _free_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class TestRestartEndpoint(unittest.TestCase):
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
                urllib.request.urlopen(f"{cls.base_url}/overlay/state", timeout=0.5)
                return
            except Exception as exc:  # noqa: BLE001 -- just polling for the socket to come up
                last_err = exc
                time.sleep(0.05)
        raise AssertionError(f"server never came up: {last_err}")

    def test_restart_queues_non_blocking_systemctl_restart(self):
        with patch("web.server.subprocess.Popen") as popen:
            body = urllib.request.urlopen(f"{self.base_url}/restart", timeout=1.0).read()
        self.assertIn(b'"ok": true', body)
        self.assertEqual(
            popen.call_args.args[0],
            ["systemctl", "--user", "--no-block", "restart", "robot.service"],
        )

    def test_restart_reports_failure_when_systemctl_missing(self):
        with patch("web.server.subprocess.Popen", side_effect=OSError):
            body = urllib.request.urlopen(f"{self.base_url}/restart", timeout=1.0).read()
        self.assertIn(b'"ok": false', body)

    def test_page_has_restart_button_and_version_label(self):
        page = urllib.request.urlopen(f"{self.base_url}/", timeout=1.0).read()
        self.assertIn(b'id="restart"', page)
        self.assertIn(b'class="ver"', page)
        self.assertNotIn(b"{VERSION}", page)


class TestGitVersion(unittest.TestCase):
    def _run(self, outputs):
        it = iter(outputs)

        def fake_run(*args, **kwargs):
            return subprocess.CompletedProcess(args, 0, stdout=next(it) + "\n")

        return patch("web.server.subprocess.run", side_effect=fake_run)

    def test_clean_tree(self):
        with self._run(["main", "abc1234", ""]):
            self.assertEqual(_git_version(), "main @ abc1234")

    def test_dirty_tree_is_starred(self):
        with self._run(["feat/x", "abc1234", " M file.py"]):
            self.assertEqual(_git_version(), "feat/x @ abc1234*")

    def test_git_failure_falls_back(self):
        with patch("web.server.subprocess.run", side_effect=FileNotFoundError):
            self.assertEqual(_git_version(), "version unknown")


if __name__ == "__main__":
    unittest.main()
