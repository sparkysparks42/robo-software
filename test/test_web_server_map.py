# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""HTTP-level coverage for web/server.py's /map and /map.json endpoints (Workstream F,
NAV_MAP_UPGRADE_PLAN.md). Stands up a real MjpegStreamServer on an ephemeral port -- no existing
test exercised this server's HTTP layer before, but the class is a plain constructor + .start()
with no hardware dependency when picam/vision_proxy are both omitted (the idle capture loop is a
no-op in that case), so a real socket is the most direct way to check the routing/JSON shape."""

import json
import socket
import tempfile
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from unittest.mock import patch

from mapping.map2d import SimpleMapper
from web.server import MjpegStreamServer, VideoFrameBuffer


def _free_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class TestMapEndpoints(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.port = _free_port()
        cls.base_url = f"http://127.0.0.1:{cls.port}"
        server = MjpegStreamServer(VideoFrameBuffer(), cls.port, fps=1.0)
        server.start()
        deadline = time.monotonic() + 3.0
        last_err = None
        while time.monotonic() < deadline:
            try:
                urllib.request.urlopen(f"{cls.base_url}/map.json", timeout=0.5)
                return
            except Exception as err:  # noqa: BLE001 -- retry until the listener is up
                last_err = err
                time.sleep(0.05)
        raise RuntimeError(f"stream server never came up: {last_err}")

    def _get_json(self, path):
        with urllib.request.urlopen(f"{self.base_url}{path}", timeout=2.0) as resp:
            return json.loads(resp.read())

    def test_map_json_no_map_saved(self):
        with tempfile.TemporaryDirectory() as tmp:
            missing_dir = str(Path(tmp) / "does-not-exist")
            with patch("web.server.MAP_DIR", missing_dir):
                data = self._get_json("/map.json")
        self.assertEqual(data, {"ok": False, "reason": "no map saved yet"})

    def test_map_json_returns_meta_and_tags(self):
        with tempfile.TemporaryDirectory() as tmp:
            mapper = SimpleMapper()
            mapper.add_tag_mark(7, 12.0, -8.0, 90.0)
            mapper.save_npz(out_dir=tmp)
            with patch("web.server.MAP_DIR", tmp), patch("mapping.map2d.MAP_DIR", tmp):
                data = self._get_json("/map.json")
        self.assertTrue(data["ok"])
        self.assertEqual(data["cols"], mapper.cols)
        self.assertEqual(data["rows"], mapper.rows)
        self.assertEqual(len(data["tags"]), 1)
        self.assertEqual(data["tags"][0]["tag_id"], 7)

    def test_map_png_404_when_missing(self):
        with tempfile.TemporaryDirectory() as tmp:
            missing_png = str(Path(tmp) / "does-not-exist.png")
            with patch("web.server._MAP_PNG_PATH", missing_png):
                try:
                    urllib.request.urlopen(f"{self.base_url}/map", timeout=2.0)
                    self.fail("expected HTTP 404")
                except urllib.error.HTTPError as err:
                    self.assertEqual(err.code, 404)

    def test_map_png_served_when_present(self):
        with tempfile.TemporaryDirectory() as tmp:
            png_path = str(Path(tmp) / "latest_map.png")
            mapper = SimpleMapper()
            mapper.render(out_png=png_path)
            with patch("web.server._MAP_PNG_PATH", png_path):
                with urllib.request.urlopen(f"{self.base_url}/map", timeout=2.0) as resp:
                    self.assertEqual(resp.status, 200)
                    self.assertEqual(resp.headers.get("Content-Type"), "image/png")
                    self.assertGreater(len(resp.read()), 0)


if __name__ == "__main__":
    unittest.main()
