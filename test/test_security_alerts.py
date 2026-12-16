# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Security alerts: which ones go to ntfy, and what the hook sends."""

from __future__ import annotations

import json
import os
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

import robot_support
from robot_support import known_faces_only, security_face_alert, security_object_alert

HOOK = Path(__file__).resolve().parent.parent / "tools" / "security_alert_hook.sh"


class KnownFacesOnlyTest(unittest.TestCase):
    def test_all_recognised(self):
        self.assertTrue(known_faces_only(["person_a"]))
        self.assertTrue(known_faces_only(["person_a", "person_e"]))

    def test_any_unknown_or_none(self):
        self.assertFalse(known_faces_only([]))
        self.assertFalse(known_faces_only(["Unknown"]))
        self.assertFalse(known_faces_only(["person_a", "Unknown"]))
        self.assertFalse(known_faces_only(["person_a", ""]))


class EmitAlertTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        patcher = patch("robot_support.SECURITY_ALERT_DIR", self.tmp.name)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.frame = np.zeros((40, 60, 3), dtype=np.uint8)

    def _hook_env(self, popen):
        self.assertEqual(popen.call_count, 1)
        return popen.call_args.kwargs["env"]

    @patch("robot_support.subprocess.Popen")
    def test_recognised_face_not_sent(self, popen):
        security_face_alert(self.frame, ["person_a"])
        self.assertEqual(self._hook_env(popen)["SECURITY_ALERT_NOTIFY"], "0")

    @patch("robot_support.subprocess.Popen")
    def test_unknown_face_sent(self, popen):
        security_face_alert(self.frame, ["person_a", "Unknown"])
        env = self._hook_env(popen)
        self.assertEqual(env["SECURITY_ALERT_NOTIFY"], "1")
        self.assertEqual(env["NTFY_SERVER"], robot_support.NTFY_SERVER)

    @patch("robot_support.subprocess.Popen")
    def test_person_sent(self, popen):
        security_object_alert(self.frame, [{"label": "person", "score": 0.66}], ["Unknown"])
        self.assertEqual(self._hook_env(popen)["SECURITY_ALERT_NOTIFY"], "1")
        args = popen.call_args.args[0]
        self.assertTrue(Path(args[1]).is_file())
        self.assertEqual(args[2], "objects=person:0.66")

    @patch("robot_support.subprocess.Popen")
    def test_person_with_recognised_face_not_sent(self, popen):
        security_object_alert(self.frame, [{"label": "person", "score": 0.66}], ["person_a"])
        self.assertEqual(self._hook_env(popen)["SECURITY_ALERT_NOTIFY"], "0")

    @patch("robot_support.subprocess.Popen")
    def test_dog_not_sent(self, popen):
        security_object_alert(self.frame, [{"label": "dog", "score": 0.7}])
        self.assertEqual(self._hook_env(popen)["SECURITY_ALERT_NOTIFY"], "0")

    @patch("robot_support.subprocess.Popen")
    def test_dog_and_person_sent(self, popen):
        security_object_alert(self.frame, [{"label": "dog", "score": 0.7}, {"label": "person", "score": 0.58}])
        self.assertEqual(self._hook_env(popen)["SECURITY_ALERT_NOTIFY"], "1")


class HookScriptTest(unittest.TestCase):
    """Runs the real hook with a fake curl on PATH that records its arguments."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        root = Path(self.tmp.name)
        (root / "tools").mkdir()
        self.hook = root / "tools" / HOOK.name
        self.hook.write_bytes(HOOK.read_bytes())
        self.hook.chmod(0o755)
        bin_dir = root / "bin"
        bin_dir.mkdir()
        self.curl_log = root / "curl_args"
        fake_curl = bin_dir / "curl"
        fake_curl.write_text(f'#!/bin/sh\nprintf "%s\\n" "$@" > "{self.curl_log}"\n')
        fake_curl.chmod(0o755)
        self.image = root / "alert.jpg"
        self.image.write_bytes(b"jpeg")
        self.queue = root / "alerts" / "pending_alerts.jsonl"
        self.path = f"{bin_dir}:{os.environ['PATH']}"

    def _run(self, labels, **env):
        full_env = {k: v for k, v in os.environ.items() if k not in ("NTFY_TOPIC", "NTFY_TOKEN")}
        full_env.update(PATH=self.path, NTFY_SERVER="https://ntfy.example/", **env)
        subprocess.run([str(self.hook), str(self.image), labels], env=full_env, check=True)

    def test_sends_picture(self):
        self._run("objects=person:0.66", SECURITY_ALERT_NOTIFY="1", NTFY_TOPIC="topic1", NTFY_TOKEN="tok")
        args = self.curl_log.read_text().splitlines()
        self.assertIn(str(self.image), args)
        self.assertEqual(args[-1], "https://ntfy.example/topic1")
        self.assertIn("Filename: alert.jpg", args)
        self.assertTrue(any(a.startswith("Title: ") and a.endswith(": person") for a in args))
        self.assertIn("Message: objects=person:0.66", args)
        self.assertIn("Authorization: Bearer tok", args)
        record = json.loads(self.queue.read_text())
        self.assertTrue(record["notify"])

    def test_not_sent_when_notify_off(self):
        self._run("faces=person_a", SECURITY_ALERT_NOTIFY="0", NTFY_TOPIC="topic1")
        self.assertFalse(self.curl_log.exists())
        self.assertFalse(json.loads(self.queue.read_text())["notify"])

    def test_not_sent_without_topic(self):
        self._run("faces=Unknown", SECURITY_ALERT_NOTIFY="1")
        self.assertFalse(self.curl_log.exists())
        self.assertTrue(self.queue.exists())


if __name__ == "__main__":
    unittest.main()
