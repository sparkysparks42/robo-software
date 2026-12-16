# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import asyncio
import json
import unittest
from unittest.mock import patch

import audio_openai_realtime as rt
import command_catalog

IMU_PAYLOAD = {
    "ok": True,
    "heading_deg": 123.456,
    "tilt_deg": 4.649,
    "tip_state": "upright",
    "state_name": "IDLE",
    "battery_ok": True,
    "battery": {"voltage_v": 13.74017, "percent": 99.6},
}


class FakeWs:
    def __init__(self):
        self.sent = []

    async def send(self, raw):
        self.sent.append(json.loads(raw))


def _session():
    s = rt.RealtimeSession(
        api_key="k",
        model="m",
        voice="v",
        fifo_path="/nonexistent",
        max_session_sec=1,
        silence_timeout_sec=1,
        speak_chunk_fn=None,
    )
    s._ws = FakeWs()
    return s


def _fc(call_id, name):
    return {"type": "function_call", "call_id": call_id, "name": name, "arguments": "{}"}


class GetStatusTests(unittest.TestCase):
    def test_summarizes_imu_payload(self):
        with patch.object(rt, "_http_get", return_value=json.dumps(IMU_PAYLOAD).encode()):
            out = rt.tool_get_status()
        self.assertEqual(
            out,
            {
                "ok": True,
                "state": "IDLE",
                "battery_percent": 100,
                "battery_voltage_v": 13.74,
                "tilt_deg": 4.6,
                "tip_state": "upright",
                "heading_deg": 123.5,
            },
        )

    def test_unreachable_server_reports_failure(self):
        with patch.object(rt, "_http_get", side_effect=OSError("refused")):
            out = rt.tool_get_status()
        self.assertFalse(out["ok"])
        self.assertIn("refused", out["reason"])

    def test_battery_unavailable(self):
        d = dict(IMU_PAYLOAD, battery_ok=False)
        with patch.object(rt, "_http_get", return_value=json.dumps(d).encode()):
            out = rt.tool_get_status()
        self.assertEqual(out["battery"], "unavailable")
        self.assertNotIn("battery_percent", out)


class LookTests(unittest.TestCase):
    def test_returns_jpeg(self):
        with patch.object(rt, "_http_get", return_value=b"\xff\xd8jpeg"):
            result, jpeg = rt.tool_look()
        self.assertTrue(result["ok"])
        self.assertEqual(jpeg, b"\xff\xd8jpeg")

    def test_camera_unavailable(self):
        with patch.object(rt, "_http_get", side_effect=OSError("503")):
            result, jpeg = rt.tool_look()
        self.assertFalse(result["ok"])
        self.assertIsNone(jpeg)


class ToolWiringTests(unittest.TestCase):
    def test_tools_declared_and_catalog_points_at_them(self):
        names = [t["name"] for t in rt.TOOL_DEFINITIONS]
        self.assertIn("get_status", names)
        self.assertIn("look", names)
        self.assertIn("get_status tool", command_catalog._TOKEN_TRANSLATION_NOTE)

    def test_batched_calls_get_one_response_create_after_image(self):
        s = _session()
        event = {
            "type": "response.done",
            "response": {"output": [_fc("a", "get_status"), _fc("b", "look")]},
        }
        with patch.object(rt, "_http_get", side_effect=[json.dumps(IMU_PAYLOAD).encode(), b"JPEG"]):
            asyncio.run(s._handle_event(event))
        sent = s._ws.sent
        types = [e["type"] for e in sent]
        self.assertEqual(types.count("response.create"), 1)
        self.assertEqual(types[-1], "response.create")
        image_msgs = [
            e for e in sent if e["type"] == "conversation.item.create" and e["item"]["type"] == "message"
        ]
        self.assertEqual(len(image_msgs), 1)
        part = image_msgs[0]["item"]["content"][1]
        self.assertEqual(part["type"], "input_image")
        self.assertTrue(part["image_url"].startswith("data:image/jpeg;base64,"))

    def test_response_without_tool_calls_sends_nothing(self):
        s = _session()
        asyncio.run(s._handle_event({"type": "response.done", "response": {"output": []}}))
        self.assertEqual(s._ws.sent, [])


if __name__ == "__main__":
    unittest.main()
