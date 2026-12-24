# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""tools/coral_usb_trace.py: which Coral USB traffic patterns trigger a dump, replayed from synthetic usbmon text."""

from __future__ import annotations

import argparse
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))

import coral_usb_trace  # noqa: E402

FRAME_US = 125_000  # 8 frames a second, as in watch mode


class Usbmon:
    """Writes usbmon 'u' text lines: per frame, weight and input bulk-outs, then one bulk-in for the result."""

    def __init__(self):
        self.t = 1_000_000_000
        self.tag = 0
        self.lines = []

    def new_tag(self):
        self.tag += 1
        return f"ffff{self.tag:012x}"

    def line(self, tag, event, addr, status, length, tail):
        self.lines.append(f"{tag} {self.t} {event} {addr} {status} {length} {tail}")

    def bulk_out(self, dev, length):
        tag = self.new_tag()
        self.line(tag, "S", f"Bo:2:{dev:03d}:1", -115, length, "= 01000000")
        self.t += 3000
        self.line(tag, "C", f"Bo:2:{dev:03d}:1", 0, length, ">")

    def frame(self, dev):
        start = self.t
        for length in (1048576,) * 5 + (798720,):
            self.bulk_out(dev, length)
        tag = self.new_tag()
        self.line(tag, "S", f"Bi:2:{dev:03d}:2", -115, 87360, "<")
        self.t += 20000
        self.line(tag, "C", f"Bi:2:{dev:03d}:2", 0, 87360, "= 00ff")
        self.t = start + FRAME_US

    def frames(self, dev, seconds):
        for _ in range(int(seconds * 1e6 / FRAME_US)):
            self.frame(dev)

    def interrupt_in(self, dev):
        """The event endpoint: submitted once and outstanding for good, which must never trigger."""
        tag = self.new_tag()
        self.line(tag, "S", f"Ii:2:{dev:03d}:3", -115, 16, "<")
        return tag


def replay(gen):
    with tempfile.TemporaryDirectory() as d:
        capture = Path(d, "capture.txt")
        capture.write_text("\n".join(gen.lines) + "\n")
        out = Path(d, "out")
        out.mkdir()
        args = argparse.Namespace(replay=str(capture), window=30.0, silent=3.0, min_rate=5.0, post=30.0,
                                  max_per_hour=4, max_mb=500.0, no_stacks=True, gdb=False)
        coral_usb_trace.run_replay(args, out)
        summary = json.loads((out / "summary.json").read_text())
        dumps = {p.name: p.read_text() for p in out.glob("hang-*.txt")}
    return summary, dumps


class TestCoralUsbTrace(unittest.TestCase):
    def test_parse(self):
        p = coral_usb_trace.parse("ffff00000001 1000000123 C Bi:2:009:2 -2 0")
        self.assertEqual(p, ("ffff00000001", 1000000123, "C", "B", "i", 2, 9, 2, "-2"))
        self.assertIsNone(coral_usb_trace.parse("garbage"))

    def test_normal_traffic_never_triggers(self):
        gen = Usbmon()
        gen.interrupt_in(9)
        gen.frames(9, 90)
        summary, dumps = replay(gen)
        self.assertEqual(summary["triggers"], [])
        self.assertEqual(dumps, {})
        self.assertAlmostEqual(summary["longest_normal_wait_s"]["Bi:9:2"], 0.02, places=3)

    def test_stuck_read_triggers_and_records_the_cancellation(self):
        gen = Usbmon()
        irq = gen.interrupt_in(9)
        gen.frames(9, 60)
        for length in (1048576,) * 5 + (798720,):
            gen.bulk_out(9, length)
        stuck = gen.new_tag()
        gen.line(stuck, "S", "Bi:2:009:2", -115, 87360, "<")
        gen.t += 15_000_000  # the vision watchdog kills the process: usbfs cancels what it was waiting on
        gen.line(stuck, "C", "Bi:2:009:2", -2, 0, "")
        gen.line(irq, "C", "Ii:2:009:3", -2, 0, "")
        gen.t += 12_000_000
        gen.frames(10, 40)  # re-enumerated after the USB power cycle
        summary, dumps = replay(gen)
        self.assertEqual(len(summary["triggers"]), 1)
        self.assertTrue(summary["triggers"][0]["reason"].startswith("pending Bi:9:2 3."))
        (text,) = dumps.values()
        self.assertIn(f"Bi:9:2 tag={stuck} outstanding", text)
        self.assertIn(f"{stuck} ", text.split("### traffic for")[1].split(" C Bi:2:009:2 -2 0")[0])
        self.assertEqual(summary["state"], "armed")  # re-armed once traffic came back

    def test_lost_completion_while_traffic_flows_is_an_orphan_not_a_hang(self):
        # usbmon drops events when its reader falls behind; a URB whose completion line was lost looks outstanding
        # while every other transfer keeps completing around it.
        gen = Usbmon()
        gen.frames(9, 30)
        start = len(gen.lines)
        gen.frame(9)
        lost = next(i for i in range(start, len(gen.lines)) if " C Bi:2:009:2 " in gen.lines[i])
        del gen.lines[lost]
        gen.frames(9, 30)
        summary, dumps = replay(gen)
        self.assertEqual(summary["triggers"], [])
        self.assertEqual(dumps, {})
        self.assertEqual(summary["orphans_by_endpoint"], {"Bi:9:2": 1})

    def test_silence_after_flow_triggers_once(self):
        gen = Usbmon()
        gen.frames(9, 60)
        gen.t += 20_000_000
        gen.frames(9, 30)
        summary, dumps = replay(gen)
        self.assertEqual([t["reason"].split()[0] for t in summary["triggers"]], ["silent"])
        self.assertEqual(len(dumps), 1)

    def test_silence_with_the_coral_closed_does_not_trigger(self):
        gen = Usbmon()
        gen.frames(9, 60)
        gen.t += 20_000_000
        gen.frames(9, 30)
        with tempfile.TemporaryDirectory() as d:
            args = argparse.Namespace(replay=None, window=30.0, silent=3.0, min_rate=5.0, post=30.0,
                                      max_per_hour=4, max_mb=500.0, no_stacks=True, gdb=False, bus=None)
            tracer = coral_usb_trace.Tracer(args, Path(d), lambda: None, held=lambda: False)
            for raw in gen.lines:
                t = coral_usb_trace.parse(raw)[1] / 1e6
                tracer.tick(t)
                tracer.feed(t, raw)
            self.assertEqual(tracer.triggers, [])


if __name__ == "__main__":
    unittest.main()
