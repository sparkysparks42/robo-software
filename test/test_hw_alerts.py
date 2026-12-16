# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""tools/hw_alerts.py: which log lines are hardware faults, throttling, and what goes to ntfy."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))

import hw_alerts  # noqa: E402
from hw_alerts import (  # noqa: E402
    FAULT,
    HEALING,
    KERNEL,
    RECOVERED,
    ROBOT,
    SENSE,
    SYSTEMD,
    Episodes,
    Notifier,
    Settling,
    handle,
    match,
    send_cleared,
)

# (source, real log line, expected key, expected kind)
FAULT_LINES = [
    (SENSE, "WARN imu read failed: Input/output error (errors=21)", "read:imu", FAULT),
    (SENSE, "WARN encoder read failed: Connection timed out (errors=1)", "read:encoder", FAULT),
    (SENSE, "WARN distance_array read failed: Input/output error (errors=2)", "read:distance_array", FAULT),
    (SENSE, "WARN proximity left read failed: Input/output error (errors=1)", "read:proximity left", FAULT),
    (SENSE, "WARN proximity right stalled: no new measurement for 1.2 s; resetting (stalls=3)",
     "stall:right", HEALING),
    (SENSE, "ERROR battery: no INA226 at 0x40 (No such device); stream disabled", "disabled:battery", FAULT),
    (SENSE, "ERROR proximity left: VL53L4CD did not come up (timeout); sensor disabled", "disabled:proximity", FAULT),
    (SENSE, "ERROR optical_flow: no PMW3901 on /dev/spidev0.0 (product id 0x00, expected 0x49: not wired, "
            "unpowered or wrong CS); stream disabled, retrying every 30 s", "disabled:optical_flow", FAULT),
    (SENSE, "WARN optical_flow read failed: no answer (burst all zeros or all ones) (errors=1)", "read:optical_flow",
     FAULT),
    (SENSE, "WARN optical_flow lost: stopped answering for 5 reads; no flow data until it answers, retrying every "
            "30 s", "flow", HEALING),
    (SENSE, "INFO optical_flow back: PMW3901 on /dev/spidev0.0 answering again (recoveries=1)", "flow-ok", RECOVERED),
    (SENSE, "WARN camera stalled: no frame for 2.0 s; restarting libcamera ov9281 (stalls=1)",
     "camera-stall", HEALING),
    (SENSE, "INFO camera restarted after stall (stalls=1)", "camera-ok", RECOVERED),
    (SENSE, "ERROR camera restart failed: camera start failed (failures=1); retrying in 2.0 s", "camera-fail", FAULT),
    (ROBOT, "[WARNING][vision/edgetpu] person detector: Coral present but unusable "
            "(Failed to load delegate from libedgetpu.so.1) -- not using it", "coral", FAULT),
    (ROBOT, "[WARNING][vision/edgetpu] person detector: Coral is unusable (Failed to load delegate) -- "
            "power-cycling USB hub 1-1 (every USB device drops for ~3s)", "coral-cycle", HEALING),
    (ROBOT, "[WARNING][vision/edgetpu] person detector: Coral recovered after the USB power cycle", "coral-ok",
     RECOVERED),
    (ROBOT, "[ERROR][vision/edgetpu] person detector: Coral still unusable after the USB power cycle (x)",
     "coral-fail", FAULT),
    (ROBOT, "[ERROR][vision/persondetect] person detector: Coral inference failed -- switching to CPU",
     "coral-infer", FAULT),
    (ROBOT, "[ERROR][procs/supervisor] child 'vision' restarted 5 times in 300s -- GIVING UP. That subsystem "
            "is now DOWN.", "child-down:vision", FAULT),
    (ROBOT, "[ERROR][vision/vision_proc] vision process: capture failed", "video", FAULT),
    (ROBOT, "[WARNING][procs/supervisor] child 'vision' was killed by signal 9", "child:vision", HEALING),
    (ROBOT, "[ERROR][drivers/max14870_motor] motor: left MAX14870 FAULT asserted (GPIO5 low) -- over-current",
     "motor:left", FAULT),
    (ROBOT, "[WARNING][support] battery alert: low (20%, 11.70 V)", "battery-low", FAULT),
    (ROBOT, "[WARNING][support] battery alert: critical (5%, 11.20 V)", "battery-critical", FAULT),
    (ROBOT, "[WARNING][support] explore: battery too low to move (9%, at/below 20%), not stuck", "battery-weak",
     FAULT),
    (KERNEL, "i2c-bcm2835 fe804000.i2c: i2c transfer timed out", "i2c", FAULT),
    (KERNEL, "usb 2-2: device not accepting address 3, error -62", "usb:2-2", FAULT),
    (KERNEL, "usb usb2-port2: unable to enumerate USB device", "usb:usb2-port2", FAULT),
    (KERNEL, "usb 1-1: device descriptor read/64, error -71", "usb:1-1", FAULT),
    (KERNEL, "xhci_hcd 0000:01:00.0: Timeout while waiting for setup device command", "usb-xhci", FAULT),
]

QUIET_LINES = [
    (SENSE, "INFO servo channel 0 off"),
    (SENSE, "WARN imu tip: level -> tilted (tilt 14.0 deg, held 0.5 s)"),
    (ROBOT, "[TELEMETRY][sensors] sensors imu(age=0.004 gz=57 err=0) batt(v=13.87 pct=99)"),
    (ROBOT, "[INFO][vision/edgetpu] person detector (yolox): backend=coral (Coral detected) init=8819ms"),
    (ROBOT, "[WARNING][vision/edgetpu] face detector: Coral is unusable (x); last USB power cycle 12s ago, "
            "not cycling again yet"),
    (KERNEL, "usb 2-2: LPM exit latency is zeroed, disabling LPM."),
    (KERNEL, "usb 2-2: New USB device found, idVendor=18d1, idProduct=9302, bcdDevice= 1.00"),
    # The same fault text from a different source is not this source's rule.
    (ROBOT, "WARN imu read failed: Input/output error (errors=21)"),
]


class MatchTest(unittest.TestCase):
    def test_fault_lines(self):
        for source, line, key, kind in FAULT_LINES:
            with self.subTest(line=line):
                hit = match(source, line)
                self.assertIsNotNone(hit)
                rule, got_key, _title = hit
                self.assertEqual(got_key, key)
                self.assertEqual(rule.kind, kind)

    def test_quiet_lines(self):
        for source, line in QUIET_LINES:
            with self.subTest(line=line):
                self.assertIsNone(match(source, line))

    def test_kernel_entries_are_kernel_source(self):
        self.assertEqual(hw_alerts.source_of({"_TRANSPORT": "kernel", "SYSLOG_IDENTIFIER": "kernel"}), KERNEL)
        self.assertEqual(hw_alerts.source_of({"_TRANSPORT": "syslog", "SYSLOG_IDENTIFIER": ROBOT}), ROBOT)


class EpisodesTest(unittest.TestCase):
    def setUp(self):
        self.now = [0.0]
        self.e = Episodes(quiet_s=1800, remind_s=21600, clock=lambda: self.now[0])

    def tick(self, seconds):
        self.now[0] += seconds

    def test_one_alert_per_episode_however_long_it_repeats(self):
        self.assertEqual(self.e.admit("video"), (True, 0))
        for _ in range(120):  # every minute for two hours
            self.tick(60)
            self.assertEqual(self.e.admit("video"), (False, 0))
        self.assertEqual(self.e.admit("coral"), (True, 0))  # keys are independent

    def test_reminder_after_remind_s_carries_the_count(self):
        self.e.admit("video")
        for _ in range(359):
            self.tick(60)
            self.assertEqual(self.e.admit("video"), (False, 0))
        self.tick(60)
        self.assertEqual(self.e.admit("video"), (True, 359))
        self.tick(60)
        self.assertEqual(self.e.admit("video"), (False, 0))

    def test_quiet_for_quiet_s_starts_a_new_episode(self):
        self.e.admit("i2c")
        self.tick(1799)
        self.assertEqual(self.e.admit("i2c"), (False, 0))
        self.tick(1800)
        self.assertEqual(self.e.admit("i2c"), (True, 0))

    def test_expire_returns_only_ended_episodes_that_repeated(self):
        self.e.admit("once", "one-off", FAULT)
        self.e.admit("video", "video feed: no frames", FAULT)
        self.tick(60)
        self.e.admit("video", "video feed: no frames", FAULT)
        self.assertEqual(self.e.expire(), [])
        self.tick(1800)
        ended = self.e.expire()
        self.assertEqual([k for k, _ in ended], ["video"])
        self.assertEqual(ended[0][1].events, 2)
        self.assertEqual(self.e.open, {})


class FakeOpener:
    def __init__(self):
        self.requests = []

    def __call__(self, req, timeout):
        self.requests.append(req)
        return self

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False


class NotifyTest(unittest.TestCase):
    def test_posts_title_priority_tags_and_token(self):
        opener = FakeOpener()
        n = Notifier("https://ntfy.example/", "topic1", "tok", robot="robot1", opener=opener)
        entry = {"_TRANSPORT": "syslog", "SYSLOG_IDENTIFIER": SENSE,
                 "MESSAGE": "WARN camera stalled: no frame for 2.0 s; restarting libcamera ov9281 (stalls=1)"}
        self.assertTrue(handle(entry, Episodes(), n))
        (req,) = opener.requests
        self.assertEqual(req.full_url, "https://ntfy.example/topic1")
        self.assertEqual(req.get_header("Title"), "robot1: video feed stalled, restarting the camera")
        self.assertEqual(req.get_header("Priority"), "4")
        self.assertEqual(req.get_header("Tags"), "wrench")
        self.assertEqual(req.get_header("Authorization"), "Bearer tok")
        self.assertIn("Auto-heal in progress.", req.data.decode())

    def test_without_topic_only_logs(self):
        opener = FakeOpener()
        n = Notifier("https://ntfy.example/", "", robot="robot1", opener=opener)
        entry = {"_TRANSPORT": "kernel", "MESSAGE": "i2c-bcm2835 fe804000.i2c: i2c transfer timed out"}
        self.assertTrue(handle(entry, Episodes(), n))
        self.assertEqual(opener.requests, [])

    def test_non_fault_and_binary_messages_are_ignored(self):
        opener = FakeOpener()
        n = Notifier("https://ntfy.example/", "topic1", robot="robot1", opener=opener)
        self.assertFalse(handle({"SYSLOG_IDENTIFIER": SENSE, "MESSAGE": "INFO servo channel 0 off"}, Episodes(), n))
        self.assertFalse(handle({"SYSLOG_IDENTIFIER": SENSE, "MESSAGE": [1, 2, 3]}, Episodes(), n))
        self.assertEqual(opener.requests, [])

    def test_cleared_alert_for_a_repeated_fault_episode_only(self):
        opener = FakeOpener()
        n = Notifier("https://ntfy.example/", "topic1", robot="robot1", opener=opener)
        now = [0.0]
        e = Episodes(quiet_s=1800, clock=lambda: now[0])
        video = {"SYSLOG_IDENTIFIER": ROBOT, "MESSAGE": "[ERROR][vision/vision_proc] vision process: capture failed"}
        self.assertTrue(handle(video, e, n))
        for _ in range(10):
            now[0] += 2
            self.assertFalse(handle(video, e, n))
        now[0] += 1800
        send_cleared(e, n)
        titles = [r.get_header("Title") for r in opener.requests]
        self.assertEqual(titles, ["robot1: video feed: no frames", "robot1: cleared: video feed: no frames"])
        self.assertEqual(opener.requests[1].get_header("Tags"), "white_check_mark")
        send_cleared(e, n)
        self.assertEqual(len(opener.requests), 2)


class SettlingTest(unittest.TestCase):
    def setUp(self):
        self.now = [0.0]
        self.opener = FakeOpener()
        self.n = Notifier("https://ntfy.example/", "topic1", robot="robot1", opener=self.opener)
        self.e = Episodes(clock=lambda: self.now[0])
        self.s = Settling(clock=lambda: self.now[0])

    def feed(self, source, message):
        entry = {"_TRANSPORT": "kernel"} if source == KERNEL else {"SYSLOG_IDENTIFIER": source}
        entry["MESSAGE"] = message
        return handle(entry, self.e, self.n, self.s)

    def titles(self):
        return [r.get_header("Title") for r in self.opener.requests]

    def test_service_restart_holds_sensor_errors_and_is_not_sent(self):
        self.assertFalse(self.feed(SYSTEMD, "Started robot.service - robot python service."))
        self.assertFalse(self.feed(SENSE, "WARN imu read failed: Input/output error (errors=1)"))
        self.assertFalse(self.feed(KERNEL, "i2c-bcm2835 fe804000.i2c: i2c transfer timed out"))
        self.assertEqual(self.opener.requests, [])

    def test_held_fault_alerts_once_the_window_closes(self):
        self.feed(SYSTEMD, "Stopping robosense.service - robosense native sensor daemon...")
        self.feed(SENSE, "WARN imu read failed: Input/output error (errors=1)")
        self.now[0] += 121
        self.assertTrue(self.feed(SENSE, "WARN imu read failed: Input/output error (errors=2)"))
        self.assertEqual(self.titles(), ["robot1: imu read failed"])

    def test_usb_power_cycle_holds_the_bus_errors_it_causes(self):
        self.assertTrue(self.feed(ROBOT, "[WARNING][vision/edgetpu] person detector: Coral is unusable (x) -- "
                                         "power-cycling USB hub 1-1 (every USB device drops for ~3s)"))
        self.now[0] += 6
        self.assertFalse(self.feed(KERNEL, "usb 1-1.3: device descriptor read/64, error -32"))
        self.assertFalse(self.feed(SENSE, "WARN encoder read failed: Connection timed out (errors=1)"))
        self.now[0] += 25
        self.assertTrue(self.feed(SENSE, "WARN encoder read failed: Connection timed out (errors=2)"))
        self.assertEqual(self.titles(), ["robot1: Coral hung, power-cycling USB", "robot1: encoder read failed"])

    def test_real_faults_are_never_held(self):
        self.feed(SYSTEMD, "Started robosense.service - robosense native sensor daemon.")
        self.assertTrue(self.feed(SENSE, "ERROR proximity left: VL53L4CD did not come up (timeout); sensor disabled"))
        self.assertTrue(self.feed(ROBOT, "[ERROR][drivers/max14870_motor] motor: left MAX14870 FAULT asserted"))
        self.assertEqual(len(self.opener.requests), 2)


if __name__ == "__main__":
    unittest.main()
