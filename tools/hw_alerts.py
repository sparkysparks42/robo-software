#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Hardware fault alerts to ntfy, run by hw-alerts.service.

Follows the journal of the robot service, the robosense daemon and the kernel, and posts every
hardware fault in RULES to ntfy: sensor read errors, stalls and bring-up failures, the video feed, the
Coral, motor driver faults, crashed child processes, a draining battery (low and critical), I2C/USB/undervoltage
kernel errors. Auto-heal
attempts (a camera or floor-sensor restart, a Coral USB power cycle) and their recoveries are posted
too, each as its own alert.

Alerts go out once per episode: the first match of a rule's key is sent at once, repeats are counted
and not sent, an episode still going after HW_ALERT_REMIND_S (default 6 h) is sent again with the
count, and one quiet for HW_ALERT_QUIET_S (default 30 min) ends -- with a "cleared" alert when it
repeated.

Settling: while the robot or robosense service is starting, stopping or restarting, and while a Coral USB
power cycle re-enumerates the bus, sensor and bus errors are expected. Those (SETTLING_KEYS) are held for
the window the trigger sets (HW_ALERT_SETTLE_S, default 120 s, after a service start/stop; 30 s after a
USB power cycle): logged here as [held], never sent, and not counted, so one still happening once the
window closes alerts as usual. Faults outside SETTLING_KEYS (a sensor disabled at startup, motor driver,
undervoltage, Coral, camera) are never held. NTFY_TOPIC (the robot's one topic, shared with the security alerts)
and the optional NTFY_TOKEN come from the environment (local/robot.env); NTFY_SERVER from
config.py. Without a topic the alerts only go to this service's own log. `hw_alerts.py --test` sends one test alert.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

ROBOT = "robot_service"
SENSE = "robosense"
KERNEL = "kernel"
SYSTEMD = "systemd"  # the user service manager's own messages about robot.service / robosense.service

FAULT = "fault"
HEALING = "healing"
RECOVERED = "recovered"
SETTLE = "settle"  # never sent: opens a settling window (see the module docstring)
TAGS = {FAULT: "warning", HEALING: "wrench", RECOVERED: "white_check_mark"}

JOURNAL_CMD = [
    "journalctl", "-f", "-n", "0", "-o", "json",
    f"SYSLOG_IDENTIFIER={ROBOT}", "+", f"SYSLOG_IDENTIFIER={SENSE}", "+", "_TRANSPORT=kernel",
    "+", "USER_UNIT=robot.service", "+", "USER_UNIT=robosense.service",
]

SERVICE_SETTLE_S = float(os.environ.get("HW_ALERT_SETTLE_S", "120"))
USB_CYCLE_SETTLE_S = 30.0

# Alert keys held during a settling window: sensor reads and resets, the I2C/USB buses, the video feed
# and robosense going quiet -- what a service restart or a USB power cycle disturbs for a few seconds.
SETTLING_KEYS = re.compile(
    r"^(?:read|stall|init|recovery|tof-stale|robosense):|^(?:i2c|usb:.*|usb-xhci|servo|imu-int|video|robosense-silent)$"
)


@dataclass(frozen=True)
class Rule:
    source: str
    pattern: re.Pattern
    key: str  # str.format()ed with the match groups, like title
    title: str
    priority: int  # ntfy: 1 min .. 5 urgent
    kind: str = FAULT
    settle_s: float = 0.0  # > 0: this event also holds SETTLING_KEYS alerts for this long


def _r(source, pattern, key, title, priority, kind=FAULT, settle_s=0.0):
    return Rule(source, re.compile(pattern), key, title, priority, kind, settle_s)


RULES = (
    # service manager: a robot or robosense service starting, stopping or being restarted
    _r(SYSTEMD, r"^(?:Starting|Started|Stopping|Stopped) (robot|robosense)\.service|^(robot|robosense)\.service: "
       r"(?:Main process exited|Scheduled restart|Failed)", "service", "service restart", 1, SETTLE,
       SERVICE_SETTLE_S),
    # robosense daemon: sensors, camera
    _r(SENSE, r"(imu|encoder|battery|distance_array|optical_flow|proximity \w+) read failed", "read:{0}",
       "{0} read failed", 3),
    _r(SENSE, r"servo (?:off|write) failed", "servo", "servo write failed", 3),
    _r(SENSE, r"proximity (\w+) stalled", "stall:{0}", "floor sensor {0} stalled, resetting it", 4, HEALING),
    _r(SENSE, r"(proximity \w+|distance_array) recovery failed", "recovery:{0}", "{0} reset failed", 4),
    _r(SENSE, r"VL53L5CX failed \d+ resets in a row", "tof-held", "distance array held in reset", 5),
    _r(SENSE, r"^(?:ERROR|WARN) (\w+)(?: \w+)?: .*(?:stream|sensor|frames|servo commands) disabled", "disabled:{0}",
       "{0} disabled at startup", 5),
    _r(SENSE, r"(\w+) init attempt \d+/\d+ failed", "init:{0}", "{0} bring-up retry", 3),
    _r(SENSE, r"optical_flow lost", "flow", "optical flow sensor lost, retrying", 4, HEALING),
    _r(SENSE, r"optical_flow back", "flow-ok", "optical flow sensor back", 2, RECOVERED),
    _r(SENSE, r"imu: no interrupt edges", "imu-int", "IMU interrupt line silent", 3),
    _r(SENSE, r"magnetometer did not start", "mag", "magnetometer did not start", 3),
    _r(SENSE, r"camera stalled", "camera-stall", "video feed stalled, restarting the camera", 4, HEALING),
    _r(SENSE, r"camera restarted after stall", "camera-ok", "camera restarted, video back", 2, RECOVERED),
    _r(SENSE, r"camera restart failed", "camera-fail", "camera restart failed", 5),
    # robot service: Coral, video feed, motors, child processes, sensor freshness
    _r(ROBOT, r"Coral .* -- power-cycling USB", "coral-cycle", "Coral hung, power-cycling USB", 4, HEALING,
       USB_CYCLE_SETTLE_S),
    _r(ROBOT, r"Coral (?:recovered|back on USB) after the (?:USB )?power cycle", "coral-ok",
       "Coral recovered after USB power cycle", 2, RECOVERED),
    _r(ROBOT, r"Coral still unusable after|Coral USB power cycle failed|no Coral on USB .* after the power cycle",
       "coral-fail", "Coral did not recover", 5),
    _r(ROBOT, r"Coral present but unusable", "coral", "Coral unusable, detectors on CPU", 4),
    _r(ROBOT, r"(\w+ \w+): Coral inference failed", "coral-infer", "Coral failed mid-run ({0}), on CPU", 4),
    _r(ROBOT, r"motor: (\w+) MAX14870 FAULT (?:already )?asserted", "motor:{0}", "{0} motor driver FAULT", 5),
    _r(ROBOT, r"motor: (\w+) MAX14870 FAULT cleared", "motor-ok:{0}", "{0} motor driver FAULT cleared", 2, RECOVERED),
    _r(ROBOT, r"child '(\w+)' (?:was killed by signal|exited with code)", "child:{0}",
       "{0} process died, restarting it", 4, HEALING),
    _r(ROBOT, r"child '(\w+)' restarted .* GIVING UP", "child-down:{0}", "{0} process DOWN, gave up restarting it", 5),
    _r(ROBOT, r"vision process: capture failed", "video", "video feed: no frames", 4),
    _r(ROBOT, r"robosense published nothing within", "robosense-silent", "robosense sensors silent", 5),
    _r(ROBOT, r"robosense (\w+) failed:", "robosense:{0}", "robosense {0} failed", 4),
    _r(ROBOT, r"power output (\w+) .*init failed", "power-output:{0}", "power output {0} failed", 4),
    _r(ROBOT, r"(\S+): battery too low to move", "battery-weak", "battery too low to move ({0} stopped)", 4),
    _r(ROBOT, r"battery alert: (low) \((\d+)%, ([\d.]+) V\)", "battery-{0}", "battery {0}: {1}% ({2} V)", 4),
    _r(ROBOT, r"battery alert: (critical) \((\d+)%, ([\d.]+) V\)", "battery-{0}", "battery {0}: {1}% ({2} V)", 5),
    _r(ROBOT, r"(\w+) distance array(?: read failed|: no frame newer)", "tof-stale:{0}", "{0} distance array stale", 3),
    # kernel: buses and power
    _r(KERNEL, r"i2c transfer timed out", "i2c", "I2C bus timeout", 3),
    _r(KERNEL, r"usb (\S+?):? .*(?:not accepting address|unable to enumerate|descriptor read.*error)", "usb:{0}",
       "USB device {0} failing", 4),
    _r(KERNEL, r"Timeout while waiting for setup device command", "usb-xhci", "USB controller timeout", 4),
    _r(KERNEL, r"over-current", "usb-overcurrent", "USB over-current", 5),
    _r(KERNEL, r"[Uu]ndervoltage detected", "undervoltage", "undervoltage", 5),
    _r(KERNEL, r"unicam.*(?:[Ee]rror|[Tt]imeout|[Ff]ail)", "csi", "camera (CSI) error", 4),
)


def source_of(entry):
    if entry.get("_TRANSPORT") == "kernel":
        return KERNEL
    return entry.get("SYSLOG_IDENTIFIER", "")


def match(source, message):
    """(rule, key, title) for the first rule matching this log line, or None."""
    for rule in RULES:
        if rule.source != source:
            continue
        m = rule.pattern.search(message)
        if m:
            groups = m.groups()
            return rule, rule.key.format(*groups), rule.title.format(*groups)
    return None


@dataclass
class Episode:
    title: str
    kind: str
    started: float
    last_seen: float
    last_sent: float
    events: int = 1
    unsent: int = 0  # repeats since the last alert sent


class Episodes:
    """One alert per fault episode, per key. The first event opens the episode and is sent; repeats are
    counted, not sent, except a reminder once remind_s has passed since the last one sent. An episode
    with no event for quiet_s ends; expire() returns the ended ones that repeated, for a "cleared" alert.
    admit() runs on the journal thread and expire() on the timer thread, hence the lock."""

    def __init__(self, quiet_s=1800.0, remind_s=21600.0, clock=time.monotonic):
        self.quiet_s = quiet_s
        self.remind_s = remind_s
        self.clock = clock
        self.open = {}
        self.lock = threading.Lock()

    def admit(self, key, title="", kind=FAULT):
        """(send, repeats_not_sent_since_the_last_alert)."""
        now = self.clock()
        with self.lock:
            ep = self.open.get(key)
            if ep is None or now - ep.last_seen >= self.quiet_s:
                self.open[key] = Episode(title, kind, started=now, last_seen=now, last_sent=now)
                return True, 0
            ep.last_seen = now
            ep.events += 1
            if now - ep.last_sent >= self.remind_s:
                ep.last_sent = now
                repeats, ep.unsent = ep.unsent, 0
                return True, repeats
            ep.unsent += 1
            return False, 0

    def expire(self):
        """End the episodes quiet for quiet_s; [(key, episode)] of the ended ones that repeated."""
        now = self.clock()
        ended = []
        with self.lock:
            for key, ep in list(self.open.items()):
                if now - ep.last_seen >= self.quiet_s:
                    del self.open[key]
                    if ep.events > 1:
                        ended.append((key, ep))
        return ended


class Settling:
    """Settling windows: hold(seconds) opens or extends one; held(key) says whether an alert for this key
    is held right now."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.until = 0.0

    def hold(self, seconds):
        self.until = max(self.until, self.clock() + float(seconds))

    def held(self, key):
        return self.clock() < self.until and SETTLING_KEYS.search(key) is not None


class Notifier:
    def __init__(self, server, topic, token=None, robot=None, opener=urllib.request.urlopen):
        self.url = f"{server.rstrip('/')}/{topic}" if server and topic else None
        self.token = token
        self.robot = robot or socket.gethostname().lower()
        self.opener = opener

    def send(self, title, body, priority, kind):
        full_title = f"{self.robot}: {title}"
        print(f"[{kind}] {full_title} -- {body}", flush=True)
        if not self.url:
            return False
        stamped = f"{time.strftime('%a %b %d %H:%M:%S')}\n{body}"  # the ntfy app shows older messages' times poorly
        req = urllib.request.Request(self.url, data=stamped.encode(), method="POST")
        req.add_header("Title", full_title)
        req.add_header("Priority", str(priority))
        req.add_header("Tags", TAGS[kind])
        if self.token:
            req.add_header("Authorization", f"Bearer {self.token}")
        try:
            with self.opener(req, timeout=10):
                pass
            return True
        except Exception as exc:  # network down, bad token, server error: keep watching
            print(f"ntfy post failed: {exc}", file=sys.stderr, flush=True)
            return False


def handle(entry, episodes, notifier, settling=None):
    """Post one journal entry if it is a hardware fault. True when an alert went out (or was logged)."""
    message = entry.get("MESSAGE")
    if not isinstance(message, str):
        return False
    hit = match(source_of(entry), message)
    if hit is None:
        return False
    rule, key, title = hit
    if settling is not None:
        if rule.settle_s > 0:
            settling.hold(rule.settle_s)
        if settling.held(key):
            print(f"[held] {notifier.robot}: {title} -- {message.strip()[:200]}", flush=True)
            return False
    if rule.kind == SETTLE:
        return False
    send, repeats = episodes.admit(key, title, rule.kind)
    if not send:
        return False
    body = message.strip()[:400]
    if repeats:
        body += f"\n(still happening: +{repeats} more since the last alert)"
    if rule.kind == HEALING:
        body += "\nAuto-heal in progress."
    notifier.send(title, body, rule.priority, rule.kind)
    return True


def send_cleared(episodes, notifier):
    """Post a "cleared" alert for each fault episode that repeated and has now been quiet. Recovery
    rules (already good news) get none."""
    for _key, ep in episodes.expire():
        if ep.kind == RECOVERED:
            continue
        minutes = (ep.last_seen - ep.started) / 60.0
        quiet_min = episodes.quiet_s / 60.0
        body = f"{ep.events} events over {minutes:.0f} min; none for {quiet_min:.0f} min."
        notifier.send(f"cleared: {ep.title}", body, 2, RECOVERED)


def _expire_forever(episodes, notifier, period_s=60.0):
    while True:
        time.sleep(period_s)
        try:
            send_cleared(episodes, notifier)
        except Exception as exc:  # keep the timer alive; the journal thread is the one that matters
            print(f"cleared-alert pass failed: {exc}", file=sys.stderr, flush=True)


def main(argv=None):
    ap = argparse.ArgumentParser(description=(__doc__ or "hw_alerts").splitlines()[0])
    ap.add_argument("--test", action="store_true", help="send one test alert and exit")
    args = ap.parse_args(argv)

    server = os.environ.get("NTFY_SERVER", "").strip()
    if not server:
        from config import NTFY_SERVER
        server = NTFY_SERVER
    topic = os.environ.get("NTFY_TOPIC", "").strip()
    notifier = Notifier(server, topic, os.environ.get("NTFY_TOKEN", "").strip() or None)
    if args.test:
        ok = notifier.send("hardware alerts test", "Hardware fault alerts reach this topic.", 3, FAULT)
        return 0 if ok else 1
    if not notifier.url:
        print("NTFY_TOPIC is not set: hardware faults are logged here only", flush=True)
    episodes = Episodes(
        quiet_s=float(os.environ.get("HW_ALERT_QUIET_S", "1800")),
        remind_s=float(os.environ.get("HW_ALERT_REMIND_S", "21600")),
    )
    settling = Settling()
    settling.hold(SERVICE_SETTLE_S)  # at boot the services start alongside this one, before it is watching
    threading.Thread(target=_expire_forever, args=(episodes, notifier), daemon=True).start()

    proc = subprocess.Popen(JOURNAL_CMD, stdout=subprocess.PIPE, text=True)
    assert proc.stdout is not None  # stdout=PIPE
    print(f"watching the journal for hardware faults ({len(RULES)} rules)", flush=True)
    for line in proc.stdout:
        try:
            entry = json.loads(line)
        except json.JSONDecodeError:
            continue
        handle(entry, episodes, notifier, settling)
    return proc.wait() or 1  # journalctl -f only ends on error; let systemd restart us


if __name__ == "__main__":
    sys.exit(main())
