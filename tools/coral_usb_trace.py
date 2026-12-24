#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Coral USB hang tracer.

Keeps the last --window seconds of usbmon text for the Coral's USB bus in RAM. When the Coral stops
answering it writes that buffer to a dump file, adds the kernel stack and wait channel of every thread of the
process holding the Coral open (the vision process), then keeps appending the bus traffic for --post
seconds: when the robot's watchdog kills vision (~15 s after the hang), usbfs cancels the URBs it was still
waiting on, and those cancellations (status -2/-108) name exactly what the host was waiting for.

Nothing is written to flash until a hang, except summary.json once a minute (a few KB).

A trigger needs the Coral's bulk traffic (>= --min-rate completions/s over the 10 s before) to have stopped
for --silent seconds. A real hang stays silent until the watchdog kills vision; a URB that only looks
outstanding because usbmon dropped its completion line has traffic flowing around it, and is counted as an
orphan instead. Interrupt endpoints wait by design and are ignored.
  pending  silent with a bulk URB to or from the Coral still outstanding (the device stopped answering)
  silent   silent with nothing outstanding (the host stopped asking) while a process still has the Coral open
           (a stopped robot.service closes it first)

The kernel's usbmon text buffer holds only ~100 events (a few tens of ms of Coral traffic), so `cat` reads it
into a 1 MB pipe at a higher priority than this script. --gdb adds a gdb backtrace of the holder; it stops
the process while gdb loads symbols, long enough for the vision watchdog to kill a healthy process.

Live (root: reads debugfs, loads usbmon if needed and unloads it on exit if it loaded it):
  sudo systemd-run --unit=coral-usb-trace -p Nice=5 -p TimeoutStopSec=30 \\
      /usr/bin/python3 ~/robot/src/robosrc/tools/coral_usb_trace.py --out DIR
  stop: sudo systemctl stop coral-usb-trace
Replay a saved usbmon text capture (testing; the usbmon timestamps are the clock, any device is the Coral):
  python3 coral_usb_trace.py --replay FILE --out DIR --no-stacks

Outputs in DIR: hang-<time>-<n>-<reason>.txt per trigger, summary.json (rates, usbmon lost events, orphans,
the longest normal bulk wait seen, triggers).
"""
import argparse
import collections
import fcntl
import json
import os
import queue
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

CORAL_IDS = {("18d1", "9302"), ("1a6e", "089a")}  # running, and bootloader before the firmware upload
USB_DEVICES = Path("/sys/bus/usb/devices")
USBMON_DIR = Path("/sys/kernel/debug/usb/usbmon")
TICK_S = 0.25
RATE_WINDOW_S = 10.0
FLOWING_S = 1.0  # a Coral bulk completion this recent means its traffic is flowing
MAX_BUFFER_LINES = 500_000  # ~100 MB of Python strings at worst; 30 s is normally far less
PIPE_BYTES = 1 << 20  # /proc/sys/fs/pipe-max-size's default


def find_coral():
    """(bus, devnum) of the Coral, or None."""
    for d in USB_DEVICES.iterdir():
        try:
            ids = ((d / "idVendor").read_text().strip(), (d / "idProduct").read_text().strip())
            if ids in CORAL_IDS:
                return int((d / "busnum").read_text()), int((d / "devnum").read_text())
        except OSError:
            continue
    return None


def parse(line):
    """usbmon 'u' text: tag ts event addr status length ... -> (tag, ts_us, event, kind, dir, bus, dev, ep, status)."""
    f = line.split()
    if len(f) < 5:
        return None
    a = f[3].split(":")
    if len(a) != 4 or len(a[0]) != 2:
        return None
    try:
        return f[0], int(f[1]), f[2], a[0][0], a[0][1], int(a[1]), int(a[2]), int(a[3]), f[4]
    except ValueError:
        return None


class Tracer:
    def __init__(self, args, out, coral_dev, held=lambda: True):
        self.a = args
        self.held = held  # callable: does any process still have the Coral open?
        self.held_cache = (None, -1e9)
        self.out = out
        self.coral_dev = coral_dev  # callable -> current Coral devnum, or None for "any device"
        self.buf = collections.deque(maxlen=MAX_BUFFER_LINES)
        self.pending = {}  # tag -> (t, addr, length)
        self.completions = collections.deque()  # times of Coral bulk completions, last RATE_WINDOW_S
        self.last_completion = None
        self.state = "armed"  # armed -> post (appending after a trigger) -> rearm (waiting for traffic)
        self.dump = None
        self.post_until = 0.0
        self.rearm_count = 0
        self.dumps_this_hour = collections.deque()
        self.lines = 0
        self.lines_minute = collections.deque()
        self.ep_counts = collections.Counter()
        self.max_normal_wait = {}  # addr -> longest completed bulk wait seen (s)
        self.orphans = collections.Counter()  # addr -> URBs dropped as outstanding while traffic flowed
        self.lost_at_start = lost_events(usbmon_stats(args.bus)) if args.bus is not None else None
        self.triggers = []
        self.started = time.strftime("%Y-%m-%d %H:%M:%S")
        self.next_summary = 0.0
        self.bytes_written = 0

    def is_coral(self, dev):
        want = self.coral_dev()
        return want is None or dev == want

    def feed(self, t, line):
        self.lines += 1
        self.lines_minute.append(t)
        self.buf.append((t, line))
        while self.buf and t - self.buf[0][0] > self.a.window:
            self.buf.popleft()
        if self.state == "post" and self.dump is not None:
            self.dump.write(f"{t:.6f} {line}\n")
        p = parse(line)
        if p is None:
            return
        tag, _ts, ev, kind, _dir, _bus, dev, ep, _status = p
        if kind != "B" or not self.is_coral(dev):
            return
        addr = f"B{_dir}:{dev}:{ep}"
        if ev == "S":
            self.pending[tag] = (t, addr)
        elif ev in ("C", "E"):
            self.ep_counts[addr] += 1
            started = self.pending.pop(tag, None)
            if started is not None and self.state == "armed":
                wait = t - started[0]
                if wait > self.max_normal_wait.get(addr, 0.0):
                    self.max_normal_wait[addr] = round(wait, 4)
            self.completions.append(t)
            self.last_completion = t
            if self.state == "rearm":
                self.rearm_count += 1
                if self.rearm_count >= 20:
                    self.state = "armed"

    def tick(self, now):
        while self.completions and now - self.completions[0] > RATE_WINDOW_S:
            self.completions.popleft()
        while self.lines_minute and now - self.lines_minute[0] > 60.0:
            self.lines_minute.popleft()
        if self.last_completion is not None and now - self.last_completion < FLOWING_S:
            # Outstanding for longer than a silence would need while traffic flows: its completion line was lost.
            stale = [tag for tag, (t0, _addr) in self.pending.items() if now - t0 > self.a.silent]
            for tag in stale:
                self.orphans[self.pending.pop(tag)[1]] += 1
        if self.state == "post" and now >= self.post_until:
            self.finish_dump(now)
        elif self.state == "armed":
            reason = self.check(now)
            if reason:
                self.trigger(now, reason)
        if now >= self.next_summary:
            self.write_summary(now)
            self.next_summary = now + 60.0

    def check(self, now):
        if self.last_completion is None or now - self.last_completion <= self.a.silent:
            return None
        before = sum(1 for t in self.completions if self.last_completion - t <= RATE_WINDOW_S)
        if before / RATE_WINDOW_S < self.a.min_rate:
            return None
        silent = now - self.last_completion
        if self.pending:
            age, addr = max((now - t0, addr) for t0, addr in self.pending.values())
            return f"pending {addr} {age:.1f}s, silent {silent:.1f}s"
        if self.still_held(now):
            return f"silent {silent:.1f}s after {before / RATE_WINDOW_S:.0f}/s"
        return None

    def still_held(self, now):
        # A stopped robot.service also goes silent, but closes the Coral first; checked at most every 5 s.
        value, at = self.held_cache
        if now - at > 5.0:
            value = self.held()
            self.held_cache = (value, now)
        return value

    def trigger(self, now, reason):
        wall = time.strftime("%Y-%m-%d %H:%M:%S")
        rec = {"wall": wall, "t": round(now, 3), "reason": reason, "dumped": False}
        self.triggers.append(rec)
        while self.dumps_this_hour and now - self.dumps_this_hour[0] > 3600:
            self.dumps_this_hour.popleft()
        if len(self.dumps_this_hour) >= self.a.max_per_hour or self.bytes_written >= self.a.max_mb * 1e6:
            rec["skipped"] = "rate or size cap"
            self.state = "rearm"
            self.rearm_count = 0
            self.pending.clear()
            return
        self.dumps_this_hour.append(now)
        name = self.out / f"hang-{time.strftime('%Y%m%d-%H%M%S')}-{len(self.triggers)}-{reason.split()[0]}.txt"
        rec["file"] = name.name
        rec["dumped"] = True
        self.dump = open(name, "w")
        d = self.dump
        d.write(f"### Coral USB trigger {wall}: {reason}\n### outstanding Coral bulk URBs at trigger:\n")
        for tag, (t0, addr) in sorted(self.pending.items(), key=lambda kv: kv[1][0]):
            d.write(f"###   {addr} tag={tag} outstanding {now - t0:.3f}s\n")
        d.write(f"### last Coral bulk completion {now - self.last_completion:.3f}s ago\n" if self.last_completion
                else "### no Coral bulk completion seen\n")
        d.write(f"### longest normal waits per endpoint: {json.dumps(self.max_normal_wait)}\n")
        d.write(f"### orphans so far: {json.dumps(dict(self.orphans))}; usbmon {self.lost_summary()}\n")
        d.write(f"### buffer: last {self.a.window:.0f}s, {len(self.buf)} lines (t = monotonic s at read)\n")
        for t, line in self.buf:
            d.write(f"{t:.6f} {line}\n")
        d.flush()
        if not self.a.no_stacks:
            d.write("### stacks\n")
            d.write(stacks(self.a.gdb))
            d.flush()
        d.write(f"### traffic for {self.a.post:.0f}s after the trigger"
                " (the watchdog kill cancels what was outstanding)\n")
        self.state = "post"
        self.post_until = now + self.a.post

    def finish_dump(self, now):
        if self.dump is not None:
            self.dump.write(f"### end {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
            self.bytes_written += self.dump.tell()
            self.dump.close()
            self.dump = None
        self.pending.clear()
        self.state = "rearm"
        self.rearm_count = 0

    def write_summary(self, now):
        s = {
            "started": self.started,
            "updated": time.strftime("%Y-%m-%d %H:%M:%S"),
            "state": self.state,
            "window_s": self.a.window,
            "buffer_lines": len(self.buf),
            "lines_total": self.lines,
            "lines_per_s_last_min": round(len(self.lines_minute) / 60.0, 1),
            "coral_bulk_completions_per_s": round(len(self.completions) / RATE_WINDOW_S, 1),
            "coral_bulk_completions_by_endpoint": dict(self.ep_counts),
            "longest_normal_wait_s": self.max_normal_wait,
            "orphans_by_endpoint": dict(self.orphans),
            "usbmon": self.lost_summary(),
            "dump_mb": round(self.bytes_written / 1e6, 2),
            "triggers": self.triggers[-50:],
        }
        tmp = self.out / "summary.json.tmp"
        tmp.write_text(json.dumps(s, indent=1))
        tmp.replace(self.out / "summary.json")

    def lost_summary(self):
        if self.a.bus is None:
            return None
        stats = usbmon_stats(self.a.bus)
        lost = lost_events(stats)
        if lost is None or self.lost_at_start is None:
            return stats
        return f"{stats} (lost since start {lost - self.lost_at_start})"


def usbmon_stats(bus):
    try:
        return (USBMON_DIR / f"{bus}s").read_text().strip()  # "nreaders N events N text_lost N"
    except OSError:
        return None


def lost_events(stats):
    fields = (stats or "").split()
    try:
        return int(fields[fields.index("text_lost") + 1])
    except (ValueError, IndexError):
        return None


def coral_holders():
    c = find_coral()
    if c is None:
        return [], None
    node = f"/dev/bus/usb/{c[0]:03d}/{c[1]:03d}"
    pids = []
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            if any(os.readlink(f"/proc/{pid}/fd/{fd}") == node for fd in os.listdir(f"/proc/{pid}/fd")):
                pids.append(int(pid))
        except OSError:
            continue
    return pids, node


def stacks(gdb):
    """Kernel stack and wait channel of every thread holding the Coral, read without stopping it; gdb on request."""
    pids, node = coral_holders()
    out = [f"# Coral node {node}, held by {pids}\n"]
    for pid in pids:
        for tid in sorted(os.listdir(f"/proc/{pid}/task"), key=int):
            base = f"/proc/{pid}/task/{tid}"
            try:
                comm = Path(base, "comm").read_text().strip()
                wchan = Path(base, "wchan").read_text().strip()
                kstack = Path(base, "stack").read_text()
            except OSError as exc:
                comm, wchan, kstack = "?", "?", f"({exc})\n"
            out.append(f"## pid {pid} tid {tid} {comm} wchan={wchan}\n{kstack}")
        if not gdb:
            continue
        try:
            r = subprocess.run(["gdb", "-p", str(pid), "-batch", "-nx", "-ex", "set pagination off",
                                "-ex", "thread apply all bt 40"], capture_output=True, text=True, timeout=30)
            out.append(f"## gdb pid {pid}\n{r.stdout}{r.stderr[-2000:]}")
        except (OSError, subprocess.TimeoutExpired) as exc:
            out.append(f"## gdb pid {pid} failed: {exc}\n")
    return "".join(out)


def run_live(args, out):
    coral = find_coral()
    if coral is None:
        sys.exit("no Coral on USB")
    args.bus = coral[0]
    loaded = False
    if not USBMON_DIR.exists():
        subprocess.run(["modprobe", "usbmon"], check=True)
        loaded = True
    state = {"dev": coral[1], "checked": 0.0}

    def coral_dev():
        now = time.monotonic()
        if now - state["checked"] > 1.0:
            c = find_coral()
            state["checked"] = now
            if c is not None:
                state["dev"] = c[1]
        return state["dev"]

    tr = Tracer(args, out, coral_dev, held=lambda: bool(coral_holders()[0]))
    q = queue.SimpleQueue()
    # usbmon's text reader returns one event per read() and holds only ~100: cat drains it into a 1 MB pipe,
    # 10 nice levels above this script, so a pause here never overflows the kernel buffer.
    cat = subprocess.Popen(["nice", "-n", "-10", "cat", str(USBMON_DIR / f"{args.bus}u")], stdout=subprocess.PIPE)
    assert cat.stdout is not None
    cat_fd = cat.stdout.fileno()
    fcntl.fcntl(cat_fd, fcntl.F_SETPIPE_SZ, PIPE_BYTES)

    def reader():
        fd = cat_fd
        rest = b""
        while True:
            chunk = os.read(fd, 1 << 18)
            if not chunk:
                q.put(None)
                return
            t = time.monotonic()
            lines = (rest + chunk).split(b"\n")
            rest = lines.pop()
            q.put((t, lines))

    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))  # systemctl stop: run the cleanup below
    threading.Thread(target=reader, daemon=True).start()
    print(f"coral_usb_trace: bus {args.bus} Coral dev {coral[1]}, window {args.window}s, out {out}", flush=True)
    try:
        while True:
            deadline = time.monotonic() + TICK_S
            while True:
                try:
                    item = q.get(timeout=max(0.0, deadline - time.monotonic()))
                except queue.Empty:
                    break
                if item is None:
                    sys.exit("usbmon reader ended")
                t, lines = item
                for raw in lines:
                    tr.feed(t, raw.decode("ascii", "replace"))
            tr.tick(time.monotonic())
    except KeyboardInterrupt:
        pass
    finally:
        if tr.state == "post":
            tr.finish_dump(time.monotonic())
        tr.write_summary(time.monotonic())
        cat.terminate()
        cat.wait(timeout=5)
        if loaded:
            subprocess.run(["modprobe", "-r", "usbmon"])


def run_replay(args, out):
    args.bus = None
    tr = Tracer(args, out, lambda: None)
    t = None
    with open(args.replay) as f:
        for line in f:
            line = line.rstrip("\n")
            p = parse(line)
            if p is None:
                continue
            nt = p[1] / 1e6
            if t is not None:
                step = t + TICK_S
                while step < nt:  # the ticks live mode would have run between these two lines
                    tr.tick(step)
                    step += TICK_S
            t = nt
            tr.feed(t, line)
            tr.tick(t)
    # The file ending is not the Coral going silent: only let an open dump finish its post window.
    step = (t or 0.0) + TICK_S
    while tr.state == "post":
        tr.tick(step)
        step += TICK_S
    tr.write_summary(step)


def main():
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n")[0])
    ap.add_argument("--out", required=True, help="output directory (created)")
    ap.add_argument("--window", type=float, default=30.0, help="seconds of traffic kept in RAM (default 30)")
    ap.add_argument("--silent", type=float, default=3.0, help="no bulk completion this long after flow triggers (s)")
    ap.add_argument("--min-rate", type=float, default=5.0, help="completions/s that count as flowing")
    ap.add_argument("--post", type=float, default=30.0, help="seconds of traffic appended after a trigger")
    ap.add_argument("--max-per-hour", type=int, default=4)
    ap.add_argument("--max-mb", type=float, default=500.0, help="stop dumping after this many MB")
    ap.add_argument("--no-stacks", action="store_true", help="skip the kernel stacks")
    ap.add_argument("--gdb", action="store_true",
                    help="add a gdb backtrace of the holder (stops it while gdb loads symbols; see above)")
    ap.add_argument("--replay", help="usbmon text file to replay instead of the live bus")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    if args.replay:
        run_replay(args, out)
    else:
        run_live(args, out)


if __name__ == "__main__":
    main()
