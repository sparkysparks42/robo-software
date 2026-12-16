#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Summarise `[TELEMETRY][sensors] i2c ...` journal lines into an A/B-comparable table.

This is the instrument for the process-isolation migration (AGENTS.md "TOP PRIORITY"). Each journal
line is one measurement window; this groups the windows by whether the robot was DRIVING and reports
the numbers the migration is judged on.

Read it with the same discipline the telemetry section of AGENTS.md asks for: the number that
matters is the WORST GAP UNDER MOTION, not the idle mean. Odometry, spin termination and
scan-matching all depend on the tail, and Documentation/plan-archive/SLAM_PLAN.md notes that a gap past
max_abs_dt_sec (0.2 s) silently discards rotation.

Usage:
    ssh user@robot-hostname 'journalctl --user -u robot.service --since "-10 min" --no-pager' \
        | python3 tools/sampling_report.py --label baseline

    # or compare two captures
    python3 tools/sampling_report.py --label after --compare baseline.json
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from typing import Dict, List, Optional

# imu(hz=98.2 mean=10.2 p95=13.0 max=20.5 late=1 rd=1.9/11.3 wt=0.4/9.8)
_STREAM_RE = re.compile(r"\b(imu|enc|prox|tof)\(([^)]*)\)")
_FIELD_RE = re.compile(r"(\w+)=([-\d.]+)")
_STATE_RE = re.compile(r"\bi2c state=(\d+) drive=(\d+) load=([\d.]+)")

STREAMS = ("imu", "enc", "prox", "tof")


def parse_line(line: str) -> Optional[dict]:
    head = _STATE_RE.search(line)
    if head is None:
        return None
    window = {
        "state": int(head.group(1)),
        "drive": int(head.group(2)),
        "load": float(head.group(3)),
        "streams": {},
    }
    for name, body in _STREAM_RE.findall(line):
        if name not in STREAMS:
            continue
        fields = {k: float(v) for k, v in _FIELD_RE.findall(body)}
        window["streams"][name] = fields
    return window if window["streams"] else None


def summarise(windows: List[dict]) -> dict:
    """Aggregate windows into per-stream stats.

    `max` is aggregated as a MAX of per-window maxima -- a tail is not something you average. `hz`
    and `p95` are averaged across windows, which is fair because the windows are equal length.
    """
    out: Dict[str, dict] = {}
    for stream in STREAMS:
        rows = [w["streams"][stream] for w in windows if stream in w["streams"]]
        if not rows:
            continue
        n = len(rows)
        out[stream] = {
            "windows": n,
            "hz": sum(r.get("hz", 0.0) for r in rows) / n,
            "mean_dt": sum(r.get("mean", 0.0) for r in rows) / n,
            "p95_dt": sum(r.get("p95", 0.0) for r in rows) / n,
            "worst_dt": max(r.get("max", 0.0) for r in rows),
            "late": sum(r.get("late", 0.0) for r in rows),
        }
    return out


def _fmt_table(title: str, stats: dict, windows: int, load: float) -> str:
    lines = [
        "",
        "{}  ({} windows, mean load {:.2f})".format(title, windows, load),
        "  {:<6} {:>7} {:>9} {:>9} {:>10} {:>6}".format("stream", "hz", "mean ms", "p95 ms", "WORST ms", "late"),
    ]
    if not stats:
        lines.append("  (no windows)")
        return "\n".join(lines)
    for stream in STREAMS:
        s = stats.get(stream)
        if s is None:
            continue
        lines.append(
            "  {:<6} {:>7.1f} {:>9.1f} {:>9.1f} {:>10.1f} {:>6.0f}".format(
                stream, s["hz"], s["mean_dt"], s["p95_dt"], s["worst_dt"], s["late"]
            )
        )
    return "\n".join(lines)


def _fmt_compare(title: str, before: dict, after: dict) -> str:
    lines = [
        "",
        "{} -- worst gap, before -> after".format(title),
        "  {:<6} {:>10} {:>10} {:>10}".format("stream", "before", "after", "change"),
    ]
    for stream in STREAMS:
        b, a = before.get(stream), after.get(stream)
        if b is None or a is None:
            continue
        bw, aw = b["worst_dt"], a["worst_dt"]
        delta = "n/a" if bw <= 0 else "{:+.0f}%".format((aw - bw) / bw * 100.0)
        lines.append("  {:<6} {:>9.1f}ms {:>9.1f}ms {:>10}".format(stream, bw, aw, delta))
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--label", default="capture", help="name for this capture")
    ap.add_argument("--save", help="write the summary to this JSON file")
    ap.add_argument("--compare", help="read a previously saved JSON and show before/after")
    args = ap.parse_args()

    windows = [w for w in (parse_line(ln) for ln in sys.stdin) if w is not None]
    if not windows:
        print("no [TELEMETRY][sensors] i2c windows found on stdin", file=sys.stderr)
        return 1

    idle = [w for w in windows if w["drive"] == 0]
    driving = [w for w in windows if w["drive"] == 1]

    result = {
        "label": args.label,
        "idle": summarise(idle),
        "driving": summarise(driving),
        "idle_windows": len(idle),
        "driving_windows": len(driving),
        "idle_load": (sum(w["load"] for w in idle) / len(idle)) if idle else 0.0,
        "driving_load": (sum(w["load"] for w in driving) / len(driving)) if driving else 0.0,
    }

    print("=" * 62)
    print("sampling report: {}".format(args.label))
    print("=" * 62)
    print(_fmt_table("IDLE", result["idle"], len(idle), result["idle_load"]))
    print(_fmt_table("DRIVING", result["driving"], len(driving), result["driving_load"]))

    if args.compare:
        with open(args.compare) as fh:
            prev = json.load(fh)
        print("")
        print("-" * 62)
        print("vs {}".format(prev.get("label", args.compare)))
        print("-" * 62)
        print(_fmt_compare("IDLE", prev.get("idle", {}), result["idle"]))
        print(_fmt_compare("DRIVING", prev.get("driving", {}), result["driving"]))

    if args.save:
        with open(args.save, "w") as fh:
            json.dump(result, fh, indent=2)
        print("\nsaved -> {}".format(args.save))
    print("")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
