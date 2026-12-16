# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Read system RAM utilization on Linux.

Dependency-free and importable on a dev box (same discipline as ``cpu_health.py`` /
``gc_probe.py`` / ``drivers/tilt.py``): a diagnostic must never be the reason something fails to
start.

Reads ``/proc/meminfo`` directly rather than shelling out -- it's already in kB per line, no
subprocess needed. ``MemAvailable`` (not ``MemFree``) is the number that actually answers "how much
RAM can a new process get before swapping/OOM" -- it accounts for reclaimable cache/buffers that
``MemFree`` alone would count as unavailable and make utilization look far worse than it is.
"""

from __future__ import annotations

from typing import Dict, Optional

MEMINFO_PATH = "/proc/meminfo"


def read_meminfo_kb() -> Optional[Dict[str, int]]:
    try:
        values: Dict[str, int] = {}
        with open(MEMINFO_PATH, "r", encoding="utf-8") as fh:
            for line in fh:
                key, _, rest = line.partition(":")
                rest = rest.strip()
                if not rest:
                    continue
                parts = rest.split()
                try:
                    values[key.strip()] = int(parts[0])
                except (ValueError, IndexError):
                    continue
        return values or None
    except OSError:
        return None


def get_mem_status() -> Dict[str, object]:
    """One-shot snapshot: total/available/free/used in MB plus used_percent, all None-safe."""
    meminfo = read_meminfo_kb()
    if meminfo is None or "MemTotal" not in meminfo:
        return {
            "total_mb": None,
            "available_mb": None,
            "free_mb": None,
            "used_mb": None,
            "used_percent": None,
        }
    total_kb = meminfo.get("MemTotal", 0)
    free_kb = meminfo.get("MemFree", 0)
    # MemAvailable is present on any kernel >= 3.14; fall back to MemFree if somehow absent.
    available_kb = meminfo.get("MemAvailable", free_kb)
    used_kb = max(0, total_kb - available_kb)
    used_percent = (used_kb / total_kb * 100.0) if total_kb > 0 else None
    return {
        "total_mb": total_kb / 1024.0,
        "available_mb": available_kb / 1024.0,
        "free_mb": free_kb / 1024.0,
        "used_mb": used_kb / 1024.0,
        "used_percent": used_percent,
    }


def format_mem_status(status: Optional[Dict[str, object]]) -> str:
    if not status:
        return ""
    used_percent = status.get("used_percent")
    used_str = "?" if used_percent is None else "%.1f" % used_percent
    return "mem(used=%s%% avail=%sMB total=%sMB)" % (
        used_str,
        "?" if status.get("available_mb") is None else "%.0f" % status["available_mb"],
        "?" if status.get("total_mb") is None else "%.0f" % status["total_mb"],
    )
