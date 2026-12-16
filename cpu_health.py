# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Read CPU temperature and throttling state on a Raspberry Pi.

Dependency-free and importable on a dev box (same discipline as ``gc_probe.py`` /
``drivers/tilt.py``): a diagnostic must never be the reason something fails to start.

``vcgencmd get_throttled`` returns a bitmask (see Raspberry Pi firmware docs):
  bit 0  under-voltage detected (now)
  bit 1  arm frequency capped (now)
  bit 2  currently throttled (now)
  bit 3  soft temperature limit active (now, Pi4+ only)
  bit 16 under-voltage has occurred since boot
  bit 17 arm frequency capping has occurred since boot
  bit 18 throttling has occurred since boot
  bit 19 soft temperature limit has occurred since boot
"""

from __future__ import annotations

import subprocess
from typing import Dict, Optional

THERMAL_ZONE_PATH = "/sys/class/thermal/thermal_zone0/temp"

_THROTTLED_BITS = {
    "under_voltage_now": 0,
    "freq_capped_now": 1,
    "throttled_now": 2,
    "temp_limit_now": 3,
    "under_voltage_occurred": 16,
    "freq_capped_occurred": 17,
    "throttled_occurred": 18,
    "temp_limit_occurred": 19,
}


def read_cpu_temp_c() -> Optional[float]:
    try:
        with open(THERMAL_ZONE_PATH, "r", encoding="utf-8") as fh:
            millidegrees = int(fh.read().strip())
        return millidegrees / 1000.0
    except (OSError, ValueError):
        return None


def read_throttled_raw() -> Optional[int]:
    try:
        out = subprocess.run(
            ["vcgencmd", "get_throttled"],
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        ).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return None
    # Expected form: "throttled=0x50000"
    if "=" not in out:
        return None
    try:
        return int(out.split("=", 1)[1], 16)
    except ValueError:
        return None


def decode_throttled(raw: Optional[int]) -> Dict[str, bool]:
    if raw is None:
        return {name: False for name in _THROTTLED_BITS}
    return {name: bool(raw & (1 << bit)) for name, bit in _THROTTLED_BITS.items()}


def get_cpu_status() -> Dict[str, object]:
    """One-shot snapshot: temp_c (None if unreadable), throttled_raw, and its decoded bits."""
    raw = read_throttled_raw()
    status: Dict[str, object] = {
        "temp_c": read_cpu_temp_c(),
        "throttled_raw": raw,
    }
    status.update(decode_throttled(raw))
    return status


def format_cpu_status(status: Optional[Dict[str, object]]) -> str:
    if not status:
        return ""
    temp_c = status.get("temp_c")
    temp_str = "?" if temp_c is None else "%.1f" % temp_c
    return "cpu(temp=%sC uv=%d cap=%d throttle=%d templim=%d)" % (
        temp_str,
        1 if status.get("under_voltage_now") else 0,
        1 if status.get("freq_capped_now") else 0,
        1 if status.get("throttled_now") else 0,
        1 if status.get("temp_limit_now") else 0,
    )
