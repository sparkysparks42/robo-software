# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Fresh-frame wait shared by the mapping sweep and the escape sector scan."""

from math import isfinite
from time import monotonic, sleep
from typing import Callable, Optional

from robot_logging import get_logger

logger = get_logger("drivers/sensor_freshness")


def fresh_distance_array(sensor_hub, timeout_sec: float = 1.2, *, label: str = "sweep",
                         cancelled: Optional[Callable[[], bool]] = None):
    """Return an 8x8 frame timestamped after this call, or None on timeout, read failure or cancel.

    The hub caches the last frame, so reading right after a pan would score the old direction.
    The frame's own `ts` decides: a separate age query can describe a newer publication than the
    frame it certifies. On timeout the cached frame is NOT returned -- when the 8x8 stops
    publishing (reset, firmware reload) it can be minutes old. `ts` is when the read completed,
    not when every zone was exposed.
    """
    if sensor_hub is None:
        return None
    started = monotonic()
    deadline = started + max(0.1, float(timeout_sec))
    while monotonic() < deadline:
        if cancelled is not None and cancelled():
            return None
        try:
            frame = sensor_hub.refresh_distance_array_now()
        except Exception as err:
            logger.error("%s distance array read failed: %s", label, err)
            return None
        now = monotonic()
        try:
            ts = float(frame["ts"]) if frame is not None else float("nan")
        except (KeyError, TypeError, ValueError):
            ts = float("nan")
        if now < deadline and isfinite(ts) and started <= ts <= now:
            return frame
        sleep(min(0.05, max(0.0, deadline - now)))
    logger.warning("%s distance array: no frame newer than %.1fs ago; skipping it", label, timeout_sec)
    return None
