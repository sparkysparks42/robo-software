# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Hardware-free cooperative waits for operator cancellation."""

from time import sleep
from typing import Callable


def wait_cancelled(seconds: float, cancelled: Callable[[], bool], sleep_fn=sleep) -> bool:
    """Wait in at most 50 ms slices; return True as soon as cancellation is observed."""
    remaining = max(0.0, seconds)
    while remaining > 0:
        if cancelled():
            return True
        step = min(remaining, 0.05)
        sleep_fn(step)
        remaining -= step
    return cancelled()
