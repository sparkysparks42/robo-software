# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Python access to the robosense daemon.

Data: `latest(stream)` / `since(stream, cursor)` read the daemon's shared-memory streams (no
syscall, no daemon round trip); `FrameReader` / `RingCamera` read its camera frame ring. Commands:
`Client` talks to its Unix socket.

A stream that is missing (daemon not running yet) reads as None; readers reopen it at most once a
second, so a daemon restart with a new schema is picked up without restarting the caller.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Optional

from ._native import SCHEMA_VERSION, FrameReader, StreamReader, monotonic
from .camera import FrameTimeout, RingCamera
from .client import Client, CommandError, ServoHat, default_socket_path

__all__ = [
    "SCHEMA_VERSION",
    "Client",
    "ServoHat",
    "CommandError",
    "FrameReader",
    "FrameTimeout",
    "RingCamera",
    "StreamReader",
    "default_socket_path",
    "latest",
    "monotonic",
    "reader",
    "since",
]

_REOPEN_EVERY_SEC = 1.0
_STALE_HEARTBEAT_SEC = 2.0

_lock = threading.Lock()
_readers: dict[tuple[str, str], StreamReader] = {}
_last_try: dict[tuple[str, str], float] = {}


def reader(stream: str, prefix: str = "robosense") -> Optional[StreamReader]:
    """The cached reader for `stream`, or None when the region cannot be mapped right now."""
    key = (stream, prefix)
    with _lock:
        r = _readers.get(key)
        if r is not None and r.heartbeat_age_sec() < _STALE_HEARTBEAT_SEC:
            return r
        now = time.monotonic()
        if now - _last_try.get(key, -1e9) < _REOPEN_EVERY_SEC:
            return r
        _last_try[key] = now
        try:
            _readers[key] = StreamReader(stream, prefix)
        except (OSError, RuntimeError, ValueError):
            if r is None:
                return None
        return _readers.get(key)


def latest(stream: str, prefix: str = "robosense") -> Optional[dict[str, Any]]:
    r = reader(stream, prefix)
    return r.latest() if r is not None else None


def since(stream: str, cursor: int, prefix: str = "robosense") -> tuple[list[dict[str, Any]], int, int]:
    """(samples after `cursor`, new cursor, lost). Start with cursor 0 for everything in the ring."""
    r = reader(stream, prefix)
    if r is None:
        return [], cursor, 0
    return r.since(cursor)
