# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Command client for the robosense socket: a 4-byte big-endian length, then a msgpack map.

One connection, guarded by a lock so threads can share a Client. A broken connection is reopened
on the next call.
"""

from __future__ import annotations

import itertools
import os
import socket
import struct
import threading
import time
from typing import Any, Optional

import msgpack

_LEN = struct.Struct(">I")
_MAX_REPLY = 1 << 16


class CommandError(RuntimeError):
    pass


def default_socket_path() -> str:
    """Same resolution as the daemon: $ROBOSENSE_SOCKET, $XDG_RUNTIME_DIR/robosense.sock,
    /run/robosense/cmd.sock."""
    explicit = os.environ.get("ROBOSENSE_SOCKET")
    if explicit:
        return explicit
    runtime = os.environ.get("XDG_RUNTIME_DIR")
    if runtime:
        return os.path.join(runtime, "robosense.sock")
    return "/run/robosense/cmd.sock"


class Client:
    def __init__(self, path: Optional[str] = None, timeout_sec: float = 3.0):
        self.path = path or default_socket_path()
        self.timeout_sec = float(timeout_sec)
        self._sock: Optional[socket.socket] = None
        self._lock = threading.Lock()
        self._ids = itertools.count(1)

    def call(self, cmd: str, **args: Any) -> dict[str, Any]:
        """Send one command and return its reply. Raises CommandError when the daemon answers
        ok=False, OSError when it cannot be reached."""
        with self._lock:
            req_id = next(self._ids)
            body = msgpack.packb({"cmd": cmd, "id": req_id, **args}, use_bin_type=True)
            try:
                sock = self._connect()
                sock.sendall(_LEN.pack(len(body)) + body)
                reply = self._recv(sock)
            except OSError:
                self._close()
                raise
        if reply.get("id") != req_id:
            self.close()
            raise CommandError(f"{cmd}: reply id {reply.get('id')} != {req_id}")
        if not reply.get("ok"):
            raise CommandError(f"{cmd}: {reply.get('error', 'failed')}")
        return reply

    def ping(self) -> dict[str, Any]:
        return self.call("ping")

    def stats(self, reset: bool = False) -> dict[str, Any]:
        return self.call("stats", reset=reset)

    def set_rate(self, stream: str, rate_hz: float) -> float:
        return float(self.call("set_rate", stream=stream, rate_hz=float(rate_hz))["rate_hz"])

    def reset_encoder_zero(self) -> Optional[dict[str, Any]]:
        return self.call("reset_encoder_zero").get("sample")

    def servo_set(self, channel: int, position: float) -> dict[str, Any]:
        """pi_servo_hat.move_servo_position(channel, position) on the daemon's bus thread: position is
        the servo-hat position after drivers/servo.py's offset. The daemon clamps it to the
        configured limits; the reply has the applied position, off_count and pulse_us."""
        return self.call("servo_set", channel=int(channel), position=float(position))

    def servo_off(self, channel: int) -> dict[str, Any]:
        """Disable PWM pulses on one configured servo channel; servo_set restores them."""
        return self.call("servo_off", channel=int(channel))

    def reset_imu_heading(self) -> int:
        """Zero heading_deg_total (the bias is kept). Returns the new heading_epoch."""
        return int(self.call("reset_imu_heading")["heading_epoch"])

    def recalibrate_imu(self) -> int:
        """Re-average the gyro bias over the next bias_samples samples; hold the robot still."""
        return int(self.call("recalibrate_imu")["heading_epoch"])

    def flow_frame_start(self) -> None:
        """Start a raw 35x35 snapshot of the optical flow sensor. The daemon grabs it on its own thread
        (7-9 s, chip-paced); flow samples pause meanwhile and travel falls back to the encoders."""
        self.call("flow_frame_start")

    def flow_frame_get(self) -> dict[str, Any]:
        """The latest snapshot: state none | running | done | failed; when done, width, height and
        pixels (row-major, 0-255), plus sec, age_sec and timing_ms."""
        return self.call("flow_frame_get")

    def flow_frame(self, timeout_sec: float = 30.0, poll_sec: float = 0.5) -> dict[str, Any]:
        """Start a snapshot and wait for it; returns the flow_frame_get reply of the finished grab.
        Raises CommandError when it fails or does not finish in time."""
        self.flow_frame_start()
        deadline = time.monotonic() + timeout_sec
        while True:
            time.sleep(poll_sec)
            reply = self.flow_frame_get()
            if reply.get("state") == "done":
                return reply
            if reply.get("state") == "failed":
                raise CommandError(f"flow_frame: {reply.get('error') or 'failed'}")
            if time.monotonic() > deadline:
                raise CommandError(f"flow_frame: not finished after {timeout_sec:.0f} s")

    def close(self) -> None:
        with self._lock:
            self._close()

    def _connect(self) -> socket.socket:
        if self._sock is None:
            sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            sock.settimeout(self.timeout_sec)
            try:
                sock.connect(self.path)
            except OSError:
                sock.close()
                raise
            self._sock = sock
        return self._sock

    def _close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None

    def _recv(self, sock: socket.socket) -> dict[str, Any]:
        (n,) = _LEN.unpack(self._recv_exact(sock, _LEN.size))
        if n > _MAX_REPLY:
            raise OSError(f"robosense reply too large: {n} bytes")
        reply = msgpack.unpackb(self._recv_exact(sock, n), raw=False)
        if not isinstance(reply, dict):
            raise OSError("robosense reply is not a map")
        return reply

    @staticmethod
    def _recv_exact(sock: socket.socket, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("robosense closed the connection")
            buf += chunk
        return bytes(buf)


class ServoHat:
    """Drop-in for the pi_servo_hat.PiServoHat object drivers/servo.py drives: move_servo_position()
    goes to the daemon, which owns the servo board. Offsets, clamps and ramping stay in servo.py."""

    minimum_pulse_width = 1.0
    maximum_pulse_width = 2.0

    def __init__(self, client: Optional[Client] = None):
        self.client = client or Client()

    def move_servo_position(self, channel: int, position: float, swing: Optional[int] = None) -> None:
        if swing not in (None, 90):
            raise ValueError("robosense servos use swing 90")
        self.client.servo_set(channel, position)

