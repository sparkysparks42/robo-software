# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Single-writer / many-reader "latest value" shared memory, via a seqlock.

WHY NOT A QUEUE
---------------
AGENTS.md concluded that sensor readers must stay in the main process because "IPC per sample would
be worse". That conclusion is correct FOR A QUEUE and only for a queue: a queue is a stream, so it
forces the reader to keep up with the writer, and it costs a round trip through a pipe plus a wakeup
per sample.

But nothing in this robot wants a stream of samples. Every consumer wants the NEWEST one:
`latest_imu()`, `latest_proximity()`, `latest_distance_array()`, the forward gate's age check, the
spin-termination encoder read. That is a shared variable, not a channel. A reader that misses three
IMU samples has lost nothing, because the fourth superseded them.

So the transport is a slot holding the most recent snapshot, overwritten in place. A reader never
blocks, never falls behind, and costs one memcpy. That is what makes moving the bus out viable at
100 Hz where a queue would not be.

THE SEQLOCK
-----------
    writer:  seq += 1 (now ODD = "write in progress"); write payload; seq += 1 (now EVEN = stable)
    reader:  read seq; if odd -> retry; copy payload; read seq again; if changed -> retry

Readers are wait-free in the common case and never block the writer -- which is the property that
matters, because the writer is the real-time sensor loop and must never wait on a consumer.

HONEST CAVEAT ON MEMORY ORDERING
--------------------------------
CPython gives no explicit memory barriers, so this leans on the fact that Python-level operations
are coarse (each is many machine instructions through the interpreter loop, with the struct pack and
the buffer copy being separate C calls) and on the retry loop catching any interleaving that does
slip through. This is the standard pattern for the job and it is used here for data that is
self-validating anyway -- every payload carries its own timestamp, and every safety-relevant
consumer already age-checks it (PROXIMITY_MAX_AGE_SEC) rather than trusting freshness implicitly.
A torn read that somehow survived the retry would present as a stale or malformed sample, and both
of those already fail closed.

WHY PICKLE THE PAYLOAD
----------------------
The alternative -- a bespoke struct layout per sensor -- means hand-maintaining six binary schemas
that must stay in lockstep with dicts the rest of the robot already consumes. Pickling the existing
snapshot dict keeps every consumer's data shape byte-identical to what it gets today, which removes
an entire class of migration bug at a cost of ~50-100 us per read. At the rates involved that is
noise, and it is the right trade for code that gates motion.
"""

from __future__ import annotations

import pickle
import struct
from multiprocessing import shared_memory
from typing import Any, Optional

from robot_logging import get_logger

logger = get_logger("procs/shm")

_HEADER = struct.Struct("<QI")  # seq (u64), payload length (u32)
_HEADER_SIZE = _HEADER.size
DEFAULT_SIZE = 262144  # payload bytes of a slot created without a size


class ShmSlot:
    """One latest-value slot. Create with `create=True` in the writer, attach in readers by name. An attach takes
    the payload size from the segment unless `size` is given, so every side checks against the size it was created
    with (a 1 MB frame slot attached with a 256 KB default refused every frame over 256 KB)."""

    def __init__(self, name: Optional[str] = None, size: Optional[int] = None, create: bool = False):
        if create:
            self._size = int(size) if size is not None else DEFAULT_SIZE
            self._shm = shared_memory.SharedMemory(create=True, size=self._size + _HEADER_SIZE)
        else:
            if name is None:
                raise ValueError("attaching to an ShmSlot requires its name")
            self._shm = shared_memory.SharedMemory(name=name)
            self._size = int(size) if size is not None else self._shm.size - _HEADER_SIZE
        buf = self._shm.buf
        if buf is None:
            raise RuntimeError("shared memory segment exposed no buffer")
        self._buf: memoryview = buf
        if create:
            _HEADER.pack_into(self._buf, 0, 0, 0)
        self._owner = bool(create)
        self._last_seq = 0
        self._closed = False
        # Diagnostic only, set on every read() -- None on success, else which retry-loop branch
        # gave up last. Exists to answer "why did this read fail" without guessing (2026-08-06,
        # see the proximity_stale false-trip investigation in navigation/controller.py).
        self.last_fail_reason: Optional[str] = None

    @property
    def name(self) -> str:
        return self._shm.name

    def publish(self, value: Any) -> bool:
        """Writer side. Returns False if the payload does not fit (and does not publish)."""
        try:
            blob = pickle.dumps(value, protocol=pickle.HIGHEST_PROTOCOL)
        except Exception:
            logger.warning("shm publish: could not pickle payload", exc_info=True)
            return False
        if len(blob) > self._size:
            # Deliberately not truncating or growing: a half-written snapshot is worse than a
            # missed one, and a slot that silently resizes would desynchronise every reader.
            logger.error("shm publish: payload %s B exceeds slot %s B; dropped", len(blob), self._size)
            return False

        seq, _ = _HEADER.unpack_from(self._buf, 0)
        _HEADER.pack_into(self._buf, 0, seq + 1, len(blob))  # odd: write in progress
        self._buf[_HEADER_SIZE : _HEADER_SIZE + len(blob)] = blob
        _HEADER.pack_into(self._buf, 0, seq + 2, len(blob))  # even: stable
        return True

    def read(self, retries: int = 8) -> Optional[Any]:
        """Reader side. Returns the newest stable value, or None if nothing has been published."""
        reason = "retries_exhausted"
        for _ in range(retries):
            seq0, length = _HEADER.unpack_from(self._buf, 0)
            if seq0 == 0:
                self.last_fail_reason = "seq_zero"
                return None  # nothing published yet
            if seq0 & 1:
                reason = "mid_write"
                continue  # writer mid-update
            if length == 0 or length > self._size:
                reason = "bad_length"
                continue
            blob = bytes(self._buf[_HEADER_SIZE : _HEADER_SIZE + length])
            seq1, _ = _HEADER.unpack_from(self._buf, 0)
            if seq0 != seq1:
                reason = "torn"
                continue  # torn: the writer overwrote us mid-copy
            self._last_seq = seq0
            try:
                value = pickle.loads(blob)
            except Exception:
                # A successful seqlock check followed by an unpickle failure means the retry window
                # lost -- rare, and the next read will get a clean one.
                reason = "unpickle_error"
                continue
            self.last_fail_reason = None
            return value
        self.last_fail_reason = reason
        return None

    def read_stable(self, last: Optional[Any]) -> Optional[Any]:
        """read(), or `last` when the read gave up although something is published (it kept landing
        mid-write): the writer is fine, and `last` is the newest stable value. A stopped writer still
        reads stale through the value's own timestamp."""
        value = self.read()
        if value is None and self.last_fail_reason != "seq_zero":
            return last
        return value

    def seq(self) -> int:
        seq, _ = _HEADER.unpack_from(self._buf, 0)
        return seq

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            # The memoryview must be released before close(), or SharedMemory raises
            # "cannot close exported pointers exist".
            self._buf.release()
            self._shm.close()
            if self._owner:
                self._shm.unlink()
        except Exception:
            pass
