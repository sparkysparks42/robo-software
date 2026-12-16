# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Parent-side command ingress: operator STOP preempts the behavior queue."""

from queue import Queue
from typing import Callable

from config import OWW_COMMAND_STOP


class OperatorCommandQueue(Queue):
    """Queue shared by voice bridge, in-process audio, FIFO/web and injected commands.

    STOP calls the cancellation hook on the producer thread, discards older commands,
    and queues a token so the main loop can exit the behavior and clean up. Callbacks
    must not access this queue: they run under its mutex to serialize concurrent STOPs.
    """

    def __init__(self, on_stop: Callable[[], object], on_stop_consumed: Callable[[], object]):
        super().__init__()
        self._on_stop = on_stop
        self._on_stop_consumed = on_stop_consumed
        self._stop_generation = 0
        self._consumed_stop_generation = 0

    def _put(self, item):
        command = item[0] if isinstance(item, tuple) else item
        if command == OWW_COMMAND_STOP:
            self._on_stop()
            self._stop_generation += 1
            self.unfinished_tasks -= len(self.queue)
            self.queue.clear()
        super()._put(item)

    def _get(self):
        item = super()._get()
        command = item[0] if isinstance(item, tuple) else item
        if command == OWW_COMMAND_STOP:
            self._consumed_stop_generation = self._stop_generation
        return item

    def acknowledge_stop(self):
        """Release cancellation after exiting the behavior, unless a newer STOP arrived."""
        with self.mutex:
            if self._consumed_stop_generation == self._stop_generation:
                self._on_stop_consumed()
