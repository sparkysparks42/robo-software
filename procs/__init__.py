# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Process isolation for robo.

Everything in this package exists for one measured reason: this robot ran as ONE CPython process
with ~19 threads, and the binding constraint on sensor sampling was GIL contention, not the I2C bus.
An identical sleep(10 ms) loop measured 99.1 Hz / 10.4 ms worst / zero gaps >=20 ms in its own
process, and 94.0 Hz / 30.2 ms worst / 146 gaps as a thread inside robotmain -- same machine, same
moment. See AGENTS.md "TOP PRIORITY" for the full evidence.

The shape is: latency-critical work in the main process, CPU-heavy consumers out.

Modules:
    sched       CPU affinity + SCHED_FIFO helpers. Only meaningful across processes -- see the
                module docstring for why in-thread priority is not merely hard but impossible.
    supervisor  spawn-based child lifecycle: liveness, bounded restart, ordered shutdown.
    shm_slot    single-writer/many-reader latest-value shared memory, for data that must cross a
                process boundary at sensor rates without a queue round trip.
"""
