# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""CPU affinity and real-time priority helpers.

WHY THIS ONLY WORKS ACROSS PROCESSES
------------------------------------
Priority is not achievable inside a single CPython process. The GIL is a CPython mutex handed off
on a switch-interval timer; it is priority-blind, so the kernel scheduler never arbitrates the
contention that actually stalls a sensor read. A SCHED_FIFO thread would win the CPU instantly and
then sit in take_gil() behind whatever C extension is holding it.

That is not a theory here, it is measured: SENSOR_THREAD_NICE (nice -5 on all four sensor threads)
moved nothing, and config.py records why -- "nice cannot reach GIL arbitration". These helpers are
therefore only ever applied to a process, never to a thread inside a shared one.

WHAT WAS CHECKED ON robot1 (2026-08-02)
---------------------------------------
    RLIMIT_RTPRIO      95      -> SCHED_FIFO works from the user systemd unit, no root, no
                                  unit-file change. (It is commonly 0, which is why this was
                                  verified rather than assumed.)
    RLIMIT_NICE        39      -> negative nice works too.
    sched_rt_runtime   950000  -> of a 1000000 us period. This is the safety valve: a runaway RT
                                  loop cannot take more than 95% of a core, so it cannot wedge the
                                  box. Do not raise it.
    kernel             PREEMPT, *not* PREEMPT_RT.
    cores              4, no isolcpus on the cmdline at the time. isolcpus=3 was added on
                       2026-08-25 and is now set on robot1 and robot2 (hardware/HARDWARE.md).

The missing PREEMPT_RT matters for how you read the result: this shrinks the tail substantially, it
does NOT give a bounded worst case. Do not promise hard real-time from these numbers.

SAFETY
------
Only put loops that BLOCK on SCHED_FIFO. A real-time thread that sleeps or waits on I/O is fine; one
that busy-spins starves everything below it on that core until the RT throttle cuts in. The sensor
read discipline in drivers/sensor_hub.py already bans busy-spin reads (they were removed on
2026-08-01 for unrelated reasons), which is what makes RT safe to apply there.

Every helper fails soft. A process must never die because a scheduling knob was unavailable --
degraded priority is a performance problem, an exception at startup is an outage.
"""

from __future__ import annotations

import os
from typing import Iterable, Optional, Sequence

from robot_logging import get_logger

logger = get_logger("procs/sched")


def set_affinity(cpus: Optional[Iterable[int]], *, label: str) -> bool:
    """Pin the current process to `cpus`. Returns True if applied."""
    if not cpus:
        return False
    wanted = {int(c) for c in cpus}

    # Bound against the machine's CPUs, NOT against the current mask. A child inherits its parent's
    # affinity, and the parent deliberately restricts itself to the non-sensor cores -- so
    # intersecting with the inherited mask would make it impossible for the sensor child to be
    # placed on the very core reserved for it. Widening is allowed; sched_setaffinity is the
    # authority on whether it is permitted, so let it decide and report honestly if it refuses.
    total = os.cpu_count() or 0
    usable = {c for c in wanted if 0 <= c < total}
    if not usable:
        logger.warning("%s: requested CPUs %s do not exist (%s online); leaving default", label, sorted(wanted), total)
        return False
    if usable != wanted:
        logger.warning("%s: CPUs %s do not exist, using %s", label, sorted(wanted - usable), sorted(usable))

    try:
        os.sched_setaffinity(0, usable)
    except OSError as err:
        logger.warning("%s: sched_setaffinity(%s) failed (%s); leaving default", label, sorted(usable), err)
        return False
    logger.info("%s: pinned to CPUs %s", label, sorted(usable))
    return True


def set_nice(value: Optional[int], *, label: str) -> bool:
    """Set the current process nice level. Negative is higher priority."""
    if value is None:
        return False
    try:
        os.nice(int(value) - os.nice(0))
    except OSError as err:
        logger.warning("%s: nice(%s) failed (%s); leaving default", label, value, err)
        return False
    logger.info("%s: nice=%s", label, value)
    return True


def set_realtime(priority: Optional[int], *, label: str, policy: Optional[int] = None) -> bool:
    """Put the current process on a real-time scheduling policy.

    `priority` is a SCHED_FIFO priority (1..99 on Linux; RLIMIT_RTPRIO caps what this user may ask
    for -- 95 on robot1). Pass None to leave the process on the default CFS policy.

    Returns True only if the policy was actually applied, so the caller can log honestly rather than
    assuming it worked.
    """
    if priority is None:
        return False
    if not hasattr(os, "sched_setscheduler"):
        logger.warning("%s: sched_setscheduler unavailable on this platform; staying on CFS", label)
        return False

    policy = os.SCHED_FIFO if policy is None else policy
    try:
        lo = os.sched_get_priority_min(policy)
        hi = os.sched_get_priority_max(policy)
    except OSError as err:
        logger.warning("%s: cannot query RT priority range (%s); staying on CFS", label, err)
        return False

    wanted = max(lo, min(int(priority), hi))
    if wanted != int(priority):
        logger.warning("%s: RT priority %s clamped to %s (valid range %s..%s)", label, priority, wanted, lo, hi)

    try:
        os.sched_setscheduler(0, policy, os.sched_param(wanted))
    except (OSError, PermissionError) as err:
        # The usual cause is RLIMIT_RTPRIO=0. Say so, because the fix is a unit-file line
        # (LimitRTPRIO=) rather than anything in this code.
        logger.warning(
            "%s: sched_setscheduler(FIFO, %s) failed (%s); staying on CFS. "
            "If this is EPERM, RLIMIT_RTPRIO is too low -- set LimitRTPRIO= in robot.service",
            label,
            wanted,
            err,
        )
        return False

    logger.info("%s: SCHED_FIFO priority=%s", label, wanted)
    return True


def apply(
    *,
    label: str,
    cpus: Optional[Sequence[int]] = None,
    nice: Optional[int] = None,
    rt_priority: Optional[int] = None,
) -> None:
    """Apply the full scheduling policy for the current process.

    Affinity first: placement is worth more than priority when the contention is for cores rather
    than for a lock, and it applies even when RT is unavailable.
    """
    set_affinity(cpus, label=label)
    if rt_priority is not None:
        # nice is meaningless once a process is on SCHED_FIFO -- RT sits entirely above CFS.
        set_realtime(rt_priority, label=label)
    else:
        set_nice(nice, label=label)


def set_current_thread_policy(*, rt_priority: Optional[int] = None, label: str = "thread") -> bool:
    """Set the scheduling policy of the CALLING THREAD only.

    On Linux `sched_setscheduler(0, ...)` addresses the calling thread, not the whole process, which
    is what makes per-thread differentiation possible inside one child.

    This exists because of a failure measured on hardware. The I2C child ran every thread -- four
    sensor readers, the snapshot publisher and the command handler -- at SCHED_FIFO priority 10 on a
    single pinned core. Equal-priority FIFO threads do not preempt one another: a running thread
    keeps the CPU until it blocks. So when a scan panned the camera, the command thread's burst of
    back-to-back servo writes starved all four sensor readers, producing a ~1 s stall on every
    stream at once and an [Errno 5] bus fault.

    Pass rt_priority=None to drop the calling thread to ordinary CFS, so that ANY real-time thread
    preempts it immediately. That is the fix for a thread that does bursty work and must never
    outrank a sensor read.
    """
    if not hasattr(os, "sched_setscheduler"):
        return False
    try:
        if rt_priority is None:
            os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
            logger.info("%s: dropped to CFS so real-time sensor threads always preempt it", label)
        else:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(int(rt_priority)))
            logger.info("%s: SCHED_FIFO priority=%s", label, rt_priority)
        return True
    except (OSError, PermissionError, ValueError) as err:
        logger.warning("%s: could not set thread scheduling (%s)", label, err)
        return False


def _parse_cpulist(text: str) -> set:
    """Parse a kernel cpulist such as "3" or "0-1,3" into a set of ints."""
    cpus = set()
    for part in text.strip().split(","):
        part = part.strip()
        if not part:
            continue
        lo, _, hi = part.partition("-")
        cpus.update(range(int(lo), int(hi or lo) + 1))
    return cpus


def check_core_isolation(
    robot_cpus: Iterable[int], *, path: str = "/sys/devices/system/cpu/isolated"
) -> bool:
    """Warn when the core reserved for sensors is not isolated by the kernel.

    The reserved core is whichever online CPU the robot's own processes (``robot_cpus``, the main and
    worker CPU sets) never use. The design needs ``isolcpus=<core>`` on the kernel command line so
    nothing else is scheduled there; without it the sensor thread shares that core. Never raises;
    returns True when the reserved core is isolated, or when nothing is reserved (nothing to check).
    """
    try:
        online = _parse_cpulist(open("/sys/devices/system/cpu/online").read())
        reserved = online - set(robot_cpus)
        if not reserved:
            return True
        isolated = _parse_cpulist(open(path).read())
    except (OSError, ValueError) as err:
        logger.warning("core isolation: could not read CPU lists (%s); not checked", err)
        return True
    if reserved <= isolated:
        logger.info("core isolation: reserved CPUs %s are isolated", sorted(reserved))
        return True
    logger.warning(
        "core isolation: reserved sensor CPUs %s are NOT isolated (isolated=%s). Add isolcpus=%s to "
        "/boot/firmware/cmdline.txt and reboot; see Documentation/SETUP.md step 10.",
        sorted(reserved),
        sorted(isolated) or "none",
        ",".join(str(c) for c in sorted(reserved)),
    )
    return False


def describe() -> str:
    """One-line summary of the current process's scheduling, for startup logs."""
    parts = []
    try:
        parts.append("cpus={}".format(sorted(os.sched_getaffinity(0))))
    except (AttributeError, OSError):
        parts.append("cpus=?")
    try:
        policy = os.sched_getscheduler(0)
        names = {
            getattr(os, "SCHED_OTHER", -1): "OTHER",
            getattr(os, "SCHED_FIFO", -2): "FIFO",
            getattr(os, "SCHED_RR", -3): "RR",
            getattr(os, "SCHED_BATCH", -4): "BATCH",
            getattr(os, "SCHED_IDLE", -5): "IDLE",
        }
        parts.append("policy={}".format(names.get(policy, policy)))
        parts.append("rtprio={}".format(os.sched_getparam(0).sched_priority))
    except (AttributeError, OSError):
        parts.append("policy=?")
    try:
        parts.append("nice={}".format(os.nice(0)))
    except OSError:
        parts.append("nice=?")
    return " ".join(parts)
