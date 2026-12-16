# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Child process lifecycle: spawn, liveness, bounded restart, ordered shutdown.

WHY SPAWN AND NOT FORK
----------------------
The default start method on Linux is fork, and fork is wrong for this process. By the time
robotmain starts any child it already holds: ~19 running threads, gpiozero/lgpio GPIO handles, an
open ALSA PCM handle, a camera handle, and the I2C adapter fd. fork() copies every one of those into
the child. Duplicating an lgpio or I2C handle across two processes is a real corruption hazard --
and it is exactly the failure mode (unserialized bus access) that AGENTS.md records as having caused
encoder corruption before the bus was serialized. fork() in a process with threads is also only
async-signal-safe until exec, which we never call.

spawn costs a fresh interpreter and a re-import of config per child. config is constants, so that is
cheap and, more importantly, it is honest: a spawn child starts with nothing it did not ask for.

WHY CHILD DEATH NEEDS HANDLING AND THREAD DEATH DID NOT
------------------------------------------------------
A dead daemon thread leaves a traceback in the journal and usually takes something visible with it.
A dead child process is silent -- the parent keeps running, and the only symptom is that a subsystem
quietly stopped. A wake-word process that died is a robot that has silently lost voice control.

So every child gets: an exit log with its exit code, bounded restart (bounded, because a child that
crashes on a hardware fault will crash again, and an unbounded restart loop hides the fault behind
log spam), and an explicit shutdown on SIGTERM. Daemon threads die with the process; child processes
do NOT, so without that last part `systemctl --user restart` leaks a process every cycle.
"""

from __future__ import annotations

import faulthandler
import multiprocessing as mp
import os
import signal
import sys
from dataclasses import dataclass, field
from time import monotonic
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from robot_logging import LoggingSettings, configure_logging, get_logger, install_print_bridge

logger = get_logger("procs/supervisor")

_CTX = mp.get_context("spawn")


@dataclass
class ChildScheduling:
    """Scheduling policy applied inside the child, after it starts.

    Applied in the child rather than by the parent because SCHED_FIFO and affinity are per-process
    and the child is the process that has to live with them.
    """

    cpus: Optional[Sequence[int]] = None
    nice: Optional[int] = None
    rt_priority: Optional[int] = None


def _child_bootstrap(
    entry: Callable[..., Any],
    name: str,
    log_settings: LoggingSettings,
    scheduling: Optional[ChildScheduling],
    args: Tuple,
    kwargs: Dict[str, Any],
) -> None:
    """Runs inside the child. Re-establishes the things spawn does not inherit, then hands off.

    Ordering matters: logging first, so that a failure in scheduling or in the entry point is
    reported the same way as any other robot log line rather than vanishing into a bare traceback.
    """
    configure_logging(log_settings)
    install_print_bridge()
    child_log = get_logger("procs/{}".format(name))

    # A child inherits the parent's SIGTERM disposition. We want the default here: the supervisor
    # terminates children explicitly, and a child that traps SIGTERM would just delay shutdown.
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    # SIGUSR1 prints every thread's stack to stderr (the journal). The watchdog sends it before
    # killing a wedged child, so the log says what the child was stuck in.
    faulthandler.register(signal.SIGUSR1, all_threads=True)

    if scheduling is not None:
        from procs import sched

        sched.apply(
            label="child/{}".format(name),
            cpus=scheduling.cpus,
            nice=scheduling.nice,
            rt_priority=scheduling.rt_priority,
        )

    from procs import sched as _sched

    child_log.info("child '%s' started pid=%s %s", name, os.getpid(), _sched.describe())
    try:
        entry(*args, **kwargs)
    except KeyboardInterrupt:
        pass
    except Exception:
        child_log.error("child '%s' died with an exception", name, exc_info=True)
        raise
    finally:
        child_log.info("child '%s' exiting pid=%s", name, os.getpid())


@dataclass
class ChildProcess:
    name: str
    entry: Callable[..., Any]
    args: Tuple = ()
    kwargs: Dict[str, Any] = field(default_factory=dict)
    scheduling: Optional[ChildScheduling] = None
    restart: bool = True
    max_restarts: int = 5
    restart_window_sec: float = 300.0
    restart_backoff_sec: float = 2.0

    # Called before EVERY restart; returns the fresh args tuple for the replacement.
    #
    # This is not optional plumbing -- without it a restart deadlocks. multiprocessing.Queue guards
    # its reader with an internal lock, and a child SIGKILLed inside get() dies HOLDING that lock.
    # The replacement then blocks forever in Queue.get() -> _rlock.__enter__, while the supervisor
    # reports it healthy because the process exists. Found by killing the mapping child on
    # 2026-08-03; py-spy showed the replacement parked in synchronize.py:95 and the map silently
    # stopped updating for good. So the owner rebuilds the channel and rewires its parent-side end.
    rebuild: Optional[Callable[[], Tuple]] = None

    # "Is this child doing its job?", as opposed to "does the process exist?". A wedged child is
    # alive, so process liveness alone cannot see the failure above -- or any future one like it.
    health_check: Optional[Callable[[], bool]] = None
    health_grace_sec: float = 45.0
    health_fail_after_sec: float = 15.0

    _proc: Optional[Any] = None
    _restart_times: List[float] = field(default_factory=list)
    _next_restart_at: float = 0.0
    _gave_up: bool = False
    _started_at: float = 0.0
    _unhealthy_since: float = 0.0

    def start(self, log_settings: LoggingSettings) -> bool:
        if self.is_alive():
            return True
        self._log_settings = log_settings
        try:
            self._proc = _CTX.Process(
                target=_child_bootstrap,
                args=(self.entry, self.name, log_settings, self.scheduling, self.args, self.kwargs),
                name="robo-{}".format(self.name),
                daemon=False,  # daemon procs cannot have children and die untidily; we stop these explicitly
            )
            self._proc.start()
        except Exception:
            logger.error("failed to start child '%s'", self.name, exc_info=True)
            self._proc = None
            return False
        self._started_at = monotonic()
        self._unhealthy_since = 0.0
        logger.info("started child '%s' pid=%s", self.name, self._proc.pid)
        return True

    def _check_health(self, now: float) -> None:
        """Restart a child that is alive but not working.

        Deliberately separate from the exit path: the failure this exists for leaves a perfectly
        live process behind. Only runs after health_grace_sec, because a child legitimately takes a
        while to become useful -- the I2C child pays the IMU's ~10 s stationary bias calibration
        before it can publish anything, and rushing that is its own bug.
        """
        if self.health_check is None or self._proc is None or self._gave_up:
            return
        if now - self._started_at < self.health_grace_sec:
            return
        try:
            healthy = bool(self.health_check())
        except Exception:
            healthy = False

        if healthy:
            self._unhealthy_since = 0.0
            return
        if self._unhealthy_since == 0.0:
            self._unhealthy_since = now
            return
        if now - self._unhealthy_since < self.health_fail_after_sec:
            return

        logger.error(
            "child '%s' pid=%s is ALIVE but has not been doing its job for %.0fs -- killing it so it "
            "can be restarted with a fresh channel",
            self.name,
            self._proc.pid,
            now - self._unhealthy_since,
        )
        try:
            if self._proc.pid is not None:
                os.kill(self._proc.pid, signal.SIGUSR1)  # stack dump into the journal first
                self._proc.join(timeout=0.5)
        except Exception:
            logger.warning("could not request a stack dump from child '%s'", self.name, exc_info=True)
        try:
            self._proc.kill()
            self._proc.join(timeout=2.0)
        except Exception:
            logger.warning("could not kill wedged child '%s'", self.name, exc_info=True)
        self._unhealthy_since = 0.0

    def is_alive(self) -> bool:
        return self._proc is not None and self._proc.is_alive()

    def pid(self) -> Optional[int]:
        return self._proc.pid if self._proc is not None else None

    def poll(self, now: float) -> None:
        """Cheap liveness check. Safe to call from the 50 Hz main loop."""
        if self._gave_up or not hasattr(self, "_log_settings"):
            return
        if self._proc is not None and self._proc.is_alive():
            self._check_health(now)
            return

        if self._proc is not None:
            code = self._proc.exitcode
            # Log each exit once, retaining the pending restart across later polls.
            if code is not None and code < 0:
                logger.warning("child '%s' was killed by signal %s", self.name, -code)
            elif code:
                logger.warning("child '%s' exited with code %s", self.name, code)
            else:
                logger.info("child '%s' exited cleanly", self.name)
            self._proc = None

        if not self.restart:
            self._gave_up = True
            return

        self._restart_times = [t for t in self._restart_times if now - t < self.restart_window_sec]
        if len(self._restart_times) >= self.max_restarts:
            # Deliberately give up rather than loop. A child that keeps dying is reporting a real
            # fault (missing hardware, bad config); an endless restart loop buries that in noise.
            logger.error(
                "child '%s' restarted %s times in %.0fs -- GIVING UP. That subsystem is now DOWN.",
                self.name,
                len(self._restart_times),
                self.restart_window_sec,
            )
            self._gave_up = True
            return

        if now < self._next_restart_at:
            # _proc is None while waiting. The next poll must still reach this branch;
            # otherwise a replacement that exits during backoff is never restarted.
            return
        self._restart_times.append(now)
        self._next_restart_at = now + self.restart_backoff_sec

        # Fresh IPC before the replacement starts. See the `rebuild` field comment: reusing a queue
        # whose previous reader was killed mid-get() deadlocks the replacement instantly.
        if self.rebuild is not None:
            try:
                self.args = tuple(self.rebuild())
            except Exception:
                logger.error(
                    "child '%s': rebuild hook failed; not restarting, because reusing the old "
                    "channel would deadlock the replacement",
                    self.name,
                    exc_info=True,
                )
                self._gave_up = True
                return

        logger.warning("restarting child '%s' (attempt %s)", self.name, len(self._restart_times))
        self.start(self._log_settings)

    def stop(self, timeout_sec: float = 3.0) -> None:
        self.restart = False  # also cancel a restart currently waiting through backoff
        proc = self._proc
        if proc is None:
            return
        if not proc.is_alive():
            return
        logger.info("stopping child '%s' pid=%s", self.name, proc.pid)
        try:
            proc.terminate()
            proc.join(timeout=timeout_sec)
            if proc.is_alive():
                logger.warning("child '%s' ignored SIGTERM; killing", self.name)
                proc.kill()
                proc.join(timeout=1.0)
        except Exception:
            logger.warning("error stopping child '%s'", self.name, exc_info=True)
        self._proc = None


class ProcessSupervisor:
    """Owns every child process. One instance, created by robotmain."""

    def __init__(self, log_settings: Optional[LoggingSettings] = None, poll_every_sec: float = 1.0):
        self._children: List[ChildProcess] = []
        self._log_settings = log_settings or LoggingSettings()
        self._poll_every_sec = float(poll_every_sec)
        self._last_poll = 0.0
        self._shutdown_done = False

    def add(self, child: ChildProcess) -> ChildProcess:
        self._children.append(child)
        return child

    def spawn(self, name: str, entry: Callable[..., Any], *args, **kwargs) -> ChildProcess:
        scheduling = kwargs.pop("scheduling", None)
        restart = kwargs.pop("restart", True)
        child = ChildProcess(name=name, entry=entry, args=args, kwargs=kwargs, scheduling=scheduling, restart=restart)
        self.add(child)
        child.start(self._log_settings)
        return child

    def poll(self, now: Optional[float] = None) -> None:
        now = monotonic() if now is None else now
        if now - self._last_poll < self._poll_every_sec:
            return
        self._last_poll = now
        for child in self._children:
            child.poll(now)

    def alive_names(self) -> List[str]:
        return [c.name for c in self._children if c.is_alive()]

    def status(self) -> str:
        if not self._children:
            return "procs: none"
        return "procs: " + " ".join(
            "{}={}".format(c.name, c.pid() if c.is_alive() else "DOWN") for c in self._children
        )

    def shutdown(self, timeout_sec: float = 3.0) -> None:
        if self._shutdown_done:
            return
        self._shutdown_done = True
        # Reverse order: later children may depend on earlier ones.
        for child in reversed(self._children):
            child.stop(timeout_sec=timeout_sec)

    def install_signal_handlers(self) -> None:
        """Make SIGTERM run shutdown.

        Without this, systemd's SIGTERM on `restart`/`stop` kills the parent immediately, atexit
        never runs, and every child is orphaned -- one leaked process per restart cycle. Daemon
        threads made this a non-issue before; child processes do not have that property.
        """

        def _handler(signum, _frame):
            logger.info("received signal %s -- shutting down child processes", signum)
            self.shutdown()
            # Restore the default and re-raise so the exit status still reflects the signal, which
            # is what systemd reads.
            signal.signal(signum, signal.SIG_DFL)
            os.kill(os.getpid(), signum)

        for sig in (signal.SIGTERM, signal.SIGINT):
            try:
                signal.signal(sig, _handler)
            except (ValueError, OSError):
                # Not the main thread, or the platform disallows it. Non-fatal.
                logger.warning("could not install handler for signal %s", sig)

        import atexit

        atexit.register(self.shutdown)


def is_child_process() -> bool:
    """True inside a spawned child. Guards parent-only setup in modules both sides import."""
    return _CTX.current_process().name != "MainProcess" or getattr(sys, "_robo_is_child", False)
