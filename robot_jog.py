# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Hold-to-move ("jog") policy for the web D-pad and `robo jog`.

Pure policy: the clock and every motion call are injected, so the whole safety story is unit
testable with no hardware. `robotmain` owns the wiring.

Deliberately top-level rather than inside `navigation/`: importing anything from that package runs
`navigation/__init__.py`, which pulls in the controller and its hardware dependencies (envoy,
gpiozero). Keeping this module at the top level -- like `robot_telemetry.py` and `robot_support.py`
-- means `test/test_jog.py` can import it on a dev box with no robot attached, which is the entire
reason the policy lives in its own object.

## Two rules that shape this module

1. **Idle or manual-map only.** A jog must never override or interrupt a running behavior. Unlike `robo drive` /
   `robo spin`, which preempt to idle, an out-of-state jog is REJECTED -- no motion, no state
   change, the behavior carries on. `jog_allowed()` is the single predicate for that decision, used
   both by the main loop (authoritative) and the web server (so the UI can grey the buttons out).

2. **The browser is never trusted to stop the robot, only to keep it going.** Motion is a lease that
   must be renewed by keepalives; a lost mouseup, a closed tab or a dropped link simply stops
   renewing it. There are two independent expiries:
     - `JOG_TTL_SEC` in the navigation controller (a hard floor that survives a stalled main loop)
     - `tick()` here (policy: the per-press hold cap, logging, and a redundant stop)

Reverse gets a much tighter hold cap than forward because the cliff/obstacle gate is forward-only
-- the ToF sensors face forward and pitch down, so a held reverse is driving blind.
"""

from __future__ import annotations

from typing import Callable, Optional

from config import STATE_IDLE, STATE_MANUAL_MAP

#: Directions accepted by the drive pad. `stop` is always honoured, in any state.
JOG_DRIVE_DIRECTIONS = ("fwd", "rev", "cw", "ccw", "stop")

#: Directions accepted by the camera pad.
JOG_CAM_DIRECTIONS = ("up", "down", "left", "right", "center", "stop")


def jog_allowed(main_state) -> bool:
    """Whether manual jog may run in `main_state`.

    STATE_IDLE and STATE_MANUAL_MAP (the operator-driven mapping mode, which exists to be jogged),
    deliberately nothing else. Note STATE_WAITING_COMMAND (the ~60 s window after the wake word)
    is NOT idle, so saying "robo" disables manual control until it times out. If that proves
    annoying, widening it here is the single change -- both the main loop and the web server read
    this one predicate.
    """
    try:
        return int(main_state) in (int(STATE_IDLE), int(STATE_MANUAL_MAP))
    except (TypeError, ValueError):
        return False


class JogController:
    """Tracks one held jog direction and stops the motors when the lease expires.

    `stop_fn` is called at most once per press -- `tick()` is level-triggered off `_direction`,
    which is cleared as soon as a stop is issued.
    """

    def __init__(
        self,
        *,
        # Return types are deliberately `object`, not None: navigation.allStop() and the drive
        # wrappers return a NavigationResult that this class has no use for, and annotating them
        # `-> None` makes every real call site a type error.
        drive_fn: Callable[[str, float], object],
        stop_fn: Callable[[], object],
        log_fn: Optional[Callable[[str, str], None]] = None,
        ttl_sec: float = 0.4,
        max_hold_sec: float = 4.0,
        reverse_max_hold_sec: float = 1.5,
        stale_sec: float = 0.5,
        log_every_sec: float = 1.0,
    ):
        self._drive_fn = drive_fn
        self._stop_fn = stop_fn
        self._log_fn = log_fn or (lambda level, message: None)
        self.ttl_sec = max(0.05, float(ttl_sec))
        self.max_hold_sec = max(0.1, float(max_hold_sec))
        self.reverse_max_hold_sec = max(0.1, float(reverse_max_hold_sec))
        self.stale_sec = max(0.0, float(stale_sec))
        self.log_every_sec = max(0.0, float(log_every_sec))

        self._direction: Optional[str] = None
        self._deadline = 0.0
        self._started_ts = 0.0
        self._last_command_ts = 0.0
        self._blocked_until_release = False
        self._last_reject_log_ts = 0.0
        self._reject_suppressed = 0

    # -- queries ---------------------------------------------------------

    def active(self) -> bool:
        return self._direction is not None

    def direction(self) -> Optional[str]:
        return self._direction

    def _hold_limit(self, direction: str) -> float:
        return self.reverse_max_hold_sec if direction == "rev" else self.max_hold_sec

    # -- commands --------------------------------------------------------

    def on_command(self, direction: str, rx_ts: float, now: float) -> str:
        """Apply a jog keepalive. Returns "applied" | "stale" | "stopped" | "rejected".

        `rx_ts` is stamped when the token was read off the FIFO, so a command that sat in the queue
        behind a blocking primitive is discarded rather than acted on late.
        """
        direction = str(direction or "").strip().lower()

        if direction == "stop":
            self._blocked_until_release = False
            self.cancel(now, reason="released")
            return "stopped"

        if direction not in JOG_DRIVE_DIRECTIONS:
            return "rejected"

        if self.stale_sec > 0.0 and (now - float(rx_ts)) > self.stale_sec:
            # Queued behind something slow; acting on it now would move the robot in response to a
            # button that was released a while ago.
            return "stale"

        # After the per-press hold cap fires the button is usually STILL HELD, so keepalives keep
        # arriving. Without this the next one would look like a brand-new press, hand out a fresh
        # budget, and the robot would stutter onward indefinitely -- which would make
        # JOG_MAX_HOLD_SEC bound nothing at all. Require a genuine release first: either an explicit
        # stop, or a gap longer than the TTL (i.e. the keepalive stream actually ended).
        gap = now - self._last_command_ts
        self._last_command_ts = now
        if self._blocked_until_release:
            if gap <= self.ttl_sec:
                return "blocked"
            self._blocked_until_release = False

        if direction != self._direction:
            if self._direction is not None:
                # Direction change mid-hold: re-arm rather than stop, but restart the hold budget so
                # the cap bounds each direction independently.
                self._log_fn("info", "jog %s -> %s" % (self._direction, direction))
            else:
                self._log_fn("info", "jog start %s" % direction)
            self._direction = direction
            self._started_ts = now

        self._deadline = now + self.ttl_sec
        self._drive_fn(direction, self.ttl_sec)
        return "applied"

    def reject(self, direction: str, main_state, now: float, reason: str = "manual control is idle-only") -> str:
        """A jog arrived while the robot was not idle (or battery is low): log (rate-limited) and do
        nothing else.

        No motion, no state change -- the running behavior is not disturbed. Rate limiting matters
        because a held button against a running scan would otherwise emit ~7 lines/sec. `reason`
        lets the caller say WHY (idle-only vs. battery low) without this module knowing about
        battery state itself.
        """
        direction = str(direction or "").strip().lower()
        if direction == "stop":
            # Always honour a stop, even out of state: refusing to stop would be backwards.
            self.cancel(now, reason="released")
            return "stopped"

        if self.log_every_sec <= 0.0 or (now - self._last_reject_log_ts) >= self.log_every_sec:
            suffix = ""
            if self._reject_suppressed:
                suffix = " (+%d suppressed)" % self._reject_suppressed
            self._log_fn(
                "info",
                "jog %s refused: %s, state=%s%s" % (direction, reason, main_state, suffix),
            )
            self._last_reject_log_ts = now
            self._reject_suppressed = 0
        else:
            self._reject_suppressed += 1
        return "rejected"

    def tick(self, now: float) -> Optional[str]:
        """Watchdog. Returns "ttl" or "max_hold" on the tick that stops motion, else None."""
        if self._direction is None:
            return None

        held = now - self._started_ts
        if held > self._hold_limit(self._direction):
            # Latch until the operator genuinely releases; see on_command.
            self._blocked_until_release = True
            return self._stop(now, "max_hold", held)
        if now > self._deadline:
            return self._stop(now, "ttl", held)
        return None

    def cancel(self, now: float, reason: str = "cancel") -> Optional[str]:
        """Stop an in-flight jog (release, STOP/SLEEP, or the robot leaving idle)."""
        if self._direction is None:
            return None
        return self._stop(now, reason, now - self._started_ts)

    def _stop(self, now: float, reason: str, held_sec: float) -> str:
        direction = self._direction
        self._direction = None
        self._deadline = 0.0
        self._started_ts = 0.0
        self._stop_fn()
        self._log_fn("info", "jog stop %s reason=%s held=%.2fs" % (direction, reason, held_sec))
        return reason
