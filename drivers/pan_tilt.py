# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Manual camera pan/tilt jog on a dedicated worker thread.

## Why a thread

`drivers.servo.servoMove` is blocking: after the first command on a channel it sweeps in 1 deg steps
with a 20 ms sleep between them, holding a module-level lock the whole way. A 6 deg jog step is
therefore ~120 ms of blocking. Calling that from the 50 Hz main loop at a ~7 Hz keepalive rate would
stall the loop most of the time -- and that loop owns the drive deadman. Coupling camera latency to
the motion watchdog is a safety smell, so the sweep happens here instead and `jog()` returns
immediately.

## Coalescing, not queueing

Held buttons produce a stream of keepalives. Each one moves the *target* by a step and wakes the
worker; the worker always sweeps toward the newest target. Nothing accumulates, so releasing the
button costs at most one step (~120 ms) of residual motion. No camera deadman is needed for the
same reason -- servoMove's own 1 deg/20 ms rate caps slew at 50 deg/s regardless of what we ask for.

## Manual hold

While `manual_hold_active()` is true, `robotmain`'s STATE_IDLE branch stops re-centring the camera
(it otherwise re-commands home every iteration and would sweep a jogged camera straight
back). The hold is sticky until explicitly released -- by `center()`, or by the robot leaving idle,
where behaviors command their own angles anyway. (2026-07-30)
"""

from __future__ import annotations

import threading
from typing import Callable, Dict, Optional

from drivers import servo


def _clamp(value: float, low: float, high: float) -> float:
    return low if value < low else (high if value > high else value)


class PanTiltJogger:
    def __init__(
        self,
        servokit,
        *,
        pan_channel: int,
        tilt_channel: int,
        step_deg: float = 6.0,
        pan_min_deg: float = 50.0,
        pan_max_deg: float = 160.0,
        tilt_min_deg: float = 68.0,
        tilt_max_deg: float = 178.0,
        home_pan_deg: float = 90.0,
        home_tilt_deg: float = 90.0,
        servo_move: Optional[Callable] = None,
        servo_jump: Optional[Callable] = None,
        log_fn: Optional[Callable[[str, str], None]] = None,
    ):
        self._servokit = servokit
        self.pan_channel = int(pan_channel)
        self.tilt_channel = int(tilt_channel)
        self.step_deg = abs(float(step_deg))
        self.pan_min_deg = float(pan_min_deg)
        self.pan_max_deg = float(pan_max_deg)
        self.tilt_min_deg = float(tilt_min_deg)
        self.tilt_max_deg = float(tilt_max_deg)
        self.home_pan_deg = float(home_pan_deg)
        self.home_tilt_deg = float(home_tilt_deg)
        self._servo_move = servo_move or servo.servoMove
        self._servo_jump = servo_jump or servo.servoJump
        self._log_fn = log_fn or (lambda level, message: None)

        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._manual = False
        self._target: Dict[str, Optional[float]] = {"pan": None, "tilt": None}
        # Axes whose PENDING target should be reached in one instant write (servoJump) rather than
        # servoMove's smooth 1deg/20ms sweep -- set by center(), consumed and cleared by _run().
        self._jump_axes: set = set()

    # -- lifecycle -------------------------------------------------------

    def start(self) -> bool:
        if self._running:
            return True
        self._running = True
        self._thread = threading.Thread(target=self._run, name="pan-tilt-jog", daemon=True)
        self._thread.start()
        return True

    def stop(self, timeout_sec: float = 1.0):
        self._running = False
        self._wake.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=timeout_sec)

    # -- queries ---------------------------------------------------------

    def manual_hold_active(self) -> bool:
        return self._manual

    def state(self) -> Dict[str, object]:
        with self._lock:
            return {
                "manual": self._manual,
                "pan_deg": self._current("pan"),
                "tilt_deg": self._current("tilt"),
            }

    # -- commands --------------------------------------------------------

    def jog(self, direction: str) -> bool:
        """Step the camera. Non-blocking: updates the target and wakes the worker."""
        direction = str(direction or "").strip().lower()
        if direction == "center":
            self.center()
            return True
        if direction == "stop":
            # Camera motion is inherently bounded (one step of residual sweep), so a release just
            # stops pushing the target. Nothing to cancel.
            return True

        # Servo angle -> physical direction. Both axes are INVERTED relative to the naive reading,
        # which is what the first version of this got wrong (2026-07-31). Each is corroborated by
        # existing code, not guessed:
        #
        #   PAN: mapping/head_geometry.py::head_yaw_deg is `MAP_PAN_SIGN * VL53L5CX_PAN_GAIN *
        #   (pan_deg - VL53L5CX_PAN_ZERO_DEG)` (gain and zero measured 2026-09-24) and the repo keeps
        #   headings in standard math convention (+deg = CCW, see IMU_HEADING_SIGN), so a HIGHER pan
        #   angle bears CCW = LEFT. Therefore left = +step, right = -step.
        #
        #   TILT: config's VL53L5CX_TILT_ELEVATION_TABLE (measured 2026-09-24) falls as the servo
        #   angle rises -- servo 64 aims ~32 deg up, 140 ~45 deg down. robotmain corroborates:
        #   line-follow uses a high tilt (aimed at the floor) and face-follow tilt 60 (aimed up at
        #   faces). So a HIGHER tilt angle aims DOWN. Therefore up = -step, down = +step.
        if direction in ("left", "right"):
            axis, delta = "pan", (self.step_deg if direction == "left" else -self.step_deg)
            low, high = self.pan_min_deg, self.pan_max_deg
        elif direction in ("up", "down"):
            axis, delta = "tilt", (-self.step_deg if direction == "up" else self.step_deg)
            low, high = self.tilt_min_deg, self.tilt_max_deg
        else:
            return False

        with self._lock:
            target = _clamp(self._current(axis) + delta, low, high)
            self._target[axis] = target
            self._manual = True
        self._wake.set()
        return True

    def jog_to(self, *, pan_deg: Optional[float] = None, tilt_deg: Optional[float] = None) -> bool:
        """Move directly to an absolute angle on either or both axes (clamped to the same
        pan/tilt limits `jog()` uses), instead of stepping by `step_deg`. Same manual-hold
        semantics as `jog()` -- sets `_manual=True` so STATE_IDLE's re-centring stays suppressed
        until `center()` or the robot leaves idle. For hardware iteration (e.g. hunting for a
        self-obstruction angle after a mechanical rebuild) where the fixed jog step is too coarse
        to land on a specific value. Non-blocking, same coalescing-worker pattern as `jog()`.
        """
        if pan_deg is None and tilt_deg is None:
            return False
        with self._lock:
            if pan_deg is not None:
                self._target["pan"] = _clamp(float(pan_deg), self.pan_min_deg, self.pan_max_deg)
            if tilt_deg is not None:
                self._target["tilt"] = _clamp(float(tilt_deg), self.tilt_min_deg, self.tilt_max_deg)
            self._manual = True
        self._wake.set()
        return True

    def center(self):
        """Return to the idle home angles and RELEASE the manual hold.

        Instant, not a smooth sweep (`servoJump`, not `servoMove`) -- a "return home" has no
        reason to be graceful, and the smooth path used to step through every intermediate
        degree: measured live 2026-08-26, a recenter after an 8x6deg jog produced 48-83 individual
        servo commands and a real, measured IMU sample-rate drop under the shared fair bus lock
        (see AGENTS.md's IMU section). See `_run()` for how `_jump_axes` picks the mover.
        """
        with self._lock:
            self._target["pan"] = self.home_pan_deg
            self._target["tilt"] = self.home_tilt_deg
            self._jump_axes.update(("pan", "tilt"))
            self._manual = False
        self._wake.set()
        self._log_fn("info", "cam center")

    def sync_from_driver(self):
        """Drop the manual hold and forget our target.

        Called when the robot leaves idle: behaviors command their own pan/tilt angles, so any
        target we are holding is about to be stale. The next jog re-reads the live angle from the
        servo driver rather than resuming from a remembered one.
        """
        with self._lock:
            if not self._manual and self._target["pan"] is None and self._target["tilt"] is None:
                return
            self._manual = False
            self._target["pan"] = None
            self._target["tilt"] = None

    # -- internals -------------------------------------------------------

    def _channel(self, axis: str) -> int:
        return self.pan_channel if axis == "pan" else self.tilt_channel

    def _home(self, axis: str) -> float:
        return self.home_pan_deg if axis == "pan" else self.home_tilt_deg

    def _current(self, axis: str) -> float:
        """Where the camera is now: our own target if we have one, else whatever the servo driver
        was last asked for (a behavior may have moved it), else the home angle."""
        target = self._target.get(axis)
        if target is not None:
            return float(target)
        try:
            live = servo.last_requested_angle(self._channel(axis))
        except Exception:
            live = None
        return float(live) if live is not None else self._home(axis)

    def _run(self):
        while self._running:
            self._wake.wait(timeout=0.25)
            self._wake.clear()
            if not self._running:
                break
            with self._lock:
                pending = {axis: self._target.get(axis) for axis in ("pan", "tilt")}
                jump_axes = set(self._jump_axes)
                self._jump_axes.clear()
            for axis, angle in pending.items():
                if angle is None:
                    continue
                mover = self._servo_jump if axis in jump_axes else self._servo_move
                try:
                    mover(self._servokit, self._channel(axis), angle)
                except Exception as err:  # servo errors are already rate-limited inside the driver
                    self._log_fn("warning", "cam jog %s failed: %s" % (axis, err))
                else:
                    # Requested (pre-offset, pre-clamp) angle -- same value config.py's CAM_*_MIN/MAX
                    # bounds are expressed in, and the only record of "where the camera is" at all,
                    # since these are open-loop servos with no hardware position feedback. Added so a
                    # manual jog (web D-pad or `robo cam`) can be read back live via the journal
                    # instead of guessed at.
                    # With the servo-hat position and pulse it sent, so a limit can be checked against
                    # the servo's rated pulse range.
                    position, pulse_us = servo.servo_pulse(self._servokit, self._channel(axis), angle)
                    self._log_fn(
                        "info",
                        "cam jog %s -> %.1fdeg (pos %.1f, %.0fus)" % (axis, angle, position, pulse_us),
                    )
                # Clear the reached target so this axis goes quiet on the next wake instead of
                # re-driving and re-logging the SAME angle every ~0.25s forever -- found spamming
                # the journal 2026-09-09: `self._wake.wait(timeout=0.25)` exists so `stop()` is
                # noticed promptly, not to keep re-asserting a stale target on every timeout tick.
                # Only clear if nothing newer arrived mid-move (a real jog() during a slow
                # servoMove sweep) -- compare-and-clear under the lock avoids dropping that.
                with self._lock:
                    if self._target.get(axis) == angle:
                        self._target[axis] = None
