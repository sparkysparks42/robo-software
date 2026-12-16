# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Trapezoidal speed profile for encoder-terminated moves, plus a closed-loop floor under it.

Top-level and **dependency-free on purpose**, exactly like `robot_jog.py` and `drivers/hazard.py`:
`navigation/controller.py` pulls in gpiozero and cannot be imported on a dev box, so the profile
math lives here where `test/test_motion_ramp.py` can exercise it without a robot attached. Do not
import config or hardware from this module -- every tunable arrives as an argument.

WHY THIS EXISTS (2026-08-03)
---------------------------
The open-loop trapezoid commands **PWM**, but what a surface actually needs is a floor on **speed**.
`MOTION_RAMP_MIN_SPEED = 0.6` was picked as "a duty that reliably moves both spin and drive" -- and
it does, on hardwood, where 0.6 turns the tracks at ~3.6 in/s. On deep-pile carpet 0.6 moves the
chassis at approximately zero, and because the profile is distance-based and open-loop it keeps
cutting duty toward that floor on schedule while the tracks grind to a halt.

Measured on the floor 2026-08-03: 4 of 6 regression spins faulted. A -360 deg spin reached 21.859 of
21.877 in -- **99.9%** -- and could not finish the last 0.02 in. Two of the four died inside the
decel leg at 0.85 and 0.60 PWM. A 90 deg spin is only 5.17 in against 4.5 in of ramp_up+ramp_down,
so ~87% of a short spin is ramp and only ~0.7 in ever reaches full PWM.

THE FIX: keep the trapezoid as a **demand**, and put a speed-closed floor underneath it.
`SpinRampAssist` watches measured encoder rate. Below `min_ips` it raises the floor; above
`release_ips` it lets the floor decay back. On hardwood the tracks never fall below `min_ips`, the
boost stays at zero, and the profile is bit-for-bit what it was -- so the anti-slip soft-start and
soft-stop that hardwood needs are untouched, and `SPIN_COAST_COMP_DEG` does not need re-deriving.
On carpet the floor lifts only as far as that surface demands, which is the same "only the current
needed for the surface is applied" principle the launch/breakaway ramp already uses at the *start*
of a move. This is the same idea applied to the rest of it.

BOUNDS (read before widening anything)
--------------------------------------
- The boost is capped (`max_boost`) and can never exceed the **commanded** cruise speed. A caller
  that asks for 0.8 gets at most 0.8; this primitive does not decide it knows better than its
  caller. If a behavior needs more torque, raise the speed it commands.
- Cumulative boosted time per move is capped (`max_assist_sec`). Past it the floor decays to zero
  and the existing stall guard / timeout wins, per the design note in README section 9. That bound
  is about **motor-driver life** (a held stall at high PWM is what killed the 2026-07-12 TB6612),
  not about stall *detection* -- the stall guard reads encoder progress and is entirely independent
  of this module.
- The assist cannot push into a wedge. A wedged chassis whose tracks are slipping reports HIGH
  encoder rate, so the boost decays; a wedged chassis whose tracks are held reports zero progress,
  so the stall guard fires within `SPIN_STALL_WINDOW_SEC` regardless of what duty is applied.
"""

from typing import Optional

__all__ = ["trapezoid_speed", "SpinRampAssist"]


def trapezoid_speed(
    moved: float,
    target: float,
    cruise: float,
    ramp_min: float,
    ramp_up_in: float,
    ramp_down_in: float,
) -> float:
    """Trapezoidal speed profile over an encoder-terminated move (positive magnitude).

    Accelerate ramp_min -> cruise over the first ramp_up_in of travel, hold cruise, then
    decelerate cruise -> ramp_min over the last ramp_down_in before target. Distance-based so
    it self-scales to the real target and is immune to control-loop jitter; if the move is
    shorter than ramp_up_in + ramp_down_in the accel/decel legs overlap and it naturally
    becomes a triangle peaking below cruise. Only meaningful when cruise > ramp_min; otherwise
    returns cruise unchanged (slow moves run constant).

    ramp_min is a DUTY, not a speed, and that is the limitation `SpinRampAssist` exists to cover:
    a duty that reliably moves the robot on one surface can be under the stall point on another.
    """
    cruise = float(cruise)
    ramp_min = float(ramp_min)
    span = cruise - ramp_min
    if span <= 0.0:
        return cruise
    moved = max(0.0, float(moved))
    remaining = max(0.0, float(target) - moved)
    accel = cruise if ramp_up_in <= 1e-9 else ramp_min + span * min(moved / float(ramp_up_in), 1.0)
    decel = cruise if ramp_down_in <= 1e-9 else ramp_min + span * min(remaining / float(ramp_down_in), 1.0)
    return max(ramp_min, min(cruise, accel, decel))


class SpinRampAssist:
    """Closed-loop floor under `trapezoid_speed`, driven by measured encoder rate.

    One instance per controller, `reset()` at the start of every move. `update()` is called once
    per control tick and returns the duty to apply.

    The rate estimate is windowed, NOT per-tick. The control loop runs at ~50 Hz and the encoder
    publishes at ~50 Hz with a worst gap of ~23 ms under motion, so two adjacent ticks routinely
    see the same encoder sample and a per-tick difference would read as a phantom stall.
    `min_window_sec` must stay comfortably above that gap.
    """

    def __init__(
        self,
        min_ips: float,
        release_ips: float,
        boost_per_sec: float,
        decay_per_sec: float,
        max_boost: float,
        max_assist_sec: float,
        min_window_sec: float,
        ema_alpha: float,
    ):
        self._min_ips = float(min_ips)
        self._release_ips = max(float(release_ips), float(min_ips))
        self._boost_per_sec = max(0.0, float(boost_per_sec))
        self._decay_per_sec = max(0.0, float(decay_per_sec))
        self._max_boost = max(0.0, float(max_boost))
        self._max_assist_sec = max(0.0, float(max_assist_sec))
        self._min_window_sec = max(1e-3, float(min_window_sec))
        self._ema_alpha = min(1.0, max(0.0, float(ema_alpha)))
        self._win_ts: Optional[float] = None
        self._win_moved = 0.0
        self._last_ts = 0.0
        self._ips: Optional[float] = None
        self._boost = 0.0
        self._assist_sec = 0.0
        self._peak_boost = 0.0

    def reset(self) -> None:
        self._win_ts = None
        self._win_moved = 0.0
        self._last_ts = 0.0
        self._ips = None
        self._boost = 0.0
        self._assist_sec = 0.0
        self._peak_boost = 0.0

    @property
    def measured_ips(self) -> Optional[float]:
        """Smoothed avg-wheel speed in in/s, or None before the first full window."""
        return self._ips

    @property
    def boost(self) -> float:
        return self._boost

    @property
    def peak_boost(self) -> float:
        return self._peak_boost

    @property
    def assist_sec(self) -> float:
        return self._assist_sec

    def update(
        self,
        now: float,
        moved: float,
        demand: float,
        floor_base: float,
        cruise: float,
        engaged: bool = True,
    ) -> float:
        """Return the duty to apply this tick.

        `demand` is the open-loop trapezoid output, `floor_base` the duty the trapezoid would
        decelerate to (MOTION_RAMP_MIN_SPEED), `cruise` the commanded speed and hard ceiling.

        `engaged=False` keeps the rate estimator and the clock running but returns `demand`
        untouched -- used while the launch/breakaway ramp owns the duty, so the assist inherits a
        warm speed estimate instead of starting blind the instant launch hands over.
        """
        now = float(now)
        moved = max(0.0, float(moved))
        if self._win_ts is None:
            self._win_ts = now
            self._win_moved = moved
            self._last_ts = now
            return float(demand)

        dt_step = max(0.0, now - self._last_ts)
        self._last_ts = now
        window = now - self._win_ts
        if window >= self._min_window_sec:
            raw = max(0.0, moved - self._win_moved) / window
            self._ips = raw if self._ips is None else self._ips + self._ema_alpha * (raw - self._ips)
            self._win_ts = now
            self._win_moved = moved

        if not engaged or self._ips is None:
            return float(demand)

        budget_left = self._assist_sec < self._max_assist_sec
        if budget_left and self._ips < self._min_ips:
            self._boost = min(self._max_boost, self._boost + self._boost_per_sec * dt_step)
        elif not budget_left or self._ips > self._release_ips:
            self._boost = max(0.0, self._boost - self._decay_per_sec * dt_step)
        # between min_ips and release_ips with budget left: hold, so the floor cannot chatter.

        if self._boost > 0.0:
            self._assist_sec += dt_step
            self._peak_boost = max(self._peak_boost, self._boost)

        cruise = float(cruise)
        return min(cruise, max(float(demand), float(floor_base) + self._boost))
