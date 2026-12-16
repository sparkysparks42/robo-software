# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Pure-math dynamics helpers for Documentation/BALANCE_PLAN.md (dynamic drive stability), Phases 1-3.

Top-level and **dependency-free on purpose**, exactly like `motion_ramp.py` and `drivers/tilt.py`:
`navigation/controller.py` pulls in gpiozero and cannot be imported on a dev box, so this module
lives here where `test/test_motion_dynamics.py` can exercise it without a robot attached. Do not
import config or hardware from this module -- every tunable arrives as an argument.

Phases 1-3 ship (see Documentation/BALANCE_PLAN.md section 5's file table for the full Phases 1-4 roster --
`SurfaceProfile` is Phase 4 and is deliberately not stubbed out here):

- `StallModel` (Phase 1) -- a demand-relative generalization of the existing absolute "no progress
  in N seconds" stall guards (`PRIMITIVE_DRIVE_STALL_*` / `SPIN_STALL_*` in config.py), so a
  gentler decel/launch ramp cannot false-trip it.
- `PitchEstimator` + `LongitudinalAccelEstimator` + `compute_theta_eff` (Phase 1) -- the telemetry
  trio behind theta_eff (Documentation/BALANCE_PLAN.md section 1.2), which is what the whole plan optimises.
  Report-only, same posture as `drivers/tilt.py`: nothing here gates motion.
- `ApproachGovernor` (Phase 2) -- tapers a speed cap against 8x8 forward clearance. Can only ever
  lower the cap it returns (Documentation/BALANCE_PLAN.md invariant 2); never authorises motion.
- `JerkLimiter` (Phase 3) -- slew-rate-limits commanded duty so a duty change is no longer an
  instantaneous step.
"""

from __future__ import annotations

from math import atan, atan2, degrees
from typing import Optional

__all__ = [
    "StallModel",
    "PitchEstimator",
    "LongitudinalAccelEstimator",
    "compute_theta_eff",
    "ApproachGovernor",
    "JerkLimiter",
    "GRAVITY_IN_PER_S2",
    "voltage_compensation_gain",
    "motor_voltage_duty_cap",
    "apply_duty_cap",
]

#: Standard gravity, in inches/s^2 (9.80665 m/s^2). Physical constant, not a tunable -- kept here
#: rather than in config.py so callers don't need to import config just to convert units.
GRAVITY_IN_PER_S2 = 386.089


def voltage_compensation_gain(voltage_v: Optional[float], ref_v: float, max_gain: float) -> float:
    """Duty multiplier that holds motor drive voltage (duty x battery V) at its `ref_v` level.

    PWM duty sets only a FRACTION of the pack voltage, so the same duty delivers less torque as the
    battery sags. Returns ref_v / voltage_v, clamped to [1.0, max_gain]: never boosts above nominal
    on a healthy pack (no gain above `ref_v`), and is capped so a failing pack cannot drive a huge
    overdrive. Returns 1.0 (no compensation) for a missing or non-positive reading -- an unreadable
    battery must never change motor output.
    """
    if voltage_v is None:
        return 1.0
    v = float(voltage_v)
    if v <= 0.0 or float(ref_v) <= 0.0:
        return 1.0
    return max(1.0, min(float(max_gain), float(ref_v) / v))


def motor_voltage_duty_cap(voltage_v: Optional[float], max_motor_v: float, unknown_v: float) -> float:
    """Largest duty magnitude that keeps the motor's average voltage (duty x pack V) at or under
    `max_motor_v`: 1.0 at or below it, max_motor_v / voltage_v above. A missing or non-positive
    reading is treated as `unknown_v` (the worst-case pack) -- unlike voltage_compensation_gain,
    this is a protection limit, so an unreadable battery must fail toward the safe side.
    """
    v = float(voltage_v) if voltage_v is not None else 0.0
    if v <= 0.0:
        v = float(unknown_v)
    if v <= float(max_motor_v) or v <= 0.0:
        return 1.0
    return float(max_motor_v) / v


def apply_duty_cap(left: float, right: float, cap: float) -> tuple[float, float]:
    """Scale (left, right) together so neither magnitude exceeds `cap`, preserving their ratio
    (a plain per-side clamp would flatten an arc or a MOTOR_*_SCALE-style trim into a straight
    line). Unchanged when both are already within the cap."""
    peak = max(abs(float(left)), abs(float(right)))
    if peak <= cap or peak <= 0.0:
        return float(left), float(right)
    k = cap / peak
    return float(left) * k, float(right) * k


class StallModel:
    """Demand-relative stall detector.

    Generalizes the existing absolute stall guards (`PRIMITIVE_DRIVE_STALL_MIN_PROGRESS_IN`/
    `_WINDOW_SEC` in `_handle_drive_distance`/`_handle_arc_distance`, `SPIN_STALL_MIN_PROGRESS_IN`/
    `_WINDOW_SEC` in `_handle_spin`) into one that scales with the ACTUAL commanded ramp, per
    Documentation/BALANCE_PLAN.md Phase 1: "make the detector consume the same profile the ramp generates."

    `expected_in` accumulates `|applied_duty| * full_speed_ips * dt` every tick -- what the move
    "should" have covered by now if the surface offered no resistance at all. A slow ramp (a soft
    launch, a jerk-limited decel) commands low duty and therefore accumulates low `expected_in`,
    so it cannot false-trip the ratio check the way an absolute "less than X inches in Y seconds"
    window could -- immune to ramp shape by construction. Once `expected_in` clears `arm_min_in`
    (too little commanded to judge yet, below it), a real stall shows up as `measured_in` badly
    lagging `expected_in`, independent of how slow the commanded ramp itself is.

    One instance per controller move, `reset()` at the start of every move (same lifecycle as
    `motion_ramp.SpinRampAssist`). `update()` is called once per control tick with the duty that
    was actually applied since the last tick; `check()` is called with the measured progress since
    the move started and returns a fault-detail dict once armed and the ratio drops below
    `progress_ratio`, else `None`.
    """

    def __init__(
        self,
        progress_ratio: float,
        arm_min_in: float,
        recent_window_sec: float = 0.0,
        recent_min_in: float = 0.0,
    ):
        self._progress_ratio = max(0.0, float(progress_ratio))
        self._arm_min_in = max(0.0, float(arm_min_in))
        self._recent_window_sec = max(0.0, float(recent_window_sec))
        self._recent_min_in = max(0.0, float(recent_min_in))
        self._expected_in = 0.0
        self._elapsed_sec = 0.0
        self._history: list[tuple[float, float]] = []

    def reset(self) -> None:
        self._expected_in = 0.0
        self._elapsed_sec = 0.0
        self._history = []

    @property
    def expected_inches(self) -> float:
        return self._expected_in

    def update(self, applied_duty: float, full_speed_ips: float, dt_sec: float) -> float:
        """Advance the expected-progress integral by one control tick; returns the running total."""
        dt = max(0.0, float(dt_sec))
        self._elapsed_sec += dt
        self._expected_in += abs(float(applied_duty)) * abs(float(full_speed_ips)) * dt
        return self._expected_in

    def _recent_progress_in(self, measured_in: float) -> Optional[float]:
        """Progress made over the trailing window, or None until a full window has elapsed."""
        now = self._elapsed_sec
        self._history.append((now, abs(float(measured_in))))
        cutoff = now - self._recent_window_sec
        while len(self._history) > 1 and self._history[1][0] <= cutoff:
            self._history.pop(0)
        if self._history[0][0] > cutoff:
            return None
        return self._history[-1][1] - self._history[0][1]

    def check(self, measured_in: float) -> Optional[dict]:
        """Return `{"expected_in", "measured_in", "ratio"}` once a stall is armed and detected, else None.

        The cumulative ratio alone cannot tell a slow-but-moving chassis from a stuck one: on carpet
        the tracks move at a fraction of the model's ideal speed, so measured/expected decays steadily
        and eventually crosses any threshold. When `recent_window_sec` is set, a low ratio only faults
        if the chassis also gained less than `recent_min_in` over that trailing window.
        """
        if self._expected_in < self._arm_min_in:
            return None
        ratio = abs(float(measured_in)) / self._expected_in
        recent = self._recent_progress_in(measured_in) if self._recent_window_sec > 0.0 else None
        if ratio >= self._progress_ratio:
            return None
        if self._recent_window_sec > 0.0 and (recent is None or recent >= self._recent_min_in):
            return None
        return {"expected_in": self._expected_in, "measured_in": float(measured_in), "ratio": ratio}


class PitchEstimator:
    """Complementary-filtered chassis pitch (nose-down positive, degrees) from gyro + accel.

    Dependency-free: every input arrives already resolved into the chassis (forward, up) frame by
    the caller (see `IMU_ACCEL_AXIS_*` / `IMU_GYRO_AXIS_PITCH` in config.py) -- this class does no
    axis remapping and does not read raw IMU registers, so it has no opinion on which physical
    register is which.

    Per Documentation/BALANCE_PLAN.md section 2: this is feedforward-dominant work, and the IMU here is used "to
    measure the result and trim the budget, not to close a fast loop" -- report-only, same posture
    as `drivers/tilt.py`. Nothing here gates motion.

    `update()` derives its own dt from consecutive calls' `ts` (like `LongitudinalAccelEstimator`),
    NOT a fixed EMA alpha and NOT the IMU driver's own inter-sample `dt` -- see Documentation/BALANCE_PLAN.md
    section 2.1: `IMU_POLL_HZ` is not steady under load (139-172 Hz measured under `robo scan` vs a
    225 Hz target), and a caller that polls `imu_reader.latest()` slower than the driver's own
    internal thread would under-integrate the gyro rate if it only ever saw the driver's tiny
    inter-sample `dt` -- using the actual wall-clock gap between calls to THIS estimator instead
    means a slow or jittery caller still integrates the right total rotation, at the cost of
    zero-order-holding the latest rate sample across that gap (a fair approximation given the gyro
    rate changes little over one telemetry tick).
    """

    def __init__(self, tau_sec: float):
        self._tau_sec = max(1e-3, float(tau_sec))
        self._pitch_deg = 0.0
        self._pitch_rate_dps = 0.0
        self._last_ts: Optional[float] = None

    def reset(self, pitch_deg: float = 0.0) -> None:
        self._pitch_deg = float(pitch_deg)
        self._pitch_rate_dps = 0.0
        self._last_ts = None

    @property
    def pitch_deg(self) -> float:
        return self._pitch_deg

    @property
    def pitch_rate_dps(self) -> float:
        return self._pitch_rate_dps

    def update(
        self,
        ts: float,
        gyro_pitch_dps: float,
        accel_forward_g: float,
        accel_up_g: float,
        encoder_ax_g: float,
    ) -> float:
        """Advance the filter to wall-clock `ts`; returns the updated pitch estimate.

        `encoder_ax_g` is `LongitudinalAccelEstimator`'s output (chassis-forward-positive, in g)
        and is subtracted from the raw accelerometer forward reading before the accel-only pitch
        angle is computed, per Documentation/BALANCE_PLAN.md section 2.1: "an accelerometer-derived pitch that
        has the encoder-derived longitudinal acceleration subtracted out." Without this, a hard
        launch or brake reads as a large accel-only pitch even on a level, rigid floor, because an
        accelerometer measures specific force and cannot on its own distinguish "gravity says I'm
        tilted" from "I'm linearly accelerating" -- exactly the ambiguity a complementary filter
        would otherwise fold straight back into the estimate it is supposed to correct.
        """
        ts = float(ts)
        dt_sec = 0.0 if self._last_ts is None else max(0.0, ts - self._last_ts)
        self._last_ts = ts
        self._pitch_rate_dps = float(gyro_pitch_dps)
        gyro_pitch_deg = self._pitch_deg + self._pitch_rate_dps * dt_sec

        corrected_forward_g = float(accel_forward_g) - float(encoder_ax_g)
        # atan2, not asin/acos: stays well-behaved (no divide-by-zero, correct quadrant) even
        # upside down or on a side, though the small-angle range this project actually cares about
        # never approaches those poles. Sign: drivers/tilt.py's calibrated pose table records
        # accel_forward = -1g nose-down (on its front) / +1g nose-up (on its back), so nose-down
        # pitch (this class's positive direction) is -accel_forward at zero linear accel.
        accel_pitch_deg = degrees(atan2(-corrected_forward_g, float(accel_up_g)))

        alpha = 1.0 if dt_sec <= 0.0 else self._tau_sec / (self._tau_sec + dt_sec)
        self._pitch_deg = alpha * gyro_pitch_deg + (1.0 - alpha) * accel_pitch_deg
        return self._pitch_deg


class LongitudinalAccelEstimator:
    """dt-aware d(speed)/dt from successive encoder avg-position samples, in g.

    Differentiating position TWICE (once to speed, once more to acceleration) amplifies any
    small timing/quantization jitter in the encoder reads enormously -- confirmed on hardware
    2026-09-17: with no smoothing at all, a stationary or gently-moving robot produced
    `accel_x_g` readings of +-1.5-1.9g, physically impossible for a chassis whose top speed is
    ~0.15 m/s. A single EMA pole smooths the intermediate speed estimate before the second
    differencing step.

    Like `PitchEstimator`, the smoothing pole is expressed as a TIME CONSTANT (`tau_sec`) and the
    per-call alpha is derived fresh from the actual elapsed `dt`, NOT a fixed per-tick coefficient
    -- a fixed alpha would move the filter's corner frequency whenever the caller's sampling rate
    changes (Documentation/BALANCE_PLAN.md section 2.1's warning about IMU_POLL_HZ applies here too, and the
    first version of this class got this wrong: it took a plain `ema_alpha` and applied it
    per-call regardless of dt).

    Feeds `PitchEstimator`'s gravity-vs-acceleration disambiguation (see its own docstring) and is
    itself one of the telemetry fields Documentation/BALANCE_PLAN.md Phase 1 ships (`a_x`, part of theta_eff) --
    both consumers read the SAME filtered value; there is no separate raw/filtered copy of it.
    """

    def __init__(self, tau_sec: float, gravity_in_per_s2: float = GRAVITY_IN_PER_S2):
        self._tau_sec = max(1e-3, float(tau_sec))
        self._g = max(1e-6, float(gravity_in_per_s2))
        self.reset()

    def reset(self) -> None:
        self._last_ts: Optional[float] = None
        self._last_pos_in: Optional[float] = None
        self._filtered_ips: Optional[float] = None

    @property
    def filtered_ips(self) -> Optional[float]:
        return self._filtered_ips

    def update(self, ts: float, avg_position_in: float) -> float:
        """Return the current longitudinal acceleration estimate, in g (chassis-forward-positive)."""
        ts = float(ts)
        avg_position_in = float(avg_position_in)
        if self._last_ts is None:
            self._last_ts = ts
            self._last_pos_in = avg_position_in
            return 0.0
        dt = ts - self._last_ts
        self._last_ts = ts
        if dt <= 1e-6:
            return 0.0
        raw_ips = (avg_position_in - float(self._last_pos_in)) / dt
        self._last_pos_in = avg_position_in
        prev_filtered = self._filtered_ips
        if prev_filtered is None:
            filtered_ips = raw_ips
        else:
            # Standard dt-aware EMA: alpha (weight on the fresh sample) grows toward 1 as dt grows
            # past tau_sec (a stale filtered value should defer to a fresh-enough reading) and
            # shrinks toward 0 as dt shrinks below tau_sec (heavier smoothing at a fast tick rate).
            alpha = dt / (dt + self._tau_sec)
            filtered_ips = prev_filtered + alpha * (raw_ips - prev_filtered)
        self._filtered_ips = filtered_ips
        if prev_filtered is None:
            return 0.0
        return ((filtered_ips - prev_filtered) / dt) / self._g


def compute_theta_eff(
    pitch_estimator: PitchEstimator,
    accel_estimator: LongitudinalAccelEstimator,
    *,
    ts: float,
    gyro_pitch_dps: float,
    accel_forward_g: float,
    accel_up_g: float,
    encoder_avg_position_in: float,
) -> dict:
    """Advance both Phase 1 estimators by one sample and return theta_eff + its inputs.

    Stays dependency-free by taking already-resolved chassis-frame values -- the caller does its
    own axis-map lookup (see `IMU_ACCEL_AXIS_*`/`IMU_GYRO_AXIS_PITCH` in config.py) before calling
    this, the same division of labor `PitchEstimator.update` itself already documents.
    `pitch_estimator`/`accel_estimator` are stateful and persist across calls -- construct one
    pair per process (see `navigation.controller.NavigationController`), not one per call, and
    call this from exactly one place so the filters advance once per sample, not twice.
    """
    accel_x_g = accel_estimator.update(ts, encoder_avg_position_in)
    pitch_deg = pitch_estimator.update(ts, gyro_pitch_dps, accel_forward_g, accel_up_g, accel_x_g)
    # theta_eff = atan(a_x / g) + chassis_pitch (Documentation/BALANCE_PLAN.md section 1.2) -- accel_x_g is
    # already normalized by g, so no further division is needed here.
    theta_eff_deg = degrees(atan(accel_x_g)) + pitch_deg
    return {
        "pitch_deg": pitch_deg,
        "pitch_rate_dps": pitch_estimator.pitch_rate_dps,
        "accel_x_g": accel_x_g,
        "theta_eff_deg": theta_eff_deg,
    }


class ApproachGovernor:
    """Speed cap from 8x8 forward clearance (Documentation/BALANCE_PLAN.md Phase 2).

    `update()` returns a value in `[creep_speed, 1.0]` that a caller MULTIPLIES its own commanded
    speed by -- it never authorises motion or raises a cap beyond what the caller already asked
    for (Documentation/BALANCE_PLAN.md invariant 2: "the governor may only ever lower the speed cap").

    Two distinct kinds of "not seeing" are handled differently, per the plan's own distinction:

    - An empty forward corridor (no 8x8 hits) is CLEAR, or the head is pointed away -- either way
      the caller should already be passing a clearance of `float("inf")` (or anything past
      `taper_far_cm`) for this case, not `None`. See Documentation/BALANCE_PLAN.md Phase 2's "coverage fails
      OPEN, deliberately": an off-forward head produces fewer hits, not wrong ones, so it must
      read as clear, not as a reason to slow down.
    - A genuinely STALE or missing frame (`frame_age_sec` is `None`, or exceeds `max_age_sec`) is
      the opposite: real data has stopped arriving, so the cap DECAYS toward `creep_speed` over
      time (never snapping instantly, never rising) until fresh data returns.

    A fresh, in-range reading LOWERS the cap immediately (a closer wall must not wait on a rate
    limit) but only RAISES it at `release_per_sec` -- the 5 Hz-vs-50 Hz rule in Documentation/BALANCE_PLAN.md
    section 3: "the governor cannot chase a 5 Hz signal at 50 Hz." Calling `update()` every control
    tick with the SAME still-cached clearance value (because the 8x8 itself has not produced a new
    frame yet) is what makes the cap naturally HOLD between frames -- the same taper target is
    recomputed and comes out unchanged, with no separate "is this a new frame" bookkeeping needed.
    """

    def __init__(
        self,
        *,
        taper_far_cm: float,
        taper_near_cm: float,
        creep_speed: float,
        release_per_sec: float,
        decay_per_sec: float,
        max_age_sec: float,
    ):
        self._taper_far_cm = max(0.0, float(taper_far_cm))
        self._taper_near_cm = max(0.0, float(taper_near_cm))
        self._creep_speed = min(1.0, max(0.0, float(creep_speed)))
        self._release_per_sec = max(0.0, float(release_per_sec))
        self._decay_per_sec = max(0.0, float(decay_per_sec))
        self._max_age_sec = max(0.0, float(max_age_sec))
        self._cap = 1.0
        self._last_ts: Optional[float] = None

    def reset(self) -> None:
        self._cap = 1.0
        self._last_ts = None

    @property
    def cap(self) -> float:
        return self._cap

    def _taper_target(self, clearance_cm: float) -> float:
        if clearance_cm >= self._taper_far_cm:
            return 1.0
        if clearance_cm <= self._taper_near_cm:
            return self._creep_speed
        span_cm = max(1e-6, self._taper_far_cm - self._taper_near_cm)
        frac = (clearance_cm - self._taper_near_cm) / span_cm
        return self._creep_speed + frac * (1.0 - self._creep_speed)

    def update(self, ts: float, clearance_cm: Optional[float], frame_age_sec: Optional[float]) -> float:
        """Advance to wall-clock `ts`; returns the current speed cap in `[creep_speed, 1.0]`."""
        ts = float(ts)
        dt = 0.0 if self._last_ts is None else max(0.0, ts - self._last_ts)
        self._last_ts = ts

        if frame_age_sec is None or float(frame_age_sec) > self._max_age_sec:
            self._cap = max(self._creep_speed, self._cap - self._decay_per_sec * dt)
            return self._cap

        target = self._taper_target(float(clearance_cm))
        if target <= self._cap:
            self._cap = target  # lowering in response to fresh data is immediate
        else:
            self._cap = min(target, self._cap + self._release_per_sec * dt)
        return self._cap


class JerkLimiter:
    """Slew-rate limiter on commanded duty (Documentation/BALANCE_PLAN.md Phase 3).

    Bounds `|d(duty)/dt|` so a duty change is no longer an instantaneous step -- see section 1.2's
    magnitude budget (holding `theta_eff <= 5deg` needs `a <= 0.86 m/s^2`, which costs under 0.2s
    and about a centimetre of stopping distance at this robot's top speed). Two independently
    tunable rates because the plan's own priority is asymmetric: "Decel is the priority; accel is
    cosmetic per the operator, and it gets the limiter for free."

    Stateful (`reset()` per move, same lifecycle as `motion_ramp.SpinRampAssist`); `update()` is
    called once per control tick with the caller's own demanded duty and returns the duty this
    tick is actually allowed to move toward that demand by.
    """

    def __init__(self, accel_per_sec: float, decel_per_sec: float):
        self._accel_per_sec = max(0.0, float(accel_per_sec))
        self._decel_per_sec = max(0.0, float(decel_per_sec))
        self._duty = 0.0

    def reset(self, duty: float = 0.0) -> None:
        self._duty = float(duty)

    @property
    def duty(self) -> float:
        return self._duty

    def update(self, dt_sec: float, demand: float) -> float:
        """Slew `self.duty` toward `demand` by at most one tick's worth of the applicable rate.

        Which rate applies is judged by whether `|demand|` is growing or shrinking relative to the
        CURRENT duty, not by sign -- a demand that reverses sign (e.g. a stop-then-reverse) is
        still magnitude-decreasing through zero first, the same physical event as a plain stop, and
        only starts "accelerating" again once past zero into the new direction.
        """
        dt_sec = max(0.0, float(dt_sec))
        demand = float(demand)
        decelerating = abs(demand) < abs(self._duty)
        max_step = (self._decel_per_sec if decelerating else self._accel_per_sec) * dt_sec
        delta = demand - self._duty
        if abs(delta) <= max_step:
            self._duty = demand
        else:
            self._duty += max_step if delta > 0.0 else -max_step
        return self._duty
