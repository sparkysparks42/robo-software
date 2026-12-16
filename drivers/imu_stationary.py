# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Stationary detection for gyro-bias tracking on the ICM-20948.

Audit reference: audits/2026-09-20-heading.md, option 1 ("stationary-gated bias tracking on the
existing raw path"). This module answers one question every sample: is the chassis confidently at
rest right now? It says nothing about *what* to do with that answer -- `drivers/ICM20948.py` uses
it to gate gyro-bias calibration/tracking; nothing here touches heading or motion.

Pure math: no hardware imports, no `monotonic()`. `dt` is passed in by the caller, same discipline
as `drivers/tilt.py::TiltTracker`, which this module borrows its dt-aware-EMA/dwell/hysteresis shape
from directly.

## Why variance, not raw value

Gyro bias is unknown at the point this runs (that's the whole reason it needs calibrating), so "is
gz close to zero" is not a usable test -- a biased gz can sit anywhere. Variance over a short window
is bias-agnostic: it measures how much the signal is *moving around*, regardless of where it's
centered, which is exactly the "is the sensor detecting real angular-rate/linear-accel change, or
just riding its own fixed offset" question. The accel-norm check uses the same idea; it additionally
relies on the true offset being 1g rather than 0, but only the spread around whatever it's centered
at matters for the variance test itself.

## Asymmetric dwell (enter slow, exit fast)

A false "still stationary" reading during the first samples of real motion is the dangerous
direction -- it would let bias calibration/tracking keep running against contaminated data. A false
"not stationary" during a real stationary window only costs a slightly later bias update. So commit
to `stationary=True` only after `enter_dwell_sec` of sustained quiet, but drop back to `False` after
only `exit_dwell_sec` (default 0 -- immediate) on the first sample that fails the quiet test.
"""

from __future__ import annotations

from typing import Dict, Optional


class StationaryGate:
    """Classifies "confidently at rest" from gyro-rate and accel-norm variance.

    `update()` must be called on every IMU sample, in order, with that sample's own `dt` -- same
    calling convention as `TiltTracker.update()`. `is_stationary()` reflects the last-committed
    state; `state()` exposes it plus the current std-dev estimates for telemetry/tuning visibility.
    """

    def __init__(
        self,
        *,
        gyro_lsb_per_dps: float = 131.0,
        accel_lsb_per_g: float = 16384.0,
        gyro_std_dps: float = 0.05,
        accel_std_g: float = 0.02,
        variance_tau_sec: float = 0.3,
        enter_dwell_sec: float = 1.0,
        exit_dwell_sec: float = 0.0,
    ):
        self.gyro_lsb_per_dps = float(gyro_lsb_per_dps) if float(gyro_lsb_per_dps) > 0.0 else 131.0
        self.accel_lsb_per_g = float(accel_lsb_per_g) if float(accel_lsb_per_g) > 0.0 else 16384.0
        self.gyro_std_dps = max(0.0, float(gyro_std_dps))
        self.accel_std_g = max(0.0, float(accel_std_g))
        self.variance_tau_sec = max(0.0, float(variance_tau_sec))
        self.enter_dwell_sec = max(0.0, float(enter_dwell_sec))
        self.exit_dwell_sec = max(0.0, float(exit_dwell_sec))

        # EMA of x and x^2 for both signals; variance = E[x^2] - E[x]^2.
        self._gz_mean: Optional[float] = None
        self._gz_sq_mean: float = 0.0
        self._accel_mean: Optional[float] = None
        self._accel_sq_mean: float = 0.0

        self._gyro_std_dps_now = 0.0
        self._accel_std_g_now = 0.0

        self._stationary = False
        self._candidate: Optional[bool] = None
        self._candidate_sec = 0.0

    @staticmethod
    def _ema(prev: Optional[float], value: float, alpha: float) -> float:
        if prev is None:
            return value
        return prev + alpha * (value - prev)

    def update(self, ax_raw, ay_raw, az_raw, gz_raw, dt, gz_bias_raw: Optional[float] = None) -> None:
        """`gz_bias_raw`, when given, is the caller's current best gyro-bias estimate (raw units).

        Variance alone cannot tell a real, smooth, constant-rate rotation apart from a fixed
        (as-yet-unknown) sensor offset -- both look like zero variance. That's fine during the
        initial bootstrap calibration, where there IS no bias estimate yet and variance-only
        detection is what the audit's option 1 specifies ("reject/restart startup calibration
        when gyro variance ... indicates motion"). But once a bias estimate exists, a slow
        deliberate turn must not be allowed to look stationary just because it's smooth -- that's
        the audit's explicit "critical false-stationarity test". So once `gz_bias_raw` is passed,
        ALSO require the EMA-filtered rate measured against that reference to stay under the same
        threshold. This reuses `_gz_mean` (already tracked below) rather than a second filter.
        """
        dt = max(0.0, float(dt))
        first = self._gz_mean is None
        alpha = 0.0 if (self.variance_tau_sec <= 0.0 or dt <= 0.0) else dt / (self.variance_tau_sec + dt)

        gz_dps = float(gz_raw) / self.gyro_lsb_per_dps
        accel_g = ((float(ax_raw) ** 2 + float(ay_raw) ** 2 + float(az_raw) ** 2) ** 0.5) / self.accel_lsb_per_g

        # Locally-typed (never None) rather than reading self._gz_mean etc. back after the
        # assignment below -- both branches always produce a definite float, but the attributes
        # themselves stay Optional[float] (None until the first sample) for external callers.
        if first:
            gz_mean = gz_dps
            gz_sq_mean = gz_dps * gz_dps
            accel_mean = accel_g
            accel_sq_mean = accel_g * accel_g
        else:
            gz_mean = self._ema(self._gz_mean, gz_dps, alpha)
            gz_sq_mean = self._ema(self._gz_sq_mean, gz_dps * gz_dps, alpha)
            accel_mean = self._ema(self._accel_mean, accel_g, alpha)
            accel_sq_mean = self._ema(self._accel_sq_mean, accel_g * accel_g, alpha)
        self._gz_mean, self._gz_sq_mean = gz_mean, gz_sq_mean
        self._accel_mean, self._accel_sq_mean = accel_mean, accel_sq_mean

        gz_var = max(0.0, gz_sq_mean - gz_mean * gz_mean)
        accel_var = max(0.0, accel_sq_mean - accel_mean * accel_mean)
        self._gyro_std_dps_now = gz_var ** 0.5
        self._accel_std_g_now = accel_var ** 0.5

        if first:
            # One sample can't establish variance -- treat as "not yet decided" rather than
            # committing on zero-information.
            self._candidate = None
            self._candidate_sec = 0.0
            return

        quiet = self._gyro_std_dps_now <= self.gyro_std_dps and self._accel_std_g_now <= self.accel_std_g
        if quiet and gz_bias_raw is not None:
            bias_dps = float(gz_bias_raw) / self.gyro_lsb_per_dps
            corrected_rate_dps = gz_mean - bias_dps
            if abs(corrected_rate_dps) > self.gyro_std_dps:
                quiet = False

        if quiet == self._stationary:
            # Already at the state this sample implies -- nothing to dwell toward.
            self._candidate = None
            self._candidate_sec = 0.0
            return

        if self._candidate != quiet:
            self._candidate = quiet
            self._candidate_sec = 0.0
        self._candidate_sec += dt

        dwell = self.enter_dwell_sec if quiet else self.exit_dwell_sec
        if self._candidate_sec < dwell:
            return

        self._stationary = quiet
        self._candidate = None
        self._candidate_sec = 0.0

    def is_stationary(self) -> bool:
        return self._stationary

    def state(self) -> Dict[str, object]:
        return {
            "stationary": self._stationary,
            "stationary_gyro_std_dps": self._gyro_std_dps_now,
            "stationary_accel_std_g": self._accel_std_g_now,
        }


def bias_needs_recal(imu_snapshot: Optional[Dict[str, object]]) -> bool:
    """One-line accessor so behavior code doesn't duplicate `ICM20948Reader.latest()`'s field name.

    Centralizes the "does the bias need attention soon" read, per this repo's funnel-through-one-
    function convention. A missing/empty snapshot reads as "no" -- a behavior with no IMU data has
    bigger problems than a stale bias.
    """
    if not imu_snapshot:
        return False
    return bool(imu_snapshot.get("bias_needs_recal", False))
