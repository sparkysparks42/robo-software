# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Chassis orientation / tip-over detection from the ICM-20948 accelerometer.

The committed tip STATE (`TiltTracker`'s upright/tilted/on_back/... label) is REPORT ONLY: no
consumer may gate motion on it. It commits ~1 s late (EMA + dwell), and the journal saying so
afterwards is its whole point. (2026-07-30)

The one motion gate here is `TiltStopGate` (TODO §1, SAF-9, 2026-11-05). It reads the daemon's
FAST tilt (`fast_tilt_deg`: robosense's `imu.tilt.fast_tau_sec` 0.1 s EMA, no dwell), never the
committed state. On a first jog test (2026-11-05) the 0.5 s `tilt_deg` let the chassis reach 26 deg
before a 12 deg stop; the fast angle crosses 12 deg ~0.25 s sooner on a step. Samples without the
fast fields (the Python acquisition backend) fall back to `tilt_deg`. `navigation/controller.py`
uses it to brake forward motion (`TILT_STOP_*` in config.py). Nothing in this module imports `navigation`.

Pure math: no hardware imports, no `monotonic()`. `dt` is passed in by the caller (the IMU reader
thread), which is what makes the whole thing unit-testable against recorded samples.

## Signs -- the trap

An accelerometer measures *specific force*, not acceleration, so at rest it reads **+1 g along
whichever chassis axis is pointing at the sky**. In the chassis frame (forward / left / up):

    pose                       fx (fwd)   fy (left)   fz (up)
    upright                        0          0         +1
    on its front (nose down)      -1          0          0
    on its back (nose up)         +1          0          0
    on its left side               0         -1          0
    on its right side              0         +1          0
    inverted                       0          0         -1

## Thresholds are measured, not guessed

From InfluxDB `imu` history on 2026-07-30 (upright until ~16:00 EDT, a sustained abnormal tilt
16:00-18:59, then a real fall onto its back):

    pose                    ax      ay       az      |a|      tilt
    upright               + 800   - 600   +16270   0.995g     3.6 deg
    "weird tilt"          +3050   + 320   +15980   0.993g    11   deg
    on its back           +9156   + 400   +13435   0.993g    34   deg

The real tip-over sits at **34 deg** raw (31.7 deg against the upright reference), so an upright
cone of 35 deg -- which looks entirely reasonable on paper -- would have classified that actual fall
as `upright`. Hence the small 5 deg upright cone in `config.py`; `test/test_tilt.py` pins all three
of these poses as regressions and is what will stop you widening it back toward 35 deg.

The *tipped* threshold is a separate policy knob and was raised to 46 deg on 2026-08-01 (operator
decision, after all four faces were confirmed correct on hardware). A face is named only past
46 deg; below that the chassis reports `tilted`, which is still abnormal and still logs at warning
level. So the 31.7 deg fall above now reads `tilted` rather than `on_back` -- reported, but not
named.

Upright measures 3.6 deg rather than 0 because the board is not mounted perfectly level. Tilt is
therefore measured against a stored upright reference vector (`IMU_TILT_UPRIGHT_REF_RAW`) rather
than against raw +Z, so every threshold means what it says.
"""

from __future__ import annotations

from math import acos, atan2, cos, degrees, sin, sqrt
from typing import Dict, Optional, Tuple

TIP_UPRIGHT = "upright"
TIP_TILTED = "tilted"
TIP_ON_BACK = "on_back"
TIP_ON_FRONT = "on_front"
TIP_LEFT_SIDE = "left_side"
TIP_RIGHT_SIDE = "right_side"
TIP_INVERTED = "inverted"
TIP_UNKNOWN = "unknown"

# Stable integer codes for InfluxDB graphing (a string tag cannot be plotted as a series).
TIP_CODES = {
    TIP_UNKNOWN: -1,
    TIP_UPRIGHT: 0,
    TIP_TILTED: 1,
    TIP_ON_BACK: 2,
    TIP_ON_FRONT: 3,
    TIP_LEFT_SIDE: 4,
    TIP_RIGHT_SIDE: 5,
    TIP_INVERTED: 6,
}

#: Every state that is not "sitting normally on its tracks".
TIP_ABNORMAL = frozenset(
    {TIP_TILTED, TIP_ON_BACK, TIP_ON_FRONT, TIP_LEFT_SIDE, TIP_RIGHT_SIDE, TIP_INVERTED}
)


def tip_code(state: str) -> int:
    return TIP_CODES.get(state, -1)


def _axis(sample: Tuple[float, float, float], spec: Tuple[int, float]) -> float:
    index, sign = spec
    return float(sample[int(index)]) * float(sign)


def apply_axis_map(ax, ay, az, forward, left, up) -> Tuple[float, float, float]:
    """Map raw (ax, ay, az) onto the chassis (forward, left, up) frame.

    `forward`/`left`/`up` are each an (index, sign) pair -- see IMU_ACCEL_AXIS_* in config.py.
    """
    sample = (ax, ay, az)
    return _axis(sample, forward), _axis(sample, left), _axis(sample, up)


def classify_orientation(
    fx: float,
    fy: float,
    fz: float,
    *,
    upright_max_deg: float,
    tipped_min_deg: float,
    inverted_min_deg: float,
) -> Tuple[str, float]:
    """Classify a chassis-frame gravity vector. Returns (label, tilt_deg).

    tilt_deg is the angle between the chassis "up" axis and gravity: 0 = level, 90 = on a side,
    180 = upside down. Bands: upright -> tilted -> directional tip states -> inverted.
    """
    magnitude = sqrt(fx * fx + fy * fy + fz * fz)
    if magnitude <= 1e-9:
        return TIP_UNKNOWN, 0.0

    cos_tilt = max(-1.0, min(1.0, fz / magnitude))
    tilt_deg = degrees(acos(cos_tilt))

    if tilt_deg <= float(upright_max_deg):
        return TIP_UPRIGHT, tilt_deg
    if tilt_deg >= float(inverted_min_deg):
        return TIP_INVERTED, tilt_deg
    if tilt_deg < float(tipped_min_deg):
        # Off level enough to be worth reporting, not far enough to call it a tip-over. This is the
        # band the real 2026-07-30 pre-fall pose (11 deg) sat in for ~3 hours.
        return TIP_TILTED, tilt_deg

    # Past the tip threshold: name the face it is resting on. Whichever horizontal axis carries more
    # of gravity wins; its sign says which end/side is now pointing up.
    if abs(fx) >= abs(fy):
        return (TIP_ON_BACK if fx > 0.0 else TIP_ON_FRONT), tilt_deg
    return (TIP_RIGHT_SIDE if fy > 0.0 else TIP_LEFT_SIDE), tilt_deg


class TiltTracker:
    """Filters raw accelerometer samples into a committed orientation state.

    Pipeline: raw -> g -> upright-reference rotation -> dt-aware EMA -> gravity-magnitude gate ->
    classify -> hysteresis -> dwell -> commit.

    `update()` returns a transition record on the sample where the state commits, else None. It
    never logs and never formats strings -- it runs inside the 100 Hz IMU thread under its lock.
    """

    def __init__(
        self,
        *,
        lsb_per_g: float = 16384.0,
        axis_forward: Tuple[int, float] = (0, 1.0),
        axis_left: Tuple[int, float] = (1, 1.0),
        axis_up: Tuple[int, float] = (2, 1.0),
        upright_ref_raw: Optional[Tuple[float, float, float]] = None,
        tau_sec: float = 0.5,
        gravity_tol_g: float = 0.25,
        upright_max_deg: float = 15.0,
        tipped_min_deg: float = 25.0,
        hysteresis_deg: float = 5.0,
        inverted_min_deg: float = 145.0,
        dwell_sec: float = 0.75,
        unknown_after_sec: float = 3.0,
    ):
        self.lsb_per_g = float(lsb_per_g) if float(lsb_per_g) > 0.0 else 16384.0
        self.axis_forward = (int(axis_forward[0]), float(axis_forward[1]))
        self.axis_left = (int(axis_left[0]), float(axis_left[1]))
        self.axis_up = (int(axis_up[0]), float(axis_up[1]))
        self.tau_sec = max(0.0, float(tau_sec))
        self.gravity_tol_g = max(0.01, float(gravity_tol_g))
        self.upright_max_deg = float(upright_max_deg)
        self.tipped_min_deg = max(float(tipped_min_deg), float(upright_max_deg))
        self.hysteresis_deg = max(0.0, float(hysteresis_deg))
        self.inverted_min_deg = float(inverted_min_deg)
        self.dwell_sec = max(0.0, float(dwell_sec))
        self.unknown_after_sec = max(0.0, float(unknown_after_sec))

        # Rotation that takes the measured upright gravity vector onto (0, 0, 1), so a level robot
        # reads ~0 deg instead of the ~3.6 deg its mounting offset would otherwise produce.
        self._ref_pitch_rad, self._ref_roll_rad = self._reference_angles(upright_ref_raw)

        self._filtered: Optional[Tuple[float, float, float]] = None
        self._state = TIP_UNKNOWN
        self._tilt_deg = 0.0
        self._gravity_ok = False
        self._held_sec = 0.0
        self._candidate: Optional[str] = None
        self._candidate_sec = 0.0
        self._reject_sec = 0.0

    def _reference_angles(self, upright_ref_raw) -> Tuple[float, float]:
        if not upright_ref_raw:
            return 0.0, 0.0
        fx, fy, fz = apply_axis_map(
            float(upright_ref_raw[0]) / self.lsb_per_g,
            float(upright_ref_raw[1]) / self.lsb_per_g,
            float(upright_ref_raw[2]) / self.lsb_per_g,
            self.axis_forward,
            self.axis_left,
            self.axis_up,
        )
        magnitude = sqrt(fx * fx + fy * fy + fz * fz)
        if magnitude <= 1e-9:
            return 0.0, 0.0
        return atan2(fx, fz), atan2(fy, fz)

    def _apply_reference(self, fx: float, fy: float, fz: float) -> Tuple[float, float, float]:
        """Small-angle de-rotation of the mounting offset. The reference tilt is a few degrees, so
        successive planar rotations about the left and forward axes are exact enough and much
        cheaper than a full rotation matrix."""
        if self._ref_pitch_rad == 0.0 and self._ref_roll_rad == 0.0:
            return fx, fy, fz
        cp, sp = cos(self._ref_pitch_rad), sin(self._ref_pitch_rad)
        fx, fz = fx * cp - fz * sp, fx * sp + fz * cp
        cr, sr = cos(self._ref_roll_rad), sin(self._ref_roll_rad)
        fy, fz = fy * cr - fz * sr, fy * sr + fz * cr
        return fx, fy, fz

    def update(self, ax_raw, ay_raw, az_raw, dt) -> Optional[Dict[str, object]]:
        dt = max(0.0, float(dt))

        fx, fy, fz = apply_axis_map(
            float(ax_raw) / self.lsb_per_g,
            float(ay_raw) / self.lsb_per_g,
            float(az_raw) / self.lsb_per_g,
            self.axis_forward,
            self.axis_left,
            self.axis_up,
        )
        fx, fy, fz = self._apply_reference(fx, fy, fz)

        # dt-aware EMA rather than a fixed alpha: the IMU rate swings 92 -> 62 Hz under motion, and
        # a fixed alpha would shift the filter's corner frequency exactly when the robot is moving.
        if self._filtered is None or self.tau_sec <= 0.0 or dt <= 0.0:
            self._filtered = (fx, fy, fz)
        else:
            alpha = dt / (self.tau_sec + dt)
            px, py, pz = self._filtered
            self._filtered = (
                px + alpha * (fx - px),
                py + alpha * (fy - py),
                pz + alpha * (fz - pz),
            )

        gx, gy, gz = self._filtered
        magnitude = sqrt(gx * gx + gy * gy + gz * gz)
        self._gravity_ok = abs(magnitude - 1.0) <= self.gravity_tol_g
        self._held_sec += dt

        if not self._gravity_ok:
            # Linear acceleration is contaminating the reading (braking, a full-PWM launch, an
            # impact). Hold whatever we last committed; only give up after a sustained stretch.
            self._reject_sec += dt
            self._candidate = None
            self._candidate_sec = 0.0
            if self._state != TIP_UNKNOWN and self._reject_sec >= self.unknown_after_sec:
                return self._commit(TIP_UNKNOWN)
            return None

        self._reject_sec = 0.0

        upright_max = self.upright_max_deg
        inverted_min = self.inverted_min_deg
        if self._state == TIP_UPRIGHT:
            # Sticky upright: leave only past the widened cone, re-enter at the nominal one.
            upright_max += self.hysteresis_deg
        elif self._state == TIP_INVERTED:
            inverted_min -= self.hysteresis_deg

        candidate, tilt_deg = classify_orientation(
            gx,
            gy,
            gz,
            upright_max_deg=upright_max,
            tipped_min_deg=self.tipped_min_deg,
            inverted_min_deg=inverted_min,
        )
        self._tilt_deg = tilt_deg

        if candidate == self._state:
            self._candidate = None
            self._candidate_sec = 0.0
            return None

        if candidate != self._candidate:
            self._candidate = candidate
            self._candidate_sec = 0.0
        self._candidate_sec += dt
        if self._candidate_sec < self.dwell_sec:
            return None

        return self._commit(candidate)

    def _commit(self, new_state: str) -> Dict[str, object]:
        previous, held = self._state, self._held_sec
        self._state = new_state
        self._held_sec = 0.0
        self._candidate = None
        self._candidate_sec = 0.0
        gx, gy, gz = self._filtered or (0.0, 0.0, 0.0)
        return {
            "from": previous,
            "to": new_state,
            "tilt_deg": self._tilt_deg,
            "held_sec": held,
            "fx": gx,
            "fy": gy,
            "fz": gz,
        }

    def state(self) -> Dict[str, object]:
        gx, gy, gz = self._filtered or (0.0, 0.0, 0.0)
        return {
            "tip_state": self._state,
            "tip_code": tip_code(self._state),
            "tilt_deg": self._tilt_deg,
            "tip_ok": self._gravity_ok,
            "tip_held_sec": self._held_sec,
            "tip_fx": gx,
            "tip_fy": gy,
            "tip_fz": gz,
        }


# --- Tilt safety stop (TODO §1, SAF-9) --------------------------------------------------------

TILT_STOP_REASON = "tilt"
TILT_STOP_STALE_REASON = "tilt_imu_stale"


def tilt_raised_side(fy: float, fz: float, min_roll_deg: float) -> str:
    """Which track is up: "left", "right", or "both" when the roll is too small to tell.

    Chassis frame as in the module docstring: +fy is gravity along the LEFT axis, i.e. the left side
    is pointing up. A tilt with the left side raised means the left track is on the obstacle, which
    `navigation.runtime.hazard_turn_deg` reads as "hazard on the left" and turns right, away from it.
    """
    roll_deg = degrees(atan2(float(fy), float(fz))) if (fy or fz) else 0.0
    if abs(roll_deg) < float(min_roll_deg):
        return "both"
    return "left" if roll_deg > 0.0 else "right"


class TiltStopGate:
    """Should forward motion stop because the chassis is tilting? Pure; one call per control tick.

    Input is the IMU sample dict (`hub.latest_imu()`): its own monotonic `ts`, and either the fast
    tilt (`fast_tilt_deg`, `fast_tilt_ok`, `fast_fx/fy/fz`) or, without it, the 0.5 s tracker's
    `tilt_deg`, `tip_ok` and `tip_fx/fy/fz`. `source` on the hazard says which was used.

    - No usable sample (None, no `ts`, no tilt) this tick: the last good sample is used while it
      is still within `max_age_sec` by its OWN timestamp (a torn shm read returns None, 2026-11-05);
      past that, fail closed (`tilt_imu_stale`, SAF-5). The caller only applies this to forward motion.
    - The gravity gate rejects the sample (braking, a launch, an impact): the angle is not trusted.
      Nothing changes: the dwell timer is held, and a tripped gate STAYS tripped.
    - `tilt >= stop_deg` continuously for `dwell_sec`: trips (`tilt`), and LATCHES. It clears only
      after the trusted angle has stayed below `clear_deg` for `clear_sec`. Without the latch, a
      chassis rocking back under 12 deg for a tick let the next forward keepalive drive (2026-11-05).

    Returns a hazard dict shaped like the controller's other safety stops, or None.
    """

    def __init__(
        self,
        *,
        stop_deg: float,
        dwell_sec: float,
        max_age_sec: float,
        side_min_roll_deg: float,
        clear_deg: Optional[float] = None,
        clear_sec: float = 0.0,
    ):
        self.stop_deg = float(stop_deg)
        self.clear_deg = min(self.stop_deg, float(stop_deg if clear_deg is None else clear_deg))
        self.clear_sec = max(0.0, float(clear_sec))
        self._tripped: Optional[Dict[str, object]] = None
        self._below_since: Optional[float] = None
        self._last_good: Optional[Dict[str, object]] = None
        self.dwell_sec = max(0.0, float(dwell_sec))
        self.max_age_sec = max(0.0, float(max_age_sec))
        self.side_min_roll_deg = max(0.0, float(side_min_roll_deg))
        self._over_since: Optional[float] = None
        self.last_tilt_deg: Optional[float] = None
        self.last_source: Optional[str] = None
        self.samples_seen = 0

    def reset(self) -> None:
        self._over_since = None
        self._tripped = None
        self._below_since = None

    @property
    def tripped(self) -> bool:
        return self._tripped is not None

    @staticmethod
    def _usable(imu: Optional[Dict[str, object]]) -> bool:
        if not imu or imu.get("ts") is None:
            return False
        return imu.get("fast_tilt_deg") is not None or imu.get("tilt_deg") is not None

    def update(self, imu: Optional[Dict[str, object]], now: float) -> Optional[Dict[str, object]]:
        if self._usable(imu):
            self._last_good = imu
        elif self._last_good is not None:
            imu = self._last_good  # its own ts decides whether it is still fresh, below
        ts = imu.get("ts") if imu else None
        fast = bool(imu) and imu.get("fast_tilt_deg") is not None  # type: ignore[union-attr]
        prefix, ok_key = ("fast_", "fast_tilt_ok") if fast else ("tip_", "tip_ok")
        tilt = imu.get("fast_tilt_deg" if fast else "tilt_deg") if imu else None
        age = (float(now) - float(ts)) if ts is not None else None  # type: ignore[arg-type]
        if imu is None or tilt is None or age is None or age > self.max_age_sec:
            self._over_since = None
            self._below_since = None
            return {
                "reason": TILT_STOP_STALE_REASON,
                "side": "both",
                "age_sec": float(age) if age is not None else -1.0,
                "threshold_sec": self.max_age_sec,
                "has_tilt": tilt is not None,
            }
        self.samples_seen += 1
        tilt_deg = float(tilt)  # type: ignore[arg-type]
        self.last_tilt_deg = tilt_deg
        self.last_source = "fast" if fast else "tracker"
        if not bool(imu.get(ok_key, True)):
            return dict(self._tripped) if self._tripped is not None else None
        if self._tripped is not None:
            if tilt_deg >= self.clear_deg:
                self._below_since = None
            else:
                if self._below_since is None:
                    self._below_since = float(now)
                if float(now) - self._below_since >= self.clear_sec:
                    self._tripped = None
                    self._below_since = None
                    self._over_since = None
                    return None
        elif tilt_deg < self.stop_deg:
            self._over_since = None
            return None
        if self._over_since is None:
            self._over_since = float(now)
        held = float(now) - self._over_since
        if self._tripped is None and held < self.dwell_sec:
            return None
        fx = float(imu.get(prefix + "fx", 0.0) or 0.0)  # type: ignore[arg-type]
        fy = float(imu.get(prefix + "fy", 0.0) or 0.0)  # type: ignore[arg-type]
        fz = float(imu.get(prefix + "fz", 0.0) or 0.0)  # type: ignore[arg-type]
        self._tripped = {
            "reason": TILT_STOP_REASON,
            "source": self.last_source,
            "side": tilt_raised_side(fy, fz, self.side_min_roll_deg),
            "tilt_deg": tilt_deg,
            "threshold_deg": self.stop_deg,
            "clear_deg": self.clear_deg,
            "held_sec": held,
            "pitch_deg": degrees(atan2(fx, fz)) if (fx or fz) else 0.0,
            "roll_deg": degrees(atan2(fy, fz)) if (fy or fz) else 0.0,
        }
        return dict(self._tripped)
