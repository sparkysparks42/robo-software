# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Forward cliff/obstacle classification from the two downward-pitched VL53L4CDs.

Pure math: no hardware imports, no `monotonic()`, no config imports (thresholds are passed in).
That is what lets both the motion gate and the web page call the SAME function -- see below -- and
what makes it testable on a dev box with no robot attached, exactly like `drivers/tilt.py`.

## Why this is its own module

The logic used to live inline in `NavigationController._detect_proximity_hazard`. It was lifted out
on 2026-08-01 so the web UI could display the hazard state without reimplementing it. **A
reimplementation would have been a bug factory**: the display would silently drift from the real
gate at every future threshold change, and a "FWD: CLEAR" badge that disagrees with the controller
is worse than no badge at all. One function, two callers.

## Forward only -- and that is deliberate

`_detect_proximity_hazard` bails out before calling this for any command that is not forward
motion, so reverse and spin are never gated. That is not an oversight: **both proximity sensors face
forward and pitch down**, so they carry no information about what is behind or beside the robot.
Gating reverse on a forward-facing sensor would be theatre. The consequence is recorded across
`AGENTS.md` and `README.md`: reverse is unguarded, which is why the jog reverse hold cap is tighter
than the forward one.

A visible side effect, confirmed on hardware 2026-08-01 and accepted as correct: a tipped-over robot
refuses forward drive but still spins and reverses. Nothing reads tip state -- the tipped chassis
simply aims these sensors at nothing useful, which reads as a cliff.

## The hazards

- **floor_sensor_error** -- a sensor that failed to read (status < 0, as both sensor backends publish a
  failed read) or is missing from the sample. Not a cliff: a cliff is a live sensor seeing no floor,
  and behaviors back up and turn away from one. A broken sensor sees nothing, so the robot stops
  instead (`floor_sensor_fault`, used by the floor-sensor watchdog and the motion-command gate).
- **cliff** -- the floor fell away, or the reading is unusable. An INVALID reading counts as a cliff:
  when in doubt about the floor, stop. This is also what a tipped or lifted robot produces.
- **obstacle** -- something solid is within the stop distance.

A sensor error wins over a cliff, and a cliff over an obstacle, because driving off an edge is less
recoverable than a bump.
"""

from __future__ import annotations

from typing import Any, Dict, Optional

#: The hazard kinds, as they appear at the front of the `reason` string.
HAZARD_CLIFF = "cliff"
HAZARD_OBSTACLE = "obstacle"
HAZARD_SENSOR_ERROR = "floor_sensor_error"


def _readings(prox: Dict[str, Any]):
    """Pull the left/right readings out of a sensor-hub proximity sample.

    The hub reports `sensors: {left: ..., right: ...}`; the fallback single-sensor shape is what
    older callers and the bench harness produce.
    """
    sensors = prox.get("sensors") or {str(prox.get("sensor", "front")): prox}
    return sensors.get("left"), sensors.get("right")


def is_floor_sensor_error(reading) -> bool:
    """A failed read: both backends publish one as status < 0 (`ProximitySample.status`)."""
    if reading is None:
        return False
    try:
        return int(reading.get("status", 0)) < 0
    except (TypeError, ValueError):
        return True


def floor_sensor_errors(prox: Dict[str, Any]) -> Dict[str, str]:
    """{side: "read error" | "missing"} for each floor sensor that is not working.

    A side is "missing" only in the two-sensor shape (`sensors: {...}`): a sensor that never came up
    or dropped out is left out of it, and its silence must not read as a clear floor.
    """
    out: Dict[str, str] = {}
    if prox.get("sensors") is not None:
        left, right = _readings(prox)
        for name, reading in (("left", left), ("right", right)):
            if reading is None:
                out[name] = "missing"
            elif is_floor_sensor_error(reading):
                out[name] = "read error"
    elif is_floor_sensor_error(prox):
        out[str(prox.get("sensor", "front"))] = "read error"
    return out


def floor_sensor_fault(prox: Optional[Dict[str, Any]], age_sec: Optional[float], max_age_sec: float) -> Optional[str]:
    """Why the floor sensors cannot be trusted, or None when both are working.

    "no data", "stale (0.83 s)", or per side "left read error" / "right missing". A cliff or an
    obstacle is not a fault: those are working sensors seeing something.
    """
    if prox is None or age_sec is None:
        return "no data"
    if float(age_sec) > float(max_age_sec):
        return f"stale ({float(age_sec):.2f} s)"
    errors = floor_sensor_errors(prox)
    if not errors:
        return None
    return ", ".join(f"{side} {why}" for side, why in sorted(errors.items()))


class FloorGlitchFilter:
    """Rides out short floor-sensor dropouts.

    A side that fails (read error or missing) for less than `glitch_sec` keeps its last good reading,
    as SensorHub's per-sensor cache does for a not-ready poll, so one bad read does not stop the
    robot. Past that it is a fault. One instance per consumer (the motion thread, the roam loop, the
    watchdog): each keeps its own last-good cache. The caller passes `now`, which keeps this module
    free of clocks.
    """

    def __init__(self, glitch_sec: float):
        self._glitch_sec = float(glitch_sec)
        self._last_good: Dict[str, Dict[str, Any]] = {}
        self._bad_since: Dict[str, float] = {}

    def filter(self, prox: Optional[Dict[str, Any]], now: float):
        """(prox with glitching sides filled from their last good reading, fault detail or None).

        The fault detail names each side failing for `glitch_sec` or more, or with no good reading
        to fall back on. `prox` None passes through as (None, None): staleness is the caller's check.
        """
        if prox is None:
            return None, None
        errors = floor_sensor_errors(prox)
        sensors = prox.get("sensors")
        if sensors is not None:
            for name in ("left", "right"):
                if name not in errors and sensors.get(name) is not None:
                    self._last_good[name] = sensors[name]
                    self._bad_since.pop(name, None)
        if not errors:
            return prox, None
        faults = []
        filled = dict(sensors) if sensors is not None else None
        for name, why in sorted(errors.items()):
            since = self._bad_since.setdefault(name, float(now))
            good = self._last_good.get(name)
            if filled is not None and good is not None and float(now) - since < self._glitch_sec:
                filled[name] = good
            else:
                faults.append(f"{name} {why}")
        if not faults:
            out = dict(prox)
            out["sensors"] = filled
            return out, None
        return prox, ", ".join(faults)


def _is_edge(reading, edge_distance_cm: float) -> bool:
    """Cliff test. An INVALID reading counts: when in doubt about the floor, stop."""
    if reading is None:
        return False
    if not bool(reading.get("valid", False)):
        return True
    distance_cm = float(reading.get("distance_cm", -1.0))
    return distance_cm < 0.0 or distance_cm >= float(edge_distance_cm)


def _is_obstacle(reading, stop_distance_cm: float) -> bool:
    if reading is None or not bool(reading.get("valid", False)):
        return False
    distance_cm = float(reading.get("distance_cm", -1.0))
    return distance_cm >= 0.0 and distance_cm <= float(stop_distance_cm)


def classify_sensor_states(
    prox: Optional[Dict[str, Any]],
    *,
    edge_distance_cm: float,
    stop_distance_cm: float,
) -> Dict[str, Dict[str, Any]]:
    """Per-sensor view of the same judgement `classify_forward_hazard` makes, for display.

    The gate returns ONE winning hazard because it only needs to decide whether to stop. An operator
    watching the sensors needs to see both sides independently -- left can be over an edge while
    right is against a chair leg. Both functions call the same `_is_edge` / `_is_obstacle`
    predicates, so the readout cannot disagree with the gate about a given sensor.

    Returns {"left": {...}, "right": {...}} with `distance_cm`, `valid` and `state`, where state is
    "error" | "cliff" | "obstacle" | "ok" | "unknown" (no reading plumbed through). Error wins over
    cliff and cliff over obstacle, matching the gate's precedence.
    """
    left, right = _readings(prox) if prox is not None else (None, None)
    states = {}
    for name, reading in (("left", left), ("right", right)):
        if reading is None:
            states[name] = {"distance_cm": -1.0, "valid": False, "state": "unknown"}
            continue
        if is_floor_sensor_error(reading):
            state = "error"
        elif _is_edge(reading, edge_distance_cm):
            state = HAZARD_CLIFF
        elif _is_obstacle(reading, stop_distance_cm):
            state = HAZARD_OBSTACLE
        else:
            state = "ok"
        states[name] = {
            "distance_cm": float(reading.get("distance_cm", -1.0)),
            "valid": bool(reading.get("valid", False)),
            "state": state,
        }
    return states


def classify_forward_hazard(
    prox: Optional[Dict[str, Any]],
    *,
    edge_distance_cm: float,
    stop_distance_cm: float,
) -> Optional[Dict[str, Any]]:
    """Return a hazard dict blocking forward motion, or None if forward is clear.

    The returned dict is the payload the controller logs as `stopped_for_safety` and the web page
    renders: `reason` (`cliff_left` / `obstacle_right` / ... , with `_both` for a two-sided cliff),
    `side`, the offending `distance_cm`, and the `threshold_cm` it was judged against.

    `prox` of None means "no reading at all" and returns None rather than a hazard: a missing sample
    is a sensor/plumbing problem, and callers already treat absent proximity data separately. An
    *invalid* reading, by contrast, is a live sensor saying it cannot see the floor -- that is a
    cliff.
    """
    if prox is None:
        return None

    errors = floor_sensor_errors(prox)
    if errors:
        side = "both" if len(errors) > 1 else next(iter(errors))
        return {
            "reason": HAZARD_SENSOR_ERROR,
            "side": side,
            "distance_cm": -1.0,
            "threshold_cm": 0.0,
            "detail": ", ".join(f"{s} {why}" for s, why in sorted(errors.items())),
        }

    left, right = _readings(prox)

    left_edge = _is_edge(left, edge_distance_cm)
    right_edge = _is_edge(right, edge_distance_cm)
    if left_edge or right_edge:
        side = "both" if (left_edge and right_edge) else ("left" if left_edge else "right")
        reading = left if left_edge else right
        return {
            "reason": f"{HAZARD_CLIFF}_{side}",
            "side": side,
            "distance_cm": float(reading.get("distance_cm", -1.0)) if reading is not None else -1.0,
            "threshold_cm": float(edge_distance_cm),
        }

    left_obstacle = _is_obstacle(left, stop_distance_cm)
    right_obstacle = _is_obstacle(right, stop_distance_cm)
    if left_obstacle or right_obstacle:
        if left_obstacle and right_obstacle:
            # Report the CLOSER of the two -- it is the one that will be hit first.
            left_distance = float(left.get("distance_cm", 1e9)) if left is not None else 1e9
            right_distance = float(right.get("distance_cm", 1e9)) if right is not None else 1e9
            side = "left" if left_distance <= right_distance else "right"
        else:
            side = "left" if left_obstacle else "right"
        reading = left if side == "left" else right
        return {
            "reason": f"{HAZARD_OBSTACLE}_{side}",
            "side": side,
            "distance_cm": float(reading.get("distance_cm", -1.0)) if reading is not None else -1.0,
            "threshold_cm": float(stop_distance_cm),
        }

    return None
