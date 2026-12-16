# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Steering a tracked chassis after a person seen by the camera, shared by follow-me / come-here
(behaviors/follow_me.py) and halloween's chase (behaviors/halloween.py); follow-face (behaviors/tracking.py)
uses plan_drive and stalled for a locked face.

Which person (select_person's lock), then one drive decision per new frame (plan_drive: speed from their
range, the 8x8 hold and obstacle handling, track velocities for their bearing), plus a stall check. Both
behaviors call exactly these functions, so a follow and a halloween chase cannot drift apart; they differ
only in the numbers they pass (stop/resume distance, top speed) and halloween's costume overhang stop.
Commands go out through navigation.steerDrive (gated forward, TTL deadman).
"""

from __future__ import annotations

import math
from typing import Callable, Optional

from config import (
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    CAMERA_CAPTURE_SIZE,
    CAMERA_CX,
    CAMERA_FX,
    FOLLOW_AVOID_ARC_INNER,
    FOLLOW_AVOID_ARC_OUTER,
    FOLLOW_AVOID_BODY_HALF_WIDTH_CM,
    FOLLOW_AVOID_MIN_X_CM,
    FOLLOW_AVOID_PERSON_MARGIN_CM,
    FOLLOW_AVOID_SPEED,
    FOLLOW_FACE_DEADBAND_DEG,
    FOLLOW_FULL_SPEED_RANGE_CM,
    FOLLOW_LOST_SEC,
    FOLLOW_MAX_SPEED,
    FOLLOW_MIN_DRIVE_SPEED,
    FOLLOW_SPIN_ENTER_DEG,
    FOLLOW_SPIN_EXIT_DEG,
    FOLLOW_SPIN_SPEED,
    FOLLOW_STALL_MIN_IN,
    FOLLOW_STALL_SEC,
    FOLLOW_STEER_FULL_DEG,
    FOLLOW_STEER_GAIN,
    FOLLOW_UNRANGED_SPEED,
    PERSON_APPEARANCE_ALPHA,
    PERSON_APPEARANCE_LONE_MAX,
    PERSON_APPEARANCE_MATCH_MAX,
    PERSON_APPEARANCE_UPDATE_MAX,
    PERSON_APPEARANCE_WEIGHT,
    PERSON_LOCK_GATE_DEG,
    PERSON_LOCK_GATE_GROW_DPS,
    PERSON_LOCK_MAX_RANGE_RATE_CMPS,
    PERSON_LOCK_MAX_RATE_DPS,
    PERSON_LOCK_RANGE_SCALE_CM,
    PERSON_LOCK_RATE_SMOOTHING,
    PERSON_LOCK_REACQUIRE_SEC,
    PERSON_MAP_FEET_MARGIN_PX,
    SERVO_TILT,
)
from drivers import servo
from mapping.head_geometry import camera_elevation_deg
from mapping.person_map import floor_range_cm, tof_range_cm
from mapping.tag_map import camera_to_robot_observation
from robot_logging import get_logger
from robot_support import speak_status
from vision import appearance

logger = get_logger("behaviors/person_chase")


def person_bearing_deg(box) -> float:
    """Spin command (robo spin sign: + = CW = right) that faces the box's horizontal centre, from
    the optical axis (CAMERA_CX, not the frame midpoint) and the undistorted focal length."""
    center_x = (box[0] + box[2]) / 2.0
    return math.degrees(math.atan2(center_x - CAMERA_CX, CAMERA_FX))


def pick_target(people, last_bearing_deg, tracking: bool) -> dict:
    """The person to follow (people must be non-empty): the highest detector score (operator, 2026-10-28).
    Scores come in coarse steps, so ties are common: then, while tracking, the one nearest the last
    bearing (a second person walking past does not steal the follow); otherwise the largest box (nearest)."""
    if tracking:
        return max(people, key=lambda d: (d["score"], -abs(person_bearing_deg(d["box"]) - last_bearing_deg)))
    return max(people, key=lambda d: (d["score"], d["box"][3] - d["box"][1]))


def new_lock() -> dict:
    """Per-session state for select_person(). `ts`: when the locked person was last seen. `room_deg`: their
    bearing in room terms (+ = CW, robot spin sign; robot frame when the IMU is unavailable), `rate_dps` its
    smoothed rate; `range_cm` / `range_rate` likewise; `sig`: their appearance fingerprint."""
    return {"ts": None, "room_deg": 0.0, "rate_dps": 0.0, "range_cm": None, "range_rate": 0.0, "sig": None}


def imu_heading_deg(sensorHub):
    """The IMU's free-running heading (math convention, + = CCW), or None. Never the consuming
    pop_heading_delta_deg, which the motion estimator owns."""
    imu = sensorHub.latest_imu() if sensorHub is not None else None
    value = imu.get("heading_deg_total") if imu else None
    return None if value is None else float(value)


def person_range_now(sensorHub, box):
    """person_range_cm for `box` from the latest 8x8 frame at the live tilt, head at home pan (both chases keep
    the head there)."""
    distance_array = sensorHub.latest_distance_array() if sensorHub is not None else None
    tilt = servo.last_requested_angle(SERVO_TILT) or CAM_HOME_TILT_DEG
    return person_range_cm(box, distance_array, tilt, CAM_HOME_PAN_DEG)


def choose_target(holder, people, *, sensorHub, heading_deg, label, now):
    """(target or None, why): select_person on holder["lock"] with ranges from person_range_now, logging why a
    frame gave no target once per change (holder["lock_note"]). The one target choice follow-me, come-here and
    halloween's chase all use."""
    target, why = select_person(
        holder["lock"], people, heading_deg=heading_deg, range_fn=lambda box: person_range_now(sensorHub, box),
        now=now,
    )
    if target is None and why != holder["lock_note"]:
        logger.info("%s: %s", label, why)
    holder["lock_note"] = why if target is None else ""
    return target, why


def select_person(lock, people, *, heading_deg, range_fn, now):
    """(the person to follow or None, why) from this frame's detections, updating `lock` (new_lock()).

    Locked (seen within FOLLOW_LOST_SEC): only someone inside the bearing gate around the predicted room
    bearing counts, however well anyone else scores; the lowest cost there wins (bearing and range error,
    plus appearance). Lost: for PERSON_LOCK_REACQUIRE_SEC only the best appearance match within
    PERSON_APPEARANCE_MATCH_MAX, or a lone person within PERSON_APPEARANCE_LONE_MAX (None while nobody
    matches); otherwise, or with no fingerprints to compare, the highest score. The returned dict is a copy
    with "range_cm" (range_fn(box), may be None) and "bearing_deg"."""
    seen = []
    for d in people:
        bearing = person_bearing_deg(d["box"])
        rng = range_fn(d["box"]) if range_fn is not None else None
        room = bearing if heading_deg is None else bearing - heading_deg
        seen.append((dict(d, bearing_deg=bearing, range_cm=rng), room, _appearance_distance(lock["sig"], d)))
    if not seen:
        return None, "nobody detected"

    active = lock["ts"] is not None and now - lock["ts"] <= FOLLOW_LOST_SEC
    alone = False
    if active:
        dt = max(0.0, now - lock["ts"])
        pred_room = lock["room_deg"] + lock["rate_dps"] * dt
        pred_range = None if lock["range_cm"] is None else lock["range_cm"] + lock["range_rate"] * dt
        gate = PERSON_LOCK_GATE_DEG + PERSON_LOCK_GATE_GROW_DPS * dt
        scored = []
        for entry in seen:
            target, room, app = entry
            err = abs(room - pred_room)
            if err > gate:
                continue
            cost = (err / gate) ** 2
            if pred_range is not None and target["range_cm"] is not None:
                cost += (min(abs(target["range_cm"] - pred_range), 2.0 * PERSON_LOCK_RANGE_SCALE_CM)
                         / PERSON_LOCK_RANGE_SCALE_CM) ** 2
            if app is not None:
                cost += PERSON_APPEARANCE_WEIGHT * app
            scored.append((cost, entry))
        if not scored:
            return None, "%d detected, none inside the %.0f deg lock gate" % (len(seen), gate)
        alone = len(scored) == 1
        entry = min(scored, key=lambda s: s[0])[1]
        why = "locked" if alone else "locked (closest of %d in the gate)" % len(scored)
    elif (
        lock["sig"] is not None
        and lock["ts"] is not None
        and now - lock["ts"] <= PERSON_LOCK_REACQUIRE_SEC
        and any(e[2] is not None for e in seen)
    ):
        best = min((e for e in seen if e[2] is not None), key=lambda e: e[2])
        bar = PERSON_APPEARANCE_LONE_MAX if len(seen) == 1 else PERSON_APPEARANCE_MATCH_MAX
        if best[2] > bar:
            return None, "%d detected, waiting for the lost person (best match %.2f vs %.2f)" % (
                len(seen), best[2], bar)
        entry, alone = best, True
        why = "re-found by appearance %.2f%s" % (best[2], " (alone in view)" if len(seen) == 1 else "")
    else:
        target = pick_target([e[0] for e in seen], 0.0, tracking=False)
        entry = next(e for e in seen if e[0] is target)
        lock.update(sig=None, rate_dps=0.0, range_cm=None, range_rate=0.0)
        why = "highest score %.2f" % target["score"]

    _update_lock(lock, entry, active, alone, now)
    return entry[0], why


def appearance_distance(lock, detection):
    """Appearance distance of a detection from the locked person (0..1), or None without both fingerprints."""
    return _appearance_distance(lock["sig"], detection)


def adopt(lock, detection, *, heading_deg, range_cm, now) -> dict:
    """Lock onto `detection` found some other way (a confirmed search clue), as a fresh sighting; returns the
    target dict select_person() would have."""
    bearing = person_bearing_deg(detection["box"])
    target = dict(detection, bearing_deg=bearing, range_cm=range_cm)
    room = bearing if heading_deg is None else bearing - heading_deg
    _update_lock(lock, (target, room, _appearance_distance(lock["sig"], detection)), False, True, now)
    return target


def _appearance_distance(sig, detection):
    other = detection.get("sig")
    if sig is None or other is None:
        return None
    return appearance.distance(sig, other)


def _update_lock(lock, entry, active, alone, now):
    target, room, app = entry
    rng = target["range_cm"]
    s = PERSON_LOCK_RATE_SMOOTHING
    if active:
        dt = now - lock["ts"]
        if dt >= 0.05:
            rate = max(-PERSON_LOCK_MAX_RATE_DPS, min(PERSON_LOCK_MAX_RATE_DPS, (room - lock["room_deg"]) / dt))
            lock["rate_dps"] = (1.0 - s) * lock["rate_dps"] + s * rate
            if rng is not None and lock["range_cm"] is not None:
                # Step toward the reading at most the rate cap: a one-frame range jump barely moves it, and a
                # bad first reading is still walked off.
                cap = PERSON_LOCK_MAX_RANGE_RATE_CMPS * dt
                step = max(-cap, min(cap, rng - lock["range_cm"]))
                lock["range_rate"] = (1.0 - s) * lock["range_rate"] + s * step / dt
                lock["range_cm"] += step
            elif rng is not None:
                lock["range_cm"] = rng
    else:
        lock.update(rate_dps=0.0, range_rate=0.0, range_cm=rng)
    sig = target.get("sig")
    if sig is not None:
        if lock["sig"] is None:
            lock["sig"] = list(sig)
        elif alone and app is not None and app <= PERSON_APPEARANCE_UPDATE_MAX:
            lock["sig"] = appearance.blend(lock["sig"], sig, PERSON_APPEARANCE_ALPHA)
    lock.update(ts=now, room_deg=room)


def forward_speed(range_cm, *, stop_cm: float, resume_cm=None, holding: bool, max_speed: float = FOLLOW_MAX_SPEED):
    """Forward demand from the person's range (spin centre). 0 inside stop_cm, ramping from
    FOLLOW_MIN_DRIVE_SPEED up to max_speed at FOLLOW_FULL_SPEED_RANGE_CM. With resume_cm, once
    holding it waits until they are past it (hysteresis). Unknown range -> FOLLOW_UNRANGED_SPEED
    (the 8x8 hold still stops it up close)."""
    if range_cm is None:
        return float(min(FOLLOW_UNRANGED_SPEED, max_speed))
    if range_cm <= stop_cm or (holding and resume_cm is not None and range_cm < resume_cm):
        return 0.0
    frac = (range_cm - stop_cm) / max(1.0, FOLLOW_FULL_SPEED_RANGE_CM - stop_cm)
    frac = max(0.0, min(1.0, frac))
    low = min(FOLLOW_MIN_DRIVE_SPEED, max_speed)
    return float(low + frac * (max_speed - low))


def obstacle_plan(hits, person_range_cm):
    """(action, side, note) for the 8x8 hold's hits (detect_forward_overhead_hazard info["hits"]: (x, y, z,
    row, col) from the spin centre, y + = left) while following someone `person_range_cm` away (None =
    unknown). side: + = turn right (CW, the robo spin sign). Actions:
      "clear" - nothing near; "pass" - something only beside the robot on one side: keep going, not toward it;
      "arc"   - something in its path, the other side free: arc that way; "spin" - the same, too close to arc;
      "hold"  - both sides taken, or the hits may be the person: stop, as the hold always did."""
    if not hits:
        return "clear", 0, ""
    if person_range_cm is None:
        return "hold", 0, "8x8 %.0f cm ahead, person range unknown" % hits[0][0]
    near = [h for h in hits if h[0] < person_range_cm - FOLLOW_AVOID_PERSON_MARGIN_CM]
    if len(near) < len(hits):
        return "hold", 0, "8x8 %.0f cm ahead may be the person (%.0f cm)" % (hits[0][0], person_range_cm)
    in_path = [h for h in near if abs(h[1]) <= FOLLOW_AVOID_BODY_HALF_WIDTH_CM]
    left = any(h[1] > 0.0 for h in near)
    right = any(h[1] < 0.0 for h in near)
    min_x = min(h[0] for h in near)
    if left and right:
        if in_path:
            return "hold", 0, "blocked: 8x8 %.0f cm ahead on both sides" % min_x
        return "clear", 0, "walls on both sides, path clear"
    side = -1 if right else 1  # away from the side the hits are on
    where = "right" if right else "left"
    if not in_path:
        return "pass", side, "%s %.0f cm ahead beside the path" % (where, min_x)
    if min_x < FOLLOW_AVOID_MIN_X_CM:
        return "spin", side, "%s %.0f cm ahead in the path, too close to arc" % (where, min_x)
    return "arc", side, "%s %.0f cm ahead in the path" % (where, min_x)


def new_drive() -> dict:
    """Per-session state for plan_drive(): `spinning` (in-place facing turn), `holding` (stopped short of
    them: their range, the 8x8, or an extra stop), `avoid` (the last obstacle_plan action, logged on change),
    `said_blocked` ("Something is in my way" already said for this obstacle)."""
    return {"spinning": False, "holding": False, "avoid": None, "said_blocked": False}


def plan_drive(
    drive,
    *,
    label: str,
    bearing_deg: float,
    range_cm,
    stop_cm: float,
    resume_cm,
    max_speed: float,
    close: bool,
    close_info: dict,
    extra_stop: Optional[Callable[[], Optional[str]]] = None,
):
    """(left, right) track velocities for one new frame of a person at bearing_deg / range_cm, updating
    `drive` (new_drive()). The one drive decision follow-me, come-here and halloween's chase all use:

    1. forward_speed(range) with the caller's stop/resume distances and top speed;
    2. the 8x8 hold (`close`, `close_info` from halloween._close_ahead) through obstacle_plan: drive on past a
       wall beside it, arc/spin round something in its path toward the free side, else hold (saying "Something
       is in my way" once when the hits are plainly not the person and it wanted to move);
    3. `extra_stop()`, asked only while still moving forward: a reason string stops it (halloween's costume
       overhang), None carries on;
    4. avoid_command for an avoidance, else steer_command (spins in place when far off-axis)."""
    speed = forward_speed(range_cm, stop_cm=stop_cm, resume_cm=resume_cm, holding=drive["holding"],
                          max_speed=max_speed)
    action, side, note = "clear", 0, ""
    if close:
        hits = close_info.get("hits") or []
        action, side, note = obstacle_plan(hits, range_cm) if hits else ("hold", 0, "8x8 hold")
    if action != drive["avoid"]:
        if action != "clear" or drive["avoid"] is not None:
            logger.info("%s: obstacle %s%s", label, action, " (%s)" % note if note else "")
        drive["avoid"] = action
    if action == "hold":
        if note.startswith("blocked") and speed > 0.0 and not drive["said_blocked"]:
            speak_status("Something is in my way")
            drive["said_blocked"] = True
        speed = 0.0
    elif action == "clear":
        drive["said_blocked"] = False
    stop_note = extra_stop() if (extra_stop is not None and speed > 0.0) else None
    if stop_note:
        speed = 0.0
    if action in ("pass", "arc", "spin") and speed > 0.0:
        # Driving toward them past something the 8x8 sees: around it rather than stopped behind it.
        cmd, spinning = avoid_command(action, side, bearing_deg, speed, drive["spinning"])
    else:
        cmd, spinning = steer_command(bearing_deg, speed, drive["spinning"])
    holding = speed <= 0.0
    if holding and not drive["holding"]:
        logger.info(
            "%s: holding (range %s cm, 8x8 %s cm ahead%s)", label,
            "?" if range_cm is None else "%.0f" % range_cm,
            "-" if not close else "%.0f" % close_info["min_x_cm"],
            "; %s" % stop_note if stop_note else "",
        )
    drive.update(spinning=spinning, holding=holding)
    return cmd


def avoid_command(action, side, bearing_deg: float, speed: float, spinning: bool):
    """((left, right), spinning) for an obstacle_plan action other than "clear"/"hold": "pass" steers at the
    person, never toward the obstacle's side, at no more than FOLLOW_AVOID_SPEED; "arc" drives the outer track
    FOLLOW_AVOID_ARC_OUTER and the inner FOLLOW_AVOID_ARC_INNER; "spin" turns in place."""
    if action == "pass":
        bearing = min(bearing_deg, 0.0) if side < 0 else max(bearing_deg, 0.0)
        return steer_command(bearing, min(speed, FOLLOW_AVOID_SPEED), spinning)
    if action == "arc":
        cmd = (FOLLOW_AVOID_ARC_OUTER, FOLLOW_AVOID_ARC_INNER) if side > 0 else (
            FOLLOW_AVOID_ARC_INNER, FOLLOW_AVOID_ARC_OUTER)
        return cmd, False
    return ((FOLLOW_SPIN_SPEED, -FOLLOW_SPIN_SPEED) if side > 0 else (-FOLLOW_SPIN_SPEED, FOLLOW_SPIN_SPEED)), True


def steer_command(bearing_deg: float, speed: float, spinning: bool):
    """((left, right), spinning) for a person at bearing_deg (+ = right) and a forward demand.

    Far off-axis (> FOLLOW_SPIN_ENTER_DEG, or still > FOLLOW_SPIN_EXIT_DEG once spinning) or
    stopped and off by more than FOLLOW_FACE_DEADBAND_DEG: spin in place toward them. Otherwise a
    differential drive: the inside track slows by FOLLOW_STEER_GAIN at FOLLOW_STEER_FULL_DEG."""
    off = abs(bearing_deg)
    if (spinning and off > FOLLOW_SPIN_EXIT_DEG) or off > FOLLOW_SPIN_ENTER_DEG or (
        speed <= 0.0 and off > FOLLOW_FACE_DEADBAND_DEG
    ):
        s = float(FOLLOW_SPIN_SPEED)
        # robo spin + = CW = right: left track forward, right track back.
        return ((s, -s) if bearing_deg > 0 else (-s, s)), True
    if speed <= 0.0:
        return (0.0, 0.0), False
    turn = max(-1.0, min(1.0, bearing_deg / FOLLOW_STEER_FULL_DEG))
    inner = speed * (1.0 - FOLLOW_STEER_GAIN * abs(turn))
    return ((speed, inner) if turn > 0 else (inner, speed)), False


def person_range_cm(box, distance_array, tilt_deg: float, pan_deg: float):
    """Range (cm from the spin centre) to the person in `box` (capture pixels): from their feet on
    the floor when the box bottom is in frame, else from the 8x8 zones under the box (up close the
    feet drop out of view at home tilt). None if neither works."""
    w, h = CAMERA_CAPTURE_SIZE
    x1, _, x2, y2 = (float(v) for v in box)
    bearing = person_bearing_deg(box)
    rng = None
    if y2 < h - PERSON_MAP_FEET_MARGIN_PX:
        rng = floor_range_cm(y2, bearing, camera_elevation_deg(tilt_deg))
    if rng is None:
        rng = tof_range_cm(box, w, h, distance_array)
    if rng is None:
        return None
    robot_range, _, _ = camera_to_robot_observation(rng, bearing, None, pan_deg)
    return float(robot_range)


def encoder_inches(sensorHub):
    enc = sensorHub.latest_encoder() if sensorHub is not None else None
    if not enc:
        return None
    try:
        return (float(enc["left_inches"]) + float(enc["right_inches"])) / 2.0
    except (KeyError, TypeError, ValueError):
        return None


def stalled(state, sensorHub, now, driving_forward: bool) -> bool:
    """True after FOLLOW_STALL_SEC of forward demand with < FOLLOW_STALL_MIN_IN of track travel
    (wedged on something the gate cannot see). Any non-forward tick resets the window. Uses
    state["stall_ref"]."""
    if not driving_forward:
        state["stall_ref"] = None
        return False
    inches = encoder_inches(sensorHub)
    if inches is None:
        return False
    ref = state["stall_ref"]
    if ref is None or abs(inches - ref[1]) >= FOLLOW_STALL_MIN_IN:
        state["stall_ref"] = (now, inches)
        return False
    return now - ref[0] >= FOLLOW_STALL_SEC
