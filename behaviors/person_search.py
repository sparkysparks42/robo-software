# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Finding a person follow-me / come-here lost, from clues instead of a blind sweep (operator, 2026-10-28:
"take clues to try and find the person").

Pure bookkeeping; behaviors/follow_me.py does the turning and looking. Everything is in ROOM bearings (+ = CW,
the robo spin sign): camera bearing minus the IMU's free-running heading (person_chase.imu_heading_deg), so a
clue keeps its direction while the robot turns. Without the IMU, follow-me keeps the facing itself from the
turns it commanded.

A clue is (room bearing, weight, time, kind); its weight fades with PERSON_SEARCH_CLUE_TAU_SEC:
  - "last seen" / "heading": where the lock last saw them, and where they were walking to;
  - "weak":     a person under the bar (the stream's grey "?" boxes);
  - "turn":     a detection in a frame taken during a search turn (its bearing is approximate);
  - "rejected": a detection the lock turned down (not clearly them, or not the only candidate).
Evidence at a bearing sums the clues near it; a direction looked at and found empty damps the clues that were
already there (newer ones count in full). The next look goes to the strongest direction; with nothing left
above PERSON_SEARCH_MIN_EVIDENCE it sweeps the way the person was moving. A weak clue seen
PERSON_SEARCH_CONFIRM_HITS times in one spot during one look is taken as the person.
"""

from __future__ import annotations

import math

from behaviors.person_chase import person_bearing_deg
from config import (
    FOLLOW_SEARCH_MAX_DEG,
    FOLLOW_SEARCH_STEP_DEG,
    PERSON_APPEARANCE_LONE_MAX,
    PERSON_SEARCH_CHECKED_HALF_DEG,
    PERSON_SEARCH_CHECKED_KEEP,
    PERSON_SEARCH_CLUE_SIGMA_DEG,
    PERSON_SEARCH_CLUE_TAU_SEC,
    PERSON_SEARCH_CONFIRM_DEG,
    PERSON_SEARCH_CONFIRM_HITS,
    PERSON_SEARCH_HEADING_WEIGHT,
    PERSON_SEARCH_LAST_SEEN_WEIGHT,
    PERSON_SEARCH_LEAD_SEC,
    PERSON_SEARCH_MAX_SEC,
    PERSON_SEARCH_MIN_EVIDENCE,
    PERSON_SEARCH_REJECTED_WEIGHT,
    PERSON_SEARCH_TURN_WEIGHT,
    PERSON_SEARCH_WEAK_WEIGHT,
)

_MOVING_DPS = 5.0  # a lock rate above this says which way they went


def wrap_deg(a: float) -> float:
    """`a` in (-180, 180]."""
    a = math.fmod(a, 360.0)
    if a <= -180.0:
        a += 360.0
    elif a > 180.0:
        a -= 360.0
    return a


def new_search(lock, now, last_bearing_deg=0.0) -> dict:
    """Search state, seeded from the lock (person_chase.new_lock()) when it ever saw anyone."""
    s = {"clues": [], "checked": [], "started_ts": now, "swept_deg": 0.0, "sweep_dir": 1.0, "hits": []}
    rate = lock.get("rate_dps", 0.0) if lock else 0.0
    if lock and lock.get("ts") is not None:
        since = max(0.0, now - lock["ts"])
        seen_at = lock["room_deg"] + rate * min(since, 1.0)
        add_clue(s, seen_at, PERSON_SEARCH_LAST_SEEN_WEIGHT, now, "last seen")
        if abs(rate) > _MOVING_DPS:
            add_clue(s, lock["room_deg"] + rate * PERSON_SEARCH_LEAD_SEC, PERSON_SEARCH_HEADING_WEIGHT, now, "heading")
    if abs(rate) > _MOVING_DPS:
        s["sweep_dir"] = math.copysign(1.0, rate)
    elif last_bearing_deg:
        s["sweep_dir"] = math.copysign(1.0, last_bearing_deg)
    return s


def add_clue(s, room_deg, weight, now, kind) -> None:
    s["clues"].append((wrap_deg(room_deg), float(weight), now, kind))


def note_frame(s, *, people, clues, heading_deg, now, settled: bool, lock_sig_distance) -> None:
    """Record one frame's hints. `people`: detections the lock did not take; `clues`: weak detections;
    `heading_deg`: the robot's heading when the frame was taken; `now`: when it was taken (a look marked empty
    after that damps them, one marked before does not); `settled`: taken while still and looking (False = from
    a turn); `lock_sig_distance(d)`: appearance distance from the lost person or None. Someone clearly else
    (over PERSON_APPEARANCE_LONE_MAX) is not a clue."""
    def room(d):
        return wrap_deg(person_bearing_deg(d["box"]) - (heading_deg or 0.0))

    for d in people:
        app = lock_sig_distance(d)
        if app is not None and app > PERSON_APPEARANCE_LONE_MAX:
            continue
        kind, weight = ("rejected", PERSON_SEARCH_REJECTED_WEIGHT) if settled else ("turn", PERSON_SEARCH_TURN_WEIGHT)
        add_clue(s, room(d), weight, now, kind)
    for d in clues:
        app = lock_sig_distance(d)
        if app is not None and app > PERSON_APPEARANCE_LONE_MAX:
            continue
        add_clue(s, room(d), PERSON_SEARCH_WEAK_WEIGHT, now, "weak")
        if settled:
            s["hits"].append((room(d), now, d))


def confirmed(s):
    """The latest weak detection, once PERSON_SEARCH_CONFIRM_HITS of this look's weak hits agree on a spot
    (within +-PERSON_SEARCH_CONFIRM_DEG of it); else None."""
    hits = s["hits"]
    if len(hits) < PERSON_SEARCH_CONFIRM_HITS:
        return None
    latest_room, _, latest = hits[-1]
    near = [h for h in hits if abs(wrap_deg(h[0] - latest_room)) <= PERSON_SEARCH_CONFIRM_DEG]
    return latest if len(near) >= PERSON_SEARCH_CONFIRM_HITS else None


def start_look(s) -> None:
    """A new look begins (after a turn): weak hits from earlier looks no longer count toward confirming."""
    s["hits"] = []


def mark_checked(s, facing_room_deg, now) -> None:
    """The view at `facing_room_deg` was looked at and nobody was confirmed there."""
    s["checked"].append((wrap_deg(facing_room_deg), now))


def evidence(s, room_deg, now) -> float:
    total = 0.0
    for c_room, weight, ts, _kind in s["clues"]:
        w = weight * math.exp(-(now - ts) / PERSON_SEARCH_CLUE_TAU_SEC)
        for k_room, k_ts in s["checked"]:
            if k_ts >= ts and abs(wrap_deg(c_room - k_room)) <= PERSON_SEARCH_CHECKED_HALF_DEG:
                w *= PERSON_SEARCH_CHECKED_KEEP
        d = wrap_deg(room_deg - c_room)
        total += w * math.exp(-0.5 * (d / PERSON_SEARCH_CLUE_SIGMA_DEG) ** 2)
    return total


def next_look(s, facing_room_deg, now):
    """(kind, room bearing to face, note) for the next look, or None to give up. kind is "clue" (the strongest
    direction with evidence at least PERSON_SEARCH_MIN_EVIDENCE) or "sweep" (one step on, the way they went)."""
    if now - s["started_ts"] > PERSON_SEARCH_MAX_SEC:
        return None
    best = None
    for c_room, _w, _ts, kind in s["clues"]:
        e = evidence(s, c_room, now)
        if best is None or e > best[0]:
            best = (e, c_room, kind)
    if best is not None and best[0] >= PERSON_SEARCH_MIN_EVIDENCE:
        return "clue", best[1], "%s clue, evidence %.2f" % (best[2], best[0])
    if s["swept_deg"] >= FOLLOW_SEARCH_MAX_DEG:
        return None
    return "sweep", wrap_deg(facing_room_deg + s["sweep_dir"] * FOLLOW_SEARCH_STEP_DEG), "no clues left"
