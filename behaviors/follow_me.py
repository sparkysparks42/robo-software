# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Follow me (`robo follow-me`) and come to me (`robo come-here`): drive after a person.

Both are one state machine (FOLLOW_KIND_FOLLOW / FOLLOW_KIND_COME) with two phases:

- SEARCH: stop-and-look, on clues (behaviors/person_search.py): where the person was last seen and was
  heading, people under the detector bar, detections from mid-turn frames and ones the lock turned down.
  It turns to the strongest direction not yet looked at and looks there (PERSON_SEARCH_CLUE_DWELL_SEC;
  a weak sighting repeated in one spot counts as the person); with no clue left it sweeps
  FOLLOW_SEARCH_STEP_DEG steps the way they went (FOLLOW_SEARCH_DWELL_SEC each). FOLLOW_SEARCH_MAX_DEG of
  sweeping or PERSON_SEARCH_MAX_SEC gives up to idle ("I lost you" / "I can't see anyone").
- TRACK: closed-loop velocity steering on every new detector frame (the Coral runs it per frame),
  so it never stops to turn: a differential track ratio from the person's bearing, forward speed
  from their range (feet on the floor, else the 8x8 zones under their box), full speed when far.
  Far off-axis (FOLLOW_SPIN_ENTER_DEG) it spins in place to face them first. Follow keeps
  FOLLOW_DISTANCE_CM and holds there facing them; come-to-me stops at COME_ARRIVE_CM, says so and
  goes idle. Nobody in view for FOLLOW_LOST_SEC -> stop and SEARCH.

Safety: every forward command goes through the controller's cliff/obstacle gate (fails closed),
with a TTL deadman (FOLLOW_CMD_TTL_SEC) so a stalled loop stops the motors. The 8x8 hold
(halloween's _close_ahead, HALLOWEEN_APPROACH_STOP_DISTANCE_CM from the spin centre) stops forward
motion whatever the range estimate says, unless its hits are plainly not the person and leave one side
open (person_chase.obstacle_plan): then it drives on past a wall beside it (slower, never turning
into it), or arcs/spins round something in its path toward the free side. No reverse, ever (reverse
is unguarded). A forward stall (FOLLOW_STALL_SEC with < FOLLOW_STALL_MIN_IN of travel) gives up to idle
instead of grinding; there is no corner escape here. Come-to-me is bounded by COME_TIMEOUT_SEC. No map writes (not a
_MAP_WRITE_STATE); the pose is unused.
"""

from __future__ import annotations

from time import monotonic, sleep

import navigation
from behaviors.halloween import _close_ahead, _people_in_view, _turn_toward
from behaviors.person_chase import (
    adopt,
    appearance_distance,
    choose_target,
    imu_heading_deg,
    new_drive,
    new_lock,
    person_range_now,
    plan_drive,
    stalled,
)
from behaviors.person_search import (
    confirmed,
    mark_checked,
    new_search,
    next_look,
    note_frame,
    start_look,
    wrap_deg,
)
from config import (
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    COME_ARRIVE_BEARING_DEG,
    COME_ARRIVE_CM,
    COME_TIMEOUT_SEC,
    FOLLOW_CMD_TTL_SEC,
    FOLLOW_DETECTION_MAX_AGE_SEC,
    FOLLOW_DISTANCE_CM,
    FOLLOW_LOST_SEC,
    FOLLOW_MAX_SPEED,
    FOLLOW_RESUME_CM,
    FOLLOW_SEARCH_DWELL_SEC,
    OWW_COMMAND_SLEEP,
    OWW_COMMAND_STOP,
    PERSON_SEARCH_CLUE_DWELL_SEC,
    SERVO_PAN,
    SERVO_TILT,
    STATE_FOLLOW_ME,
    STATE_IDLE,
)
from drivers import servo
from navigation.runtime import hold_for_gyro_recal
from robot_logging import get_logger
from robot_support import require_mode_hardware, speak_status, stuck_message

logger = get_logger("behaviors/follow_me")

FOLLOW_KIND_FOLLOW = "follow"
FOLLOW_KIND_COME = "come"

_PHASE_SEARCH = "search"
_PHASE_TRACK = "track"


def new_follow_state(kind: str) -> dict:
    """Fresh per-session state; robotmain builds one on every follow-me / come-here entry.
    `settled_ts`: when the last search spin finished; only frames captured after it count.
    `frame_ts`: capture ts of the last detector frame acted on. `bearing_deg`: the target's last
    bearing (robo spin sign, + = right), used to pick the same person next frame and the search
    direction. `cmd`: the (left, right) velocity being re-sent.
    `lock`: person_chase.new_lock(), so it stays on the person it found; `lock_note`: why the last
    frame gave no target. `search`: person_search state while searching (None otherwise); `look_kind`:
    what the current look is at ("here", "clue", "sweep"); `turned_deg`: search turns commanded (+ = CW),
    the facing when the IMU is unavailable; `turn_span`: (start ts, heading, end ts, heading) of the last
    search turn, to place a sighting from a frame taken during it. `drive`: person_chase.new_drive(), the
    shared drive decision's state (spinning, holding, obstacle action)."""
    return {
        "lock": new_lock(), "lock_note": "", "search": None, "look_kind": "here", "turned_deg": 0.0,
        "turn_span": None, "drive": new_drive(),
        "kind": kind, "phase": _PHASE_SEARCH, "started_ts": None, "settled_ts": 0.0, "frame_ts": None,
        "look_since": None, "last_seen_ts": None, "bearing_deg": 0.0,
        "range_cm": None, "cmd": (0.0, 0.0),
        "stall_ref": None, "log_ts": 0.0, "moving": False,
    }


# ---- the mode -----------------------------------------------------------------------------------


def _detector_note(vision_proxy) -> str:
    """Why a look found nobody: how old the detector's latest result is (a stalled camera vs no person)."""
    if vision_proxy is None:
        return "in-process camera"
    age = vision_proxy.latest_detections_age_sec()
    return "detections %s old" % ("?" if age is None else "%.2fs" % age)


def _exit_to_idle(state, reason, say=None):
    logger.info("follow-me[%s]: exiting (%s)", state["kind"], reason)
    navigation.allStop()
    if say:
        speak_status(say)
    return STATE_IDLE


def _enter_search(state, now, reason):
    if state["phase"] != _PHASE_SEARCH:
        logger.info("follow-me[%s]: %s -> searching", state["kind"], reason)
    navigation.allStop()
    state.update(phase=_PHASE_SEARCH, look_since=now, look_kind="here", search=None, drive=new_drive(),
                 cmd=(0.0, 0.0), stall_ref=None, moving=False)


def _heading(state, sensorHub):
    """Robot heading for room bearings (+ = CCW): the IMU's, else minus the search turns commanded."""
    heading = imu_heading_deg(sensorHub)
    return -state["turned_deg"] if heading is None else heading


def _heading_at(state, ts, heading_now):
    """Heading when frame `ts` was taken: interpolated across the last search turn for a frame from during it
    (clamped to its start for one from before), else the current heading."""
    span = state["turn_span"]
    if span is None or ts is None or ts >= span[2]:
        return heading_now
    t0, h0, t1, h1 = span
    frac = 0.0 if t1 <= t0 else max(0.0, min(1.0, (ts - t0) / (t1 - t0)))
    return h0 + frac * (h1 - h0)


def _clues_for(vision_proxy, frame_ts):
    """The weak person sightings published with the frame `frame_ts` (none from another frame)."""
    if vision_proxy is None or frame_ts is None or vision_proxy.latest_meta_ts() != frame_ts:
        return []
    return vision_proxy.latest_person_clues()


def run_follow_me_mode(
    *,
    picam,
    sensorHub,
    mapper,
    imuReader,
    encoderTracker,
    servokit,
    verbalCommand,
    follow_state,
    frame_buffer=None,
    vision_proxy=None,
):
    state = follow_state
    kind = state["kind"]
    if verbalCommand in (OWW_COMMAND_STOP, OWW_COMMAND_SLEEP):
        return _exit_to_idle(state, "stop")
    if not require_mode_hardware(
        "follow me",
        picam=picam,
        sensorHub=sensorHub,
        vision_proxy=vision_proxy,
        require_camera_hw=True,
        require_proximity_hw=True,
    ):
        return _exit_to_idle(state, "hardware unavailable")

    now = monotonic()
    if state["started_ts"] is None:
        state["started_ts"] = now
        state["look_since"] = now
    if kind == FOLLOW_KIND_COME and now - state["started_ts"] > COME_TIMEOUT_SEC:
        return _exit_to_idle(state, "timeout", say="I could not reach you")

    # Every tick: the head stays at home so the 8x8 hold and the range geometry hold.
    servo.servoMove(servokit, SERVO_PAN, CAM_HOME_PAN_DEG)
    servo.servoMove(servokit, SERVO_TILT, CAM_HOME_TILT_DEG)

    people, frame_ts = _people_in_view(picam, vision_proxy, frame_buffer, max_age_sec=FOLLOW_DETECTION_MAX_AGE_SEC)
    if people is None:
        return _exit_to_idle(state, "camera unavailable")
    clues = _clues_for(vision_proxy, frame_ts)
    heading = _heading(state, sensorHub)

    # Only a frame captured after the last search spin, and not one already acted on, is news.
    # frame_ts is None on the legacy in-process path, where every call is a fresh capture.
    fresh = frame_ts is None or (frame_ts > state["settled_ts"] and frame_ts != state["frame_ts"])
    # A frame from during the last search turn: never acted on, but its sightings are search clues.
    turn_frame = not fresh and frame_ts is not None and frame_ts != state["frame_ts"]
    target, why = None, ""
    if fresh:
        state["frame_ts"] = frame_ts
        if people:
            target, why = choose_target(state, people, sensorHub=sensorHub, heading_deg=heading,
                                        label="follow-me[%s]" % kind, now=now)

    if state["phase"] == _PHASE_SEARCH:
        search = state["search"]
        if search is None:
            search = state["search"] = new_search(state["lock"], now, state["bearing_deg"])
        if (turn_frame or (fresh and target is None)) and (people or clues):
            if turn_frame:
                state["frame_ts"] = frame_ts
            frame_heading = _heading_at(state, frame_ts, heading) if turn_frame else heading
            note_frame(search, people=people, clues=clues, heading_deg=frame_heading,
                       now=now if frame_ts is None else min(now, frame_ts),
                       settled=not turn_frame, lock_sig_distance=lambda d: appearance_distance(state["lock"], d))
            weak = confirmed(search) if not turn_frame else None
            if weak is not None:
                rng = person_range_now(sensorHub, weak["box"])
                target = adopt(state["lock"], weak, heading_deg=heading, range_cm=rng, now=now)
                why = "a weak sighting confirmed in one spot"
        if target is not None:
            state["bearing_deg"] = target["bearing_deg"]
            state["range_cm"] = target["range_cm"]
            state["last_seen_ts"] = now
            state.update(phase=_PHASE_TRACK, search=None)
            logger.info(
                "follow-me[%s]: person found (score %.2f, bearing %+.1f deg, %s) -> tracking",
                kind, target["score"], state["bearing_deg"], why,
            )
        else:
            dwell = PERSON_SEARCH_CLUE_DWELL_SEC if state["look_kind"] == "clue" else FOLLOW_SEARCH_DWELL_SEC
            if now - state["look_since"] < dwell:
                sleep(0.03)
                return STATE_FOLLOW_ME
            facing = -heading
            mark_checked(search, facing, now)
            look = next_look(search, facing, now)
            if look is None:
                if kind == FOLLOW_KIND_COME:
                    return _exit_to_idle(state, "nobody found", say="I can't see anyone")
                return _exit_to_idle(state, "lost the person", say="I lost you")
            look_kind, room, note = look
            turn = wrap_deg(room - facing)
            if look_kind == "sweep":
                search["swept_deg"] += abs(turn)
            logger.info("follow-me[%s]: searching: %s -> turning %+.0f deg (%.0f swept; %s)",
                        kind, note, turn, search["swept_deg"], _detector_note(vision_proxy))
            if abs(turn) >= 2.0:
                t0 = monotonic()
                _turn_toward(turn, mapper=mapper, imuReader=imuReader, encoderTracker=encoderTracker,
                             sensorHub=sensorHub, label="follow-me-search")
                state["turned_deg"] += turn
                state["turn_span"] = (t0, heading, monotonic(), _heading(state, sensorHub))
            start_look(search)
            state["settled_ts"] = monotonic()
            state["look_since"] = state["settled_ts"]
            state["look_kind"] = look_kind
            return STATE_FOLLOW_ME

    # ---- TRACK ----
    if target is not None:
        state["bearing_deg"] = target["bearing_deg"]
        state["range_cm"] = target["range_cm"]
        state["last_seen_ts"] = now
    elif state["last_seen_ts"] is None or now - state["last_seen_ts"] > FOLLOW_LOST_SEC:
        _enter_search(state, now, "person out of view for %.1fs" % FOLLOW_LOST_SEC)
        return STATE_FOLLOW_ME

    if fresh:
        # Re-plan on news only; between frames the last command is re-sent (renewing its TTL).
        stop_cm, resume_cm = (COME_ARRIVE_CM, None) if kind == FOLLOW_KIND_COME else (FOLLOW_DISTANCE_CM,
                                                                                     FOLLOW_RESUME_CM)
        close, close_info = _close_ahead(sensorHub)
        cmd = plan_drive(
            state["drive"], label="follow-me[%s]" % kind, bearing_deg=state["bearing_deg"],
            range_cm=state["range_cm"], stop_cm=stop_cm, resume_cm=resume_cm, max_speed=FOLLOW_MAX_SPEED,
            close=close, close_info=close_info,
        )
        state["cmd"] = cmd
        spinning = state["drive"]["spinning"]
        if (kind == FOLLOW_KIND_COME and state["drive"]["holding"]
                and abs(state["bearing_deg"]) <= COME_ARRIVE_BEARING_DEG):
            return _exit_to_idle(state, "arrived", say="Here I am")
        if now - state["log_ts"] >= 1.0:
            state["log_ts"] = now
            logger.info(
                "follow-me[%s]: bearing %+.1f deg range %s cm -> L %.2f R %.2f%s", kind, state["bearing_deg"],
                "?" if state["range_cm"] is None else "%.0f" % state["range_cm"], cmd[0], cmd[1],
                " (spin)" if spinning else "",
            )

    left, right = state["cmd"]
    if stalled(state, sensorHub, now, driving_forward=(left + right) > 0.0 and left * right >= 0.0):
        return _exit_to_idle(state, "forward stall", say=stuck_message("follow-me", sensorHub))
    if left == 0.0 and right == 0.0:
        if state["moving"]:
            navigation.allStop()
            state["moving"] = False
    elif hold_for_gyro_recal(f"follow-me[{kind}]", sensorHub):
        state.update(moving=False, stall_ref=None)  # held still on purpose: not a stall
    else:
        navigation.steerDrive(left, right, ttl_sec=FOLLOW_CMD_TTL_SEC)
        state["moving"] = True
    sleep(0.03)
    return STATE_FOLLOW_ME
