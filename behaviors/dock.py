# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Dock approach (`robo dock`), undock (`robo undock`) and the no-motion pose check (`robo dock --check`).

`robo dock` first drives to the dock with goto (behaviors/goto.py, `new_goto_state(dock=True)`): a map route to
DOCK_GOTO_STANDOFF_CM out along the dock tag's map normal, then STATE_DOCK takes over. It skips that leg when the
map already puts the robot within DOCK_GOTO_SKIP_CM in front of the tag (`goto_first`), or without a map, a pose or
a mark for the tag; `robo dock --here` always skips it. The low-battery return home starts the same way
(`start_dock`). The rest of this module is the approach from there.

The dock is a straight platform ending at the charger, with a small AprilTag (DOCK_TAG_ID, DOCK_TAG_SIZE_CM)
on the wall centred on it. Rules: never spin on the dock, and be lined up before reaching it.

Geometry. A tag fix gives range, bearing and face normal, read through the head's pan
(mapping/head_geometry.py). The dock frame has its origin at the tag, +x straight out of the wall, +y to the
right of a robot facing the wall. The DOCK LINE is the line the robot sits on when docked: through the
docked spin-centre pose (DOCK_DOCKED_X_CM, DOCK_DOCKED_Y_CM, heading DOCK_DOCKED_HEADING_DEG off square),
measured with `robo dock --check` on the docked robot. The line frame puts the docked pose at the origin
with +x back out along the line: x_L is the distance still to drive, y_L the lateral miss (+ = right), and
headings are + = CCW with 180 = facing the dock along the line. The heading is the IMU's, relative to the
line's direction in IMU terms (the "axis"): a median of IMU heading + tag normal over every frame so far,
each weighted by 1/range^2 (one frame's normal is good to a few degrees at a metre, a fraction of one at
the dock). A docked view (undock, the end of a dock) is remembered for DOCK_AXIS_MEMORY_SEC and counts as
such a close frame; the gyro carries it.

Motion is straight drives and in-place spins only (velocity arcs on carpet turn far less than commanded),
each followed by a stationary fix. The tag's normal is good to about a degree within DOCK_AXIS_MAX_RANGE_CM
and unreliable beyond (about ten degrees, sometimes flipped), so the work is done close in, in short steps,
the way an operator docks it by hand:
- MEASURE: still, head on the tag, DOCK_MEASURE_FRAMES frames taken after the head settles. Before the first
  fix the head looks where the map puts the tag (the robot's map pose and the tag's mark), if it has both.
  No tag in DOCK_ACQUIRE_SEC: turn once to face the map's prediction if it is beyond the head's reach, else
  turn DOCK_SEARCH_STEP_DEG (the map's way round, CCW without it) and look again, a full turn at most.
- then one move (plan_move):
  * farther out than the stepping zone (DOCK_STEP_START_CM): onto the dock line at the zone's edge with a
    spin, a straight drive and a spin square (the only big turns), or straight along the line if roughly on it;
  * in the stepping zone: a small turn (at most DOCK_STEP_MAX_TURN_DEG) to aim DOCK_STEP_AIM_GAIN deg per cm of
    lateral miss toward the line, then DOCK_STEP_CM straight; more than DOCK_STEP_MAX_LATERAL_CM off the line
    there: go around (turn away, drive out past the zone, turn back, step in again), but only when a second
    fix from the same stop still calls for it;
  * at DOCK_STRAIGHT_FROM_CM: within DOCK_FINAL_LATERAL_TOL_CM and DOCK_FINAL_HEADING_TOL_DEG -> FINAL; a small
    turn square if only the heading is off; else a go-around as above.
  Spins re-spin on the IMU to DOCK_SPIN_TOL_DEG (DOCK_SPIN_TRIES at most). At most DOCK_MAX_MOVES moves.
- FINAL: straight on at DOCK_FINAL_SPEED on an IMU heading hold (a differential of at most DOCK_FINAL_MAX_DIFF:
  a trim, never a turn), the distance from tag frames taken on the move, carried on the encoders between them.
  Stops (brake) at DOCK_STOP_AT_CM along the line (past the calibrated docked pose, onto the electrodes), at the
  charger (a stall within DOCK_CONTACT_X_CM),
  or after DOCK_FINAL_OVERRUN_CM past where the tag said the dock ends.
  Steps and the final leg drop the obstacle stops (the floor pair reads the charger as an obstacle); cliffs,
  floor faults, stale data and tilt still stop them.

Safety: docking never reverses; only undock does (straight back off the platform). Forward drives out in the
room keep the
obstacle stops (a wall ends a leg early; the next fix replans); a safety stop on the final leg ends the
behavior. The 8x8 overhead stop looks where the head does. No map writes.

Undock: needs the tag within DOCK_UNDOCK_SLACK_CM of the platform; straight back DOCK_UNDOCK_CM, then a 180.
"""

from __future__ import annotations

import math
import os
from collections import deque
from time import monotonic, sleep
from typing import Optional

import navigation
from behaviors.goto import new_goto_state
from behaviors.person_chase import encoder_inches, imu_heading_deg, stalled
from config import (
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    CAM_PAN_MAX_DEG,
    CAM_PAN_MIN_DEG,
    DOCK_ACQUIRE_SEC,
    DOCK_ALIGN_HEADING_TOL_DEG,
    DOCK_AXIS_MAX_RANGE_CM,
    DOCK_AXIS_MEMORY_SEC,
    DOCK_AXIS_OUTLIER_DEG,
    DOCK_CHECK_FRAMES,
    DOCK_CMD_TTL_SEC,
    DOCK_CONTACT_X_CM,
    DOCK_DOCKED_HEADING_DEG,
    DOCK_DOCKED_X_CM,
    DOCK_DOCKED_Y_CM,
    DOCK_FAR_MAX_LATERAL_CM,
    DOCK_FINAL_HEADING_GAIN,
    DOCK_FINAL_HEADING_TOL_DEG,
    DOCK_FINAL_LATERAL_TOL_CM,
    DOCK_FINAL_MAX_DIFF,
    DOCK_FINAL_OVERRUN_CM,
    DOCK_FINAL_SPEED,
    DOCK_GO_AROUND_OUT_CM,
    DOCK_GOTO_SKIP_CM,
    DOCK_GOTO_STANDOFF_CM,
    DOCK_GOTO_STANDOFF_MAX_CM,
    DOCK_HEAD_REACH_DEG,
    DOCK_HEAD_SETTLE_SEC,
    DOCK_HEAD_STEP_DEG,
    DOCK_IMU_MISSING_SEC,
    DOCK_INTERCEPT_MAX_DEG,
    DOCK_MAX_GO_AROUNDS,
    DOCK_MAX_MOVES,
    DOCK_MEASURE_FRAMES,
    DOCK_MOVE_SPEED,
    DOCK_PLATFORM_CM,
    DOCK_PLATFORM_SWEEP_DEG,
    DOCK_RUN_CM,
    DOCK_SEARCH_STEP_DEG,
    DOCK_SPIN_TOL_DEG,
    DOCK_SPIN_TRIES,
    DOCK_STEP_AIM_GAIN,
    DOCK_STEP_AIM_TAPER_DEG_PER_CM,
    DOCK_STEP_CM,
    DOCK_STEP_MAX_AIM_DEG,
    DOCK_STEP_MAX_LATERAL_CM,
    DOCK_STEP_MAX_TURN_DEG,
    DOCK_STEP_START_CM,
    DOCK_STEP_ZONE_SLACK_CM,
    DOCK_STOP_AT_CM,
    DOCK_STRAIGHT_FROM_CM,
    DOCK_TAG_ID,
    DOCK_UNDOCK_CM,
    DOCK_UNDOCK_SLACK_CM,
    MAP_DIR,
    OWW_COMMAND_SLEEP,
    OWW_COMMAND_STOP,
    SCAN_CLEAR_SPIN_SPEED,
    SERVO_PAN,
    SERVO_TILT,
    STATE_DOCK,
    STATE_GOTO,
    STATE_IDLE,
)
from drivers import servo
from mapping.head_geometry import camera_lens_xy, camera_yaw_deg, pan_axis_xy, pan_for_camera_yaw_deg
from mapping.map2d import read_persisted_tag_marks
from navigation.runtime import hold_for_gyro_recal
from robot_logging import get_logger
from robot_support import require_mode_hardware, speak_status, stuck_message
from vision.vision_proc import MODE_APRILTAG

logger = get_logger("behaviors/dock")

_MEASURE = "measure"
_FINAL = "final"

_CM_PER_IN = 2.54

# The last docked view's axis: (axis deg in IMU terms, weight, monotonic ts). Survives between runs.
_axis_memory: Optional[tuple] = None


# ---- geometry (pure) -----------------------------------------------------------------------------


def wrap_deg(deg: float) -> float:
    return (float(deg) + 180.0) % 360.0 - 180.0


def weighted_circular_median_deg(samples) -> Optional[float]:
    """Weighted median of (angle deg, weight) pairs, as offsets from the first so a set straddling +-180 stays
    together."""
    samples = list(samples)
    if not samples:
        return None
    ref = samples[0][0]
    offsets = sorted((wrap_deg(a - ref), w) for a, w in samples)
    half = 0.5 * sum(w for _, w in offsets)
    acc = 0.0
    for offset, w in offsets:
        acc += w
        if acc >= half:
            return wrap_deg(ref + offset)
    return wrap_deg(ref + offsets[-1][0])


def tag_in_robot(range_cm: float, bearing_deg: float, pan_deg: float):
    """(forward, left) cm of the tag from the spin centre: camera range and bearing (+ = right of the optical
    axis) through the head at servo pan `pan_deg`."""
    lx, ly = camera_lens_xy(pan_deg)
    direction = math.radians(camera_yaw_deg(pan_deg) - float(bearing_deg))
    return lx + range_cm * math.cos(direction), ly + range_cm * math.sin(direction)


def heading_d_from_normal(normal_bearing_deg: float, pan_deg: float) -> float:
    """Robot heading in the dock frame (180 = facing the wall square-on, + = CCW) from one frame's tag normal
    (bearing from the optical axis, + = right, +-180 square-on) through the head at `pan_deg`."""
    return wrap_deg(float(normal_bearing_deg) - camera_yaw_deg(pan_deg))


def dock_frame_position(tag_fwd: float, tag_left: float, heading_d_deg: float):
    """(x, y) of the spin centre in the dock frame, from the tag's robot-frame position and the robot's
    dock-frame heading."""
    th = math.radians(heading_d_deg)
    c, s = math.cos(th), math.sin(th)
    return c * -tag_fwd - s * -tag_left, s * -tag_fwd + c * -tag_left


def line_pose(x_d: float, y_d: float, heading_d_deg: float):
    """(x_L, y_L, heading_err_deg) in the line frame: x_L still to drive along the dock line, y_L the lateral
    miss (+ = right of the line, facing the dock), heading error + = rotated CCW (left) of the line."""
    phi = math.radians(DOCK_DOCKED_HEADING_DEG)
    dx, dy = x_d - DOCK_DOCKED_X_CM, y_d - DOCK_DOCKED_Y_CM
    c, s = math.cos(-phi), math.sin(-phi)
    return c * dx - s * dy, s * dx + c * dy, wrap_deg(heading_d_deg - DOCK_DOCKED_HEADING_DEG - 180.0)


def plan_move(x_l: float, y_l: float, err: float):
    """The next move from a stationary fix (line frame: x_l to go, y_l + = right of the line, err + = CCW).
    Forward and in-place turns only: docking never reverses (only undock does).
    ("final",): at DOCK_STRAIGHT_FROM_CM, on the line and square: straight onto the dock;
    ("square",): there, on the line, a small turn off square: turn square;
    ("step", heading_err_deg, cm): in the stepping zone (out to DOCK_STEP_START_CM): a small turn to aim
      DOCK_STEP_AIM_GAIN deg per cm of miss toward the line (at most DOCK_STEP_MAX_AIM_DEG, tapering by
      DOCK_STEP_AIM_TAPER_DEG_PER_CM to nothing at the straight-in point, and at most
      DOCK_STEP_MAX_TURN_DEG of turn), then DOCK_STEP_CM straight;
    ("drive", cm) / ("square",): farther out, within DOCK_FAR_MAX_LATERAL_CM of the line: square to it within
      DOCK_ALIGN_HEADING_TOL_DEG, then straight along it to the zone;
    ("go", heading_deg, cm): farther out and further off the line: spin toward the line point at the zone's edge
      (at most DOCK_INTERCEPT_MAX_DEG off the line, so the point slides out up to DOCK_RUN_CM), drive there, spin
      square. In the zone more than DOCK_STEP_MAX_LATERAL_CM off the line, or at the straight-in point still off
      it: the same, turning around and forward out to DOCK_GO_AROUND_OUT_CM past the zone's edge (a go-around;
      DOCK_MAX_GO_AROUNDS at most)."""
    xs, x0 = DOCK_STRAIGHT_FROM_CM, DOCK_STEP_START_CM
    if x_l <= xs + 1.0:
        if abs(y_l) <= DOCK_FINAL_LATERAL_TOL_CM:
            if abs(err) <= DOCK_FINAL_HEADING_TOL_DEG:
                return ("final",)
            if abs(err) <= DOCK_STEP_MAX_TURN_DEG:
                return ("square",)
        return _go_around_move(x_l, y_l)
    if x_l <= x0 + DOCK_STEP_ZONE_SLACK_CM:
        if abs(y_l) > DOCK_STEP_MAX_LATERAL_CM:
            return _go_around_move(x_l, y_l)
        # The aim tapers to nothing at the straight-in point, so it gets there square.
        max_aim = min(DOCK_STEP_MAX_AIM_DEG, DOCK_STEP_AIM_TAPER_DEG_PER_CM * (x_l - xs))
        aim = max(-max_aim, min(max_aim, DOCK_STEP_AIM_GAIN * y_l))
        target = err + max(-DOCK_STEP_MAX_TURN_DEG, min(DOCK_STEP_MAX_TURN_DEG, aim - err))
        return ("step", target, min(DOCK_STEP_CM, x_l - xs))
    if abs(y_l) <= DOCK_FAR_MAX_LATERAL_CM:
        # Close enough for the steps to take out: square up if need be, then straight to the zone.
        return ("drive", x_l - x0) if abs(err) <= DOCK_ALIGN_HEADING_TOL_DEG else ("square",)
    steepest = x_l - abs(y_l) / math.tan(math.radians(DOCK_INTERCEPT_MAX_DEG))
    x_p = max(x0, min(x0 + DOCK_RUN_CM, steepest))
    return ("go", math.degrees(math.atan2(-y_l, x_p - x_l)), math.hypot(x_p - x_l, y_l))


def _go_around_move(x_l: float, y_l: float):
    """("go", ...) out to the line point DOCK_GO_AROUND_OUT_CM past the stepping zone's edge: turn around, drive
    forward there, turn back square."""
    x_p = DOCK_STEP_START_CM + DOCK_GO_AROUND_OUT_CM
    return ("go", math.degrees(math.atan2(-y_l, x_p - x_l)), math.hypot(x_p - x_l, y_l))


# ---- measurement ----------------------------------------------------------------------------------


class _History:
    """Recent (ts, IMU heading, encoder cm, pan servo) samples, to read them at a frame's capture time."""

    def __init__(self):
        self._samples = deque(maxlen=120)

    def add(self, ts, heading, enc_cm, pan):
        self._samples.append((ts, heading, enc_cm, pan))

    def at(self, ts):
        """(heading, enc_cm, pan) at ts: heading and encoder interpolated, the pan then in force; clamped to
        the buffer's span; Nones when empty."""
        samples = list(self._samples)
        if not samples:
            return None, None, None
        if ts <= samples[0][0]:
            return samples[0][1:]
        for (t0, h0, e0, p0), (t1, h1, e1, _) in zip(samples, samples[1:]):
            if t0 <= ts <= t1:
                f = 0.0 if t1 <= t0 else (ts - t0) / (t1 - t0)
                heading = None if h0 is None or h1 is None else h0 + f * wrap_deg(h1 - h0)
                enc = None if e0 is None or e1 is None else e0 + f * (e1 - e0)
                return heading, enc, p0
        return samples[-1][1:]


def _dock_tag(vision_proxy):
    """(tag dict, frame ts) or (None, ts). The vision process already scaled range_cm to DOCK_TAG_SIZE_CM
    (config.py registers it in TAG_SIZES_CM)."""
    frame_ts = vision_proxy.latest_meta_ts()
    for tag in vision_proxy.latest_tags():
        if int(tag.get("tag_id", -1)) != DOCK_TAG_ID:
            continue
        if tag.get("range_cm") is None or tag.get("bearing_deg") is None or tag.get("normal_bearing_deg") is None:
            continue
        return dict(tag), frame_ts
    return None, frame_ts


def _remember_axis(axis, range_cm, why):
    global _axis_memory
    _axis_memory = (axis, 1.0 / max(range_cm, 1.0) ** 2, monotonic())
    logger.info("dock: remembering the dock axis %.2f deg (%s, range %.1f cm)", axis, why, range_cm)


# ---- the mode -------------------------------------------------------------------------------------


def new_dock_state(check: bool = False, undock: bool = False) -> dict:
    """Fresh per-run state; robotmain builds one on every `robo dock` / `robo undock` / `robo dock --check`.
    `axis`: (sample deg, weight) of the dock x-axis's direction in IMU terms, from every frame this run plus a
    remembered docked view. `frames`: this fix's frames (tag, heading, pan, enc). `dr`: dead-reckoned
    (x_l, y_l, line heading) after a move, to aim the head until the next fix. `meas`: the last fix."""
    axis = []
    memory = _axis_memory
    if memory is not None and monotonic() - memory[2] <= DOCK_AXIS_MEMORY_SEC:
        axis.append((memory[0], memory[1]))
    return {
        "check": bool(check), "undock": bool(undock), "phase": _MEASURE, "started_ts": None, "phase_ts": None,
        "frame_ts": None, "axis": axis, "axis_rough": [], "axis_from_memory": bool(axis), "axis_rejects": 0,
        "frames": [],
        "history": _History(), "dr": None, "meas": None, "searched_deg": 0.0, "moves": 0, "moving": False,
        "final_start_enc": None, "final_budget_cm": None, "stall_ref": None, "nav_event_id": None,
        "close_range": None, "cmd": (0.0, 0.0), "imu_missing_since": None, "go_arounds": 0, "confirming": False,
        "map_yaw": None, "map_tried": False, "map_aimed": False, "search_sign": 1.0, "head_offset": 0.0,
        "sweep": 0,
    }


def _exit(state, reason, say=None, *, brake=False):
    logger.info("dock: exiting (%s)", reason)
    navigation.allStop(brake=brake)
    if say:
        speak_status(say)
    return STATE_IDLE


def _set_phase(state, phase, now, why):
    logger.info("dock: %s -> %s (%s)", state["phase"], phase, why)
    state.update(phase=phase, phase_ts=now, frames=[], stall_ref=None)


def _axis_deg(state) -> Optional[float]:
    """The dock axis in IMU terms: from frames within DOCK_AXIS_MAX_RANGE_CM (and a remembered docked view)
    once there are any; until then a rough median of farther ones, where a 6 cm tag's normal is good to about
    ten degrees and sometimes flips."""
    if state["axis"]:
        return weighted_circular_median_deg(state["axis"])
    return weighted_circular_median_deg((a, 1.0) for a in state["axis_rough"])


def _add_axis_sample(state, sample_deg, range_cm):
    if range_cm > DOCK_AXIS_MAX_RANGE_CM:
        state["axis_rough"].append(sample_deg)
        return
    axis = weighted_circular_median_deg(state["axis"])
    if axis is not None and len(state["axis"]) >= 5 and abs(wrap_deg(sample_deg - axis)) > DOCK_AXIS_OUTLIER_DEG:
        state["axis_rejects"] += 1
        return
    state["axis"].append((sample_deg, 1.0 / max(range_cm, 1.0) ** 2))


def _line_heading(heading_imu, axis) -> float:
    """Robot heading in the line frame (deg, + = CCW; 180 = facing the dock along the line) from the IMU's."""
    return wrap_deg(heading_imu - axis - DOCK_DOCKED_HEADING_DEG)


def _heading_err(state, heading_imu) -> Optional[float]:
    axis = _axis_deg(state)
    if axis is None or heading_imu is None:
        return None
    return wrap_deg(_line_heading(heading_imu, axis) - 180.0)


def _normal_sample(tag, heading, pan) -> float:
    """One frame's dock-axis direction in IMU terms: the robot's heading less its heading in the dock frame."""
    return wrap_deg(heading - heading_d_from_normal(tag["normal_bearing_deg"], pan))


def _fix(state, heading_now):
    """The stationary fix from this phase's frames: every frame's axis sample added, then the median pose
    under the updated axis. Sets and returns state["meas"] = {x_l, y_l, err, range, tag_yaw, heading, enc}."""
    for tag, heading, pan, _ in state["frames"]:
        _add_axis_sample(state, _normal_sample(tag, heading, pan), tag["range_cm"])
    axis = _axis_deg(state)
    xs, ys, yaws = [], [], []
    ax, ay = pan_axis_xy()
    for tag, heading, pan, _ in state["frames"]:
        heading_d = wrap_deg(heading - axis)
        fwd, left = tag_in_robot(tag["range_cm"], tag["bearing_deg"], pan)
        x_l, y_l, _ = line_pose(*dock_frame_position(fwd, left, heading_d), heading_d)
        xs.append(x_l)
        ys.append(y_l)
        yaws.append(math.degrees(math.atan2(left - ay, fwd - ax)))
    mid = len(xs) // 2
    rng = sorted(t["range_cm"] for t, _, _, _ in state["frames"])[mid]
    state["meas"] = {
        "x_l": sorted(xs)[mid], "y_l": sorted(ys)[mid], "err": _heading_err(state, heading_now), "range": rng,
        "tag_yaw": sorted(yaws)[mid], "heading": heading_now, "enc": state["frames"][-1][3],
    }
    if state["meas"]["x_l"] <= DOCK_CONTACT_X_CM:
        _remember_axis(axis, rng, "docked view")
    return state["meas"]


def _tag_yaw_now(state, heading_now) -> Optional[float]:
    """The tag's direction from the pan axis now (deg, + = left): from the dead-reckoned pose after a move,
    else the last fix's, less the IMU's turn since."""
    dr, axis = state["dr"], _axis_deg(state)
    if dr is not None and axis is not None and heading_now is not None:
        tag_x, tag_y, _ = line_pose(0.0, 0.0, 0.0)
        return wrap_deg(math.degrees(math.atan2(tag_y - dr[1], tag_x - dr[0])) - _line_heading(heading_now, axis))
    meas = state["meas"]
    if meas is None:
        return _map_yaw_now(state, heading_now)
    if heading_now is None or meas["heading"] is None:
        return meas["tag_yaw"]
    return wrap_deg(meas["tag_yaw"] - wrap_deg(heading_now - meas["heading"]))


def _map_yaw_now(state, heading_now) -> Optional[float]:
    """The map's prediction of the tag's direction off the nose now (deg, + = left), or None."""
    if state["map_yaw"] is None or heading_now is None:
        return None
    yaw, heading0 = state["map_yaw"]
    return wrap_deg(yaw - wrap_deg(heading_now - heading0))


def _aim_head(servokit, state, heading_now):
    """Pan toward the tag (home with no idea where it is), at most DOCK_HEAD_STEP_DEG of servo per tick:
    servoMove blocks while it steps. The tilt stays at home."""
    yaw = _tag_yaw_now(state, heading_now)
    if yaw is not None:
        yaw += state["head_offset"]
    target = CAM_HOME_PAN_DEG if yaw is None else pan_for_camera_yaw_deg(yaw)
    target = max(CAM_PAN_MIN_DEG, min(CAM_PAN_MAX_DEG, target))
    current = servo.last_requested_angle(SERVO_PAN)
    if current is not None:
        target = max(current - DOCK_HEAD_STEP_DEG, min(current + DOCK_HEAD_STEP_DEG, target))
    servo.servoMove(servokit, SERVO_PAN, round(target, 1))
    servo.servoMove(servokit, SERVO_TILT, CAM_HOME_TILT_DEG)


def _safety_stopped(state) -> Optional[str]:
    """The reason of a controller safety stop since this run started, else None."""
    event = navigation.latest_event()
    if event is None or event.kind != "safety-stop" or event.ts < (state["started_ts"] or 0.0):
        return None
    if state["nav_event_id"] == event.command_id:
        return None
    state["nav_event_id"] = event.command_id
    return event.reason


def _check(state, tag, pan, now):
    """`robo dock --check`: no motion; median of DOCK_CHECK_FRAMES frames, from the tag alone."""
    if tag is not None:
        state["frames"].append(tag)
    if len(state["frames"]) < DOCK_CHECK_FRAMES:
        if now - state["started_ts"] > DOCK_ACQUIRE_SEC + 3.0:
            return _exit(state, "check: tag %d not seen" % DOCK_TAG_ID, say="I can't see the dock")
        return STATE_DOCK
    frames = state["frames"]
    rng = sorted(f["range_cm"] for f in frames)[len(frames) // 2]
    brg = sorted(f["bearing_deg"] for f in frames)[len(frames) // 2]
    heading_d = weighted_circular_median_deg((heading_d_from_normal(f["normal_bearing_deg"], pan), 1.0)
                                             for f in frames)
    if heading_d is None:  # not with DOCK_CHECK_FRAMES frames in hand; for the type checker
        return _exit(state, "check: no tag normal", say="I can't see the dock")
    x_d, y_d = dock_frame_position(*tag_in_robot(rng, brg, pan), heading_d)
    x_l, y_l, err = line_pose(x_d, y_d, heading_d)
    logger.info(
        "dock check: tag %d range %.1f cm bearing %+.2f deg normal %+.2f deg pan %.1f (%d frames) | dock frame x "
        "%.1f y %+.1f cm heading off square %+.1f deg | dock line: %.1f cm to go, lateral %+.1f cm, heading "
        "%+.1f deg", DOCK_TAG_ID, rng, brg,
        weighted_circular_median_deg((f["normal_bearing_deg"], 1.0) for f in frames),
        pan, len(frames), x_d, y_d, wrap_deg(heading_d - 180.0), x_l, y_l, err,
    )
    logger.info(
        "dock check: to calibrate on the docked robot: DOCK_DOCKED_X_CM = %.1f, DOCK_DOCKED_Y_CM = %.1f, "
        "DOCK_DOCKED_HEADING_DEG = %.1f", x_d, y_d, wrap_deg(heading_d - 180.0),
    )
    return _exit(state, "check done", say="%d centimeters to go, %.0f off center" % (round(x_l), y_l))


def _map_tag_yaw(mapper) -> Optional[float]:
    """The dock tag's direction off the nose (deg, + = left) from the map: the robot's map pose and the tag's
    persisted mark. None without a map, a pose or a mark for DOCK_TAG_ID."""
    if mapper is None:
        return None
    try:
        mark = read_persisted_tag_marks().get(DOCK_TAG_ID)
        pose = mapper.pose
    except Exception:
        logger.warning("dock: map lookup failed", exc_info=True)
        return None
    if mark is None or pose is None:
        return None
    bearing = math.degrees(math.atan2(float(mark["y_cm"]) - pose.y_cm, float(mark["x_cm"]) - pose.x_cm))
    return wrap_deg(bearing - pose.theta_deg)


def goto_first(pose, mark) -> bool:
    """`robo dock`: drive to the dock's map standoff first, unless the map pose (x_cm, y_cm) is already within
    DOCK_GOTO_SKIP_CM of the dock tag's mark and in front of it (the approach takes it from there, and a goto from
    there could turn on the platform). False without a pose or a mark."""
    if pose is None or mark is None:
        return False
    dx, dy = pose[0] - float(mark["x_cm"]), pose[1] - float(mark["y_cm"])
    h = math.radians(float(mark.get("theta_deg", 0.0)))
    in_front = dx * math.cos(h) + dy * math.sin(h) > 0.0
    return not (in_front and math.hypot(dx, dy) <= DOCK_GOTO_SKIP_CM)


def start_dock(mapper, *, battery_return=False):
    """`robo dock` and the low-battery return home: (STATE_GOTO, goto state for the route to the dock) when
    `goto_first` wants the route and there is a saved map, else (STATE_DOCK, dock state) to approach from here."""
    mark = read_persisted_tag_marks().get(DOCK_TAG_ID) if mapper is not None else None
    pose = (mapper.pose.x_cm, mapper.pose.y_cm) if mapper is not None else None
    has_map = os.path.exists(os.path.join(MAP_DIR, "map.npz"))
    if has_map and goto_first(pose, mark):
        logger.info("dock: going to the dock (tag %d) on the map first", DOCK_TAG_ID)
        return STATE_GOTO, new_goto_state(
            DOCK_TAG_ID, battery_return=battery_return, standoff_cm=DOCK_GOTO_STANDOFF_CM,
            standoff_max_cm=DOCK_GOTO_STANDOFF_MAX_CM, dock=True,
        )
    why = "no saved map" if not has_map else "no map mark for the dock tag" if mark is None else "near the dock"
    logger.info("dock: approaching from here (%s)", why)
    return STATE_DOCK, new_dock_state()


def run_dock_mode(*, picam, sensorHub, servokit, verbalCommand, dock_state, vision_proxy=None, mapper=None):
    state = dock_state
    if verbalCommand in (OWW_COMMAND_STOP, OWW_COMMAND_SLEEP):
        return _exit(state, "stop")
    if not require_mode_hardware(
        "dock",
        picam=picam,
        sensorHub=sensorHub,
        vision_proxy=vision_proxy,
        require_camera_hw=True,
        require_proximity_hw=not state["check"],
    ):
        return _exit(state, "hardware unavailable")
    if vision_proxy is None:
        return _exit(state, "needs the vision process", say="I can't see the dock")

    if state["started_ts"] is None and not state["check"]:
        # Blocks while it speaks: here, before anything moves or is timed.
        speak_status("Undocking" if state["undock"] else "Docking")
    now = monotonic()
    if state["started_ts"] is None:
        state["started_ts"] = state["phase_ts"] = now
        kind = "check" if state["check"] else "undock" if state["undock"] else "approach"
        logger.info("dock: start (%s), tag %d, stepping from %.0f cm, straight from %.0f cm out on the dock line%s",
                    kind, DOCK_TAG_ID, DOCK_STEP_START_CM, DOCK_STRAIGHT_FROM_CM,
                    ", axis remembered from a docked view" if state["axis_from_memory"] else "")
    vision_proxy.set_mode(MODE_APRILTAG)

    heading_now = imu_heading_deg(sensorHub)
    if not state["map_tried"] and not state["check"] and not state["undock"] and heading_now is not None:
        state["map_tried"] = True
        yaw = _map_tag_yaw(mapper)
        if yaw is not None:
            state["map_yaw"] = (yaw, heading_now)
            logger.info("dock: the map puts tag %d %+.0f deg off the nose", DOCK_TAG_ID, yaw)
    enc_in = encoder_inches(sensorHub)
    enc_now = None if enc_in is None else enc_in * _CM_PER_IN
    pan_now = servo.last_requested_angle(SERVO_PAN)
    if pan_now is None:
        pan_now = CAM_HOME_PAN_DEG
    state["history"].add(now, heading_now, enc_now, pan_now)

    tag, frame_ts = _dock_tag(vision_proxy)
    fresh = frame_ts is not None and frame_ts != state["frame_ts"] and frame_ts >= (state["phase_ts"] or 0.0)
    if fresh:
        state["frame_ts"] = frame_ts
    tag = tag if fresh else None

    if state["check"]:
        sleep(0.03)
        return _check(state, tag, pan_now, now)

    if heading_now is None:
        # A sample can be missing for a tick; only a lasting gap ends the run.
        if state["imu_missing_since"] is None:
            state["imu_missing_since"] = now
        if state["moving"]:
            navigation.allStop(brake=True)
            state["moving"] = False
        if now - state["imu_missing_since"] > DOCK_IMU_MISSING_SEC:
            return _exit(state, "no IMU heading for %.1fs" % DOCK_IMU_MISSING_SEC,
                         say="I can't dock without my compass")
        sleep(0.03)
        return STATE_DOCK
    state["imu_missing_since"] = None

    if state["phase"] == _FINAL:
        return _final(state, sensorHub, servokit, tag, frame_ts, heading_now, enc_now, now)

    # ---- MEASURE: still, head on the tag, frames taken once the head has settled ----
    if state["moving"]:
        navigation.allStop(brake=True)
        state["moving"] = False
    if hold_for_gyro_recal("dock", sensorHub):
        return STATE_DOCK
    _aim_head(servokit, state, heading_now)
    if tag is not None and frame_ts is not None and frame_ts >= servo.head_moved_at() + DOCK_HEAD_SETTLE_SEC:
        heading_f, enc_f, pan_f = state["history"].at(frame_ts)
        state["frames"].append((tag, heading_now if heading_f is None else heading_f,
                                pan_now if pan_f is None else pan_f, enc_f))
    if len(state["frames"]) < DOCK_MEASURE_FRAMES:
        if now - state["phase_ts"] > DOCK_ACQUIRE_SEC and not state["frames"]:
            if state["undock"] or state["searched_deg"] >= 360.0 - 1e-6:
                return _exit(state, "tag %d not seen" % DOCK_TAG_ID, say="I can't see the dock")
            seen = sorted({int(t.get("tag_id", -1)) for t in vision_proxy.latest_tags()})
            x_now = state["dr"][0] if state["dr"] is not None else (
                state["meas"]["x_l"] if state["meas"] is not None else None)
            if x_now is not None and x_now <= DOCK_PLATFORM_CM:
                # On the platform: never turn. Sweep the head around where the tag should be, then give up.
                if state["sweep"] >= len(DOCK_PLATFORM_SWEEP_DEG):
                    return _exit(state, "tag %d lost on the platform (%.0f cm to go; vision sees tags %s)"
                                 % (DOCK_TAG_ID, x_now, seen), say="I can't see the dock")
                state["head_offset"] = DOCK_PLATFORM_SWEEP_DEG[state["sweep"]]
                state["sweep"] += 1
                _set_phase(state, _MEASURE, now, "tag %d not seen on the platform (%.0f cm to go; vision sees tags "
                           "%s): head %+.0f deg" % (DOCK_TAG_ID, x_now, seen, state["head_offset"]))
                return STATE_DOCK
            logger.info("dock: tag %d not seen (vision sees tags %s)", DOCK_TAG_ID, seen)
            return _search_spin(state, servokit, sensorHub)
        sleep(0.03)
        return STATE_DOCK

    meas = _fix(state, heading_now)
    state["dr"] = None
    state["head_offset"] = 0.0
    state["sweep"] = 0
    x_l, y_l, err = meas["x_l"], meas["y_l"], meas["err"]
    logger.info(
        "dock fix %d: %.1f cm to go, lateral %+.1f cm, heading %+.1f deg | tag range %.1f, head yaw %+.0f | axis "
        "%.2f (%d close samples, %d rejected, %d far)", state["moves"], x_l, y_l, err, meas["range"],
        camera_yaw_deg(pan_now), _axis_deg(state), len(state["axis"]), state["axis_rejects"], len(state["axis_rough"]),
    )
    if state["undock"]:
        if x_l > DOCK_PLATFORM_CM + DOCK_UNDOCK_SLACK_CM:
            return _exit(state, "undock: not on the dock (%.0f cm out)" % x_l, say="I am not on the dock")
        return _undock(state, servokit, sensorHub)
    if x_l <= DOCK_CONTACT_X_CM and abs(y_l) <= DOCK_FINAL_LATERAL_TOL_CM:
        return _exit(state, "already docked", say="I am already docked")

    move = plan_move(x_l, y_l, err)
    if move[0] == "go" and x_l <= DOCK_STEP_START_CM + DOCK_STEP_ZONE_SLACK_CM:
        if not state["confirming"]:
            # One fix's lateral can jump several cm (the dock axis settling): take another from here first.
            state["confirming"] = True
            _set_phase(state, _MEASURE, monotonic(), "fix calls for a go-around (%.1f cm off the line at %.0f cm "
                       "to go); measuring again" % (y_l, x_l))
            return STATE_DOCK
        state["go_arounds"] += 1
        if state["go_arounds"] > DOCK_MAX_GO_AROUNDS:
            return _exit(state, "still off the line after %d go-arounds" % DOCK_MAX_GO_AROUNDS,
                         say="I could not line up")
        logger.info("dock: go-around %d (%.1f cm off the line at %.0f cm to go)", state["go_arounds"], y_l, x_l)
    state["confirming"] = False
    if move[0] == "final":
        return _start_final(state, now, enc_now, x_l, y_l, err)
    if state["moves"] >= DOCK_MAX_MOVES:
        return _exit(state, "not lined up after %d moves" % state["moves"], say="I could not line up")
    state["moves"] += 1
    return _do_move(state, servokit, sensorHub, move, x_l, y_l)


def _do_move(state, servokit, sensorHub, move, x_l, y_l):
    """One planned move (plan_move), then back to MEASURE with a dead-reckoned pose to aim the head."""
    axis = _axis_deg(state)
    servo.servoJump(servokit, SERVO_PAN, CAM_HOME_PAN_DEG)  # distance moves want the head home
    heading = _imu_heading(sensorHub)
    if heading is None:
        return _exit(state, "no IMU heading", say="I can't dock without my compass")
    th = _line_heading(heading, axis)
    x, y = x_l, y_l
    logger.info("dock move %d: %s", state["moves"], " ".join(m if isinstance(m, str) else "%.1f" % m for m in move))

    def drive(cm, obstacle_stop=True):
        moved = _drive_cm(cm, sensorHub, obstacle_stop=obstacle_stop)
        if moved is None or th is None:
            return None
        return x + moved * math.cos(math.radians(th)), y + moved * math.sin(math.radians(th))

    kind = move[0]
    if kind == "square":
        th = _spin_to(180.0, axis, sensorHub)
    elif kind == "drive":
        pos = drive(move[1])
        if pos is None:
            return _exit(state, "stop")
        x, y = pos
    elif kind == "step":
        # Small turn, short straight; by the charger, so no obstacle stop (the floor pair sees it).
        th = _spin_to(180.0 + move[1], axis, sensorHub)
        if th is None:
            return _exit(state, "stop")
        pos = drive(move[2], obstacle_stop=False)
        if pos is None:
            return _exit(state, "stop")
        x, y = pos
    else:  # "go"
        th = _spin_to(move[1], axis, sensorHub)
        if th is None:
            return _exit(state, "stop")
        pos = drive(move[2])
        if pos is None:
            return _exit(state, "stop")
        x, y = pos
        th = _spin_to(180.0, axis, sensorHub)
    if th is None:
        return _exit(state, "stop")
    state["dr"] = (x, y, th)
    _set_phase(state, _MEASURE, monotonic(), "moved; dead reckoning %.0f cm to go, lateral %+.1f cm" % (x, y))
    return STATE_DOCK


def _imu_heading(sensorHub) -> Optional[float]:
    """The IMU heading, waiting up to DOCK_IMU_MISSING_SEC through a missing sample; None if it stays missing."""
    deadline = monotonic() + DOCK_IMU_MISSING_SEC
    while True:
        heading = imu_heading_deg(sensorHub)
        if heading is not None or monotonic() > deadline:
            return heading
        sleep(0.02)


def _drive_cm(cm, sensorHub, *, obstacle_stop=True) -> Optional[float]:
    """Straight distance move (forward is gated; reverse is not); the encoder travel it made, None on a stop."""
    before = encoder_inches(sensorHub)
    result = navigation.robotDriveDistance(cm / _CM_PER_IN, speed=DOCK_MOVE_SPEED, obstacle_stop=obstacle_stop)
    if navigation.abort_requested():
        return None
    if result is not None and not getattr(result, "ok", True):
        logger.info("dock: %+.1f cm move ended early: %s", cm, getattr(result, "reason", "?"))
    after = encoder_inches(sensorHub)
    if before is None or after is None:
        return cm
    return (after - before) * _CM_PER_IN


def _spin_to(target_deg, axis, sensorHub) -> Optional[float]:
    """Spin in place to line-frame heading `target_deg`, re-spinning on the IMU's word until within
    DOCK_SPIN_TOL_DEG (a spin lands a few degrees off; a 15 deg one turned 10-11 on carpet), at most
    DOCK_SPIN_TRIES spins. The line-frame heading reached, None on a stop."""
    for _ in range(DOCK_SPIN_TRIES):
        heading = _imu_heading(sensorHub)
        if heading is None:
            return None
        turn_ccw = wrap_deg(target_deg - _line_heading(heading, axis))
        if abs(turn_ccw) <= DOCK_SPIN_TOL_DEG:
            break
        navigation.robotSpin(-turn_ccw, speed=SCAN_CLEAR_SPIN_SPEED)  # robotSpin: + = CW
        if navigation.abort_requested():
            return None
        sleep(0.2)  # let the IMU catch the coast
    heading = _imu_heading(sensorHub)
    return None if heading is None else _line_heading(heading, axis)


def _search_spin(state, servokit, sensorHub):
    """No tag in view. With the map's prediction and the tag beyond the head's reach (DOCK_HEAD_REACH_DEG): turn
    once to face it. Otherwise turn DOCK_SEARCH_STEP_DEG with the head home, the short way round when the map
    gives a direction (CCW without one), and look again."""
    predicted = _map_yaw_now(state, _imu_heading(sensorHub))
    if predicted is not None and not state["map_aimed"] and abs(predicted) > DOCK_HEAD_REACH_DEG:
        state["map_aimed"] = True
        turn = predicted
        why = "turning %+.0f deg to where the map puts the tag" % turn
    else:
        servo.servoJump(servokit, SERVO_PAN, CAM_HOME_PAN_DEG)
        state.update(meas=None, dr=None, map_yaw=None)  # its prediction missed: the head stays home now
        turn = math.copysign(DOCK_SEARCH_STEP_DEG, predicted if predicted is not None else state["search_sign"])
        state["search_sign"] = turn
        state["searched_deg"] += DOCK_SEARCH_STEP_DEG
        why = "searching for the tag, %.0f deg turned" % state["searched_deg"]
    navigation.robotSpin(-turn, speed=SCAN_CLEAR_SPIN_SPEED)  # robotSpin: + = CW
    if navigation.abort_requested():
        return _exit(state, "stop while searching")
    _set_phase(state, _MEASURE, monotonic(), why)
    return STATE_DOCK


def _undock(state, servokit, sensorHub):
    """`robo undock`: straight back DOCK_UNDOCK_CM (off the platform), then turn around. The fix just taken
    was a docked view: its axis is remembered for the next dock."""
    servo.servoJump(servokit, SERVO_PAN, CAM_HOME_PAN_DEG)
    moved = _drive_cm(-DOCK_UNDOCK_CM, sensorHub)
    if moved is None:
        return _exit(state, "stop while undocking")
    navigation.robotSpin(180.0, speed=SCAN_CLEAR_SPIN_SPEED)
    if navigation.abort_requested():
        return _exit(state, "stop while turning")
    return _exit(state, "undocked (backed %.0f cm, turned around)" % -moved, say="Undocked")


# ---- FINAL: straight onto the dock ----------------------------------------------------------------


def _start_final(state, now, enc_now, x_l, y_l, err):
    state["final_start_enc"] = enc_now
    state["final_budget_cm"] = max(0.0, x_l - DOCK_STOP_AT_CM) + DOCK_FINAL_OVERRUN_CM
    state["meas"]["enc"] = enc_now
    _set_phase(state, _FINAL, now, "lined up: %.1f cm to go, lateral %+.1f cm, heading %+.1f deg" % (x_l, y_l, err))
    return STATE_DOCK


def _final(state, sensorHub, servokit, tag, frame_ts, heading_now, enc_now, now):
    """Straight, heading trimmed on the IMU; distance from the tag (fresh frames), carried on the encoders."""
    reason = _safety_stopped(state)
    if reason is not None:
        return _exit(state, "safety stop on the final leg: %s" % reason, say="Something is in my way", brake=True)
    _aim_head(servokit, state, heading_now)
    meas = state["meas"]
    axis = _axis_deg(state)
    if axis is None:
        # The final leg is only entered with the axis known; without it there is nothing to steer on.
        return _exit(state, "no dock axis on the final leg", say="I lost the dock", brake=True)
    if tag is not None:
        heading_f, enc_f, pan_f = state["history"].at(frame_ts)
        heading_f = heading_now if heading_f is None else heading_f
        pan_f = CAM_HOME_PAN_DEG if pan_f is None else pan_f
        heading_d = wrap_deg(heading_f - axis)
        fwd, left = tag_in_robot(tag["range_cm"], tag["bearing_deg"], pan_f)
        x_l, y_l, _ = line_pose(*dock_frame_position(fwd, left, heading_d), heading_d)
        meas.update(x_l=x_l, y_l=y_l, enc=enc_f, range=tag["range_cm"])
        if tag["range_cm"] <= 40.0:
            # Close: this frame's normal is good to a fraction of a degree.
            _add_axis_sample(state, _normal_sample(tag, heading_f, pan_f), tag["range_cm"])
            state["close_range"] = tag["range_cm"]
        logger.info("dock[final]: to go %.1f cm lateral %+.1f cm heading %+.1f deg | tag range %.1f | L %.2f R %.2f",
                    x_l, y_l, _heading_err(state, heading_now), tag["range_cm"], *state["cmd"])
    x_now = meas["x_l"] if meas["enc"] is None or enc_now is None else meas["x_l"] - (enc_now - meas["enc"])
    travelled = None if enc_now is None or state["final_start_enc"] is None else enc_now - state["final_start_enc"]
    if x_now <= DOCK_STOP_AT_CM:
        return _finish(state, "reached the dock (%.1f cm to go)" % x_now)
    if travelled is not None and travelled >= state["final_budget_cm"]:
        return _finish(state, "drove %.1f cm, the tag's distance plus %.0f" % (travelled, DOCK_FINAL_OVERRUN_CM))
    err = _heading_err(state, heading_now)
    if err is None:  # axis and heading are both checked above; for the type checker
        return _exit(state, "no heading error on the final leg", say="I lost the dock", brake=True)
    trim = max(-DOCK_FINAL_MAX_DIFF, min(DOCK_FINAL_MAX_DIFF, DOCK_FINAL_HEADING_GAIN * err))
    state["cmd"] = (DOCK_FINAL_SPEED + trim, DOCK_FINAL_SPEED - trim)
    if stalled(state, sensorHub, now, driving_forward=True):
        if x_now <= DOCK_CONTACT_X_CM:
            return _finish(state, "stalled at the charger (%.1f cm to go)" % x_now)
        return _exit(
            state, "stalled on the dock (%.1f cm to go)" % x_now, say=stuck_message("dock", sensorHub), brake=True,
        )
    navigation.steerDrive(*state["cmd"], ttl_sec=DOCK_CMD_TTL_SEC, obstacle_stop=False)
    state["moving"] = True
    sleep(0.03)
    return STATE_DOCK


def _finish(state, why):
    navigation.allStop(brake=True)
    state["moving"] = False
    logger.info("dock: docked: %s; last tag fix lateral %+.1f cm", why, state["meas"]["y_l"])
    if state["close_range"] is not None:
        _remember_axis(_axis_deg(state), state["close_range"], "end of the final leg")
    speak_status("Docked")
    return STATE_IDLE
