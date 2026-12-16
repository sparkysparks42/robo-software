# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Scan mode (`robo scan`): patrol the persisted map, stop at each spot and look around.

`patrol_tick` is the patrol itself; security mode (behaviors/security.py) runs it under its person
watch and alerts. Each stop comes from mapping/patrol.py: a reachable spot in the open, as far as
possible from the last SCAN_VISIT_MEMORY stops, so the robot works its way around the whole map.
The route there is followed one smoothed line or arc per tick (behaviors/route_drive.py, shared
with explore, including its hazard and stuck recovery). At the stop the head sweeps the 8x8 across
SWEEP_PAN_START_DEG..SWEEP_PAN_END_DEG (written into the map unless `map_writes=False`), then comes
home and holds SCAN_LOOK_HOLD_SEC; new tags are marked and an en-route tag fix is taken when due.

Scan needs a map: with none saved, robotmain's dispatch runs explore first, which hands back here
once its frontiers run out. A resumed patrol first tries to localize in place
(localize_before_roaming) and continues on dead reckoning if no known tag or place is found -- the
look at every stop is another chance at a fix. With nowhere to go (the map has sealed the robot in),
it looks around SCAN_BOXED_IN_MAX_LOOKS times and then stops.
"""

from __future__ import annotations

from time import monotonic, sleep

import navigation
from behaviors.localize import (
    approach_and_mark_new_tag,
    auto_mark_visible_tags,
    en_route_fix_due,
    localize_before_roaming,
    try_pose_fix_from_visible_tags,
    wait_for_fresh_tags,
)
from behaviors.route_drive import (
    ARRIVED,
    MOVED,
    STOP,
    GridFree,
    active_blacklist_cells,
    drive_route_step,
    set_route,
)
from config import (
    CAM_HOME_PAN_DEG,
    CAM_HOME_TILT_DEG,
    EXPLORE_TIGHT_INFLATION_CM,
    OWW_COMMAND_STOP,
    SCAN_BOXED_IN_MAX_LOOKS,
    SCAN_LOOK_HOLD_SEC,
    SCAN_MAP_SAVE_EVERY_SEC,
    SCAN_PATROL_SPEED,
    SCAN_STOP_CLEARANCE_CM,
    SCAN_STOP_MIN_TRAVEL_CM,
    SCAN_STOP_SPACING_CM,
    SCAN_STOP_SPREAD_CAP_CM,
    SCAN_VISIT_MEMORY,
    SERVO_TILT,
    STATE_IDLE,
    STATE_SCAN_SPACE,
)
from drivers.servo import servoMove
from mapping.map2d import read_persisted_grid
from mapping.patrol import select_patrol_stop
from mapping.planner import world_to_cell
from mapping.sweep import run_live_sweep
from robot_cancellation import wait_cancelled
from robot_logging import get_logger
from robot_support import require_mode_hardware, speak_status
from vision.vision_proc import MODE_APRILTAG

logger = get_logger("behaviors/scan")


def new_scan_state(*, localized: bool = False) -> dict:
    """Per-session patrol state; robotmain builds one on every `robo scan` entry, and with
    `localized=True` when explore hands off (it is already localized as well as it will get)."""
    return {
        "localize_done": localized,
        "path": [],
        "target_cell": None,
        "target_cells": [],
        "blacklist": {},
        "cliff_blacklist": set(),
        "consecutive_failures": 0,
        "spin_stall_recoveries": 0,
        "stuck_faults": 0,
        "escape_state": {},
        "hazard_turn_state": {},
        "visits": [],  # world (x_cm, y_cm) of recent stops, newest last
        "boxed_in_looks": 0,
    }


def _look_around(label, state, *, mapper, servokit, sensorHub, servo_pan_channel, vision_proxy,
                 marked_tag_ids, map_writes, vision_mode) -> bool:
    """Stopped at a patrol spot: sweep the head across, bring it home and hold, mark new tags, take a tag fix
    when one is due. False on `robo stop`."""
    if vision_proxy is not None and vision_mode != MODE_APRILTAG:
        vision_proxy.set_mode(MODE_APRILTAG)  # tags for the fix and marking; restored below
    try:
        points = run_live_sweep(servokit, sensorHub, servo_pan_channel)
        if navigation.abort_requested():
            return False
        if map_writes and points:
            mapper.update_from_point_cloud(points)
        servoMove(servokit, SERVO_TILT, CAM_HOME_TILT_DEG)  # the sweep leaves the head tilted at the floor
        servoMove(servokit, servo_pan_channel, CAM_HOME_PAN_DEG)
        settled = monotonic()
        if wait_cancelled(float(SCAN_LOOK_HOLD_SEC), navigation.abort_requested, sleep):
            return False
        if vision_proxy is not None:
            wait_for_fresh_tags(vision_proxy, settled)
        if map_writes:
            auto_mark_visible_tags(mapper, vision_proxy, marked_tag_ids)
        due = en_route_fix_due(mapper)
        if due is not None:
            logger.info("%s: tag fix due at the stop: %s", label, due)
            try_pose_fix_from_visible_tags(
                mapper, vision_proxy, servokit, servo_pan_channel, log_label=label,
                approach_speed=SCAN_PATROL_SPEED,
            )
        return not navigation.abort_requested()
    finally:
        if vision_proxy is not None and vision_mode != MODE_APRILTAG:
            vision_proxy.set_mode(vision_mode)


def _plan_next_stop(label, state, *, mapper, look) -> bool:
    """Plan the route to the next patrol stop into `state`. False when the patrol must stop."""
    loaded = read_persisted_grid()
    if loaded is None:
        logger.warning("%s: no persisted map to patrol", label)
        speak_status("No map to patrol yet")
        return False
    grid, cell_cm, origin_col, origin_row = loaded
    pose = mapper.pose
    start_cell = world_to_cell(pose.x_cm, pose.y_cm, cell_cm, origin_col, origin_row)
    visited = [world_to_cell(x, y, cell_cm, origin_col, origin_row) for x, y in state["visits"]]
    blacklist = active_blacklist_cells(state)
    choice = None
    for inflation_cm in (None, EXPLORE_TIGHT_INFLATION_CM):
        choice = select_patrol_stop(
            grid, start_cell, cell_cm, visited_cells=visited, blacklist=blacklist, inflation_cm=inflation_cm,
            clearance_cm=SCAN_STOP_CLEARANCE_CM, min_travel_cm=SCAN_STOP_MIN_TRAVEL_CM,
            spacing_cm=SCAN_STOP_SPACING_CM, spread_cap_cm=SCAN_STOP_SPREAD_CAP_CM,
        )
        if choice is not None:
            break
    if choice is None:
        # The robot drove in here, so the map has sealed it into a pocket. It is not stuck (the map says
        # so, not the chassis), so no corner escape: look around to re-observe and plan again.
        looks = state["boxed_in_looks"]
        if looks >= SCAN_BOXED_IN_MAX_LOOKS:
            logger.warning("%s: nowhere reachable to patrol after %d look-arounds -> idle", label, looks)
            speak_status("I can't reach anywhere to patrol")
            return False
        state["boxed_in_looks"] = looks + 1
        logger.warning("%s: nowhere reachable to patrol, looking around %d/%d", label, looks + 1,
                       SCAN_BOXED_IN_MAX_LOOKS)
        return look()
    state["boxed_in_looks"] = 0
    if choice.target_cell != state["target_cell"]:
        state["consecutive_failures"] = 0
    set_route(
        state, choice.path_cells, choice.target_cell, [choice.target_cell], pose,
        cell_cm, origin_col, origin_row, GridFree(choice.blocked, cell_cm, origin_col, origin_row),
    )
    logger.info(
        "%s: patrolling to %s via %d leg(s): %s", label, choice.target_cell, len(state["path"]),
        " ".join(f"({x:.0f},{y:.0f})" for x, y in state["path"]),
    )
    return True


def patrol_tick(
    label, state, *, mapper, servokit, imuReader, encoderTracker, sensorHub, servo_pan_channel,
    vision_proxy, marked_tag_ids, map_writes=True, vision_mode=MODE_APRILTAG, overhead_stop_cm=None,
) -> bool:
    """One patrol tick. False when the patrol must end (robo stop, nowhere to go, stuck); the caller
    saves, stops and goes idle. `vision_mode` is the caller's own detector mode, kept outside the look.
    `overhead_stop_cm`: the 8x8 overhead stop distance while driving (halloween's costume), None for the
    default."""
    def look() -> bool:
        return _look_around(
            label, state, mapper=mapper, servokit=servokit, sensorHub=sensorHub,
            servo_pan_channel=servo_pan_channel, vision_proxy=vision_proxy, marked_tag_ids=marked_tag_ids,
            map_writes=map_writes, vision_mode=vision_mode,
        )

    if not state["localize_done"]:
        state["localize_done"] = True  # one-shot attempt, regardless of outcome
        if vision_proxy is not None and vision_mode != MODE_APRILTAG:
            vision_proxy.set_mode(MODE_APRILTAG)
        localized = localize_before_roaming(
            mapper, vision_proxy, servokit, servo_pan_channel, approach_speed=SCAN_PATROL_SPEED,
            marked_tag_ids=marked_tag_ids if map_writes else None,
        )
        if vision_proxy is not None and vision_mode != MODE_APRILTAG:
            vision_proxy.set_mode(vision_mode)
        if navigation.abort_requested():
            return False
        if localized:
            mapper.save()
            speak_status("Localized")
        else:
            logger.info("%s: could not find a known tag to localize against, continuing on dead reckoning", label)
            speak_status("Continuing without a tag fix")
        return True

    if not state["path"]:
        return _plan_next_stop(label, state, mapper=mapper, look=look)

    outcome, _travelled_cm = drive_route_step(
        label, state, mapper, servokit=servokit, imuReader=imuReader, encoderTracker=encoderTracker,
        sensorHub=sensorHub, servo_pan_channel=servo_pan_channel, speed=SCAN_PATROL_SPEED,
        overhead_stop_cm=overhead_stop_cm,
    )
    if outcome == STOP:
        return False
    arrived = outcome == ARRIVED or (outcome == MOVED and not state["path"])
    if outcome == MOVED and map_writes:
        auto_mark_visible_tags(mapper, vision_proxy, marked_tag_ids)
        if approach_and_mark_new_tag(
            mapper, vision_proxy, servokit, servo_pan_channel, marked_tag_ids,
            approach_speed=SCAN_PATROL_SPEED, log_label=label,
        ):
            state["path"] = []  # the approach drove off the route: replan
        if navigation.abort_requested():
            return False
    if arrived:
        mapper.set_current_path([])
        state["path"] = []
        state["target_cell"] = None
        pose = mapper.pose
        state["visits"] = (state["visits"] + [(pose.x_cm, pose.y_cm)])[-int(SCAN_VISIT_MEMORY):]
        logger.info("%s: at the patrol stop (%.0f, %.0f), looking around", label, pose.x_cm, pose.y_cm)
        return look()
    return True


def run_scan_mode(
    *,
    sensorHub,
    mapper,
    servokit,
    imuReader,
    encoderTracker,
    verbalCommand,
    servo_pan_channel,
    vision_proxy=None,
    scan_state=None,
    marked_tag_ids=None,
):
    """Called every main-loop tick while `mainState == STATE_SCAN_SPACE`."""
    if scan_state is None:
        scan_state = new_scan_state()
    if marked_tag_ids is None:
        marked_tag_ids = set()
    if not require_mode_hardware("scan", sensorHub=sensorHub, require_proximity_hw=True):
        navigation.allStop()
        mapper.set_current_path([])
        sleep(0.2)
        return STATE_IDLE
    if vision_proxy is not None:
        vision_proxy.set_mode(MODE_APRILTAG)
    keep_going = patrol_tick(
        "scan", scan_state, mapper=mapper, servokit=servokit, imuReader=imuReader,
        encoderTracker=encoderTracker, sensorHub=sensorHub, servo_pan_channel=servo_pan_channel,
        vision_proxy=vision_proxy, marked_tag_ids=marked_tag_ids,
    )
    if not keep_going or verbalCommand == OWW_COMMAND_STOP or navigation.abort_requested():
        logger.info("stopping scan")
        mapper.save()
        mapper.set_current_path([])
        navigation.allStop()
        return STATE_IDLE
    mapper.maybe_save(SCAN_MAP_SAVE_EVERY_SEC)
    return STATE_SCAN_SPACE
