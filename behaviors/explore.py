# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Frontier-based exploration. NAV_MAP_UPGRADE_PLAN.md Workstream D.

`robo explore`: replaces `robo map`'s random 55-115deg turn-away with goal-directed navigation
toward the boundary between known and unknown space. A NEW command, not a change to `robo map`'s
own roam policy -- see the plan's design decisions for why (lower risk, independently revertable).

Segment-driving uses blocking `navigation.robotSpin`/`robotDriveDistance` (the latter is always
`safety=True` internally) -- the SAME per-primitive hazard protection every other primitive call
in this codebase already gets -- rather than `navigation.runtime.apply_shared_proximity_safety`
(built for continuous open-loop steering with no natural stopping point, not distance-terminated
segments). Failures go through behaviors/route_drive.py's ladder, shared with scan:
consecutive-failure counting per target, a blacklist, one `run_corner_escape` attempt.

Hardware-validated 2026-09-10 (see NAV_MAP_UPGRADE_PLAN.md Workstream D notes) -- localized, drove
to real frontiers, self-recovered from corner escapes, and terminated cleanly.

**2026-09-10, operator direction:** a missing/out-of-range AprilTag must NEVER stop exploration --
this session hit that repeatedly on a large, sparsely-tagged house (the one tag placed before the
first `robo map` session falls out of the ~1m trust range within a couple of meters of travel, and
every subsequent `robo explore` call demanded a fresh in-range fix before it would move at all).
Two fixes landed together:

1. The one-shot startup `localize_before_roaming` attempt is now best-effort, same stance
   `_anchor_fresh_map` (behaviors/map_space.py) already takes for a brand-new map: try it, but
   proceed on dead-reckoning regardless of outcome -- never refuse to explore.
2. The drive loop now grows its OWN anchor network as it goes: `auto_mark_visible_tags` (any new
   tag spotted) and `try_pose_fix_from_visible_tags` (an opportunistic re-fix against any ALREADY
   known tag passed en route) both fire after every successful segment, mirroring `robo goto`'s
   identical pattern (behaviors/goto.py) exactly. `robo map` already did the marking half of this;
   explore previously did neither.

Net effect: exploration now runs on pure odometry/dead-reckoning whenever no tag is available, and
self-corrects opportunistically whenever one comes into view, instead of hard-blocking on a single
pre-placed anchor. Drift between fixes is an accepted, documented risk elsewhere in this codebase
(see AGENTS.md) -- not something to tune away here either.

**2026-09-18, Documentation/TODO.md's map/explore consolidation: `robo map`'s old random-bounce roam retired.**
`robo explore` is now the ONLY roam-and-build-a-map mode -- `robo map` (behaviors/map_space.py) is
a stub reserved for a future wall-follow implementation and no longer builds a map at all. The one
thing `robo map` could do that explore couldn't -- start from a genuinely empty map, with nothing
yet to localize against -- is folded in here as the `explore_state["fresh"]` branch of the
localize-gate below (set by robotmain's OWW_COMMAND_EXPLORE dispatch exactly like `robo map`'s own
dispatch used to).

**Hand-off to scan.** Running out of reachable frontiers does not end an explicit Explore command:
`_hand_off_to_patrol` switches to `robo scan`'s patrol (behaviors/scan.py), which keeps visiting
mapped space -- and lets ordinary contradictory free-ray evidence clear stale cells like a moved
chair -- until `robo stop`. `explore_state["handoff_state"]` (set at dispatch) names the patrol to
hand to: scan, or security when `robo security` started with no map. Explore itself stops only for
`EXPLORE_MAX_DISTANCE_IN`/`_MAX_SESSION_SEC`/battery gates or `robo stop`.

Driving uses behaviors/route_drive.py (shared with scan): one smoothed line or arc per tick, and the
shared failure ladder (hazard backoff, spin-stall nudge, blacklist, corner escape).
"""

from __future__ import annotations

from time import monotonic, sleep

import navigation
from behaviors.localize import (
    NewTagSightings,
    approach_and_mark_new_tag,
    approach_tags_glimpsed,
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
    EXPLORE_BOOTSTRAP_GRID_WAIT_INTERVAL_SEC,
    EXPLORE_BOOTSTRAP_GRID_WAIT_TIMEOUT_SEC,
    EXPLORE_MAP_SAVE_EVERY_SEC,
    EXPLORE_MAX_DISTANCE_IN,
    EXPLORE_MAX_SESSION_SEC,
    EXPLORE_SEGMENT_SPEED,
    EXPLORE_TIGHT_INFLATION_CM,
    EXPLORE_VIEWPOINT_SWEEP_SECTORS,
    OWW_COMMAND_STOP,
    STATE_EXPLORE,
    STATE_IDLE,
    STATE_SCAN_SPACE,
)
from mapping.frontier import detect_frontiers, select_frontier
from mapping.map2d import read_persisted_grid, read_persisted_planning_state
from mapping.planner import build_costmap
from mapping.sweep import run_hazard_sweep as _hazard_sweep
from mapping.sweep import run_live_sweep
from robot_logging import get_logger
from robot_support import require_mode_hardware, speak_status
from vision.vision_proc import MODE_APRILTAG

logger = get_logger("behaviors/explore")


def _bootstrap_grid_sweep(mapper, servokit, sensorHub, servo_pan_channel) -> int:
    """Single wide-angle, fine-step ToF sweep -- `run_live_sweep`'s OWN defaults
    (SWEEP_PAN_START/END/STEP_DEG: a 90deg arc at 4deg steps, 23 positions), the same "full
    mapping sweep" behaviors/map_space.py's retired do_hazard_sweep compared itself against, NOT
    `_hazard_sweep`'s narrower/coarser MAP_HAZARD_SWEEP_ARC/STEP_DEG (60deg/15deg, ~5 positions --
    fine for a quick hazard-recovery look mid-drive, but confirmed live 2026-09-18 to leave the
    fresh-map bootstrap with too little free-cell coverage: only 6 free cells total after one
    hazard sweep, one frontier just barely above the minimum-cluster-size cutoff, and it never
    planned a reachable route -- `run_explore_mode` declared "exploration complete" having driven
    nowhere). Still exactly ONE sweep from ONE heading with zero chassis rotation in between --
    more real coverage, not a second heading to disagree with the first."""
    points = run_live_sweep(servokit, sensorHub, servo_pan_channel)
    if not points:
        return 0
    mapper.update_from_point_cloud(points)
    return len(points)


def _wait_for_bootstrap_grid_to_land() -> None:
    """Fresh-map bootstrap only: bounded poll for the just-enqueued `update_from_point_cloud` +
    `save()` to actually land before the caller lets the normal replan loop read it back.

    `mapper` here is PROC_MAPPING_PROCESS's `RemoteMapper` (mapping/proc.py) by default --
    every one of its methods just enqueues to the mapping child process and returns None
    immediately; the real raycasting and npz write happen later, with no ack back to this
    process. Confirmed live 2026-09-18: on a just-cleared map, the very next tick's
    `read_persisted_grid()` (the frontier loop's own normal replan path, right after this
    function returns) reliably won that race, reading the pre-sweep EMPTY file -- `detect_
    frontiers` found nothing and `run_explore_mode` declared "exploration complete" having driven
    nowhere, even though the grid on disk a moment later (checked by hand) had the full sweep's
    data. Every LATER replan already tolerates this same staleness fine -- `mapper.maybe_save`'s
    own wall-clock throttle means a replan is ALREADY expected to sometimes read slightly-stale-
    but-substantial data -- so this is the one transition (zero data -> some data, for the very
    first time) that actually needs to wait for the write to land. Same "wait for an async
    pipeline to catch up" shape as `wait_for_fresh_tags` (behaviors/localize.py), applied to the
    mapping process instead of the vision one.

    Best-effort: if the timeout elapses with nothing found, this just returns anyway -- the
    normal frontier loop's own "no more frontiers" handling is the correct fallback for a
    genuinely empty sweep (e.g. the robot facing a wall with no floor in view), not a hang here.
    """
    deadline = monotonic() + float(EXPLORE_BOOTSTRAP_GRID_WAIT_TIMEOUT_SEC)
    while monotonic() < deadline:
        if navigation.abort_requested():
            return
        loaded = read_persisted_grid()
        if loaded is not None and detect_frontiers(loaded[0]):
            return
        sleep(float(EXPLORE_BOOTSTRAP_GRID_WAIT_INTERVAL_SEC))


def _viewpoint_surround_sweep(
    mapper, servokit, sensorHub, servo_pan_channel, vision_proxy, marked_tag_ids,
    approach_new_tags=True,
) -> bool:
    """EXPLORE_VIEWPOINT_SWEEP_SECTORS x (pan sweep + 90deg CW spin) for a full-surround look at a
    reached frontier -- the doc's own "biggest map-quality-per-minute lever." CW spins per §5.2's
    measured slip (CW ~6-7% vs CCW ~19-21% on carpet).

    Also the best chance this whole loop gets to spot a new AprilTag (a genuine 360deg look
    around), so it auto-marks after each pan sweep with the head back at home -- camera-only, no
    extra hardware motion beyond what this sweep already does. A new tag the camera sees at ANY pan
    step of a sector's sweep is noted (`NewTagSightings`, by map position), and once all sectors are
    done the robot goes to each one, nearest first: turns toward it, centres on it, closes range and
    marks it (`approach_tags_glimpsed`). The off-centre glimpse only says where to turn; the mark is
    always taken with the camera centred. Finishing the look-around first keeps the map's 360deg
    survey from one spot intact before the robot drives anywhere.

    Waits for a tags reading published after `_hazard_sweep` finishes before marking (2026-09-17
    fix): `_hazard_sweep` drives the pan servo through several positions in one call, and
    `auto_mark_visible_tags` trusts `last_requested_angle(SERVO_PAN)` -- the servo's FINAL
    position -- as the angle behind whatever tag detection is currently "latest," with only a
    generic MARK_TAG_STALE_SEC (0.5s) staleness check. At ~10Hz vision publish, that staleness
    window is loose enough to still admit a detection frame captured at an EARLIER pan position
    mid-sweep, misattributing the wrong pan_offset_deg to it and shifting the resulting map-frame
    tag position -- the exact bug class `wait_for_fresh_tags` was built to close for the
    pose-fix path (see behaviors/localize.py's docstring there). This is the one call site that
    stacks a fast multi-position pan sweep directly in front of a mark call, and it's explore's
    primary way of discovering new tags (a full 360deg look at every reached frontier), so this
    bug landed disproportionately on exploration-mode tag positions rather than `robo map`'s
    (whose own hazard sweep never calls auto_mark_visible_tags at all).

    `approach_new_tags=False` (the manual-map 360 scan) skips noting and going to new tags: that
    drives the chassis toward a spotted tag on its own, which an operator-triggered scan must not.

    Returns True if it ran to completion, False if `robo stop` cut it short mid-sweep -- both
    call sites must check this and stop dead rather than silently returning STATE_EXPLORE and
    letting the main loop call back in for another full sweep. Found live 2026-09-09: a `robo
    stop` during this sweep DID kill the in-flight motor command immediately (the abort is real),
    but with no caller checking the return value, `run_explore_mode` kept unconditionally handing
    back STATE_EXPLORE, so the very next tick re-entered and started an entirely fresh sweep --
    from the outside this looked exactly like the stop being ignored.
    """
    sightings = (
        NewTagSightings(mapper, vision_proxy, marked_tag_ids)
        if approach_new_tags and vision_proxy is not None else None
    )
    for _ in range(EXPLORE_VIEWPOINT_SWEEP_SECTORS):
        _hazard_sweep(
            mapper, servokit, sensorHub, servo_pan_channel,
            on_step=sightings.look if sightings is not None else None,
        )
        if navigation.abort_requested():
            return False
        if vision_proxy is not None:
            wait_for_fresh_tags(vision_proxy, monotonic())
        auto_mark_visible_tags(mapper, vision_proxy, marked_tag_ids)
        if navigation.abort_requested():
            return False
        # This loop alone can run 10s+ (4 sectors x sweep+spin) inside one blocking call, longer
        # than a viewer waiting on the web UI's 1s /map poll wants to sit on a stale image -- save
        # each sector's new points as they land rather than only once the whole sweep finishes.
        mapper.maybe_save(EXPLORE_MAP_SAVE_EVERY_SEC)
        if navigation.abort_requested():
            return False
        navigation.robotSpin(90.0, speed=EXPLORE_SEGMENT_SPEED)
        if navigation.abort_requested():
            return False
    if sightings is not None and sightings.tags:
        approach_tags_glimpsed(
            mapper, vision_proxy, servokit, servo_pan_channel, marked_tag_ids, sightings,
            approach_speed=EXPLORE_SEGMENT_SPEED,
        )
        mapper.maybe_save(EXPLORE_MAP_SAVE_EVERY_SEC)
        if navigation.abort_requested():
            return False
    return True


def _retire_degenerate_target(
    explore_state, mapper, servokit, sensorHub, servo_pan_channel, vision_proxy, marked_tag_ids,
    verbalCommand,
):
    """The frontier replan branch in `_drive_explore_tick`: a target whose
    planned path collapsed to just the robot's own current cell has genuinely been visited (its
    viewpoint just got surveyed), so it must be retired the same way a successfully completed one
    is -- see the frontier branch's own 2026-09-09 comment for why leaving it un-blacklisted causes
    an infinite re-sweep loop on the same spot.

    Returns the state the caller should hand straight back to `run_explore_mode`.
    """
    swept_ok = _viewpoint_surround_sweep(
        mapper, servokit, sensorHub, servo_pan_channel, vision_proxy, marked_tag_ids,
    )
    explore_state["blacklist"][explore_state["target_cell"]] = monotonic()
    explore_state["target_cell"] = None
    if not swept_ok:
        mapper.save()
        navigation.allStop()
        return STATE_IDLE
    mapper.maybe_save(EXPLORE_MAP_SAVE_EVERY_SEC)
    if verbalCommand == OWW_COMMAND_STOP:
        logger.info("stopping explore")
        mapper.save()
        navigation.allStop()
        return STATE_IDLE
    return STATE_EXPLORE


def _hand_off_to_patrol(explore_state, frontiers, active_blacklist, mapper):
    """No frontier is reachable, even at EXPLORE_TIGHT_INFLATION_CM: the reachable map is covered.
    Hand off to the patrol named by explore_state["handoff_state"] (scan by default), which keeps
    visiting mapped space until `robo stop`. Frontiers that are left but unreachable (a pocket the
    map has sealed, a closed door) are the patrol's business too: it looks around when it has
    nowhere to go."""
    open_frontiers = sum(1 for f in frontiers if any(c not in active_blacklist for c in f.cells))
    if open_frontiers == 0:
        logger.info("explore: no frontiers left, map covered -> patrolling")
        speak_status("Map done, patrolling")
    else:
        logger.info("explore: %d frontiers left but none reachable -> patrolling", open_frontiers)
        speak_status("I can't reach the rest of the map, patrolling")
    mapper.save()
    mapper.set_current_path([])
    explore_state["path"] = []
    explore_state["target_cell"] = None
    return explore_state.get("handoff_state", STATE_SCAN_SPACE)


def _warn_if_fresh_session_marked_no_tags(marked_tag_ids) -> None:
    """D-9/§5.10, folded in from the old `robo map` mode (behaviors/map_space.py, retired -- see
    Documentation/TODO.md's map/explore consolidation): a fresh session that never marks a tag leaves the saved
    map with no anchor, so the NEXT `robo explore` on it has nothing to localize against and will
    have to bootstrap fresh all over again.

    `marked_tag_ids` is cleared at the exact moment a map goes fresh (robotmain's
    OWW_COMMAND_EXPLORE dispatch) and only ever grows for the rest of that map's lifetime, so
    "still empty here" is exactly "this fresh session marked zero tags" -- no separate per-session
    counter needed the way `robo map`'s own version tracked one."""
    if marked_tag_ids:
        return
    logger.warning(
        "explore: WARNING this session marked zero tags -- the saved map has no anchor and the "
        "next robo explore will not be able to localize against it",
    )
    speak_status("Warning, no tags were marked this session")


def run_explore_mode(
    *,
    sensorHub,
    mapper,
    servokit,
    imuReader,
    encoderTracker,
    metrics,
    verbalCommand,
    servo_pan_channel,
    vision_proxy=None,
    explore_state=None,
    marked_tag_ids=None,
):
    """Called every main-loop tick while `mainState == STATE_EXPLORE`. Thin wrapper around
    `_drive_explore_tick` so the fresh-session tag-marking warning above can fire on EVERY path
    back to STATE_IDLE, not just the couple of exits `robo map`'s own version bothered to cover --
    unlike map's old open-ended roam (which only ever stopped via an explicit `robo stop` or
    corner-escape giving up), explore's most common ending is "exploration complete" (no more
    frontiers), which is exactly the case this warning most needs to catch.
    """
    if explore_state is None:
        explore_state = {}
    if marked_tag_ids is None:
        marked_tag_ids = set()
    explore_state.setdefault("fresh", False)
    next_state = _drive_explore_tick(
        sensorHub=sensorHub,
        mapper=mapper,
        servokit=servokit,
        imuReader=imuReader,
        encoderTracker=encoderTracker,
        metrics=metrics,
        verbalCommand=verbalCommand,
        servo_pan_channel=servo_pan_channel,
        vision_proxy=vision_proxy,
        explore_state=explore_state,
        marked_tag_ids=marked_tag_ids,
    )
    if navigation.abort_requested():
        # 2026-09-27 fix (hardware-observed): ingress STOP latches the abort, this tick returns to
        # IDLE, and by the time robotmain consumes the STOP token mainState is already IDLE -- so
        # its "save the map on STOP" branch (EXPLORE/GOTO/SCAN/MAP only) never runs. Several
        # abort exits inside _drive_explore_tick (e.g. right after the startup anchor sweep) return
        # without saving, so everything since the last periodic save -- including tags just marked
        # on a fresh map -- lived only in the mapping process and was lost on the next restart.
        # Saving here covers every abort exit at once.
        mapper.save()
        mapper.set_current_path([])
        return STATE_IDLE
    if next_state != STATE_EXPLORE:
        mapper.set_current_path([])
        if explore_state.get("fresh") and explore_state.get("localize_done"):
            _warn_if_fresh_session_marked_no_tags(marked_tag_ids)
    return next_state


def _drive_explore_tick(
    *,
    sensorHub,
    mapper,
    servokit,
    imuReader,
    encoderTracker,
    metrics,
    verbalCommand,
    servo_pan_channel,
    vision_proxy,
    explore_state,
    marked_tag_ids,
):
    """`explore_state` is a caller-owned dict, process-lifetime, same pattern as
    `shared_scan_stuck_state`/`marked_tag_ids`.

    `marked_tag_ids` is a process-lifetime set (robotmain owns it) -- "already marked this
    session" needs to hold across repeated `robo explore` calls, or a later session could try to
    re-mark a tag an earlier one already placed. See `behaviors.localize.auto_mark_visible_tags`.
    """
    explore_state.setdefault("target_cell", None)
    explore_state.setdefault("target_cells", [])  # the target's whole frontier cluster
    explore_state.setdefault("cliff_blacklist", set())  # frontier cells behind a cliff; no expiry
    explore_state.setdefault("path", [])
    explore_state.setdefault("blacklist", {})  # cell -> monotonic() timestamp, not a bare set
    explore_state.setdefault("consecutive_failures", 0)
    explore_state.setdefault("spin_stall_recoveries", 0)
    explore_state.setdefault("stuck_faults", 0)  # consecutive _chassis_held failures
    explore_state.setdefault("distance_in", 0.0)
    explore_state.setdefault("session_start_ts", None)
    explore_state.setdefault("localize_done", True)
    explore_state.setdefault("escape_state", {})

    if not require_mode_hardware("explore", sensorHub=sensorHub, require_proximity_hw=True):
        navigation.allStop()
        return STATE_IDLE

    if vision_proxy is not None:
        vision_proxy.set_mode(MODE_APRILTAG)  # needed by the localize-before-roaming gate below

    if explore_state["session_start_ts"] is None:
        explore_state["session_start_ts"] = monotonic()
        # Clear any route overlay a previous behavior left on the web map; explore draws its own
        # smoothed route each tick (behaviors/route_drive.py) and clears it on every exit.
        mapper.set_current_path([])

    if not explore_state["localize_done"]:
        explore_state["localize_done"] = True  # one-shot attempt, regardless of outcome
        if explore_state.get("fresh"):
            # D-9 fresh-map bootstrap, folded in from the old `robo map` startup path
            # (behaviors/map_space.py::_anchor_fresh_map, retired -- see Documentation/TODO.md's map/explore
            # consolidation). Unlike a resumed map, a just-reset grid has no free cells ANYWHERE
            # yet -- detect_frontiers only ever finds a frontier at a free cell adjacent to
            # unknown space, so without seeding some real cells first, the very first replan below
            # would find nothing and declare "exploration complete" before the robot ever moved.
            #
            # 2026-09-18 fix (operator-observed, hardware): this used to call
            # _viewpoint_surround_sweep here (4 sectors of pan-sweep + 90deg spin, stitching all
            # four ToF sweeps into the grid with no pose correction in between) -- on carpet, where
            # a `robotSpin` demand-relative stall is common (confirmed live: 2 stalls in this one
            # bootstrap, actual achieved rotation only ~208deg of the nominal 360deg total), that
            # left the four sweeps captured from inconsistent, unevenly-slipped headings all
            # stacked into one map. In an enclosed test box with walls only ~50-100cm out, even a
            # few degrees of resulting heading error puts the SAME wall's ToF hits several grid
            # cells apart across sectors -- a visible ghost/duplicate-wall artifact sitting in
            # otherwise-open floor, confirmed against a golden reference map of the same box.
            # `_viewpoint_surround_sweep` is safe when it runs LATER, after the robot has actually
            # translated to a new viewpoint (heading error stays bounded by just one segment's
            # worth of drift) -- it is not safe as the very FIRST thing a fresh session does, cold,
            # with zero grounding yet. Replaced with the same tag-only search `localize_before_
            # roaming` already uses (no chassis spin's ToF data ever reaches the grid -- pure
            # camera pan sweep plus a bounded chassis-rotation fallback that aborts on its own
            # first genuine spin fault, matching the old `_anchor_fresh_map`'s discipline) plus
            # exactly ONE `_bootstrap_grid_sweep` at whatever single heading that search ends on
            # -- one sweep can't disagree with itself, so there is no cross-heading drift to
            # stack. Uses the wider/finer sweep, not `_hazard_sweep`'s narrower one -- see
            # `_bootstrap_grid_sweep`'s own docstring for why the coarser sweep left too little
            # free-cell coverage for the very first frontier replan to find anything reachable.
            localized = localize_before_roaming(
                mapper, vision_proxy, servokit, servo_pan_channel, approach_speed=EXPLORE_SEGMENT_SPEED,
                marked_tag_ids=marked_tag_ids,
            )
            if navigation.abort_requested():
                return STATE_IDLE
            if localized:
                logger.info("explore: startup anchor sweep marked a tag")
                speak_status("Anchored on a tag")
            else:
                # 2026-09-18 fix (operator directive): logged, not spoken -- announcing "no tag
                # found" right after "Starting a new map" sounded like a failure report mid-
                # session, even though this is a normal, expected outcome (nothing to anchor
                # against yet on a brand-new map) and exploration continues immediately either
                # way. The positive outcome above stays spoken since it's genuinely useful,
                # non-alarming feedback.
                logger.info("explore: startup anchor sweep found no tag, exploring anyway")
            _bootstrap_grid_sweep(mapper, servokit, sensorHub, servo_pan_channel)
            if navigation.abort_requested():
                return STATE_IDLE
            mapper.save()
            _wait_for_bootstrap_grid_to_land()
            return STATE_EXPLORE
        # Best-effort only, per operator direction 2026-09-10: a missing/out-of-range tag must
        # NEVER stop exploration -- proceed on dead-reckoning either way (same stance the fresh
        # branch above takes for a brand-new map). The opportunistic auto-mark/re-fix calls in the
        # drive loop below are what keep this honest as it goes. `marked_tag_ids=marked_tag_ids`
        # (2026-09-17 fix): on a RESUMED map this startup search is the ONLY thing that runs
        # before normal roaming, so it must be able to mark a brand-new tag it happens to see
        # while searching for a known one, not just discard it as "not a known/mapped tag"
        # (operator live-observed exactly this: a tag clearly boxed on camera during this search
        # never made it into the map).
        localized = localize_before_roaming(
            mapper, vision_proxy, servokit, servo_pan_channel, approach_speed=EXPLORE_SEGMENT_SPEED,
            marked_tag_ids=marked_tag_ids,
        )
        if navigation.abort_requested():
            return STATE_IDLE
        if localized:
            mapper.save()
            speak_status("Localized")
        else:
            logger.info(
                "explore: could not find a known tag to localize against, "
                "continuing on dead reckoning",
            )
            speak_status("Continuing without a tag fix")
        return STATE_EXPLORE

    elapsed_sec = monotonic() - explore_state["session_start_ts"]
    if elapsed_sec >= EXPLORE_MAX_SESSION_SEC:
        logger.info("explore: session time bound reached (%.0fs)", elapsed_sec)
        speak_status("Exploration session limit reached")
        mapper.save()
        navigation.allStop()
        return STATE_IDLE
    if explore_state["distance_in"] >= EXPLORE_MAX_DISTANCE_IN:
        logger.info("explore: distance bound reached (%.0fin)", explore_state["distance_in"])
        speak_status("Exploration distance limit reached")
        mapper.save()
        navigation.allStop()
        return STATE_IDLE

    if not explore_state["path"]:
        loaded = read_persisted_planning_state()
        if loaded is None:
            logger.warning("explore: no persisted map to explore")
            speak_status("No map to explore yet")
            navigation.allStop()
            return STATE_IDLE
        grid, cell_cm, origin_col, origin_row = loaded.grid, loaded.cell_cm, loaded.origin_col, loaded.origin_row
        pose = mapper.pose
        frontiers = detect_frontiers(grid)
        active_blacklist = active_blacklist_cells(explore_state)
        inflation_cm = None
        choice = select_frontier(
            frontiers, grid, cell_cm, origin_col, origin_row, pose.x_cm, pose.y_cm,
            blacklist_cells=active_blacklist,
            current_target_cell=explore_state["target_cell"],
        )
        if choice is None:
            # See EXPLORE_TIGHT_INFLATION_CM's config.py comment: normal padding can seal a real,
            # open lane around stray speckle. Retry tighter before handing off, so a
            # still-unexplored frontier beats patrolling mapped space.
            inflation_cm = EXPLORE_TIGHT_INFLATION_CM
            choice = select_frontier(
                frontiers, grid, cell_cm, origin_col, origin_row, pose.x_cm, pose.y_cm,
                blacklist_cells=active_blacklist,
                current_target_cell=explore_state["target_cell"],
                inflation_cm=inflation_cm,
            )
            if choice is not None:
                logger.info(
                    "explore: frontier %s reachable only at tight inflation (%.0fcm)",
                    choice.goal_cell, EXPLORE_TIGHT_INFLATION_CM,
                )
        if choice is None:
            return _hand_off_to_patrol(explore_state, frontiers, active_blacklist, mapper)
        # Only reset the failure count on a genuinely NEW target -- a re-plan to the SAME
        # target (the common case right after a failed segment, since select_frontier's
        # hysteresis prefers sticking with the current target) must NOT wipe out the failures
        # that just happened, or EXPLORE_TARGET_MAX_FAILURES can never be reached. Found on
        # real hardware 2026-09-09: an obstacle sat right at a frontier's edge, invisible to
        # the map until a hazard sweep looked at it, and the impossible-to-reach segment got
        # re-planned and re-driven identically (down to the same drive_in to 13 decimal places)
        # for 20+ cycles over 80s because this reset the counter to 0 every single time, never
        # once reaching the blacklist threshold.
        if choice.goal_cell != explore_state["target_cell"]:
            explore_state["consecutive_failures"] = 0
        # Arcs are validated against the strict costmap (unknown blocked): the frontier route itself
        # may run along unknown space, but a fillet or start arc must not cut through it.
        free = GridFree(
            build_costmap(grid, cell_cm, unknown_is_blocked=True, inflation_cm=inflation_cm),
            cell_cm, origin_col, origin_row,
        )
        set_route(
            explore_state, choice.path, choice.goal_cell, choice.frontier.cells, pose,
            cell_cm, origin_col, origin_row, free,
        )
        if not explore_state["path"]:
            # Degenerate case: the frontier target was already effectively where we're
            # standing. Found live 2026-09-09: this used to leave the target un-blacklisted,
            # so the VERY NEXT tick's replan re-selected the SAME frontier, hit this same
            # degenerate branch, and swept again -- forever. A degenerate target has genuinely
            # been visited (its viewpoint just got surveyed), so it must be retired the same
            # way a successfully completed one is, not left for select_frontier to hand back
            # immediately.
            return _retire_degenerate_target(
                explore_state, mapper, servokit, sensorHub, servo_pan_channel, vision_proxy,
                marked_tag_ids, verbalCommand,
            )

    # One smoothed primitive per tick (lines joined by arcs, navigation/route_follow.py), re-smoothed
    # from the live pose every tick. A long straight leg is driven EXPLORE_SEGMENT_MAX_HOP_CM at a
    # time so the tag checks below run along it (2026-09-17: a tag glimpsed partway through one
    # long blocking drive was out of view by the single post-drive check).
    outcome, travelled_cm = drive_route_step(
        "explore", explore_state, mapper, servokit=servokit, imuReader=imuReader,
        encoderTracker=encoderTracker, sensorHub=sensorHub, servo_pan_channel=servo_pan_channel,
        speed=EXPLORE_SEGMENT_SPEED,
    )
    if outcome == STOP:
        mapper.save()
        navigation.allStop()
        return STATE_IDLE
    # Read before the tag checks below: a pose fix or a tag approach also clears the path, for a replan.
    arrived = outcome == ARRIVED or (outcome == MOVED and not explore_state["path"])
    if outcome == MOVED:
        explore_state["distance_in"] += travelled_cm / 2.54
        # Grow the anchor network as we go (any new tag spotted), and correct drift from an already-known tag passed
        # en route -- but only when the pose needs it (en_route_fix_due): the fix may drive to the tag, and a tag merely
        # in view is not worth leaving the route for. Neither call refuses or blocks exploration.
        auto_mark_visible_tags(mapper, vision_proxy, marked_tag_ids)
        due = en_route_fix_due(mapper)
        if due is not None:
            logger.info("explore: en-route tag fix due: %s", due)
            if try_pose_fix_from_visible_tags(
                mapper, vision_proxy, servokit, servo_pan_channel, log_label="explore",
                approach_speed=EXPLORE_SEGMENT_SPEED,
            ):
                explore_state["path"] = []  # planned from the old pose: replan from the corrected one
        if navigation.abort_requested():
            mapper.save()
            navigation.allStop()
            return STATE_IDLE
        # 2026-09-17 fix: a tag that auto_mark_visible_tags just saw but couldn't accept (too far,
        # too oblique) is worth a bounded detour now, not left for a luckier sighting later --
        # see approach_and_mark_new_tag's own docstring for why this is scoped to genuinely NEW
        # tags only (never re-approaches one already marked or already in the persisted map).
        if approach_and_mark_new_tag(
            mapper, vision_proxy, servokit, servo_pan_channel, marked_tag_ids,
            approach_speed=EXPLORE_SEGMENT_SPEED,
        ):
            explore_state["path"] = []  # the approach drove off the route
        if navigation.abort_requested():
            mapper.save()
            navigation.allStop()
            return STATE_IDLE
    if arrived:
        explore_state["path"] = []
        mapper.set_current_path([])
        swept_ok = _viewpoint_surround_sweep(
            mapper, servokit, sensorHub, servo_pan_channel, vision_proxy, marked_tag_ids,
        )
        explore_state["target_cell"] = None
        if not swept_ok:
            mapper.save()
            navigation.allStop()
            return STATE_IDLE

    mapper.maybe_save(EXPLORE_MAP_SAVE_EVERY_SEC)
    if verbalCommand == OWW_COMMAND_STOP:
        logger.info("stopping explore")
        mapper.save()
        navigation.allStop()
        return STATE_IDLE
    return STATE_EXPLORE
