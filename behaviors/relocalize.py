# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import json
import math
import time
from time import sleep

import navigation
from behaviors.localize import (
    _await_still_frame,
    _center_pan,
    localize_before_roaming,
    pan_sweep_for_fix,
    query_place,
    try_pose_fix_from_visible_tags,
)
from config import PLACE_CHECK_LOG, PLACE_CHECK_SPIN_STEP_DEG, PLACE_RECOG_ENABLE
from mapping import tag_passive_fix
from mapping.map2d import Pose
from robot_logging import get_logger
from robot_speech import speak
from robot_support import require_mode_hardware
from vision.vision_proc import MODE_APRILTAG

logger = get_logger("behaviors/relocalize")


def _carry_back(query, before, after) -> Pose:
    """The fixed pose at the moment of `query`: the tag search may spin and drive closer before it fixes, so the
    odometry motion from `query` to `before` (the pose just before the fix) is undone from `after` (the fix)."""
    th = math.radians(before.theta_deg)
    dx, dy = query.x_cm - before.x_cm, query.y_cm - before.y_cm
    fwd, left = dx * math.cos(th) + dy * math.sin(th), -dx * math.sin(th) + dy * math.cos(th)
    ta = math.radians(after.theta_deg)
    return Pose(after.x_cm + fwd * math.cos(ta) - left * math.sin(ta),
                after.y_cm + fwd * math.sin(ta) + left * math.cos(ta),
                after.theta_deg + (query.theta_deg - before.theta_deg))


def _spin_for_fix(mapper, vision_proxy, servokit, servo_pan_channel) -> bool:
    """A tag fix from where the robot stands: try ahead, then spin CW one step at a time (a little under the
    camera's width, so no direction is skipped) for one full turn. Never drives."""
    step = PLACE_CHECK_SPIN_STEP_DEG
    for i in range(int(math.ceil(360.0 / step)) + 1):
        if i > 0:
            if navigation.abort_requested():
                return False
            if not navigation.robotSpin(step).ok:
                logger.info("place check: search spin failed, giving up")
                return False
            _await_still_frame(vision_proxy, pan_moved=False)
        if try_pose_fix_from_visible_tags(
            mapper, vision_proxy, servokit, servo_pan_channel, log_label="relocalize --place-check", no_drive=True,
        ):
            return True
    return False


def _spin_back(turned_deg: float) -> None:
    """Undo the search's net turn (CCW degrees, odometry) so the robot faces the way it was set down."""
    back = (float(turned_deg) + 180.0) % 360.0 - 180.0  # robotSpin: positive = CW, so a CCW turn undoes as +
    if abs(back) < 2.0 or navigation.abort_requested():
        return
    if not navigation.robotSpin(back).ok:
        logger.info("place check: spin back %.0f deg failed", back)


def _place_check(mapper, vision_proxy, servokit, servo_pan_channel) -> None:
    """`robo relocalize --place-check` (Documentation/LOCALIZATION_PLAN.md §2 validation): what place recognition
    says, against a tag fix as the truth. Head home and still, one place query over every keyframe (the robot may
    have been carried), NOT applied; then a tag fix without driving: the robot only spins in place, a camera
    width at a time, until a known tag within MARK_TAG_MAX_RANGE_CM is ahead, and squares up to it by spinning.
    The fix is carried back to the query pose by the odometry between them (the spins), and the robot spins back
    to the heading it was set down at, so the operator can adjust it and check again. Logs and speaks the
    difference and appends one line to PLACE_CHECK_LOG."""
    # Passive tag fixes are held for the whole check: one landing between the query and the check's own fix moved the
    # pose underneath it, and the carry-back read that correction as motion (robot2, 2026-11-09: 178 cm reported for a
    # 17 cm match).
    with tag_passive_fix.held():
        _await_still_frame(vision_proxy, pan_moved=_center_pan(servokit, servo_pan_channel))
        result, est = query_place(mapper, vision_proxy, lost=True, log_label="relocalize --place-check")
        at_query = mapper.pose
        prior_fix = getattr(mapper, "last_pose_fix", None)
        if navigation.abort_requested():
            return
        fixed = _spin_for_fix(mapper, vision_proxy, servokit, servo_pan_channel)
    if navigation.abort_requested():
        return
    truth, moved_cm = None, None
    now = mapper.pose
    fix = getattr(mapper, "last_pose_fix", None)
    turned = now.theta_deg - at_query.theta_deg
    if fixed and fix is not None and fix is not prior_fix:
        before, after = fix
        truth = _carry_back(at_query, before, after)
        moved_cm = math.hypot(before.x_cm - at_query.x_cm, before.y_cm - at_query.y_cm)
        turned = (before.theta_deg - at_query.theta_deg) + (now.theta_deg - after.theta_deg)
    elif fixed:
        logger.warning("place check: tag fix applied but not recorded; no truth at the query spot")
    _spin_back(turned)
    row = {"ts": time.time(), "place": None if est is None else [round(v, 1) for v in est],
           "tag": None if truth is None else [round(truth.x_cm, 1), round(truth.y_cm, 1), round(truth.theta_deg, 1)],
           "moved_cm": None if moved_cm is None else round(moved_cm, 1),
           "match": None if not result else {
               k: result.get(k) for k in ("index", "matches", "inliers", "rel_yaw_deg", "depth_cm", "sigma_cm",
                                       "keyframe_sigma_cm", "offset_cm")},
           "candidates": None if not result else (result.get("info") or {}).get("candidates")}
    if est is not None and truth is not None:
        err_cm = math.hypot(est[0] - truth.x_cm, est[1] - truth.y_cm)
        err_deg = abs((est[2] - truth.theta_deg + 180.0) % 360.0 - 180.0)
        row.update(err_cm=round(err_cm, 1), err_deg=round(err_deg, 1))
        logger.warning("place check: place (%.0f, %.0f, %.0f) vs tag (%.0f, %.0f, %.0f) carried back %.0f cm: "
                       "%.0f cm, %.1f deg", *est, truth.x_cm, truth.y_cm, truth.theta_deg, moved_cm, err_cm, err_deg)
        sigma = (result or {}).get("sigma_cm")
        speak(f"Place check: {err_cm:.0f} centimeters, {err_deg:.0f} degrees"
              + ("" if sigma is None else f", give or take {sigma:.0f}"))
    elif est is not None:
        logger.warning("place check: place (%.0f, %.0f, %.0f), no tag in view to compare", *est)
        speak("Place match, but no tag in view to compare")
    else:
        logger.warning("place check: no place match (tag fix %s)", "found" if truth is not None else "not found")
        speak("Place check: no match")
    try:
        with open(PLACE_CHECK_LOG, "a", encoding="utf-8") as f:
            f.write(json.dumps(row) + "\n")
    except OSError:
        logger.warning("could not append to %s", PLACE_CHECK_LOG, exc_info=True)
    if fixed:
        mapper.save()


def run_relocalize(
    *, picam, at_detector, mapper, servokit, servo_pan_channel, vision_proxy=None, no_move=False,
    pan_sweep=False, place_check=False,
):
    """`robo relocalize`: take a real position fix from whichever already-mapped AprilTag can be
    found, searching for one rather than only checking wherever the camera already happens to be
    pointed.

    `no_move=True` (`robo relocalize --no-move`, 2026-09-16): skip the search (pan sweep, chassis-
    rotation fallback) entirely and take a single-shot fix from whatever tag is already in view,
    with zero pan/chassis motion anywhere in the fix itself either (no approach drive, no
    face-for-heading spin) -- see `try_pose_fix_from_visible_tags`'s own no_move docstring for the
    hardware finding motivating this: repeated relocalizes from a fixed spot in a sandbox too
    small for position drift to explain a 145cm swing, pointing at a heading-tracking bug in the
    search's own internal spins rather than movement imprecision. Run this diagnostic multiple
    times WITHOUT moving the robot in between to test the math's repeatability in isolation.

    `pan_sweep=True` (`robo relocalize --pan-sweep`, 2026-09-16): the next diagnostic tier once
    `--no-move` itself comes back tight and repeatable (operator finding) -- adds back in ONLY the
    pan-servo sweep search (`pan_sweep_for_fix`), still with zero chassis rotation and a no-move
    fix once a tag is found (no approach drive, no face-for-heading spin). Isolates whatever the
    pan servo itself contributes (mechanical backlash, settle timing) from the chassis-rotation
    fallback that `localize_before_roaming`'s full search would otherwise also exercise -- the
    leading suspect (see try_pose_fix_from_visible_tags's own no_move docstring: a heading solve
    falling back to a dead-reckoning theta that had drifted ~51deg across a chain of that
    fallback's own spins). Mutually exclusive with `no_move` in practice -- pass one or neither,
    never both; `no_move` wins if both are somehow set, since it's the more restrictive mode.

    Repurposed 2026-09-09 (NAV_MAP_UPGRADE_PLAN.md D-7). It used to mean "reset dead reckoning to
    the origin, assuming I'm physically at the home tag" (mapper.reset_home_pose(), HOME_TAG_ID
    only). It now means "I don't trust my current pose -- use a tag I've already mapped to fix
    it," against ANY known tag. Per D-18, an unmapped tag cannot be used to localize (placing one
    correctly requires already knowing where you are), so this refuses cleanly rather than
    guessing.

    2026-09-15: switched from calling `try_pose_fix_from_visible_tags` directly (a single sample
    at whatever direction the camera already happened to face) to `localize_before_roaming` (its
    pan-sweep-plus-chassis-rotation search wrapper, otherwise only used by `robo map`/`robo
    explore`/`robo goto` before resuming a non-empty map). Operator finding: relocalize is run
    specifically when the operator does NOT trust the robot's current pose/facing -- silently
    requiring the destination tag to already be dead ahead defeated a lot of the point, and read
    to the operator as "didn't even try to look around" once the vision-mode-switch race (see
    behaviors/localize.py::try_pose_fix_from_visible_tags) stopped masking it by failing even
    faster. See that function's docstring for the shared fix/search logic.

    Narrower than the pre-2026-09-09 version in one way, stated explicitly rather than left
    implicit: this requires `vision_proxy` (the range_cm/bearing_deg this needs only come from
    the vision child's pose-solving path) and drops the old direct-capture, no-vision-proxy
    fallback. PROC_VISION_PROCESS defaults on repo-wide, so this is low-impact in practice.
    """
    if not require_mode_hardware("relocalize", picam=picam, vision_proxy=vision_proxy, require_camera_hw=True):
        sleep(0.1)
        return
    if vision_proxy is None:
        logger.warning("relocalize: no vision proxy available, cannot get tag range/bearing")
        # Hyphenated on purpose, not a typo -- Piper's espeak-ng-based phonemizer mis-segments
        # "relocalize" as "re-LOCK-a-lize"; the hyphen forces a re + localize word-boundary split
        # and fixes the stress. 2026-09-21 operator finding.
        speak("Re-localize needs the vision process")
        return

    vision_proxy.set_mode(MODE_APRILTAG)

    if place_check:
        if not PLACE_RECOG_ENABLE:
            speak("Place check needs place recognition turned on")
            return
        _place_check(mapper, vision_proxy, servokit, servo_pan_channel)
        return
    if no_move:
        fixed = try_pose_fix_from_visible_tags(
            mapper, vision_proxy, servokit, servo_pan_channel, log_label="relocalize --no-move",
            no_move=True,
        )
    elif pan_sweep:
        fixed = pan_sweep_for_fix(
            mapper, vision_proxy, servokit, servo_pan_channel, no_move=True,
            log_label="relocalize --pan-sweep",
        )
    else:
        # Looks first (fix_from_tag_ahead), then searches -- shared with explore/goto (2026-10-27). The operator asked
        # because the pose is not trusted, so a place fix may search every keyframe.
        fixed = localize_before_roaming(mapper, vision_proxy, servokit, servo_pan_channel, place_lost=True)

    if navigation.abort_requested():
        return
    if fixed:
        mapper.save()
        speak("Re-localized")
    else:
        speak("Re-localize: could not get a fix")
