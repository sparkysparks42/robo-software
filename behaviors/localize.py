# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import math
from collections.abc import Set as AbstractSet
from time import monotonic, sleep
from typing import Any, Optional

import navigation
from config import (
    CAM_HOME_PAN_DEG,
    EN_ROUTE_FIX_MAX_AGE_SEC,
    EN_ROUTE_FIX_MIN_SIGMA_CM,
    EXPLORE_TAG_GLIMPSE_WAIT_SEC,
    LOCALIZE_CHASSIS_MAX_SPINS,
    LOCALIZE_CHASSIS_SPIN_DEG,
    LOCALIZE_PAN_SETTLE_SEC,
    MAP_HAZARD_SWEEP_ARC_DEG,
    MAP_HAZARD_SWEEP_STEP_DEG,
    MARK_TAG_MAX_RANGE_CM,
    MARK_TAG_MIN_RANGE_CM,
    MARK_TAG_STALE_SEC,
    NEW_TAG_APPROACH_RETRY_SEC,
    PLACE_FIX_SIGMA_DEG,
    PLACE_FIX_SIGMA_MAX_CM,
    PLACE_QUERY_TIMEOUT_SEC,
    PLACE_RECOG_ENABLE,
    POSE_FIX_BLEND_TAGS,
    POSE_FIX_GATE_SIGMAS,
    POSE_FIX_TAG_SIGMA_CM,
    POSE_FIX_TAG_SIGMA_DEG,
    RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG,
    RELOC_FIX_APPROACH_MAX_ROUNDS,
    RELOC_FIX_APPROACH_MAX_STALLED_ROUNDS,
    RELOC_FIX_APPROACH_MAX_STEP_CM,
    RELOC_FIX_APPROACH_PROGRESS_MIN_CM,
    RELOC_FIX_APPROACH_START_MAX_RANGE_CM,
    RELOC_FIX_APPROACH_TARGET_CM,
    RELOC_FIX_MAX_PAN_OFFSET_DEG,
    RELOC_FIX_MAX_RANGE_CM,
    RELOC_FIX_MAX_TAG_AGE_SEC,
    RELOC_FIX_SAMPLE_INTERVAL_SEC,
    RELOC_FIX_SAMPLE_MAX_SPREAD_CM,
    RELOC_FIX_SAMPLE_MAX_SPREAD_DEG,
    RELOC_FIX_SAMPLES,
    RELOC_FIX_SETTLE_MAX_ROUNDS,
    RELOC_FIX_SETTLE_RETRY_SEC,
    RELOC_FIX_VISION_FRESH_MAX_WAIT_SEC,
    RELOC_MODE_SWITCH_TIMEOUT_SEC,
    RELOC_REACQUIRE_PAN_ARC_DEG,
    RELOC_REACQUIRE_PAN_STEP_DEG,
    RELOC_SOLVE_HEADING_FROM_TAG,
    SERVO_PAN,
)
from drivers.servo import last_requested_angle, servoJump
from mapping.head_geometry import camera_lens_xy, camera_yaw_deg
from mapping.map2d import read_persisted_tag_marks
from mapping.tag_map import (
    camera_to_robot_observation,
    circular_mean_deg,
    circular_spread_deg,
    robot_pose_from_tag_observation,
    robot_theta_from_tag_heading,
    robot_to_camera_observation,
    tag_heading_from_observation,
    tag_observation_quality,
    tag_position_from_observation,
)
from robot_cancellation import wait_cancelled
from robot_logging import get_logger
from vision.vision_proc import MODE_APRILTAG
from vision.vision_proxy import tags_as_objects

logger = get_logger("behaviors/localize")


def wait_for_fresh_tags(vision_proxy, since_ts, *, max_wait_sec=RELOC_FIX_VISION_FRESH_MAX_WAIT_SEC):
    """Actively wait (bounded) until `vision_proxy` reports a tags reading whose underlying frame
    was captured at or after `since_ts` (a `monotonic()` timestamp taken right when the move that
    needs to settle -- a servoJump or chassis spin -- was issued), instead of guessing a single
    fixed sleep duration is enough margin ahead of whatever the vision child's own
    capture/detect/publish latency happens to be at that moment.

    Operator finding 2026-09-16: "no usable tag samples" logged at a pan sweep's one CORRECTLY
    CENTERED, at-rest position, while the tag was visibly boxed on the live camera feed at that
    same instant. "That's a very fundamental problem that should never happen. There's no reason
    to not have a fresh frame at that location if the sequencing is correct." A fixed settle sleep
    followed by a fixed sampling window can lose that race whenever vision's own latency that
    moment happens to exceed the guessed margin -- this closes the race by construction, waiting
    for the actual event (a frame published after the move) rather than a fixed duration, instead
    of retrying through the loss after the fact.

    A caller that never gets a fresh-enough reading within `max_wait_sec` is not stuck forever --
    it just proceeds anyway once the poll budget is exhausted, exactly as if this wait didn't
    exist; `_sample_tag_observation`'s own staleness/settle-retry handling remains the backstop
    either way. `latest_tags_age_sec() is None` (nothing published yet at all) is treated as
    "nothing to wait on" and returns immediately, same reasoning `_sample_tag_observation` already
    uses.

    Bounded by a POLL COUNT (`max_wait_sec / RELOC_FIX_SAMPLE_INTERVAL_SEC` attempts), not a
    `monotonic()` deadline -- deliberately, so this composes with the rest of this file's tests
    the same way `RELOC_FIX_SETTLE_MAX_ROUNDS` already does: with `sleep` module-patched to a
    no-op (as every test here does), a wall-clock deadline would busy-spin for a real
    `max_wait_sec` before giving up on any reading that's never fresh (e.g.
    `_StaleThenFreshVisionProxy`'s always-stale case) -- a real, multi-second stall per call, the
    exact CPU-contention-with-real-time problem this file's own module-docstring already warns
    about. A bounded poll count costs nothing extra when `sleep` is mocked, and still delivers the
    intended real-time wait (~`max_wait_sec`) when it isn't.
    """
    max_polls = max(1, int(round(max_wait_sec / RELOC_FIX_SAMPLE_INTERVAL_SEC)))
    for _ in range(max_polls):
        if navigation.abort_requested():
            return False
        age_sec = vision_proxy.latest_tags_age_sec()
        if age_sec is None or age_sec <= (monotonic() - since_ts):
            return True
        sleep(RELOC_FIX_SAMPLE_INTERVAL_SEC)
    return False


def _chassis_observation(range_cm, bearing_deg, normal_bearing_deg, pan_offset_deg):
    """A camera-frame sighting taken at `pan_offset_deg` (this module's CAM_HOME_PAN_DEG - pan_deg
    bookkeeping, unchanged) -> (range_cm, bearing_deg, normal_bearing_deg) from the robot CENTRE,
    through the calibrated head model (mapping.tag_map.camera_to_robot_observation). Replaces the
    old `bearing_deg + pan_offset_deg` arithmetic, which treated the pan as 1:1 about a home that
    points the camera straight ahead and put the lens at the spin centre -- ~2 deg and 12.7cm off
    even when perfectly centered (2026-09-24 calibration). The off-center refusal gates that use
    pan_offset_deg are NOT changed by this."""
    return camera_to_robot_observation(
        range_cm, bearing_deg, normal_bearing_deg, CAM_HOME_PAN_DEG - pan_offset_deg,
    )


def _sample_one_round(vision_proxy, *, expected_tag_id: int | None = None):
    """One round of RELOC_FIX_SAMPLES raw tag reads, returned as (tag_id, range_cm, bearing_deg,
    normal_bearing_deg) 4-tuples.

    2026-09-22 fix (operator finding, hardware, `robo goto 12`): a frame with MORE than one
    AprilTag in view used to be discarded outright ("ambiguous"), even when exactly one of them
    is the specific tag a caller is trying to sample -- confirmed live via raw `vision_proxy.
    latest_tags()` dumps: two known tags (one dead ahead at 52cm, one distant at 365cm) sat in
    the SAME frame together for the entire session, so every single sampling round came back "no
    usable tag samples," no matter how many retries, settle-time fixes, or approach-direction
    fixes were tried -- none of those addressed the real cause, this did. `expected_tag_id`
    (already threaded through by `_sample_tag_observation`/`_reacquire_tag` for the "which tag am
    I approaching" case) is now ALSO used here to rescue an otherwise-ambiguous multi-tag frame:
    if exactly one of the tags present matches, that one is used and the rest are ignored. A
    frame with only ONE tag in it is untouched by this -- still resolved (or not) exactly as
    before, so a genuine single-wrong-tag sighting still produces `_sample_tag_observation`'s own
    distinct "expected tag_id=X ... saw tag_id=Y instead" refusal rather than looking like "saw
    nothing."

    An empty round gets exactly ONE quick, cheap retry
    (RELOC_FIX_SAMPLE_INTERVAL_SEC delay, not RELOC_FIX_SETTLE_RETRY_SEC) before giving up --
    2026-09-16 operator finding: a single AprilTag detection-frame miss (motion blur, a
    marginal-confidence frame) can leave an otherwise-good, correctly-centered round with nothing
    at all, purely as per-frame vision noise -- distinct from staleness (`wait_for_fresh_tags`
    already solves that before this is ever called) and distinct from "genuinely nothing visible
    here" (true at MOST `--pan-sweep` positions, by construction, where a bigger retry cost would
    be pure waste since nothing there means nothing to find no matter how many times it's asked).
    Deliberately NOT the RELOC_FIX_SETTLE_MAX_ROUNDS/RELOC_FIX_SETTLE_RETRY_SEC ladder
    `_sample_tag_observation` uses for noisy-but-present samples -- that costs far more per retry
    (2026-09-16 follow-up finding: applying it to a fully empty round cost ~2.5-4s at nearly every
    sweep position, most of which have nothing there) and would defeat the point of this one
    staying cheap enough to pay everywhere, tag visible or not.
    """
    for attempt in range(2):
        if attempt > 0:
            sleep(RELOC_FIX_SAMPLE_INTERVAL_SEC)
        round_samples = []
        for i in range(RELOC_FIX_SAMPLES):
            if navigation.abort_requested():
                return []
            if i > 0:
                sleep(RELOC_FIX_SAMPLE_INTERVAL_SEC)
            if navigation.abort_requested():
                return []
            age_sec = vision_proxy.latest_tags_age_sec()
            if age_sec is not None and age_sec > float(RELOC_FIX_MAX_TAG_AGE_SEC):
                continue  # stale -- almost certainly still the PREVIOUS pan/chassis position's frame
            tags = tags_as_objects(vision_proxy.latest_tags())
            if expected_tag_id is not None and len(tags) > 1:
                matching = [t for t in tags if int(getattr(t, "tag_id", -1)) == expected_tag_id]
                if len(matching) == 1:
                    tags = matching
            if len(tags) != 1:
                continue  # nothing visible, or ambiguous -- skip this sample, don't abort the attempt
            t = tags[0]
            range_cm = getattr(t, "range_cm", None)
            bearing_deg = getattr(t, "bearing_deg", None)
            if range_cm is None or bearing_deg is None:
                continue
            normal_bearing_deg = getattr(t, "normal_bearing_deg", None)
            round_samples.append((
                int(t.tag_id), float(range_cm), float(bearing_deg),
                float(normal_bearing_deg) if normal_bearing_deg is not None else None,
            ))
        if round_samples:
            return round_samples
    return []


def _sample_tag_observation(vision_proxy, *, log_label, expected_tag_id=None):
    """Average RELOC_FIX_SAMPLES readings of a single, consistently-identified tag, retrying an
    entire round of samples (up to RELOC_FIX_SETTLE_MAX_ROUNDS times) if they don't agree with
    each other closely enough. Returns (tag_id, range_cm, bearing_deg, normal_bearing_deg) in
    CAMERA frame, or None (logging its own reason) if nothing usable was seen, samples disagreed
    on tag id, or (when `expected_tag_id` is given, for a re-sample mid-approach) a different tag
    showed up than the one being approached. `normal_bearing_deg` is None if this tag's sighting
    never carried pose_R data that tick -- callers doing a heading solve must already handle that;
    position-only callers simply ignore the 4th element.

    Rejects a STALE reading before trusting it (2026-09-16, operator finding): every caller here
    is invoked right after a pan move or chassis spin settles, with no prior check that the
    published tags data was actually CAPTURED after that move finished -- if vision's own publish
    cadence lags the settle, a leftover frame from the PREVIOUS pan angle (or the tag that used to
    be in view before a spin) can get silently misattributed to the new one, corrupting
    pan_offset math and, worse, tag-identity matching (hardware-observed: repeated "expected
    tag_id=2... saw tag_id=3 instead" while approaching tag 2, immediately after the
    camera/chassis had been pointed toward tag 3). Same class of bug
    navigation/escape.py::_fresh_distance_array already guards against for the 8x8 ToF array --
    this is the AprilTag camera's equivalent, applied once here at the one shared low-level read
    every caller in this file already goes through.

    Rejects an UNSETTLED reading too (2026-09-16, operator finding): freshness alone doesn't mean
    the camera has stopped moving -- "the servo occasionally oscillates when the pan goes to
    center... it always eventually stops" and/or "not enough general settle time between pan
    movements and picture snapshot." A round of RELOC_FIX_SAMPLES readings that individually pass
    every check above but disagree with EACH OTHER beyond RELOC_FIX_SAMPLE_MAX_SPREAD_CM/DEG is
    exactly what a still-settling camera looks like -- see config.py's comment there for why
    retrying an entire fresh round (rather than just averaging through the wobble) covers both
    hypotheses at once. Never refuses outright over this: past the round budget, the last round's
    average is used anyway, same never-refuse-on-noise philosophy the averaging itself already had.
    `normal_bearing_deg` is checked for agreement the same way range/bearing are (2026-09-16,
    follow-up operator finding: this settle check caught real oscillation and STILL produced a
    wrong final pose -- traced to the heading solve reading normal_bearing_deg via a separate,
    entirely unguarded single read downstream, bypassing this settle check completely even when
    range/bearing itself had already settled cleanly). Sparse (some samples this tick simply
    didn't carry pose_R data) does not count as unsettled -- the spread is only checked across
    whichever samples actually have a value.

    A round with ZERO usable samples gets exactly ONE quick, cheap retry (2026-09-16 second
    follow-up operator finding: two --pan-sweep runs still hit "no usable tag samples" at the
    correctly-centered position, even with `wait_for_fresh_tags` above already guaranteeing a
    fresh frame before sampling starts) -- a single AprilTag detection-frame miss (motion blur, a
    marginal-confidence frame) can leave an otherwise-good round with nothing at all, purely as
    per-frame vision noise, distinct from both staleness (already solved) and "genuinely nothing
    here" (true at MOST --pan-sweep positions, where a big retry cost would be pure waste -- see
    `_sample_one_round`'s docstring for why this stays cheap enough to pay everywhere rather than
    repeating the RELOC_FIX_SETTLE_MAX_ROUNDS/RELOC_FIX_SETTLE_RETRY_SEC ladder's much larger cost
    here too). Still refuses immediately if that quick retry also comes back empty, same as a
    tag-id mismatch or disagreement.
    """
    samples: list[tuple[int, float, float, float | None]] = []
    for round_num in range(RELOC_FIX_SETTLE_MAX_ROUNDS):
        if round_num > 0:
            if navigation.abort_requested():
                return None
            if wait_cancelled(RELOC_FIX_SETTLE_RETRY_SEC, navigation.abort_requested, sleep):
                return None

        samples = _sample_one_round(vision_proxy, expected_tag_id=expected_tag_id)

        if not samples:
            logger.info("%s: no usable tag samples this attempt", log_label)
            return None

        tag_id = samples[0][0]
        if any(s[0] != tag_id for s in samples):
            logger.info("%s: samples disagree on tag id %s", log_label, [s[0] for s in samples])
            return None
        if expected_tag_id is not None and tag_id != expected_tag_id:
            logger.info(
                "%s: expected tag_id=%s while approaching, saw tag_id=%s instead -- giving up",
                log_label, expected_tag_id, tag_id,
            )
            return None

        range_spread = max(s[1] for s in samples) - min(s[1] for s in samples)
        bearing_spread = max(s[2] for s in samples) - min(s[2] for s in samples)
        normal_bearings = [s[3] for s in samples if s[3] is not None]
        # Round the circle: a tag facing the camera reads a normal near +-180, so its samples straddle the wrap.
        normal_bearing_spread = circular_spread_deg(normal_bearings)
        if (
            range_spread <= RELOC_FIX_SAMPLE_MAX_SPREAD_CM
            and bearing_spread <= RELOC_FIX_SAMPLE_MAX_SPREAD_DEG
            and normal_bearing_spread <= RELOC_FIX_SAMPLE_MAX_SPREAD_DEG
        ):
            range_cm = sum(s[1] for s in samples) / len(samples)
            bearing_deg = sum(s[2] for s in samples) / len(samples)
            normal_bearing_deg = circular_mean_deg(normal_bearings)
            return tag_id, range_cm, bearing_deg, normal_bearing_deg

        logger.info(
            "%s: tag_id=%s samples still settling (range_spread=%.1fcm bearing_spread=%.1fdeg "
            "normal_bearing_spread=%.1fdeg, limits %s/%s), retrying (round %s/%s)",
            log_label, tag_id, range_spread, bearing_spread, normal_bearing_spread,
            RELOC_FIX_SAMPLE_MAX_SPREAD_CM, RELOC_FIX_SAMPLE_MAX_SPREAD_DEG,
            round_num + 1, RELOC_FIX_SETTLE_MAX_ROUNDS,
        )

    logger.info(
        "%s: tag_id=%s never settled within tolerance after %s rounds, using the last reading "
        "anyway rather than refusing outright",
        log_label, tag_id, RELOC_FIX_SETTLE_MAX_ROUNDS,
    )
    range_cm = sum(s[1] for s in samples) / len(samples)
    bearing_deg = sum(s[2] for s in samples) / len(samples)
    normal_bearings = [s[3] for s in samples if s[3] is not None]
    normal_bearing_deg = circular_mean_deg(normal_bearings)
    return tag_id, range_cm, bearing_deg, normal_bearing_deg


def _center_pan(servokit, servo_pan_channel) -> bool:
    """servoJump the pan home; True if it was somewhere else (the caller must let it settle before
    sampling -- see `_await_still_frame`)."""
    moved = last_requested_angle(SERVO_PAN) != CAM_HOME_PAN_DEG
    servoJump(servokit, servo_pan_channel, CAM_HOME_PAN_DEG)
    return moved


def _await_still_frame(vision_proxy, *, pan_moved: bool) -> bool:
    """Before sampling right after a spin, a drive segment or a pan move: let the pan settle (only
    if it moved), then wait for a frame captured after everything stopped. False on `robo stop`.

    2026-10-27 (operator finding, `robo relocalize`): the robot found the tag, squared up on it,
    then ran another camera sweep. The sample right after each re-aim spin read a mid-spin
    (blurred, no-detection) frame, so `_sample_tag_observation` came back empty and the tag was
    "lost" -- which falls through to `_reacquire_tag`'s pan sweep, every time, though the tag
    never left the frame. Same race `wait_for_fresh_tags` already closes after a sweep's pan move,
    closed here for chassis motion too.
    """
    if pan_moved and wait_cancelled(LOCALIZE_PAN_SETTLE_SEC, navigation.abort_requested, sleep):
        return False
    wait_for_fresh_tags(vision_proxy, monotonic())
    return not navigation.abort_requested()


def _reacquire_tag(vision_proxy, servokit, servo_pan_channel, tag_id, *, log_label):
    """A small camera-only pan sweep to look for a tag just lost mid-approach, before giving up
    on it entirely. Real hardware finding, 2026-09-09: after an approach drive segment, the very
    next re-sample can come back empty even though the tag hasn't actually gone anywhere -- a
    small residual heading error is enough to walk it just outside the camera's narrow ~52deg
    HFOV once the range has closed a lot. Much narrower than the full localize-search sweep
    (`MAP_HAZARD_SWEEP_ARC_DEG`) since the tag was dead ahead moments ago.

    Always returns the pan to home before returning, success or failure, so the caller's own
    chassis-frame-at-home assumption keeps holding. Returns a fresh (tag_id, range_cm,
    bearing_deg, normal_bearing_deg) sample if found again -- same 4-tuple shape as
    `_sample_tag_observation`, since callers use the two interchangeably -- else None.

    Sweep is centered on CAM_HOME_PAN_DEG (2026-09-16 fix -- was hardcoded to 90.0, 3deg off the
    then CAM_HOME_PAN_DEG=93.0 (old numbering, config.py HEAD ANGLE NUMBERING), so the sweep's OWN
    positions could land closer to home than any
    of them actually WAS home; harmless before try_pose_fix_from_visible_tags started requiring a
    sighting within RELOC_FIX_MAX_PAN_OFFSET_DEG of true home, fatal after -- a tag dead ahead of
    the chassis could never be fixed from since the sweep never actually visited true center).
    """
    # Look again where it was before sweeping (2026-10-27, hardware: a robot standing still and
    # squared up on a tag 60cm away still swept, off one empty sampling round -- a missed
    # detection frame, not a lost tag). Every caller has the pan at home already.
    if not _await_still_frame(vision_proxy, pan_moved=_center_pan(servokit, servo_pan_channel)):
        return None
    sample = _sample_tag_observation(vision_proxy, log_label=log_label, expected_tag_id=tag_id)
    if sample is not None:
        return sample
    if navigation.abort_requested():
        return None
    half = float(RELOC_REACQUIRE_PAN_ARC_DEG) / 2.0
    pan_deg = CAM_HOME_PAN_DEG - half
    end_deg = CAM_HOME_PAN_DEG + half
    step_deg = float(RELOC_REACQUIRE_PAN_STEP_DEG)
    found = None
    while pan_deg <= end_deg + 1e-6:
        if navigation.abort_requested():
            return None
        move_ts = monotonic()
        servoJump(servokit, servo_pan_channel, pan_deg)
        if wait_cancelled(LOCALIZE_PAN_SETTLE_SEC, navigation.abort_requested, sleep):
            return None
        wait_for_fresh_tags(vision_proxy, move_ts)
        if navigation.abort_requested():
            return None
        sample = _sample_tag_observation(vision_proxy, log_label=log_label, expected_tag_id=tag_id)
        if sample is not None:
            found = sample
            break
        pan_deg += step_deg
    if navigation.abort_requested():
        return None
    servoJump(servokit, servo_pan_channel, CAM_HOME_PAN_DEG)
    if found is None:
        return None
    found_tag_id, range_cm, bearing_deg, normal_bearing_deg = found
    # The camera is panned away from home during this sweep, so the bearing (and normal_bearing,
    # the tag's own facing relative to the camera) this particular sample carries is camera frame,
    # not chassis frame like every other sample in this module -- correct both the same way the
    # rest of this file does, using the SAME pan angle it was seen at.
    #
    # Callers treat every sample here as "camera at home" (and convert it to the robot centre as
    # such), so re-express this one through the calibrated head model: camera at pan_deg -> robot
    # centre -> camera at home. Replaces `+ (CAM_HOME_PAN_DEG - pan_deg)` (2026-09-24 calibration).
    robot_obs = camera_to_robot_observation(range_cm, bearing_deg, normal_bearing_deg, pan_deg)
    home_range_cm, home_bearing_deg, home_normal_deg = robot_to_camera_observation(
        *robot_obs, CAM_HOME_PAN_DEG,
    )
    return found_tag_id, home_range_cm, home_bearing_deg, home_normal_deg


def _approach_known_tag(
    vision_proxy, servokit, servo_pan_channel, tag_id, chassis_bearing_deg, *, log_label,
    approach_speed=None,
):
    """Bounded, safety-gated drive toward a spotted-but-too-far known tag (plan §5.3: "approach
    the tag before taking the fix"). Search itself stays in-place-only (see
    `localize_before_roaming`'s chassis-rotation fallback) -- this only drives toward a tag that
    has ALREADY been spotted and identified, which is a different thing from hunting for one.

    Centers the camera pan first so every re-sample during the approach is directly in the
    chassis frame (no running pan-offset bookkeeping needed) -- correct because nothing about the
    approach itself needs a panned view; the tag is dead ahead once the chassis first turns to
    face it.

    Returns the final (range_cm, bearing_deg) once BOTH within RELOC_FIX_MAX_RANGE_CM and within
    RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG of dead ahead, camera==chassis frame (pan is at home
    throughout), or None if it never reaches both at once, the tag is lost/changes identity even
    after a `_reacquire_tag` retry, a segment fails (e.g. a safety stop or a genuine bind), or
    `robo stop` is requested -- in every case leaving the fix decision to the caller, never
    guessing.

    Requiring CENTERING, not just range, is a 2026-09-16 fix (operator hardware finding: "it
    turned beyond the tag which seemed odd... the robot thinks it's pointing in a different
    direction than it actually is" -- a fix got applied with bearing_deg=-19.5, nowhere near
    centered). The initial spin-to-bearing below uses `chassis_bearing_deg` computed by the
    caller from an UNTRUSTED pan-offset estimate -- only ever a rough starting aim, per operator
    directive ("I don't trust the camera offset vs reality"). Before this fix, reaching
    RELOC_FIX_MAX_RANGE_CM alone was enough to return immediately, even off that first rough spin,
    with no check the tag was actually centered. Now, even when range is already fine, a
    still-off-center reading keeps re-aiming (using the FRESH, trusted, camera-frame bearing_deg
    from the last real sample, not the original estimate) and re-sampling for up to
    RELOC_FIX_APPROACH_MAX_ROUNDS rounds before either succeeding or giving up -- never accepting
    a position/heading measurement from an unverified sighting, matching the same "camera must
    actually be centered to be trusted" principle `try_pose_fix_from_visible_tags`'s own
    off-center refusal already enforces for the no_move path.

    `approach_speed=None` keeps this at `navigation.MAX_SPEED` (the prior, still-default behavior
    for `robo relocalize`/`robo goto`) -- `robo map`/`robo explore` pass their own slower roam
    speed (2026-09-10, operator noticed this approach drive was racing at full speed even after
    their other driving had been slowed to 0.7).
    """
    speed_kwargs: dict[str, Any] = {} if approach_speed is None else {"speed": float(approach_speed)}
    pan_moved = _center_pan(servokit, servo_pan_channel)
    spin_result = navigation.robotSpin(chassis_bearing_deg, **speed_kwargs)
    if navigation.abort_requested():
        return None
    if not spin_result.ok:
        logger.info("%s: approach: initial spin-to-bearing failed, giving up", log_label)
        return None

    best_range_cm = float("inf")
    stalled = 0
    for _ in range(RELOC_FIX_APPROACH_MAX_ROUNDS):
        # Every round starts right after a spin or drive segment (see _await_still_frame).
        if not _await_still_frame(vision_proxy, pan_moved=pan_moved):
            return None
        pan_moved = False
        sample = _sample_tag_observation(vision_proxy, log_label=log_label, expected_tag_id=tag_id)
        if sample is None:
            sample = _reacquire_tag(vision_proxy, servokit, servo_pan_channel, tag_id, log_label=log_label)
            if sample is None:
                return None
        _, range_cm, bearing_deg, _ = sample
        if range_cm < best_range_cm - RELOC_FIX_APPROACH_PROGRESS_MIN_CM:
            stalled = 0
        else:
            stalled += 1
            if stalled >= RELOC_FIX_APPROACH_MAX_STALLED_ROUNDS:
                logger.info(
                    "%s: approach: range to tag_id=%s not closing for %s rounds (%.0f cm), giving up",
                    log_label, tag_id, stalled, range_cm,
                )
                return None
        best_range_cm = min(best_range_cm, range_cm)
        if range_cm > RELOC_FIX_APPROACH_START_MAX_RANGE_CM:
            logger.info(
                "%s: approach: tag_id=%s range_cm=%.1f beyond %s, too far to steer toward at "
                "all, giving up",
                log_label, tag_id, range_cm, RELOC_FIX_APPROACH_START_MAX_RANGE_CM,
            )
            return None

        in_range = range_cm <= RELOC_FIX_MAX_RANGE_CM
        centered = abs(bearing_deg) <= RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG
        if in_range and centered:
            return range_cm, bearing_deg

        if navigation.abort_requested():
            return None
        if abs(bearing_deg) > 1e-6:
            spin_result = navigation.robotSpin(bearing_deg, **speed_kwargs)
            if navigation.abort_requested():
                return None
            if not spin_result.ok:
                logger.info("%s: approach: re-aim spin failed, giving up", log_label)
                return None

        if in_range:
            # Already close enough on range -- the re-aim spin above is all this round needed;
            # loop back to re-sample and confirm centering rather than driving unnecessarily.
            continue

        drive_cm = min(range_cm - RELOC_FIX_APPROACH_TARGET_CM, RELOC_FIX_APPROACH_MAX_STEP_CM)
        if drive_cm <= 0:
            continue  # already inside the target band despite the range check above -- re-sample
        drive_result = navigation.robotDriveDistance(drive_cm / 2.54, **speed_kwargs)
        if navigation.abort_requested():
            return None
        if not drive_result.ok:
            logger.info(
                "%s: approach: drive segment stopped (%s), giving up",
                log_label, drive_result.status,
            )
            return None

    logger.info(
        "%s: approach: exhausted %s rounds, still out of range or not centered",
        log_label, RELOC_FIX_APPROACH_MAX_ROUNDS,
    )
    return None


def _face_tag_for_heading(
    vision_proxy, servokit, servo_pan_channel, tag_id, chassis_bearing_deg, *, log_label,
    approach_speed=None, no_move=False,
):
    """Center the pan and turn the CHASSIS itself to face a spotted, identified tag squarely,
    then take one fresh sample -- so a heading solve never trusts a `normal_bearing_deg` reading
    taken with the camera panned off-center.

    `no_move=True` (robo relocalize --no-move) skips the pan-center and chassis spin entirely and
    just re-samples in place -- see try_pose_fix_from_visible_tags's own no_move docstring for why.

    Operator directive 2026-09-16, hardware finding: two localize fixes against the SAME
    stationary tag_id=1, ~30s apart with the robot barely moving in between, solved headings
    ~77deg apart -- traced to the heading solve reading whatever `normal_bearing_deg` the current
    sample happened to carry, taken at whatever pan angle `localize_before_roaming`'s search
    sweep (or a prior `_approach_known_tag` call) happened to be at when the tag was (re)acquired
    -- not necessarily home, not necessarily square to the tag. `tag_observation_quality`'s own
    incidence-angle penalty already flags an oblique sighting as untrustworthy for AUTO-MARKING a
    tag's position; this is the same concern, live, for TRUSTING a heading solve. Rather than gate
    on a quality score, physically square up first, so the sighting the solve actually uses is
    always the best-conditioned one available (dead ahead, near-zero incidence angle), not
    whatever the search happened to catch.

    Returns a fresh (tag_id, range_cm, bearing_deg, normal_bearing_deg) sample, chassis frame (pan
    is at home, chassis is aimed at the tag) AND verified within RELOC_FIX_APPROACH_CENTER_
    TOLERANCE_DEG of dead ahead, or None if it can't get there within RELOC_FIX_APPROACH_MAX_
    ROUNDS corrective re-aims, the spin fails, `robo stop` is requested, or the tag can't be
    reacquired facing forward (same `_reacquire_tag` fallback `_approach_known_tag` uses) -- in
    every case leaving the caller (try_pose_fix_from_visible_tags) to refuse the fix, never guessing.

    VERIFYING centering (not just spinning once and trusting the result) is a 2026-09-16 fix,
    same finding and same fix shape as `_approach_known_tag`'s own (see that function's
    docstring): the initial `chassis_bearing_deg` a caller passes in leans on an UNTRUSTED
    pan-offset estimate -- only ever a rough starting aim. One spin off that rough estimate is
    not guaranteed to land centered; this now re-aims off the FRESH, trusted, camera-frame
    bearing_deg from each real sample and re-checks, bounded, rather than accepting whatever the
    first attempt produced.

    Deliberately does NOT drive -- squaring up to look is not the same thing as approaching for
    range (`_approach_known_tag`'s own job). A caller that already ran that approach passes a
    `chassis_bearing_deg` near 0 here (the approach's own final sample is already centered), so
    this becomes a cheap, near-no-op confirm rather than a redundant maneuver.
    """
    if no_move:
        return _sample_tag_observation(vision_proxy, log_label=log_label, expected_tag_id=tag_id)
    speed_kwargs: dict[str, Any] = {} if approach_speed is None else {"speed": float(approach_speed)}
    pan_moved = _center_pan(servokit, servo_pan_channel)
    next_bearing_deg = chassis_bearing_deg
    for _ in range(RELOC_FIX_APPROACH_MAX_ROUNDS):
        # Within tolerance is already "facing it" (the same test the loop accepts below), so a
        # robot already looking at the tag does not move at all (2026-10-27 operator directive).
        if abs(next_bearing_deg) > RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG:
            spin_result = navigation.robotSpin(next_bearing_deg, **speed_kwargs)
            if navigation.abort_requested():
                return None
            if not spin_result.ok:
                logger.info("%s: face-for-heading: spin failed, giving up", log_label)
                return None
        if not _await_still_frame(vision_proxy, pan_moved=pan_moved):
            return None
        pan_moved = False
        sample = _sample_tag_observation(vision_proxy, log_label=log_label, expected_tag_id=tag_id)
        if sample is None:
            sample = _reacquire_tag(vision_proxy, servokit, servo_pan_channel, tag_id, log_label=log_label)
            if sample is None:
                return None
        _, _, bearing_deg, _ = sample
        if abs(bearing_deg) <= RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG:
            return sample
        if navigation.abort_requested():
            return None
        next_bearing_deg = bearing_deg

    logger.info(
        "%s: face-for-heading: could not center within tolerance after %s rounds, giving up",
        log_label, RELOC_FIX_APPROACH_MAX_ROUNDS,
    )
    return None


def en_route_fix_due(mapper) -> Optional[str]:
    """Why an en-route tag fix is worth a detour now, or None to keep to the route: the pose has drifted to
    EN_ROUTE_FIX_MIN_SIGMA_CM, or its last fix is EN_ROUTE_FIX_MAX_AGE_SEC old (or there was none). A known tag merely
    being in view is not a reason (operator, 2026-11-09: explore drove back and forth between two facing tags)."""
    sigma = getattr(mapper, "pose_sigma", None)
    if sigma is not None and float(sigma[0]) >= EN_ROUTE_FIX_MIN_SIGMA_CM:
        return "drift (pose sigma %.0f cm)" % float(sigma[0])
    last = getattr(mapper, "last_fix_mono", None)
    if last is None:
        return "no fix yet"
    if monotonic() - float(last) >= EN_ROUTE_FIX_MAX_AGE_SEC:
        return "last fix %.0f s ago" % (monotonic() - float(last))
    return None


def try_pose_fix_from_visible_tags(
    mapper, vision_proxy, servokit, servo_pan_channel, *, log_label: str = "localize",
    approach_speed=None, no_move=False, no_drive=False, expected_tag_id: int | None = None,
) -> bool:
    """Sample the currently visible AprilTag(s) and, if exactly one consistent,
    already-known (persistently mapped) tag is seen close enough to trust, apply a position fix
    to `mapper` and return True. Leaves the pose untouched and returns False otherwise -- never
    guesses. A tag seen too far away is approached (bounded drive, see `_approach_known_tag`)
    rather than refused outright, as long as it's within `MARK_TAG_MAX_RANGE_CM` -- the tag search
    itself stays in-place-only; this only drives toward a tag already spotted and identified.

    `expected_tag_id` (2026-09-22, optional): forwarded to the initial `_sample_tag_observation`
    call so a multi-tag frame can be rescued down to this specific one -- see `_sample_one_round`'s
    docstring for the hardware finding that motivated it. Pass it whenever the caller already
    knows which known tag it's trying to fix from (e.g. `pan_sweep_for_fix`'s revisit, after its
    own peek already identified a candidate); leave it `None` for a genuinely open "whatever
    known tag is in view" sample, same as before this parameter existed.

    `no_move=True` (robo relocalize --no-move, 2026-09-16): a diagnostic mode for testing the
    localization MATH's own repeatability, isolated from every source of movement-induced
    variability -- operator finding: three `robo relocalize` runs from the same spot, robot barely
    moving in between, still landed 145cm apart in a sandbox only ~127-157cm across, which rules
    out dead-reckoning POSITION drift as the cause (there's nowhere to drift TO), but not HEADING
    error accumulated across the search's own internal spins -- see the hardware trace behind
    `_face_tag_for_heading`'s docstring, where the SAME kind of thing (a wrong theta feeding
    `robot_pose_from_tag_observation`) produced an apparent position jump of almost exactly
    2 x range_cm from one bad heading alone. With `no_move` set, this skips the approach drive
    (`_approach_known_tag`) and the face-for-heading spin (`_face_tag_for_heading`) entirely --
    whatever single tag is already in view is what gets used, with zero pan or chassis motion of
    any kind, PROVIDED the camera is already within RELOC_FIX_MAX_PAN_OFFSET_DEG of home when it's
    seen -- otherwise this refuses (see the pan-offset-trust note below `known` is looked up).
    Callers must not pair this with `localize_before_roaming`'s search (pan sweep, chassis-rotation
    fallback) -- `run_relocalize` calls this directly instead when `no_move` is requested.

    Shared by `robo relocalize` (behaviors/relocalize.py, a one-shot manual command) and
    `localize_before_roaming` below (used by both `robo map` and `robo explore` before resuming a
    non-empty persisted map) -- NAV_MAP_UPGRADE_PLAN.md names this `try_pose_fix_from_visible_tags`
    and calls for it to also back `robo goto`/return-to-home once those exist (steps B.3/B.6),
    which is why this lives here rather than inlined in relocalize.py.

    Heading is solved from the tag's own orientation when `RELOC_SOLVE_HEADING_FROM_TAG`
    (config.py) is True -- the default as of 2026-09-09, after dt_apriltags' pose_R sign
    convention was hardware-confirmed (and found backwards, then fixed) against a
    physically-placed tag of known facing (see
    mapping/tag_map.py::tag_normal_bearing_from_pose_R's docstring). 2026-09-16: this always
    physically squares up on the tag first (`_face_tag_for_heading`) before trusting a sighting
    for the solve -- see that function's docstring for the hardware finding (two fixes against
    the same stationary tag, ~30s apart, solved headings ~77deg apart) that made "whatever
    sighting the search happened to catch" not good enough. With the flag OFF, this takes a
    POSITION fix only, trusting the robot's own current dead-reckoning heading. With the flag ON
    (default) and the heading solve unable to run -- squaring up fails, the tag has no stored
    heading, or the fresh reading has no usable `normal_bearing_deg` -- the fix is REFUSED
    (returns False, pose untouched) as of 2026-09-23: the old position-only fallback trusted a
    dead-reckoning heading that can be arbitrarily wrong (e.g. right after `robo map --load`) and
    produced a 54cm-wrong "successful" relocalize on hardware.

    Does NOT call mapper.save() -- that is a caller decision (relocalize saves immediately;
    the map-resume gate lets the normal roam-loop save cadence pick it up).
    """
    if vision_proxy is None:
        return False

    # Every caller calls vision_proxy.set_mode(MODE_APRILTAG) right before reaching this function,
    # but that call is fire-and-forget -- hardware-measured 2026-09-15: up to ~3s between the
    # request and the vision child actually starting to publish tag detections. A single-shot
    # caller (robo relocalize) used to sample immediately and give up in well under a second,
    # not because no tag was in view but because the vision child hadn't started looking yet
    # ("relocalize failed immediately, didn't even try to look around"). `localize_before_roaming`
    # (robo map/explore/goto) usually outlasted this race by accident -- its multi-position pan
    # sweep's own settle/sample delays add up to several seconds -- which is why only the
    # single-shot path exposed it. Centralized here so every caller is covered, not just
    # relocalize; harmless extra check on sweep callers where the mode already switched.
    deadline = monotonic() + RELOC_MODE_SWITCH_TIMEOUT_SEC
    while vision_proxy.latest_mode() != MODE_APRILTAG and monotonic() < deadline:
        if navigation.abort_requested():
            return False
        sleep(RELOC_FIX_SAMPLE_INTERVAL_SEC)

    sample = _sample_tag_observation(vision_proxy, log_label=log_label, expected_tag_id=expected_tag_id)
    if sample is None:
        return False
    tag_id, range_cm, bearing_deg, _ = sample

    known = read_persisted_tag_marks().get(tag_id)
    if known is None:
        logger.info("%s: tag_id=%s is not a known/mapped tag", log_label, tag_id)
        return False

    if range_cm < MARK_TAG_MIN_RANGE_CM:
        logger.info(
            "%s: tag_id=%s range_cm=%.1f below minimum %s",
            log_label, tag_id, range_cm, MARK_TAG_MIN_RANGE_CM,
        )
        return False

    # The vision child publishes bearing/normal_bearing in CAMERA frame (see
    # `auto_mark_visible_tags`'s docstring). `pan_offset_deg` is NOT trusted as a way to convert
    # that to chassis frame by arithmetic -- operator directive 2026-09-16, after TWO real bugs
    # came from leaning on it (2026-09-15's "74-102cm pose jumps... silently drop that offset",
    # and this session's no_move heading-path reintroduction of the same class of bug): "I don't
    # trust the camera offset vs reality at this time, and the only thing we know for sure is
    # that we can trust when the camera is centered." A sighting taken more than
    # RELOC_FIX_MAX_PAN_OFFSET_DEG off home is therefore treated exactly like "too far" below --
    # never used to compute bearing/position directly, only to decide there IS a known tag worth
    # squaring up on.
    #
    # ⚠️ SIGN FIXED 2026-09-16, hardware-confirmed: bearing_deg is "positive = right" (dt_apriltags
    # camera-frame x=right, see mapping/tag_map.py::measured_observation_from_pose_t). The pan
    # servo's OWN angle convention is the opposite -- HIGHER pan_deg = LEFT, not right, confirmed
    # live 2026-08-17 (see config.py's ESCAPE_SECTOR_PAN_DEG comment: "at pan=135 ('left')",
    # verified against real video/ToF after the 2026-08-06 servo replacement). tag_map.py's own
    # measured_observation_from_pose_t docstring claiming "pan_offset_deg ... positive = right"
    # predates that swap and was never re-validated -- stale, do not trust it. Operator hardware
    # finding that exposed this: a tag found via the camera panned RIGHT produced a spin in the
    # WRONG direction (CCW commanded where CW was needed) once pan_offset_deg started driving a
    # REAL commanded spin (_approach_known_tag/_face_tag_for_heading), not just quiet position
    # arithmetic near pan_offset~=0 where a sign error stays too small to notice.
    pan_deg = last_requested_angle(SERVO_PAN)
    pan_offset_deg = (CAM_HOME_PAN_DEG - pan_deg) if pan_deg is not None else 0.0
    off_center = abs(pan_offset_deg) > float(RELOC_FIX_MAX_PAN_OFFSET_DEG)
    if range_cm > RELOC_FIX_MAX_RANGE_CM or off_center:
        # 2026-09-20: `no_move` has no drive available to close distance with -- a far reading
        # that passes this gate is used AS-IS a few lines below ("using it as-is"), so it must
        # stay bounded by MARK_TAG_MAX_RANGE_CM, the same trust ceiling auto-marking uses. The
        # moving path instead falls through to `_approach_known_tag`, which can actually close
        # distance, so it gets the wider RELOC_FIX_APPROACH_START_MAX_RANGE_CM ceiling -- see that
        # constant's docstring in config.py for why MARK_TAG_MAX_RANGE_CM alone used to make this
        # give up before ever driving.
        max_start_range_cm = MARK_TAG_MAX_RANGE_CM if (no_move or no_drive) else RELOC_FIX_APPROACH_START_MAX_RANGE_CM
        if range_cm > max_start_range_cm:
            logger.info(
                "%s: tag_id=%s range_cm=%.1f outside [%s, %s]",
                log_label, tag_id, range_cm, MARK_TAG_MIN_RANGE_CM, max_start_range_cm,
            )
            return False
        if no_move:
            if off_center:
                # Nothing here can move to square up -- refuse rather than trust the offset math.
                # `--pan-sweep`'s outer loop just tries the next pan position; a bare `--no-move`
                # (no search at all) simply fails this attempt, same as any other refusal.
                logger.info(
                    "%s: tag_id=%s seen off-center (pan_offset_deg=%.1f, limit %s) -- --no-move "
                    "cannot square up to trust bearing/position from this sighting, refusing",
                    log_label, tag_id, pan_offset_deg, RELOC_FIX_MAX_PAN_OFFSET_DEG,
                )
                return False
            logger.info(
                "%s: tag_id=%s range_cm=%.1f beyond the preferred fix range, but --no-move "
                "skips the approach drive -- using it as-is",
                log_label, tag_id, range_cm,
            )
        elif no_drive:
            # `robo relocalize --place-check`: the robot must stay on the operator's spot. The heading solve below
            # still spins to square up (`_face_tag_for_heading`), which turns in place but never translates.
            logger.info(
                "%s: tag_id=%s range_cm=%.1f pan_offset_deg=%.1f, no drive allowed -- squaring up by spin only",
                log_label, tag_id, range_cm, pan_offset_deg,
            )
        else:
            # _approach_known_tag's own first action is centering the pan and spinning the
            # chassis to face the tag -- reused here even when range alone was already fine,
            # since an off-center sighting needs exactly that same squaring-up before it can be
            # trusted for anything. The chassis_bearing_deg passed in still leans on
            # bearing_deg + pan_offset_deg, but only as a rough INITIAL aim to spin toward --
            # never as the final measurement anything gets computed from.
            approached = _approach_known_tag(
                vision_proxy, servokit, servo_pan_channel, tag_id,
                _chassis_observation(range_cm, bearing_deg, None, pan_offset_deg)[1],
                log_label=log_label, approach_speed=approach_speed,
            )
            if approached is None:
                return False
            range_cm, bearing_deg = approached
            # _approach_known_tag centers the pan before its first spin, so this final, in-range
            # sample is already chassis frame -- reset the offset rather than reusing the
            # pre-approach value.
            pan_offset_deg = 0.0

    before = mapper.pose
    new_theta_deg = before.theta_deg
    if RELOC_SOLVE_HEADING_FROM_TAG:
        # Workstream B step 2: solve theta from the tag's known heading + this tag's freshly
        # observed facing, instead of trusting dead-reckoning -- see
        # mapping.tag_map.robot_theta_from_tag_heading's docstring for the gate this flag is.
        #
        # 2026-09-16: heading is never solved from whatever sample happened to be on hand --
        # `_face_tag_for_heading` first centers the pan and turns the CHASSIS to square up on the
        # tag, so the sighting behind the solve is always the best-conditioned one available (see
        # that function's docstring for the hardware finding that motivated this). On success,
        # range_cm/bearing_deg/pan_offset_deg are ALL superseded by that fresh, square-on sample
        # -- the position fix below must use the SAME moment's measurement the heading came from,
        # not a stale pre-facing one, or theta and (range, bearing) would describe two different
        # physical orientations. On failure (spin failed, tag lost), everything is left exactly
        # as it was: dead-reckoning theta, original sample -- the existing position-only fallback.
        #
        # normal_bearing_deg comes straight out of `faced` -- it went through
        # _sample_tag_observation's own settle-consistency check (2026-09-16 follow-up finding:
        # this used to be a SEPARATE, unguarded single vision_proxy.latest_tags() read here, which
        # could still land mid-oscillation even when range/bearing had already settled cleanly,
        # and a bad heading alone is enough to badly warp the position solve below).
        #
        # 2026-09-23 (operator-approved, hardware finding): when the heading solve CANNOT run,
        # REFUSE the fix -- no more position-only fallback on dead-reckoning theta. That
        # fallback placed the robot range_cm out along a bearing measured in a heading frame
        # that can be arbitrarily wrong (right after `robo map --load`, or after the robot was
        # carried): a relocalize 64cm from tag 12 used a 52deg dead-reckoned heading against a
        # true ~98deg and moved the pose 54cm to the wrong spot, then announced success. A fix
        # is only as good as its heading; a refused one leaves the pose untouched and lets the
        # caller report "could not get a fix" / continue on dead reckoning honestly.
        known_heading_deg = known.get("theta_deg")
        if known_heading_deg is None:
            logger.info(
                "%s: tag_id=%s has no stored heading, cannot solve heading -- refusing the fix",
                log_label, tag_id,
            )
            return False
        else:
            faced = _face_tag_for_heading(
                vision_proxy, servokit, servo_pan_channel, tag_id,
                _chassis_observation(range_cm, bearing_deg, None, pan_offset_deg)[1],
                log_label=log_label, approach_speed=approach_speed, no_move=no_move,
            )
            if faced is None:
                logger.info(
                    "%s: could not face tag_id=%s squarely for a heading solve -- refusing the "
                    "fix (no dead-reckoning-heading fallback)",
                    log_label, tag_id,
                )
                return False
            else:
                _, range_cm, bearing_deg, normal_bearing_deg = faced
                # 2026-09-16 operator finding: --pan-sweep showed real, deterministic jumping
                # with NO vibration observed -- traced to here. `_face_tag_for_heading` only
                # actually re-centers the pan (making bearing_deg/normal_bearing_deg chassis
                # frame) when it MOVES (no_move=False). With no_move=True (robo relocalize
                # --pan-sweep/--no-move), nothing re-centers -- `faced` is still CAMERA frame at
                # whatever pan angle the sweep happened to be at when it found the tag, which is
                # very often NOT home. Unconditionally zeroing pan_offset_deg here silently
                # dropped that correction for BOTH bearing_deg and normal_bearing_deg -- the exact
                # "74-102cm pose jumps... silently drop that offset" class of bug from 2026-09-15,
                # reintroduced specifically for the no_move path. Only zero it when movement
                # actually happened; the position fix below (`bearing_deg + pan_offset_deg`)
                # already relied on this being correct, it just silently wasn't for no_move.
                if not no_move:
                    pan_offset_deg = 0.0  # camera is home, chassis is aimed at the tag now
                if normal_bearing_deg is not None:
                    # normal_bearing_deg needs the SAME camera-to-chassis conversion bearing_deg
                    # gets (auto_mark_visible_tags does the same), at the pan it was actually seen
                    # at. Not a no-op even centered: the camera at home looks ~2 deg left of the
                    # chassis (2026-09-24 calibration), which the old `+ pan_offset_deg` missed.
                    chassis_normal_deg = _chassis_observation(
                        range_cm, bearing_deg, normal_bearing_deg, pan_offset_deg,
                    )[2]
                    assert chassis_normal_deg is not None  # normal in -> normal out
                    new_theta_deg = robot_theta_from_tag_heading(known_heading_deg, chassis_normal_deg)
                else:
                    logger.info(
                        "%s: tag_id=%s gave no usable heading data after facing it squarely -- "
                        "refusing the fix (no dead-reckoning-heading fallback)",
                        log_label, tag_id,
                    )
                    return False

    fix_range_cm, fix_bearing_deg, _ = _chassis_observation(range_cm, bearing_deg, None, pan_offset_deg)
    new_x_cm, new_y_cm = robot_pose_from_tag_observation(
        known["x_cm"], known["y_cm"], new_theta_deg, fix_range_cm, fix_bearing_deg,
    )
    if POSE_FIX_BLEND_TAGS:
        # Never gated: a tag fix is the reference every other fix is judged against.
        fixed = mapper.apply_pose_fix(
            new_x_cm, new_y_cm, new_theta_deg, sigma_cm=POSE_FIX_TAG_SIGMA_CM, sigma_deg=POSE_FIX_TAG_SIGMA_DEG,
            source=f"tag {tag_id}", lost=True,
        )
        new_x_cm, new_y_cm, new_theta_deg = fixed.x_cm, fixed.y_cm, fixed.theta_deg
    else:
        mapper.set_pose(new_x_cm, new_y_cm, new_theta_deg)

    delta_cm = math.hypot(new_x_cm - before.x_cm, new_y_cm - before.y_cm)
    logger.info(
        "%s: fix applied tag_id=%s range_cm=%.1f bearing_deg=%.1f "
        "pose before=(%.1f,%.1f,%.1f) after=(%.1f,%.1f,%.1f) delta_cm=%.1f",
        log_label, tag_id, range_cm, bearing_deg,
        before.x_cm, before.y_cm, before.theta_deg, new_x_cm, new_y_cm, new_theta_deg, delta_cm,
    )
    return True


def auto_mark_visible_tags(mapper, vision_proxy, marked_tag_ids, *, skip_tag_ids: AbstractSet[int] = frozenset()):
    """Auto-landmark any visible AprilTag at the tag's own computed map-frame position (not the
    robot's pose -- see AGENTS.md's AprilTag map-marking section for why the robot-pose
    approximation used here originally was wrong for auto-marking specifically, unlike the manual
    `robo mark-tag` command where operator-in-front-of-tag makes it a reasonable stand-in).

    2026-09-14 rewrite -- quality-gated replace, not first-sighting-only: field-tested, a tag
    glimpsed once at a steep/oblique angle (e.g. on a wall perpendicular to the one the robot is
    facing, caught at the edge of an anchor sweep) could get a badly wrong dt_apriltags pose solve
    that then locked in for the rest of the session, since nothing checked solve quality and
    nothing ever looked again once a tag_id was marked. Now calls `mapper.add_tag_mark(...,
    quality=...)` for EVERY valid sighting of EVERY visible tag, marked or not -- see
    `mapping.tag_map.tag_observation_quality`'s docstring for the range/incidence-angle/pose_err
    formula, and `mapping.map2d.SimpleMapper.add_tag_mark`'s docstring for why the "replace only
    if better" decision lives there rather than here: `marked_tag_ids` is a caller-owned set (NOT
    read back from `mapper.tag_marks`, since under PROC_MAPPING_PROCESS -- the default -- `mapper`
    wraps a RemoteMapper that only forwards fire-and-forget calls into the mapping child; it has no
    way to read the child's tag_marks dict, let alone a per-tag quality, back into the parent), so
    the accept/reject decision has to happen where `tag_marks` actually lives. `marked_tag_ids`
    itself now serves ONLY session-counting (has this tag_id had at least one successful
    observation this session, for `session_tags_marked`/the §5.10 "zero tags" warning) -- it no
    longer gates whether a mark attempt is sent.

    Deliberately scoped to THIS function only (i.e. `robo map`/`robo explore`, its only two
    callers) -- operator direction 2026-09-14: a tag position must stay fixed for higher-level
    behaviors (`robo goto`, `robo relocalize`) that use it as a navigation anchor while the robot's
    own dead-reckoning drifts, or the robot loses its bearings mid-approach. Those read
    `read_persisted_tag_marks()`/`mapper.tag_marks` as a stable snapshot and never call this
    function, so that boundary holds structurally regardless of what this function does.

    `skip_tag_ids`: tag_ids never marked this call. `pan_sweep_for_fix` passes every already-mapped
    tag, because its search runs BEFORE the pose fix is applied -- re-marking a known tag from that
    still-untrusted (possibly badly drifted) pose drags the tag across the map instead of fixing
    the robot (2026-09-30: tag 14 moved ~60cm on a resumed-map `robo explore` startup).

    Returns the number of tags that got their FIRST successful observation this call (0 if none)
    -- note this underCOUNTS total marking activity now that later sightings can also replace an
    earlier one; it answers "did we establish a new anchor," not "how many marks were sent."

    Shared by `robo map` (behaviors/map_space.py, where it originated) and `robo explore`
    (behaviors/explore.py, 2026-09-10) -- moved here alongside `try_pose_fix_from_visible_tags`
    so explore can grow its own anchor network while roaming instead of being stuck with only
    whatever tag(s) `robo map` happened to mark first.
    """
    if vision_proxy is None:
        return 0
    age_sec = vision_proxy.latest_tags_age_sec()
    if age_sec is None or age_sec > MARK_TAG_STALE_SEC:
        return 0
    tags = tags_as_objects(vision_proxy.latest_tags())
    if not tags:
        return 0
    # The vision child publishes bearing/normal_bearing in CAMERA frame (pan_offset_deg=0.0, see
    # vision/vision_proc.py) because it has no synchronous access to the live servo pan angle --
    # that hardware lives in the i2c child. Apply the correction here, where the main process can
    # read it directly. Known small timing gap: this reads the pan angle "now," but the detection
    # backing it can be up to MARK_TAG_STALE_SEC old.
    #
    # CAM_HOME_PAN_DEG - pan_deg, not pan_deg - CAM_HOME_PAN_DEG -- see
    # try_pose_fix_from_visible_tags's own pan_offset_deg computation for the 2026-09-16 hardware-
    # confirmed sign fix (higher pan_deg is LEFT, not right; bearing_deg is positive=right).
    pan_deg = last_requested_angle(SERVO_PAN)
    pan_offset_deg = (CAM_HOME_PAN_DEG - pan_deg) if pan_deg is not None else 0.0
    # 2026-09-16 operator directive (behaviors/localize.py commit 20457bd, "we should never be
    # calculating bearing or position if the camera is not centered... offset should always be 0
    # because bearing should not be calculated while in a sweep") -- applied at the time to
    # try_pose_fix_from_visible_tags only. Extended here 2026-09-18 after the same class of error
    # showed up in marking too: a tag sitting off-center during a pan sweep must never be marked
    # from that off-center reading -- callers that want to mark a tag seen mid-sweep must first
    # center the pan and turn the CHASSIS to face it (see `approach_and_mark_new_tag`, which does
    # exactly that via `_approach_known_tag`'s own centering step) rather than trusting
    # pan_offset_deg arithmetic to convert an off-center sighting directly into a position.
    if abs(pan_offset_deg) > float(RELOC_FIX_MAX_PAN_OFFSET_DEG):
        logger.info(
            "auto-mark: camera off-center (pan_offset_deg=%.1f, limit %s) -- refusing to "
            "calculate bearing/position from this sighting", pan_offset_deg, RELOC_FIX_MAX_PAN_OFFSET_DEG,
        )
        return 0
    # 2026-09-14: unconditional, every-sighting debug log (operator-requested -- the per-mark INFO
    # log below only ever fired ONCE per tag_id per session under the old first-sighting-only
    # scheme; a 5-minute map session logged exactly 3 lines for 3 tags even though each was almost
    # certainly seen dozens of times at ~VISION_PUBLISH_HZ). Covers every tag in view this tick
    # regardless of marked status or range/pose validity, so a real pose_err/quality distribution
    # can be built. DEBUG-gated (LOG_ENABLE_DEBUG, off by default) since this is a line per tag per
    # tick while anything is in view, not something to leave on in normal operation.
    for t in tags:
        logger.debug(
            "tag sighting tag_id=%s marked=%s range_cm=%s bearing_deg=%s pan_offset_deg=%.1f "
            "normal_bearing_deg=%s pose_err=%s",
            t.tag_id, t.tag_id in marked_tag_ids, getattr(t, "range_cm", None),
            getattr(t, "bearing_deg", None), pan_offset_deg,
            getattr(t, "normal_bearing_deg", None), getattr(t, "pose_err", None),
        )
    p = mapper.pose
    marked_count = 0
    for t in tags:
        range_cm = getattr(t, "range_cm", None)
        bearing_deg = getattr(t, "bearing_deg", None)
        if t.tag_id in skip_tag_ids:
            continue
        if range_cm is None or bearing_deg is None:
            continue  # no pose estimate for this tag this tick -- try again next tick
        if not (MARK_TAG_MIN_RANGE_CM <= range_cm <= MARK_TAG_MAX_RANGE_CM):
            continue
        # Fix for plan §5.9 ("add_tag_mark stores the wrong angle"): store the TAG's own facing,
        # derived from this detection's pose_R, not the robot's pose -- see
        # mapping.tag_map.tag_heading_from_observation's docstring. Falls back to the old
        # robot-pose placeholder only when this detection carries no normal_bearing_deg.
        normal_bearing_deg = getattr(t, "normal_bearing_deg", None)
        chassis_range_cm, chassis_bearing_deg, chassis_normal_bearing_deg = _chassis_observation(
            range_cm, bearing_deg, normal_bearing_deg, pan_offset_deg,
        )
        tag_x_cm, tag_y_cm = tag_position_from_observation(
            p.x_cm, p.y_cm, p.theta_deg, chassis_range_cm, chassis_bearing_deg
        )
        if chassis_normal_bearing_deg is not None:
            tag_heading_deg = tag_heading_from_observation(p.theta_deg, chassis_normal_bearing_deg)
        else:
            tag_heading_deg = p.theta_deg
        quality = tag_observation_quality(
            chassis_range_cm, chassis_bearing_deg, chassis_normal_bearing_deg, getattr(t, "pose_err", None),
        )
        logger.info(
            "auto-mark tag_id=%s range_cm=%.1f bearing_deg=%.1f pose_err=%s quality=%.6g",
            t.tag_id, range_cm, bearing_deg, getattr(t, "pose_err", None), quality,
        )
        mapper.add_tag_mark(t.tag_id, tag_x_cm, tag_y_cm, tag_heading_deg, quality=quality)
        if t.tag_id not in marked_tag_ids:
            marked_tag_ids.add(t.tag_id)
            marked_count += 1
    return marked_count


# tag_id -> monotonic() of the last failed approach_and_mark_new_tag approach (see NEW_TAG_APPROACH_RETRY_SEC).
_new_tag_approach_failed: dict[int, float] = {}


def approach_and_mark_new_tag(
    mapper, vision_proxy, servokit, servo_pan_channel, marked_tag_ids, *,
    approach_speed=None, log_label="explore",
) -> bool:
    """2026-09-17 fix: operator live-observed AprilTags clearly visible/identified on the video
    feed during `robo explore` that never got auto-marked. `auto_mark_visible_tags` only ever
    acts on whatever's in view AT THE MOMENT IT'S CALLED (once per driven segment/sweep step) --
    a tag glimpsed far away or at a steep angle can fail `MARK_TAG_MIN_RANGE_CM`/
    `MARK_TAG_MAX_RANGE_CM` or simply have a noisier pose than a closer, more square-on look
    would give, and explore has already moved on by the next checkpoint. Rather than leave a
    freshly-spotted tag to luck, this drives TOWARD it first.

    Only acts on a tag that has genuinely never been seen before -- not in `marked_tag_ids`
    (already marked/attempted this process lifetime) and not in `read_persisted_tag_marks()`
    (already in the map from a prior session). A tag that's merely out of range for THIS sighting
    but already known doesn't need this; `try_pose_fix_from_visible_tags`'s own approach-when-
    too-far handles opportunistic re-fixes against already-mapped tags.

    Reuses `_approach_known_tag` unchanged -- "known" there just means "already identified as a
    specific tag_id to center on and close range with," not "already in the map." It already
    tolerates individual pose-sample misses via its own retry/reacquire loop, and leaves the pan
    at CAM_HOME_PAN_DEG throughout, so the freshly-close, freshly-centered sighting handed to
    `auto_mark_visible_tags` right after is never subject to the stale-pan-angle race
    `wait_for_fresh_tags` exists to guard against elsewhere.

    Acts on at most ONE tag per call (the first genuinely-new one found in view) -- same
    one-thing-at-a-time caution `_anchor_fresh_map`'s sweep already applies -- and never refuses
    or blocks the caller's own progress: a failed/aborted approach just returns False, same
    never-refuse stance every other opportunistic call in this module already takes.

    Returns True if a new tag got marked as a result, False otherwise (nothing new in view, or
    the approach failed/was aborted).
    """
    if vision_proxy is None:
        return False
    age_sec = vision_proxy.latest_tags_age_sec()
    if age_sec is None or age_sec > MARK_TAG_STALE_SEC:
        return False
    tags = tags_as_objects(vision_proxy.latest_tags())
    if not tags:
        return False
    known_tag_ids = read_persisted_tag_marks()
    pan_deg = last_requested_angle(SERVO_PAN)
    pan_offset_deg = (CAM_HOME_PAN_DEG - pan_deg) if pan_deg is not None else 0.0
    for t in tags:
        tag_id = int(t.tag_id)
        if tag_id in marked_tag_ids or tag_id in known_tag_ids:
            continue
        range_cm = getattr(t, "range_cm", None)
        bearing_deg = getattr(t, "bearing_deg", None)
        if range_cm is None or bearing_deg is None:
            continue
        if range_cm > RELOC_FIX_APPROACH_START_MAX_RANGE_CM:
            # _approach_known_tag would turn to face it and then give up on range: on a patrol that
            # passes it every few seconds, that is a pointless turn each time. Wait to come closer.
            logger.debug("%s: new tag_id=%s at %.0f cm, too far to approach", log_label, tag_id, range_cm)
            continue
        if monotonic() - _new_tag_approach_failed.get(tag_id, -1e9) < NEW_TAG_APPROACH_RETRY_SEC:
            continue
        logger.info(
            "%s: new tag_id=%s spotted at range_cm=%.1f bearing_deg=%.1f, approaching for a "
            "better view before marking", log_label, tag_id, range_cm, bearing_deg,
        )
        return _approach_and_mark_new_tag(
            mapper, vision_proxy, servokit, servo_pan_channel, marked_tag_ids, tag_id,
            _chassis_observation(range_cm, bearing_deg, None, pan_offset_deg)[1],
            approach_speed=approach_speed, log_label=log_label,
        )
    return False


def _approach_and_mark_new_tag(
    mapper, vision_proxy, servokit, servo_pan_channel, marked_tag_ids, tag_id, chassis_bearing_deg, *,
    approach_speed, log_label,
) -> bool:
    """Turn to `chassis_bearing_deg` (a rough aim), centre on `tag_id`, close range, then mark from that centred
    sighting. A failed approach is not retried for NEW_TAG_APPROACH_RETRY_SEC. True if `tag_id` got marked."""
    approached = _approach_known_tag(
        vision_proxy, servokit, servo_pan_channel, tag_id, chassis_bearing_deg,
        log_label=log_label, approach_speed=approach_speed,
    )
    if navigation.abort_requested():
        return False
    if approached is None:
        logger.info(
            "%s: could not approach new tag_id=%s closely enough to mark, not retrying for %.0fs",
            log_label, tag_id, NEW_TAG_APPROACH_RETRY_SEC,
        )
        _new_tag_approach_failed[tag_id] = monotonic()
        return False
    auto_mark_visible_tags(mapper, vision_proxy, marked_tag_ids)
    return tag_id in marked_tag_ids


class NewTagSightings:
    """New tags the camera glimpses at any head angle during a sweep (explore's look-around), kept by map position
    so the robot can go to each once the sweep is done. A glimpse only says where to turn: the mark is still taken
    with the camera centred on the tag (`approach_tags_glimpsed`), never from the off-centre sighting itself.

    Pass `look` as the sweep's `on_step`. "New" means not marked this process (`marked_tag_ids`), not in the saved
    map, and not a recent failed approach; a tag beyond RELOC_FIX_APPROACH_START_MAX_RANGE_CM is left for later."""

    def __init__(self, mapper, vision_proxy, marked_tag_ids, *, log_label: str = "explore"):
        self._mapper = mapper
        self._vision = vision_proxy
        self._marked = marked_tag_ids
        self._known = set(read_persisted_tag_marks())
        self._log_label = log_label
        self.tags: dict[int, tuple[float, float, float]] = {}  # tag_id -> map (x_cm, y_cm), nearest range_cm

    def _fresh_check(self, settled_ts: float) -> Optional[dict]:
        """The newest tag check captured at or after `settled_ts`, waiting up to EXPLORE_TAG_GLIMPSE_WAIT_SEC."""
        polls = max(1, int(round(float(EXPLORE_TAG_GLIMPSE_WAIT_SEC) / RELOC_FIX_SAMPLE_INTERVAL_SEC)))
        for i in range(polls + 1):
            check = self._vision.latest_tag_check()
            if check and check.get("ts") is not None and float(check["ts"]) >= settled_ts:
                return check
            if i == polls or navigation.abort_requested():
                return None
            sleep(RELOC_FIX_SAMPLE_INTERVAL_SEC)
        return None

    def look(self, pan_deg: float, settled_ts: float) -> None:
        if self._vision is None:
            return
        check = self._fresh_check(settled_ts)
        if check is None:
            return
        pose = self._mapper.pose
        for t in check.get("tags") or ():
            tag_id, range_cm, bearing_deg = t.get("tag_id"), t.get("range_cm"), t.get("bearing_deg")
            if tag_id is None or range_cm is None or bearing_deg is None:
                continue
            tag_id = int(tag_id)
            if tag_id in self._marked or tag_id in self._known:
                continue
            if monotonic() - _new_tag_approach_failed.get(tag_id, -1e9) < NEW_TAG_APPROACH_RETRY_SEC:
                continue
            r, b, _ = camera_to_robot_observation(float(range_cm), float(bearing_deg), None, float(pan_deg))
            if r > RELOC_FIX_APPROACH_START_MAX_RANGE_CM:
                continue
            prev = self.tags.get(tag_id)
            if prev is not None and prev[2] <= r:
                continue
            x, y = tag_position_from_observation(pose.x_cm, pose.y_cm, pose.theta_deg, r, b)
            self.tags[tag_id] = (x, y, r)
            if prev is None:
                logger.info(
                    "%s: new tag_id=%s seen at pan %.0f (range %.0f cm, bearing %.1f deg); going to it after the sweep",
                    self._log_label, tag_id, pan_deg, r, b,
                )


def bearing_to_map_point(pose, x_cm: float, y_cm: float) -> float:
    """Robot-frame bearing (0 = forward, + = right, as tag observations) from `pose` to a map point."""
    world_deg = math.degrees(math.atan2(y_cm - pose.y_cm, x_cm - pose.x_cm))
    return (pose.theta_deg - world_deg + 180.0) % 360.0 - 180.0


def approach_tags_glimpsed(
    mapper, vision_proxy, servokit, servo_pan_channel, marked_tag_ids, sightings: NewTagSightings, *,
    approach_speed=None, log_label: str = "explore",
) -> int:
    """After a sweep: go to each new tag in `sightings`, nearest first -- turn toward where it was glimpsed, centre
    on it, close range and mark it (`_approach_and_mark_new_tag`). Returns how many got marked. Stops on `robo stop`.
    """
    marked = 0
    for tag_id, (x_cm, y_cm, range_cm) in sorted(sightings.tags.items(), key=lambda kv: kv[1][2]):
        if navigation.abort_requested():
            break
        if tag_id in marked_tag_ids:
            continue  # marked on the way to an earlier one
        bearing_deg = bearing_to_map_point(mapper.pose, x_cm, y_cm)
        logger.info(
            "%s: going to new tag_id=%s seen during the sweep (%.0f cm away then, bearing now %.1f deg)",
            log_label, tag_id, range_cm, bearing_deg,
        )
        if _approach_and_mark_new_tag(
            mapper, vision_proxy, servokit, servo_pan_channel, marked_tag_ids, tag_id, bearing_deg,
            approach_speed=approach_speed, log_label=log_label,
        ):
            marked += 1
    return marked


def _walk_pan_to(servokit, servo_pan_channel, current_deg: float, target_deg: float, step_deg: float) -> bool:
    """Move the pan servo to `target_deg`, always taking the FINAL approach step from BELOW
    (increasing pan_deg) -- the same direction `pan_sweep_for_fix`'s own sweep always walks --
    with a `LOCALIZE_PAN_SETTLE_SEC` settle after every hop, instead of one direct `servoJump`.

    2026-09-22 fix, first attempt (operator finding, hardware, `robo goto 12`): the post-sweep
    revisit used to jump straight from wherever the sweep finished (the far end of the arc) to
    the winning candidate's position in one big move. Walking there in `step_deg` hops (reusing a
    settle time already known to be sufficient for a normal sweep step) was the first fix tried,
    on the theory that a single big jump needed more mechanical settle time than a small one.

    2026-09-22 fix, second attempt (operator finding, hardware): that theory was WRONG -- a
    same-size, single-hop revisit still missed a tag seen cleanly twice moments earlier, 3 full
    retries in a row, all with the SAME step size the sweep itself used successfully. The one
    real difference: `pan_sweep_for_fix`'s sweep always walks pan_deg upward (`CAM_HOME_PAN_DEG -
    half` to `+half`), so every candidate was originally SEEN while approaching from below -- but
    the revisit, starting from wherever the sweep finished (the top of the arc), can need to walk
    DOWN to reach an earlier candidate, the first direction reversal in the whole search. RC
    servos have real gear backlash: the same COMMANDED angle lands at a measurably different
    ACTUAL angle depending on which direction it was approached from (this module's own
    `--pan-sweep` diagnostic docstring already names "mechanical backlash" as a suspect for
    exactly this subsystem) -- enough to lose a tag that was only marginally in frame. Now always
    gets below `target_deg` first (one direct jump there is fine -- nothing is sampled until the
    final upward approach settles) and walks UP into it the same way the sweep always does,
    matching backlash state to however the tag was actually seen.

    Returns False if aborted mid-walk, True once `target_deg` is reached (always calls
    `servoJump` at least once, even if `current_deg` already equals `target_deg`, so the caller
    can rely on a settle having just happened).
    """
    step = abs(float(step_deg)) or 1.0
    target = float(target_deg)
    pos = float(current_deg)
    if pos > target + 1e-6:
        pos = target - step
        servoJump(servokit, servo_pan_channel, pos)
        if wait_cancelled(LOCALIZE_PAN_SETTLE_SEC, navigation.abort_requested, sleep):
            return False
    while True:
        pos = min(pos + step, target)
        servoJump(servokit, servo_pan_channel, pos)
        if wait_cancelled(LOCALIZE_PAN_SETTLE_SEC, navigation.abort_requested, sleep):
            return False
        if abs(target - pos) <= 1e-6:
            return True


def pan_sweep_for_fix(
    mapper, vision_proxy, servokit, servo_pan_channel, approach_speed=None, *, no_move=False,
    log_label="localize-before-roaming", marked_tag_ids=None,
) -> bool:
    """One in-place pan sweep, trying for a pose fix at each position. No chassis motion.

    2026-09-17 fix: pass `marked_tag_ids` (the caller's process-lifetime set, same one
    `auto_mark_visible_tags` already uses) to ALSO auto-mark whatever's in view at each pan
    position, not just try a pose fix against an already-known tag. Operator live-observed a real
    tag clearly boxed on the camera feed during exactly this sweep -- confirmed in logs as
    `localize-before-roaming: tag_id=N is not a known/mapped tag` -- that then never made it into
    the map at all: `try_pose_fix_from_visible_tags` alone can only ever ACT on a tag the map
    already knows (it exists to correct pose FROM a trusted anchor), so a brand-new tag glimpsed
    during the search was silently discarded every time, no different from finding nothing.
    `robo map`'s own fresh-map startup (`_anchor_fresh_map`) already reuses `auto_mark_visible_
    tags` for exactly this reason; `robo explore` has no equivalent fresh-map path of its own
    (per robotmain.py's OWW_COMMAND_EXPLORE dispatch, it always calls this same function) and so
    had no way to mark a tag encountered only during its own startup search -- until now.

    2026-09-17 follow-up, live-confirmed on hardware: marking once (right after
    `wait_for_fresh_tags`, BEFORE `try_pose_fix_from_visible_tags`) still missed a tag the robot
    was pointed straight at -- `try_pose_fix_from_visible_tags`'s own `_sample_tag_observation`
    retries for several ROUNDS (each with its own settle/retry sleep) before it gets a usable
    sample, observed taking 4+ seconds of "no usable tag samples this attempt" at ONE pan
    position before finally reading the tag -- far longer than the one-shot freshness wait alone
    covers. Now also marks again right after `try_pose_fix_from_visible_tags` returns (success or
    not), so whatever only became visible/settled during ITS retries still gets a chance.

    Optional and additive: `marked_tag_ids=None` (the default) skips this entirely, preserving
    the exact prior behavior for `robo relocalize --pan-sweep` (behaviors/relocalize.py), which
    calls this directly and must stay a pure position-fix diagnostic, never a map-modifying one.

    Public (renamed from `_pan_sweep_for_fix` 2026-09-16) so `robo relocalize --pan-sweep` can
    call it directly, bypassing `localize_before_roaming`'s chassis-rotation fallback entirely --
    see `run_relocalize`'s pan_sweep docstring for why: with `--no-move` showing tight repeatable
    fixes, the next isolated variable is whatever the pan SERVO itself contributes (mechanical
    backlash, settle timing), decoupled from chassis spin, which `--no-move` already ruled out as
    clean on its own and `localize_before_roaming`'s chassis-rotation fallback is the leading
    suspect for corrupting (see try_pose_fix_from_visible_tags's own no_move docstring).

    `no_move=True` forwards through to every `try_pose_fix_from_visible_tags` call this makes, so
    once a tag IS found by the sweep, the fix itself still takes it as-is -- no approach drive, no
    face-for-heading spin. The sweep's own pan movement is deliberately NOT gated by `no_move`
    (that's the one thing this diagnostic mode exists to measure).

    Sweep is centered on CAM_HOME_PAN_DEG (2026-09-16 fix -- was hardcoded to 90.0, 3deg off the
    then CAM_HOME_PAN_DEG=93.0 (old numbering) -- see _reacquire_tag's docstring for why this went from harmless
    to fatal once try_pose_fix_from_visible_tags started requiring a sighting within
    RELOC_FIX_MAX_PAN_OFFSET_DEG of true home: a tag dead ahead of the chassis could never be
    fixed from at all, since the sweep's closest position (90.0) was consistently 3deg outside
    the 2deg tolerance -- "could not get a fix" even pointed straight at the tag).

    Each position also actively waits for a genuinely fresh frame (`wait_for_fresh_tags`,
    2026-09-16 follow-up) rather than sampling right after a fixed settle sleep and hoping --
    see that function's own docstring for the hardware finding that motivated it.

    2026-09-22 fix (operator finding, hardware): this used to commit a fix at the FIRST position
    in the sweep that saw ANY known tag (`try_pose_fix_from_visible_tags` called inline, break on
    success) -- the sweep walks pan_deg from `CAM_HOME_PAN_DEG - half` upward, so a farther tag
    sitting toward that end of the arc could win over a much closer tag sitting dead ahead at
    CAM_HOME_PAN_DEG, purely because the sweep reached the far one first. Operator ran `robo
    relocalize` twice standing directly in front of a known tag and got a fix off a second,
    distant tag instead both times. Now this walks the WHOLE arc first, taking a cheap one-round
    peek (`_sample_one_round`, no fix applied, no approach/face-heading motion) at each position
    to track the CLOSEST known tag seen anywhere in the sweep, then commits the real fix
    (`try_pose_fix_from_visible_tags`, with its full approach/face-heading/settle handling) only
    once, at that position -- falling back to the next-closest candidate, then the next, if the
    closest one's commit unexpectedly fails (e.g. lost between the peek and the revisit), same
    never-give-up-early philosophy as everywhere else in this search. Marking side effects
    (`auto_mark_visible_tags`/`approach_and_mark_new_tag`) are unchanged -- still run at every
    position regardless of which tag ends up winning the fix.

    2026-09-22 follow-up fix (operator finding, hardware, `robo goto 12`): a failed commit attempt
    can itself glimpse a DIFFERENT known tag it wasn't looking for -- `try_pose_fix_from_visible_
    tags`'s own approach/face-heading motion toward a distant candidate can sweep the camera past
    a much closer known tag, which `_sample_tag_observation`'s expected-tag-id check (correctly)
    refuses to use for THAT in-flight approach ("expected tag_id=14 ... saw tag_id=15 instead --
    giving up"). Confirmed live: this used to just discard that sighting -- the search gave up on
    the distant tag and reported "could not find a known tag to localize against" despite a much
    easier tag having been visible the whole time. Now takes one more free peek wherever the
    failed attempt left the camera pointed and adds whatever known tag it finds there to the
    candidate list before moving on, so it gets a real turn instead of being thrown away.

    2026-09-22 fix, real root cause of the "stared right at a known tag and still missed it
    during the sweep" reports (operator finding, hardware, `robo goto 12`): every ORIGINAL call
    in this sweep went through `try_pose_fix_from_visible_tags`, which internally waits (up to
    `RELOC_MODE_SWITCH_TIMEOUT_SEC`, hardware-measured up to ~3s) for the vision child to actually
    finish switching into AprilTag mode before sampling. The cheap peek added above
    (`_sample_one_round`, called directly) skips that wait entirely -- so on a session that just
    started (`vision_proxy.set_mode(MODE_APRILTAG)` called moments earlier, at the top of
    `run_goto_mode`/`run_relocalize`), the sweep's EARLY positions can peek before the vision
    child has started publishing AprilTag detections AT ALL, silently seeing nothing no matter
    what's actually in frame -- confirmed live: a sweep that found tag_id=14 at its LAST position
    (123deg, ~3-4s into the sweep) never once logged tag_id=15, which every other successful run
    that session found immediately at an early position (78-93deg) -- consistent with the mode
    switch finishing partway through, not with the tag being absent. Waiting for the mode switch
    ONCE, before the sweep starts, closes this the same way `try_pose_fix_from_visible_tags`
    always implicitly did.
    """
    deadline = monotonic() + RELOC_MODE_SWITCH_TIMEOUT_SEC
    while vision_proxy.latest_mode() != MODE_APRILTAG and monotonic() < deadline:
        if navigation.abort_requested():
            return False
        sleep(RELOC_FIX_SAMPLE_INTERVAL_SEC)
    half = float(MAP_HAZARD_SWEEP_ARC_DEG) / 2.0
    pan_deg = CAM_HOME_PAN_DEG - half
    end_deg = CAM_HOME_PAN_DEG + half
    step_deg = float(MAP_HAZARD_SWEEP_STEP_DEG)
    # tag_id -> (best range_cm seen for it, the pan_deg that saw it) -- one candidate per tag,
    # closest sighting wins if the same tag is glimpsed at more than one pan position.
    candidates: dict[int, tuple[float, float]] = {}
    while pan_deg <= end_deg + 1e-6:
        if navigation.abort_requested():
            return False
        move_ts = monotonic()
        servoJump(servokit, servo_pan_channel, pan_deg)
        if wait_cancelled(LOCALIZE_PAN_SETTLE_SEC, navigation.abort_requested, sleep):
            return False
        wait_for_fresh_tags(vision_proxy, move_ts)
        if navigation.abort_requested():
            return False
        if marked_tag_ids is not None:
            auto_mark_visible_tags(
                mapper, vision_proxy, marked_tag_ids, skip_tag_ids=set(read_persisted_tag_marks()),
            )
        # Cheap peek, NOT `try_pose_fix_from_visible_tags` -- no fix applied, no approach/face-
        # heading motion, just "is a known tag visible here, and how far." `_sample_one_round`
        # already discards ambiguous (more than one tag in frame) and empty reads on its own.
        samples = _sample_one_round(vision_proxy)
        if samples:
            tag_id = samples[0][0]
            range_cm = sum(s[1] for s in samples) / len(samples)
            if tag_id in read_persisted_tag_marks():
                best = candidates.get(tag_id)
                if best is None or range_cm < best[0]:
                    candidates[tag_id] = (range_cm, pan_deg)
                logger.info(
                    "%s: peek pan_deg=%.1f saw known tag_id=%s range_cm=%.1f (n_samples=%s)",
                    log_label, pan_deg, tag_id, range_cm, len(samples),
                )
            else:
                logger.info(
                    "%s: peek pan_deg=%.1f saw tag_id=%s (not a known/mapped tag), skipping",
                    log_label, pan_deg, tag_id,
                )
        if navigation.abort_requested():
            return False
        if marked_tag_ids is not None:
            # 2026-09-17 follow-up fix, live-confirmed: the FIRST auto-mark call above (right
            # after wait_for_fresh_tags) can still miss a real tag -- `try_pose_fix_from_visible_
            # tags`'s own `_sample_tag_observation` retries for several ROUNDS (each with its own
            # settle/retry sleep) before it gets a usable sample, confirmed on hardware taking 4+
            # seconds of "no usable tag samples this attempt" at one single pan position before
            # finally reading the tag -- far longer than `wait_for_fresh_tags` alone waits for.
            # Calling again here, after that whole attempt (successful or not), catches whatever
            # only became visible/settled during those retries instead of missing it entirely.
            auto_mark_visible_tags(
                mapper, vision_proxy, marked_tag_ids, skip_tag_ids=set(read_persisted_tag_marks()),
            )
            # 2026-09-18 fix (operator directive, originally 2026-09-16): both auto_mark_visible_
            # tags calls above will be refused by its own off-center gate at every position in
            # this sweep except the one that happens to land exactly on CAM_HOME_PAN_DEG -- a tag
            # spotted at any OTHER position needs approach_and_mark_new_tag's center-pan +
            # face-with-the-chassis dance before it can be trusted enough to mark.
            approach_and_mark_new_tag(
                mapper, vision_proxy, servokit, servo_pan_channel, marked_tag_ids,
                approach_speed=approach_speed, log_label=log_label,
            )
        pan_deg += step_deg
    if navigation.abort_requested():
        return False

    logger.info(
        "%s: sweep done, %s known-tag candidate(s) (closest first): %s",
        log_label, len(candidates),
        [(tag_id, round(rng, 1), pan) for rng, pan, tag_id in
         sorted((rng, pan, tag_id) for tag_id, (rng, pan) in candidates.items())],
    )
    tried: set[int] = set()
    while True:
        remaining = sorted(
            (rng, pan, tag_id) for tag_id, (rng, pan) in candidates.items() if tag_id not in tried
        )
        if not remaining:
            break
        _range_cm, chosen_pan_deg, chosen_tag_id = remaining[0]
        tried.add(chosen_tag_id)
        if navigation.abort_requested():
            return False
        # Walk there in the sweep's own step size (see _walk_pan_to's docstring) rather than one
        # big jump -- the revisit can be most of the arc width away from wherever the sweep
        # finished. last_requested_angle is the TRUE current position (a prior failed attempt in
        # this same loop, or the peek fallback below, may have left the servo somewhere other
        # than the previous candidate's own pan_deg).
        current_pan_deg = last_requested_angle(SERVO_PAN)
        if current_pan_deg is None:
            current_pan_deg = end_deg
        if not _walk_pan_to(servokit, servo_pan_channel, current_pan_deg, chosen_pan_deg, step_deg):
            return False
        if navigation.abort_requested():
            return False
        # 2026-09-22 fix (operator directive): up to 2 extra in-place retries -- no further servo
        # motion, just giving the vision pipeline another chance at a clean frame -- before
        # abandoning a candidate the peek JUST confirmed is really there. A single "no usable tag
        # samples" round is exactly the per-frame-miss noise `_sample_one_round`'s own docstring
        # already describes elsewhere; `_sample_tag_observation` doesn't retry that case at all,
        # so without this, one unlucky frame right after the revisit throws the candidate away.
        fixed = False
        for attempt in range(3):
            if attempt > 0 and wait_cancelled(LOCALIZE_PAN_SETTLE_SEC, navigation.abort_requested, sleep):
                return False
            wait_for_fresh_tags(vision_proxy, monotonic())
            if navigation.abort_requested():
                return False
            if try_pose_fix_from_visible_tags(
                mapper, vision_proxy, servokit, servo_pan_channel, log_label=log_label,
                approach_speed=approach_speed, no_move=no_move, expected_tag_id=chosen_tag_id,
            ):
                fixed = True
                break
            if navigation.abort_requested():
                return False
        if fixed:
            servoJump(servokit, servo_pan_channel, CAM_HOME_PAN_DEG)
            return True
        # 2026-09-22 fix, hardware finding (`robo goto 12`): the just-failed attempt above can
        # itself have driven/spun toward `chosen_tag_id` (`try_pose_fix_from_visible_tags` ->
        # `_approach_known_tag`/`_face_tag_for_heading`), and along the way glimpsed a DIFFERENT
        # known tag -- confirmed live: chasing a known-but-distant tag_id=14 repeatedly logged
        # "expected tag_id=14 ... saw tag_id=15 instead -- giving up" (a much closer known tag
        # wandering into frame mid-approach), and the search gave up on 14 without ever trying
        # 15, ending in "could not find a known tag to localize against" despite 15 being sat
        # right there the whole time. `_sample_tag_observation`'s expected-tag-id refusal is
        # correct and unchanged for THAT call (an in-flight approach must not silently drift onto
        # a different tag's math) -- but wherever this failed attempt left the camera pointed is
        # worth exactly one more free peek before moving on, so a tag revealed only by the failed
        # approach still gets a turn instead of being discarded with it.
        peek = _sample_one_round(vision_proxy)
        if peek:
            seen_tag_id = peek[0][0]
            if seen_tag_id not in tried and seen_tag_id in read_persisted_tag_marks():
                range_cm = sum(s[1] for s in peek) / len(peek)
                best = candidates.get(seen_tag_id)
                if best is None or range_cm < best[0]:
                    peek_pan_deg = last_requested_angle(SERVO_PAN)
                    if peek_pan_deg is None:
                        peek_pan_deg = chosen_pan_deg
                    candidates[seen_tag_id] = (range_cm, peek_pan_deg)
                    logger.info(
                        "%s: peek after failed tag_id=%s attempt found known tag_id=%s "
                        "range_cm=%.1f -- adding it to the candidate list",
                        log_label, chosen_tag_id, seen_tag_id, range_cm,
                    )

    servoJump(servokit, servo_pan_channel, CAM_HOME_PAN_DEG)
    return False


def fix_from_tag_ahead(
    mapper, vision_proxy, servokit, servo_pan_channel, *, log_label="relocalize", approach_speed=None,
) -> bool:
    """Look straight ahead first: if a known tag is already in view with the pan at home and within
    RELOC_FIX_MAX_RANGE_CM (a fix needs no approach drive), fix from it right away -- no sweep.
    False (pose untouched) when nothing usable is ahead, so the caller falls back to the full
    search (`localize_before_roaming`).

    2026-10-27 operator directive: `robo relocalize` facing a tag still ran the whole pan sweep
    before fixing from the tag it was looking at. Squaring up still happens via
    `try_pose_fix_from_visible_tags` -> `_face_tag_for_heading`, which no longer spins at all when
    the tag is already within RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG. With more than one known tag
    in frame the closest one is used (the same closest-wins rule as `pan_sweep_for_fix`).

    Runs at the top of `localize_before_roaming` (2026-10-27 operator directive: `robo explore`
    still ran the old sweep-first routine), so every behavior that localizes looks first.
    """
    if vision_proxy is None:
        return False
    known = read_persisted_tag_marks()
    if not known:
        return False  # a fresh map has nothing to fix against; leave the search to mark tags
    deadline = monotonic() + RELOC_MODE_SWITCH_TIMEOUT_SEC
    while vision_proxy.latest_mode() != MODE_APRILTAG and monotonic() < deadline:
        if navigation.abort_requested():
            return False
        sleep(RELOC_FIX_SAMPLE_INTERVAL_SEC)
    if not _await_still_frame(vision_proxy, pan_moved=_center_pan(servokit, servo_pan_channel)):
        return False
    # Several reads, not one: a single late or empty read used to send a robot squarely facing a
    # tag into the full sweep (2026-10-27, hardware: "no known tag straight ahead" with tag 1 dead
    # centre at 60cm, while reads aged past RELOC_FIX_MAX_TAG_AGE_SEC were still being dropped).
    ahead = []
    stale = empty = 0
    for i in range(2 * RELOC_FIX_SAMPLES):
        if i > 0:
            if wait_cancelled(RELOC_FIX_SAMPLE_INTERVAL_SEC, navigation.abort_requested, sleep):
                return False
        age_sec = vision_proxy.latest_tags_age_sec()
        if age_sec is None or age_sec > float(RELOC_FIX_MAX_TAG_AGE_SEC):
            stale += 1
            continue
        ahead = sorted(
            (float(t.range_cm), int(t.tag_id)) for t in tags_as_objects(vision_proxy.latest_tags())
            if int(getattr(t, "tag_id", -1)) in known and getattr(t, "range_cm", None) is not None
        )
        if ahead:
            break
        empty += 1
    if not ahead:
        logger.info(
            "%s: no known tag straight ahead (%s reads stale, %s without a known tag), searching",
            log_label, stale, empty,
        )
        return False
    range_cm, tag_id = ahead[0]
    if range_cm > RELOC_FIX_MAX_RANGE_CM:
        logger.info(
            "%s: known tag_id=%s ahead at range_cm=%.1f (beyond %s), searching for a closer one",
            log_label, tag_id, range_cm, RELOC_FIX_MAX_RANGE_CM,
        )
        return False
    logger.info("%s: known tag_id=%s straight ahead at range_cm=%.1f, fixing from it", log_label, tag_id, range_cm)
    return try_pose_fix_from_visible_tags(
        mapper, vision_proxy, servokit, servo_pan_channel, log_label=log_label, expected_tag_id=tag_id,
        approach_speed=approach_speed,
    )


def place_fix_pose(match: dict, query_pan_deg: float) -> tuple[float, float, float]:
    """Robot pose from a verified place match. Heading: the keyframe's camera heading turned by the measured relative
    yaw, less the query's own head yaw. Keyframes and queries are both taken with the head home (a pan command never
    enters a pose fix, as with tags), so the two head yaws cancel; they stay in the arithmetic so a stored keyframe's
    pan is honoured. Position: the keyframe's, moved by the measured offset of the query camera from the keyframe
    camera (`offset_cm`, (right, forward) in the keyframe camera's frame) when there is one, the lens offset taken out
    at each end."""
    kx, ky, kth = (float(v) for v in match["pose"])
    kf_pan = float(match["pan"])
    kf_cam_heading = kth + camera_yaw_deg(kf_pan)
    cam_heading = kf_cam_heading + float(match["rel_yaw_deg"])
    theta = (cam_heading - camera_yaw_deg(query_pan_deg) + 180.0) % 360.0 - 180.0
    offset = match.get("offset_cm")
    if not offset:
        return kx, ky, theta

    def lens_in_map(pan: float, heading: float) -> tuple[float, float]:
        lx, ly = camera_lens_xy(pan)
        h = math.radians(heading)
        return lx * math.cos(h) - ly * math.sin(h), lx * math.sin(h) + ly * math.cos(h)

    right, fwd = float(offset[0]), float(offset[1])
    h = math.radians(kf_cam_heading)
    kl = lens_in_map(kf_pan, kth)
    qx = kx + kl[0] + fwd * math.cos(h) + right * math.sin(h)
    qy = ky + kl[1] + fwd * math.sin(h) - right * math.cos(h)
    ql = lens_in_map(query_pan_deg, theta)
    return qx - ql[0], qy - ql[1], theta


def query_place(mapper, vision_proxy, *, lost: bool = False, log_label: str = "localize"):
    """Ask the vision process to match the next still frame against the keyframes: (result dict, (x, y, theta)) on
    a verified match, else (result or None, None). `lost` searches every keyframe; otherwise only those inside the
    pose gate the belief allows. The head must be home (the caller centres it and waits for a still frame): a pan
    command is never trusted for a pose, so a query with the head off home is refused."""
    pan = last_requested_angle(SERVO_PAN)
    pan = CAM_HOME_PAN_DEG if pan is None else float(pan)
    if abs(pan - CAM_HOME_PAN_DEG) > 0.1:
        logger.info("%s: place query refused, head at pan %.1f, not home", log_label, pan)
        return None, None
    if lost:
        near, radius = None, None
    else:
        pose = mapper.pose
        near = (pose.x_cm, pose.y_cm)
        radius = POSE_FIX_GATE_SIGMAS * math.hypot(mapper.pose_sigma[0], PLACE_FIX_SIGMA_MAX_CM)
    req = vision_proxy.place_query(monotonic() + 0.3, near_xy=near, radius_cm=radius)
    deadline = monotonic() + PLACE_QUERY_TIMEOUT_SEC + 2.0
    result = None
    while result is None and monotonic() < deadline:
        if navigation.abort_requested():
            return None, None
        sleep(0.1)
        result = vision_proxy.place_result(req)
    if result is None or not result.get("ok"):
        info = (result or {}).get("info") or {}
        logger.info(
            "%s: no place match (%s; %s of %s keyframes in reach; candidates %s)", log_label,
            "no reply" if result is None else (info.get("reason") or result.get("reason")),
            info.get("searched"), info.get("keyframes"), info.get("candidates"),
        )
        return result, None
    return result, place_fix_pose(result, pan)


def try_place_fix(
    mapper, vision_proxy, servokit=None, servo_pan_channel=None, *, lost: bool = False, log_label: str = "localize",
) -> bool:
    """Pose fix from place recognition (REQUIREMENTS LOC-3), with the head centred first (given the servo kit) and
    a frame taken after it stopped.
    The fix goes through apply_pose_fix with the keyframe's position sigma (its scene depth, `place_sigma_cm`) and
    PLACE_FIX_SIGMA_DEG; `lost` (the operator asked to relocalize: the pose
    is not trusted) searches every keyframe and skips the pose gate. False when recognition is off, nothing
    verified, or the fix was refused."""
    if not PLACE_RECOG_ENABLE or vision_proxy is None:
        return False
    if servokit is not None and servo_pan_channel is not None:
        if not _await_still_frame(vision_proxy, pan_moved=_center_pan(servokit, servo_pan_channel)):
            return False
    result, est = query_place(mapper, vision_proxy, lost=lost, log_label=log_label)
    if est is None or result is None:
        return False
    x, y, theta = est
    fixed = mapper.apply_pose_fix(
        x, y, theta, sigma_cm=float(result.get("sigma_cm") or PLACE_FIX_SIGMA_MAX_CM), sigma_deg=PLACE_FIX_SIGMA_DEG,
        lost=lost, source="place keyframe %s (%s inliers, yaw %+.1f, scene %s cm)" % (
            result.get("index"), result.get("inliers"), float(result["rel_yaw_deg"]), result.get("depth_cm")),
    )
    return bool(fixed.applied)


def localize_before_roaming(
    mapper, vision_proxy, servokit, servo_pan_channel, approach_speed=None, marked_tag_ids=None,
    use_place: bool = True, place_lost: bool = False,
) -> bool:
    """A bounded, in-place pan-sweep attempt to find and fix against an already-known tag,
    before a RESUMED (non-empty) map is allowed to roam -- retrying with a bounded chassis spin
    between sweeps if the first sweep finds nothing.

    `marked_tag_ids` (2026-09-17 fix, optional): forwarded straight to `pan_sweep_for_fix`'s own
    same-named parameter, so this search ALSO auto-marks any new tag it happens to see while
    looking for a known one -- see that function's docstring for the operator finding that
    motivated it. `robo map`/`robo explore` (both already track a `marked_tag_ids` set) should
    pass it; `robo relocalize` does not.

    Looks first (`fix_from_tag_ahead`, 2026-10-27): a known tag already ahead and in fix range is
    fixed from directly, and the pan sweep / chassis-rotation search runs only when there isn't one.

    Moved here from behaviors/map_space.py (Workstream D) so both `robo map` and `robo explore`
    can share it without duplicating it -- they're driving on the same persistent map with the
    same "don't roam from an unconfirmed pose" risk.

    NAV_MAP_UPGRADE_PLAN.md §5.1/D-8: a map resumed from the wrong pose corrupts silently --
    log-odds updates are cumulative and clamped, with no undo -- so a resumed session must not
    write a single cell until localized.

    The SEARCH for a tag (this function's pan sweep and its chassis-rotation fallback below)
    stays in-place-only, never driving to hunt for one -- a robot that isn't localized yet cannot
    trust what it would map by driving, and could wedge itself while still blind. Once a known
    tag IS spotted and identified, `try_pose_fix_from_visible_tags` may still drive a bounded
    APPROACH toward it if it's too far to fix from confidently (see that function's docstring and
    `_approach_known_tag`) -- a different thing from hunting, and the plan's own recommended
    fix for "sparse tags + small tags" (§5.3: "approach the tag before taking the fix").

    Chassis-rotation fallback added 2026-09-09 (plan §5.3: "the in-place tag search must be
    thorough -- full pan sweep plus bounded chassis rotation... search in place only, never
    drive to hunt for a tag"). A single pan sweep only covers a narrow arc dead ahead
    (`MAP_HAZARD_SWEEP_ARC_DEG`); a robot resumed facing away from every known tag used to refuse
    immediately instead of searching further -- caught live testing `robo explore` in a fresh
    space with only one known tag, behind the robot. Now spins CW (preferred per §5.2: CCW slips
    far worse and caps out well under 360 deg) by `LOCALIZE_CHASSIS_SPIN_DEG` and re-sweeps, up to
    `LOCALIZE_CHASSIS_MAX_SPINS` times -- bounded total additional rotation of
    `LOCALIZE_CHASSIS_SPIN_DEG * LOCALIZE_CHASSIS_MAX_SPINS`, never any translation. Aborts early
    (returns False without spinning further) if `robo stop` is requested mid-search, or if a spin
    itself fails (e.g. a genuine bind) -- this function's whole purpose is refusing to roam from
    an unconfirmed pose, so a failed recovery spin must not be treated as license to roam anyway.
    """
    if vision_proxy is None:
        return False
    if fix_from_tag_ahead(
        mapper, vision_proxy, servokit, servo_pan_channel, log_label="localize-before-roaming",
        approach_speed=approach_speed,
    ):
        return True
    if navigation.abort_requested():
        return False
    if pan_sweep_for_fix(
        mapper, vision_proxy, servokit, servo_pan_channel, approach_speed=approach_speed,
        marked_tag_ids=marked_tag_ids,
    ):
        return True
    if use_place and try_place_fix(
        mapper, vision_proxy, servokit, servo_pan_channel, lost=place_lost, log_label="localize-before-roaming",
    ):
        return True
    spin_kwargs = {} if approach_speed is None else {"speed": float(approach_speed)}
    for _ in range(LOCALIZE_CHASSIS_MAX_SPINS):
        if navigation.abort_requested():
            return False
        spin_result = navigation.robotSpin(LOCALIZE_CHASSIS_SPIN_DEG, **spin_kwargs)
        if not spin_result.ok:
            logger.info("localize-before-roaming: chassis-rotation fallback spin failed, giving up")
            return False
        if pan_sweep_for_fix(
            mapper, vision_proxy, servokit, servo_pan_channel, approach_speed=approach_speed,
            marked_tag_ids=marked_tag_ids,
        ):
            return True
        if use_place and try_place_fix(
            mapper, vision_proxy, servokit, servo_pan_channel, lost=place_lost, log_label="localize-before-roaming",
        ):
            return True
    return False
