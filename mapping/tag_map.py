# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import math
from typing import Optional

from config import (
    CAM_HOME_PAN_DEG,
    CAMERA_CX,
    CAMERA_CY,
    CAMERA_FX,
    CAMERA_FY,
    CAMERA_HEIGHT_CM,
    TAG_DEFAULT_SIZE_CM,
    TAG_HEIGHT_CM,
    TAG_POSITIONS,
    TAG_QUALITY_MAX_INCIDENCE_DEG,
    TAG_QUALITY_POSE_ERR_SCALE,
    TAG_SIZES_CM,
)
from mapping.head_geometry import camera_lens_xy, camera_yaw_deg


def known_tag_ids() -> list[int]:
    return list(TAG_POSITIONS.keys())


def tag_position(tag_id: int) -> Optional[tuple[float, float, float]]:
    """Return (x_cm, y_cm, heading_deg) of a tag in map frame, or None."""
    return TAG_POSITIONS.get(tag_id)


def tag_height_cm(tag_id: int) -> float:
    return float(TAG_HEIGHT_CM.get(tag_id, CAMERA_HEIGHT_CM))


def camera_params() -> tuple[float, float, float, float]:
    """Return (fx, fy, cx, cy) for dt_apriltags pose estimation."""
    return (CAMERA_FX, CAMERA_FY, CAMERA_CX, CAMERA_CY)


def tag_size_m(tag_id: int) -> float:
    return TAG_SIZES_CM.get(tag_id, TAG_DEFAULT_SIZE_CM) / 100.0


def range_for_tag_size(range_cm: float, tag_id: int, solved_size_cm: float = TAG_DEFAULT_SIZE_CM) -> float:
    """A range solved at `solved_size_cm` rescaled to the tag's real size (TAG_SIZES_CM): a pose solve's
    translation scales with the assumed size; bearing and orientation do not."""
    return float(range_cm) * TAG_SIZES_CM.get(int(tag_id), TAG_DEFAULT_SIZE_CM) / float(solved_size_cm)


def detect_with_pose_default(at_detector, gray, default_size_cm: float = TAG_DEFAULT_SIZE_CM) -> list:
    """
    Detect ALL visible tags with pose estimation, using one shared physical size for every
    tag rather than each tag's own configured size.

    `detect_with_pose` below is scoped to the offline EKF map: it only ever returns tags whose id
    is already a key in TAG_SIZES_CM, because that map's tags are known in advance. The live
    auto-mark path (`behaviors/localize.py::auto_mark_visible_tags`) is the opposite case -- it
    exists specifically to discover tags whose id AND real position are not known ahead of time, so
    filtering by a pre-registered id list would silently drop every tag it's meant to find. A wrong
    size assumption for a tag that isn't actually `default_size_cm` biases the resulting range
    roughly proportionally to the size error (bearing is unaffected, since it comes from the
    horizontal position within the pose-solve, not the scale) -- acceptable for a first cut given
    the freshness/range-validity gating already applied downstream, not for precision localization.
    """
    cam_p = camera_params()
    size_m = float(default_size_cm) / 100.0
    detections = at_detector.detect(gray, estimate_tag_pose=True, camera_params=cam_p, tag_size=size_m)
    return [d for d in detections if d.pose_t is not None]


def detect_with_pose(at_detector, gray) -> list:
    """
    Detect all AprilTags with correct per-tag pose estimation.

    Calls detect() once per distinct tag size so each tag's pose uses its
    physically measured size rather than a single global value.
    Returns a flat list of detections (one per tag_id), each with pose_t set.
    """
    cam_p = camera_params()

    # Group known tag IDs by their size in metres
    size_groups: dict[float, list[int]] = {}
    for tag_id, size_cm in TAG_SIZES_CM.items():
        size_m = size_cm / 100.0
        size_groups.setdefault(size_m, []).append(tag_id)

    result: dict[int, object] = {}
    for size_m, tag_ids in size_groups.items():
        detections = at_detector.detect(
            gray, estimate_tag_pose=True, camera_params=cam_p, tag_size=size_m
        )
        for det in detections:
            tid = int(det.tag_id)
            if tid in tag_ids and det.pose_t is not None:
                result[tid] = det

    return list(result.values())


def expected_observation(
    robot_x_cm: float,
    robot_y_cm: float,
    robot_theta_deg: float,
    tag_id: int,
) -> Optional[tuple[float, float]]:
    """
    Return (range_cm, bearing_deg) expected for tag_id from robot pose.
    bearing_deg is in robot frame: 0 = forward, +90 = right, -90 = left.
    Returns None if tag_id is unknown.

    ⚠️ SIGN FIXED 2026-09-09 (was `atan2(dy,dx) - theta`, the wrong sign -- see
    `tag_position_from_observation`'s docstring for the live-hardware-confirmed derivation).
    `theta_deg` is standard math/CCW-positive (confirmed: IMU heading increases on a physical CCW
    turn, and this is the same theta `integrate_pose`/raycasting already use). Under that
    convention, "+90 = right" is `theta - atan2(dy,dx)`, not the reverse -- CCW is a LEFT turn, so
    the world angle reached by increasing theta is to the robot's left, not right.
    """
    pos = TAG_POSITIONS.get(tag_id)
    if pos is None:
        return None
    tx, ty, _ = pos
    dx = tx - robot_x_cm
    dy = ty - robot_y_cm
    range_cm = math.sqrt(dx * dx + dy * dy)
    if range_cm < 1e-6:
        return None
    abs_bearing_rad = math.atan2(dy, dx)
    bearing_deg = robot_theta_deg - math.degrees(abs_bearing_rad)
    bearing_deg = _normalize_deg(bearing_deg)
    return range_cm, bearing_deg


def measured_observation_from_pose_t(
    pose_t,  # numpy array [x, y, z] in meters, camera frame
    tag_id: int,
    pan_offset_deg: float = 0.0,
) -> tuple[float, float]:
    """
    Convert a dt_apriltags pose_t (camera-frame translation, meters) to
    (horizontal_range_cm, bearing_deg) in robot frame.

    Camera frame convention (dt_apriltags):
      x = right, y = down, z = forward

    pan_offset_deg: pan servo offset from home, in this SAME positive=right convention as
    bearing_deg (so it can be added directly, as below). ⚠️ This is NOT `pan_deg - CAM_HOME_PAN_DEG`
    -- that has the OPPOSITE polarity (2026-09-16, hardware-confirmed: higher pan_deg is LEFT, not
    right -- see config.py's ESCAPE_SECTOR_PAN_DEG comment, confirmed live 2026-08-17 against real
    video/ToF after the 2026-08-06 pan servo replacement; this docstring's old "positive = right"
    claim predated that swap and was never re-validated). Callers must compute
    `CAM_HOME_PAN_DEG - pan_deg` to get a value this function's sign convention actually expects --
    see behaviors/localize.py::try_pose_fix_from_visible_tags for the corrected computation.
    In practice this parameter is always 0.0 in production: vision_proc.py has no synchronous
    access to the live pan angle and defers the correction to its consumer instead.
    Height compensation: the measured horizontal range already emerges naturally from
    the x/z components (camera frame x and z are world horizontal when camera is level).
    """
    x_m = float(pose_t[0])   # right of camera
    z_m = float(pose_t[2])   # forward of camera

    horizontal_range_cm = math.sqrt(x_m * x_m + z_m * z_m) * 100.0
    bearing_in_camera_deg = math.degrees(math.atan2(x_m, z_m))  # positive = right
    bearing_robot_deg = _normalize_deg(bearing_in_camera_deg + pan_offset_deg)
    return horizontal_range_cm, bearing_robot_deg


def camera_to_robot_observation(
    range_cm: float,
    bearing_deg: float,
    normal_bearing_deg: Optional[float],
    pan_deg: Optional[float],
) -> tuple[float, float, Optional[float]]:
    """
    Camera-frame sighting (what vision_proc publishes: horizontal range and "+ = right" bearing
    from the LENS, and the tag normal's bearing) -> the same observation from the ROBOT CENTRE,
    for a PAN SERVO command (None = CAM_HOME_PAN_DEG).

    Replaces `bearing + (CAM_HOME_PAN_DEG - pan_deg)`, which assumed a 1:1 pan servo whose home
    points the camera straight ahead, with the lens at the spin centre. Measured 2026-09-24
    (tools/tof_cam_edge_cal.py): the pan gain is 1.124 and the lens sits 12.7cm ahead of the spin
    centre -- together worth ~2 deg of bearing and up to 12.7cm of position on every fix and every
    mark. (That pass also put the camera straight ahead at pan ~91.1; the 2026-10-01 undistort
    showed the 3.3 deg behind that was the principal-point offset, so it is ~94.1 now and home, 93,
    is ~1.2 deg right of straight ahead.)

    Same sign conventions as everything else in this module: bearing and normal bearing are
    "+ = right"; the pan servo's higher angle is LEFT (2026-09-16 hardware finding).
    """
    pan = CAM_HOME_PAN_DEG if pan_deg is None else float(pan_deg)
    c = math.radians(camera_yaw_deg(pan))
    lx, ly = camera_lens_xy(pan)
    b = math.radians(bearing_deg)
    fwd, left = range_cm * math.cos(b), -range_cm * math.sin(b)  # camera frame
    tx = lx + fwd * math.cos(c) - left * math.sin(c)
    ty = ly + fwd * math.sin(c) + left * math.cos(c)
    robot_range = math.hypot(tx, ty)
    robot_bearing = _normalize_deg(-math.degrees(math.atan2(ty, tx)))
    robot_normal = (
        _normalize_deg(normal_bearing_deg - math.degrees(c)) if normal_bearing_deg is not None else None
    )
    return robot_range, robot_bearing, robot_normal


def robot_to_camera_observation(
    range_cm: float,
    bearing_deg: float,
    normal_bearing_deg: Optional[float],
    pan_deg: Optional[float],
) -> tuple[float, float, Optional[float]]:
    """Exact inverse of `camera_to_robot_observation`: what the camera at this pan would report
    for a robot-centre observation. Used to re-express a sighting taken at one pan as if it had
    been taken at another (e.g. home), so callers that treat samples as "camera at home" stay right."""
    pan = CAM_HOME_PAN_DEG if pan_deg is None else float(pan_deg)
    c = math.radians(camera_yaw_deg(pan))
    lx, ly = camera_lens_xy(pan)
    b = math.radians(-bearing_deg)
    dx, dy = range_cm * math.cos(b) - lx, range_cm * math.sin(b) - ly
    fwd = dx * math.cos(c) + dy * math.sin(c)
    left = -dx * math.sin(c) + dy * math.cos(c)
    cam_normal = (
        _normalize_deg(normal_bearing_deg + math.degrees(c)) if normal_bearing_deg is not None else None
    )
    return math.hypot(fwd, left), _normalize_deg(math.degrees(math.atan2(-left, fwd))), cam_normal


def tag_position_from_observation(
    robot_x_cm: float,
    robot_y_cm: float,
    robot_theta_deg: float,
    range_cm: float,
    bearing_deg: float,
) -> tuple[float, float]:
    """
    Inverse of `expected_observation`: convert a robot-frame (range_cm, bearing_deg) observation
    -- 0 = forward, +90 = right, matching `measured_observation_from_pose_t`'s convention -- plus
    the robot's current map pose into a map-frame tag position (x_cm, y_cm).

    ⚠️ SIGN FIXED 2026-09-09, confirmed against real hardware, not just re-derived on paper.
    `theta_deg` is standard math/CCW-positive (IMU heading increases on a physical CCW turn, the
    same theta `integrate_pose`/raycasting already use). Under that convention CCW is a LEFT
    turn, so "the world angle you reach by increasing theta" is the robot's LEFT, not its right --
    meaning `abs_bearing_deg = robot_theta_deg - bearing_deg` (subtraction) is what correctly
    combines a "+90=right" bearing with theta, not addition as this used to read. The old
    "addition" version passed its own self-consistency unit tests (both `tag_position_from_
    observation` and its declared inverse used the same wrong sign, so round-trip tests couldn't
    catch it) and looked fine for near-zero-bearing sightings (a tag nearly dead-ahead is
    ~sign-invariant), but a live `robo relocalize` test with the tag known-confirmed to the
    robot's physical right (operator-verified, non-trivial ~11deg bearing) placed the fix on the
    WRONG side -- diagnosed by rendering both candidate signs offline and having the operator
    confirm which one matched the real room. This also means any tag auto-marked at a non-trivial
    bearing before this fix (see NAV_MAP_UPGRADE_PLAN.md's Workstream B note) has a real, mirrored
    position error on top of ordinary odometry drift -- re-mark or re-map after this fix lands.
    """
    abs_bearing_rad = math.radians(robot_theta_deg - bearing_deg)
    tag_x_cm = robot_x_cm + range_cm * math.cos(abs_bearing_rad)
    tag_y_cm = robot_y_cm + range_cm * math.sin(abs_bearing_rad)
    return tag_x_cm, tag_y_cm


def robot_pose_from_tag_observation(
    tag_x_cm: float,
    tag_y_cm: float,
    robot_theta_deg: float,
    range_cm: float,
    bearing_deg: float,
) -> tuple[float, float]:
    """
    Inverse of `tag_position_from_observation`, HOLDING theta_deg FIXED rather than solving for
    it too: given a tag's known map-frame position, the robot's own already-established
    dead-reckoning heading, and a measured robot-frame (range_cm, bearing_deg) to that tag,
    return the robot's map-frame (x_cm, y_cm).

    NAV_MAP_UPGRADE_PLAN.md Workstream B step 2 calls for solving heading FROM the tag too (via
    its own orientation, `pose_R`) so a single sighting closes the whole (x, y, theta) system
    without leaving the robot on a circle around the tag. That needs dt_apriltags' pose_R sign
    convention confirmed against a physically-placed tag of known facing -- not yet done, and the
    plan itself says not to trust it without that confirmation (deferred as step B.1). Until then,
    this uses the plan's own documented fallback: "a position-only fix trusting the gyro
    heading" -- range + bearing DO fully determine (x, y) once theta is taken as given, so this
    ships a real, useful pose correction now without guessing an unverified sign convention.

    Same convention as `tag_position_from_observation` (which this is the algebraic inverse of,
    solved for robot_x/robot_y instead of tag_x/tag_y, and carries the same 2026-09-09 sign fix
    -- see its docstring): `abs_bearing_deg = robot_theta_deg - bearing_deg`, `x - r*cos`/
    `y - r*sin` since the tag is now the known point and the robot the unknown one.
    """
    abs_bearing_rad = math.radians(robot_theta_deg - bearing_deg)
    robot_x_cm = tag_x_cm - range_cm * math.cos(abs_bearing_rad)
    robot_y_cm = tag_y_cm - range_cm * math.sin(abs_bearing_rad)
    return robot_x_cm, robot_y_cm


def tag_normal_bearing_from_pose_R(pose_R, pan_offset_deg: float = 0.0, *, flip_n_x: bool = False) -> float:
    """
    Bearing (robot frame: 0 = forward, +90 = right, same convention as
    `measured_observation_from_pose_t`) of the tag's own face-normal direction, from a single
    detection's `pose_R`.

    NAV_MAP_UPGRADE_PLAN.md Workstream B step 1: "the tag normal in camera coordinates is
    `pose_R @ [0,0,1]`". dt_apriltags' `pose_R` rotates TAG-frame coordinates into CAMERA-frame
    coordinates (`camera_point = pose_R @ tag_point + pose_t`), so the tag's own local Z axis
    expressed in camera frame is just `pose_R`'s THIRD COLUMN. Its horizontal bearing uses the
    identical atan2(x, z) + pan_offset_deg transform `measured_observation_from_pose_t` already
    uses for `pose_t` -- the same camera-frame-vector-to-robot-frame-bearing conversion, just
    applied to a rotated axis instead of a translation.

    ⚠️ n_z SIGN FIXED 2026-09-09, HARDWARE-CONFIRMED. The plan's own literal `pose_R @ [0,0,1]`
    turned out backwards: negate it (equivalently `pose_R @ [0,0,-1]`) -- dt_apriltags' local +Z
    for this tag family points INTO the printed face (away from the viewer), not out of it toward
    the camera as first assumed. Confirmed by squaring the robot up dead-on in front of a known,
    already-mapped tag (bearing_deg=0.4, i.e. genuinely head-on) and running `robo relocalize`
    with `RELOC_SOLVE_HEADING_FROM_TAG` temporarily forced on: a squared-up sighting has an
    unambiguous physical prediction -- the tag's outward face-normal must point back toward the
    camera, i.e. `normal_bearing_deg` (measured relative to the robot's OWN current forward axis)
    should read close to +-180 deg, not 0. The original (un-negated) formula measured -1.9 deg --
    unmistakably the 0-degree case, not 180 -- so the sign was backwards, not just off by
    measurement noise.

    ⚠️ n_x SIGN ALSO HARDWARE-CONFIRMED 2026-09-09's dead-on test couldn't validate n_x (it's ~0
    by construction at that exact geometry, so atan2(n_x, n_z) there is decided entirely by n_z --
    see the 2026-09-15 investigation this docstring used to describe as open). Confirmed properly
    2026-09-15 with a real OFF-AXIS sighting: robot relocalized against tag 1 at a genuine ~20deg
    bearing with `RELOC_SOLVE_HEADING_FROM_TAG` on, and the resulting map position (using this
    function's default, un-flipped n_x) matched the robot's true physical position -- operator-
    confirmed against the room. `flip_n_x` (default False, i.e. this confirmed-correct sign) is
    kept as a debugging escape hatch for any FUTURE off-axis discrepancy -- same
    render-both-candidates-and-confirm method that resolved both this and the n_z question, no
    need to re-derive it from scratch if this is ever in doubt again.
    """
    n_x = float(pose_R[0][2]) if flip_n_x else -float(pose_R[0][2])
    n_z = -float(pose_R[2][2])
    bearing_in_camera_deg = math.degrees(math.atan2(n_x, n_z))
    return _normalize_deg(bearing_in_camera_deg + pan_offset_deg)


def tag_faces_camera(pose_R, pose_t) -> bool:
    """Whether a pose solve has the tag's printed face toward the camera, as every visible tag's must be: its
    outward normal (`-pose_R`'s third column, the sign tag_normal_bearing_from_pose_R uses) points back along the
    line of sight (`-pose_t`). A solve that fails this has a wrong orientation, and its normal must not be used."""
    n = [-float(pose_R[i][2]) for i in range(3)]
    t = [float(pose_t[i][0]) if hasattr(pose_t[i], "__len__") else float(pose_t[i]) for i in range(3)]
    return sum(n[i] * -t[i] for i in range(3)) > 0.0


def tag_heading_from_observation(robot_theta_deg: float, normal_bearing_deg: float) -> float:
    """
    Map-frame heading of the tag itself (which way its printed face points, in the same
    standard-math/CCW-positive frame `robot_theta_deg` and raycasting use) -- for MARKING a tag,
    i.e. the robot's own heading is already trusted/known and the tag's facing is what's new.

    Reuses the exact "robot-frame bearing -> absolute angle" transform hardware-confirmed for
    tag POSITION this session (`tag_position_from_observation`'s docstring): `abs = theta -
    bearing`, since CCW is a left turn and a "+90 = right" bearing must subtract from theta.
    That transform converts any robot-frame angle to an absolute one regardless of whether the
    angle describes a direction TO a point or a pure facing direction -- the same fixed rotation
    offset applies either way. `normal_bearing_deg` itself is now ALSO hardware-confirmed; see
    `tag_normal_bearing_from_pose_R`'s docstring for the sign fix and how it was verified.

    This is the fix for plan §5.9 ("`add_tag_mark` stores the wrong angle") -- every caller of
    `add_tag_mark` used to pass the ROBOT's own pose.theta_deg as a stand-in for the tag's
    heading, which is only ever a coincidence, never the tag's actual facing.
    """
    return _normalize_deg(robot_theta_deg - normal_bearing_deg)


def robot_theta_from_tag_heading(known_tag_heading_deg: float, normal_bearing_deg: float) -> float:
    """
    Inverse of `tag_heading_from_observation`: given a tag's ALREADY-KNOWN map-frame heading
    (from a previous mark) and a freshly observed `normal_bearing_deg` for that same tag, solve
    the robot's own current absolute heading -- without trusting dead-reckoning at all.

    NAV_MAP_UPGRADE_PLAN.md Workstream B step 2: this is what closes the (x, y, theta) system
    from a single tag sighting, rather than leaving the robot on a circle around the tag with
    position and heading coupled (the plan's own documented fallback,
    `robot_pose_from_tag_observation`, holds theta fixed/gyro-trusted instead). Once theta is
    solved here, feed it straight into `robot_pose_from_tag_observation` as `robot_theta_deg` --
    that function's x/y math needs no change at all, it already takes theta as a parameter.

    ⚠️ `RELOC_SOLVE_HEADING_FROM_TAG` (config.py) gates consumers of this -- now True by default
    as of 2026-09-09, after the hardware confirmation described in
    `tag_normal_bearing_from_pose_R`'s docstring: a robot squared up dead-on to a known tag
    (bearing_deg=0.5) solved a theta implying `normal_bearing_deg` within ~1deg of the physically
    predicted 180deg, not the ~0deg the pre-fix sign produced. Every tag's stored `theta_deg` is
    still only as good as the marking that produced it, though -- any mark made before
    `tag_heading_from_observation` replaced the old robot-pose-as-tag-heading placeholder (i.e.
    any tag never re-marked since this session's fix) still holds that placeholder, not a real
    heading -- re-mark (or `robo map --clear`) old tags before trusting a fix against them.
    """
    return _normalize_deg(known_tag_heading_deg + normal_bearing_deg)


def tag_observation_quality(
    range_cm: float,
    bearing_deg: float,
    normal_bearing_deg: Optional[float],
    pose_err: Optional[float],
) -> float:
    """
    Heuristic (2026-09-14, first cut -- NOT hardware-calibrated) quality score for one AprilTag
    observation, higher = more trustworthy. `auto_mark_visible_tags` (behaviors/localize.py)
    replaces a tag's stored map position with a new one only when this score improves on the
    stored one -- see `mapping.map2d.SimpleMapper.add_tag_mark`'s `quality` parameter.

    Grew out of the 2026-09-14 field investigation (AGENTS.md's AprilTag map-marking section):
    an auto-marked tag position was found on the wrong wall, and `pose_err` alone (dt_apriltags'
    own reprojection error) turned out to be a poor single signal for it -- see that field note
    for why (the planar-pose ambiguity that causes this failure can have a LOW reprojection error
    on the wrong solution; live data also showed >100x tick-to-tick pose_err jitter at an
    unchanged pose). Three factors, each with a real geometric or physical justification rather
    than an arbitrary curve fit:

    - **Range** (`1 / range_cm`): a fixed angular pixel-detection error corresponds to a smaller
      absolute world-space position error at short range than at long range, so closer is more
      precise. Linear, not the physically-plausible-but-uncalibrated range^2 depth-error
      dependency some monocular pose estimators show -- simplicity over an unmeasured refinement.
    - **Incidence angle** (`cos(incidence)`, from `normal_bearing_deg`): the angle between the
      camera's view direction and the tag's own face-normal. `cos` is not arbitrary here -- it IS
      the tag's foreshortening factor (how much its apparent width shrinks in-frame), which is the
      actual physical cause of pose instability/ambiguity near edge-on views. 0deg (dead-on) ->
      factor 1.0; near 90deg (edge-on) -> factor near 0. Falls back to no penalty (1.0) when
      `normal_bearing_deg` is unavailable, same stance as this function's caller re: a missing
      `normal_bearing_deg` for `tag_heading_deg`.
    - **pose_err**: deliberately a MINOR term (see field note above for why it can't be trusted
      as a standalone signal) -- `TAG_QUALITY_POSE_ERR_SCALE` (config.py) is chosen so every
      pose_err value actually measured on hardware so far (1e-8 to 7e-6) barely moves this factor
      (>0.99), while a hypothetically much worse reading (1e-3+) still gets a real penalty. A
      light tiebreaker, not a gate.

    `range_cm`/`bearing_deg`/`normal_bearing_deg` must already be in the SAME frame (chassis,
    i.e. pan-offset-corrected) -- `auto_mark_visible_tags` applies that correction before calling
    this. `TAG_QUALITY_MAX_INCIDENCE_DEG` clamps incidence before the `cos()` so a pathological
    input can't flip the sign of the whole score.

    Unmeasured, revisit-later constants: `TAG_QUALITY_POSE_ERR_SCALE`,
    `TAG_QUALITY_MAX_INCIDENCE_DEG` (config.py) -- same "flag it, don't hide it" stance as
    `MARK_TAG_MAX_RANGE_CM`'s own "unmeasured conservative guess" comment.
    """
    incidence_deg = 0.0
    if normal_bearing_deg is not None:
        toward_robot_deg = _normalize_deg(bearing_deg + 180.0)
        incidence_deg = abs(_normalize_deg(normal_bearing_deg - toward_robot_deg))
        incidence_deg = min(incidence_deg, TAG_QUALITY_MAX_INCIDENCE_DEG)
    angle_factor = math.cos(math.radians(incidence_deg))
    err_factor = 1.0
    if pose_err is not None and pose_err > 0:
        err_factor = 1.0 / (1.0 + TAG_QUALITY_POSE_ERR_SCALE * pose_err)
    range_factor = 1.0 / max(range_cm, 1.0)
    return range_factor * angle_factor * err_factor


def _normalize_deg(deg: float) -> float:
    while deg > 180.0:
        deg -= 360.0
    while deg <= -180.0:
        deg += 360.0
    return deg


def circular_mean_deg(angles_deg) -> Optional[float]:
    """Mean of angles in degrees, in (-180, 180]; None for no angles. A tag facing the camera reads a normal near
    +-180, so its samples straddle the wrap: a plain mean of 179 and -179 is 0 (the tag facing away), not 180."""
    angles = [math.radians(float(a)) for a in angles_deg]
    if not angles:
        return None
    s = sum(math.sin(a) for a in angles)
    c = sum(math.cos(a) for a in angles)
    if math.hypot(s, c) < 1e-9:  # evenly spread round the circle: no mean direction; take the first
        return _normalize_deg(math.degrees(angles[0]))
    return _normalize_deg(math.degrees(math.atan2(s, c)))


def circular_spread_deg(angles_deg) -> float:
    """Max minus min of angles in degrees, measured round their circular mean, so 179 and -179 are 2 apart."""
    angles = [float(a) for a in angles_deg]
    if len(angles) < 2:
        return 0.0
    mean = circular_mean_deg(angles)
    assert mean is not None
    offsets = [_normalize_deg(a - mean) for a in angles]
    return max(offsets) - min(offsets)
