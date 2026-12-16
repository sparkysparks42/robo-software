# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Visual place recognition: camera keyframes saved with their poses, matched later for a pose fix (REQUIREMENTS
LOC-3, Documentation/LOCALIZATION_PLAN.md §2).

Lives in the vision process, which owns the frames. A keyframe is the ORB keypoints and descriptors of one undistorted
frame plus the robot pose and head pan it was taken at. A query ranks keyframes by ratio-test matches and verifies
the best few geometrically: an essential matrix (RANSAC, the camera's pinhole intrinsics) with enough inliers and an
inlier ratio, whose rotation is close to a pure yaw (the robot is planar). The relative yaw turns the keyframe
heading into the query heading; the position is the keyframe's own, with an uncertainty set by how deep the keyframe's
scene was (`place_sigma_cm`: a view of far things looks the same from a metre further along it) combined with how
sure the pose was when the keyframe was taken (`match_sigma_cm`).

The database is one file in the map directory (PLACE_DB_FILE), so it is saved, loaded and cleared with the map: it is
reloaded whenever the file changes or disappears underneath it.
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

from config import (
    PLACE_DEPTH_FAR_CM,
    PLACE_FIX_SIGMA_CM,
    PLACE_FIX_SIGMA_MAX_CM,
    PLACE_FIX_SIGMA_PER_DEPTH,
    PLACE_KEYFRAME_MAX_SIGMA_CM,
    PLACE_KEYFRAME_SPACING_CM,
    PLACE_MAX_TILT_DEG,
    PLACE_MIN_INLIER_RATIO,
    PLACE_MIN_INLIERS,
    PLACE_MIN_MATCHES,
    PLACE_OFFSET_ENABLE,
    PLACE_OFFSET_MAX_CM,
    PLACE_OFFSET_MIN_POINTS,
    PLACE_OFFSET_SIGMA_CM,
    PLACE_OFFSET_SIGMA_FRAC,
    PLACE_ROTATION_SV_RATIO,
    PLACE_VERIFY_CANDIDATES,
    VISUAL_PLACE_MATCH_THRESHOLD,
    VISUAL_PLACE_ORB_FEATURES,
)


def _to_gray(image: np.ndarray) -> np.ndarray:
    if image.ndim == 2:
        return image
    if image.shape[2] == 4:
        return cv2.cvtColor(image, cv2.COLOR_BGRA2GRAY)
    return cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)


def extract_features(image: np.ndarray, n_features: int = VISUAL_PLACE_ORB_FEATURES):
    """(keypoint pixel coordinates Nx2 float32, descriptors Nx32 uint8); (empty, None) on a featureless frame."""
    orb = cv2.ORB_create(nfeatures=n_features)
    kps, descs = orb.detectAndCompute(_to_gray(image), None)
    if descs is None or not kps:
        return np.zeros((0, 2), np.float32), None
    return np.array([k.pt for k in kps], np.float32), descs


def ratio_matches(descs_a, descs_b) -> list:
    """Lowe ratio-test matches (cv2.DMatch, queryIdx into a, trainIdx into b)."""
    if descs_a is None or descs_b is None or len(descs_a) < 2 or len(descs_b) < 2:
        return []
    pairs = cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(descs_a, descs_b, k=2)
    return [p[0] for p in pairs if len(p) == 2 and p[0].distance < VISUAL_PLACE_MATCH_THRESHOLD * p[1].distance]


def yaw_tilt_from_rotation(R: np.ndarray) -> tuple[float, float]:
    """(yaw deg, off-vertical tilt deg) of a camera rotation x2 = R x1, camera frame x right / y down / z forward.
    Yaw is + when the second camera is turned LEFT (CCW seen from above) of the first, the robot heading sense."""
    yaw = math.degrees(math.atan2(R[0, 2], R[2, 2]))
    axis_angle = cv2.Rodrigues(R)[0].ravel()
    angle = float(np.linalg.norm(axis_angle))
    if angle < 1e-9:
        return yaw, 0.0
    vertical = abs(axis_angle[1]) / angle  # the y axis is vertical in the camera frame
    tilt = math.degrees(angle * math.sqrt(max(0.0, 1.0 - vertical * vertical)))
    return yaw, tilt


def _rotation_from_homography(H: np.ndarray, camera_matrix: np.ndarray) -> Optional[np.ndarray]:
    """The rotation a homography means when the cameras only turned (no baseline), or None when it is not one
    (a translated view of a plane): K^-1 H K is then a scaled rotation, all three singular values equal."""
    M = np.linalg.inv(camera_matrix) @ H @ camera_matrix
    U, S, Vt = np.linalg.svd(M)
    if S[2] <= 0 or S[0] / S[2] > PLACE_ROTATION_SV_RATIO:
        return None
    R = U @ Vt
    return R if np.linalg.det(R) > 0 else -R


def scene_depth_cm(distance_array: Optional[dict]) -> Optional[float]:
    """Median range the 8x8 sees ahead, over its upper six zone rows (rows 0-1 meet the floor at home tilt), a zone
    with no valid return counting as PLACE_DEPTH_FAR_CM. None without a reading."""
    if not distance_array:
        return None
    distances = distance_array.get("distance_mm") or []
    statuses = distance_array.get("target_status") or []
    if len(distances) < 64 or len(statuses) < 64:
        return None
    ranges = [
        float(distances[z]) / 10.0 if int(statuses[z]) in (5, 6, 9) else PLACE_DEPTH_FAR_CM
        for z in range(16, 64)  # row 0 is physically the bottom
    ]
    return float(min(np.median(ranges), PLACE_DEPTH_FAR_CM))


def match_sigma_cm(depth_cm: Optional[float], keyframe_sigma_cm: Optional[float]) -> float:
    """Position sigma of a fix from a keyframe: its scene-depth sigma and its own pose sigma when it was taken, combined
    (independent errors). A keyframe without a recorded pose sigma takes PLACE_KEYFRAME_MAX_SIGMA_CM, the most a
    keyframe is ever taken at."""
    kf = keyframe_sigma_cm
    if kf is None or not math.isfinite(kf):
        kf = PLACE_KEYFRAME_MAX_SIGMA_CM
    return math.hypot(place_sigma_cm(depth_cm), float(kf))


def place_sigma_cm(depth_cm: Optional[float]) -> float:
    """Position sigma of a fix from a keyframe whose scene was `depth_cm` deep (None or NaN: unknown, the largest)."""
    if depth_cm is None or not math.isfinite(depth_cm):
        return PLACE_FIX_SIGMA_MAX_CM
    return min(max(PLACE_FIX_SIGMA_PER_DEPTH * float(depth_cm), PLACE_FIX_SIGMA_CM), PLACE_FIX_SIGMA_MAX_CM)


def rotation_parallax_px(a: np.ndarray, b: np.ndarray, R: np.ndarray, camera_matrix: np.ndarray) -> float:
    """Median pixel distance between `b` and `a` turned by R alone (H = K R K^-1). Near zero when the query camera
    stands where the keyframe's stood and only turned; it grows with the distance between the two cameras, since
    near points then shift against far ones. A camera stepped back along its line of sight still verifies (the same
    scene from further away), so this, not the inlier count, tells which keyframe the robot stands at."""
    H = camera_matrix @ R @ np.linalg.inv(camera_matrix)
    p = cv2.perspectiveTransform(a.reshape(-1, 1, 2).astype(np.float64), H).reshape(-1, 2)
    return float(np.median(np.linalg.norm(p - b, axis=1)))


@dataclass
class Verified:
    inliers: int
    yaw_deg: float
    tilt_deg: float
    parallax_px: float
    # Essential-matrix model only (None when the rotation-only homography won, i.e. the camera did not move):
    # the query camera's position in the keyframe camera's frame (x right, y down, z forward) as a unit vector, and
    # the median depth of the triangulated inliers in those same units.
    baseline_dir: Optional[np.ndarray] = None
    median_depth: Optional[float] = None
    points: int = 0


def verify_pair(
    a: np.ndarray, b: np.ndarray, camera_matrix: np.ndarray,
) -> Optional[tuple[int, float, float, float]]:
    """`verify_pair_full` as (inliers, yaw deg, tilt deg, rotation parallax px), or None."""
    v = verify_pair_full(a, b, camera_matrix)
    return None if v is None else (v.inliers, v.yaw_deg, v.tilt_deg, v.parallax_px)


def verify_pair_full(a: np.ndarray, b: np.ndarray, camera_matrix: np.ndarray) -> Optional[Verified]:
    """(inliers, yaw deg, tilt deg, rotation parallax px) relating matched pixel sets `a` (keyframe) and `b`
    (query), or None.

    Two models: an essential matrix (any motion; degenerate when the robot stands where the keyframe was taken and
    only turned) and a rotation-only homography (exactly that case). The homography wins when it explains nearly as
    many matches, since the essential matrix's rotation is then unreliable. The parallax is measured over the
    winning model's inliers (`rotation_parallax_px`)."""
    if len(a) < 8:
        return None
    best = None
    try:
        E, mask = cv2.findEssentialMat(a, b, camera_matrix, method=cv2.RANSAC, prob=0.999, threshold=1.5)
        if E is not None and mask is not None and E.shape == (3, 3):
            _, R, t, pmask, X = cv2.recoverPose(E, a, b, camera_matrix, distanceThresh=1e3, mask=mask.copy())
            best = (int(np.count_nonzero(mask)), R, mask.ravel().astype(bool), _baseline(R, t, pmask, X))
    except cv2.error:
        # OpenCV 5.1's five-point solver asserts on that degenerate (pure rotation) case instead of returning no
        # model; it is the homography's case either way.
        best = None
    H, hmask = cv2.findHomography(a, b, cv2.RANSAC, 2.0)
    if H is not None and hmask is not None:
        R = _rotation_from_homography(H, camera_matrix)
        h_in = int(np.count_nonzero(hmask))
        if R is not None and (best is None or h_in >= 0.8 * best[0]):
            best = (h_in, R, hmask.ravel().astype(bool), (None, None, 0))
    if best is None:
        return None
    n_in, R, inl, (direction, depth, points) = best
    yaw, tilt = yaw_tilt_from_rotation(R)
    return Verified(n_in, yaw, tilt, rotation_parallax_px(a[inl], b[inl], R, camera_matrix), direction, depth, points)


def _baseline(R: np.ndarray, t: np.ndarray, pmask: np.ndarray, X: np.ndarray) -> tuple:
    """(query camera position in the keyframe camera frame as a unit vector, median depth of the triangulated inliers
    in units of that baseline, how many) from recoverPose: x_query = R x_keyframe + t, so the query camera sits at
    -R^T t. Points behind either camera are left out by recoverPose's own mask."""
    keep = pmask.ravel() > 0
    if not np.any(keep) or X is None:
        return None, None, 0
    P = X[:3, keep] / X[3, keep]
    P = P[:, P[2] > 0]
    if P.shape[1] == 0:
        return None, None, 0
    c = (-R.T @ t).ravel()
    n = float(np.linalg.norm(c))
    if n <= 0.0:
        return None, None, 0
    return c / n, float(np.median(P[2])) / n, int(P.shape[1])


def keyframe_offset_cm(v: Verified, depth_cm: Optional[float]) -> Optional[tuple[float, float]]:
    """How far the query camera stands from the keyframe camera, (right, forward) cm in the keyframe camera's frame,
    or None when it cannot be told: the camera only turned (homography), the keyframe's scene depth is unknown or
    a no-return far view, too few triangulated points, or an implausible size. The essential matrix gives the
    direction; the scale is the keyframe's 8x8 scene depth over the points' median depth."""
    if not PLACE_OFFSET_ENABLE or v.baseline_dir is None or not v.median_depth or v.median_depth <= 0.0:
        return None
    if depth_cm is None or not math.isfinite(depth_cm) or depth_cm >= PLACE_DEPTH_FAR_CM:
        return None
    if v.points < PLACE_OFFSET_MIN_POINTS:
        return None
    scale = float(depth_cm) / v.median_depth
    right, fwd = float(v.baseline_dir[0]) * scale, float(v.baseline_dir[2]) * scale
    if math.hypot(right, fwd) > PLACE_OFFSET_MAX_CM:
        return None
    return right, fwd


@dataclass
class PlaceMatch:
    index: int
    pose: tuple  # keyframe (x_cm, y_cm, theta_deg)
    pan_deg: float  # head pan the keyframe was taken at
    rel_yaw_deg: float  # query camera heading minus keyframe camera heading
    matches: int
    inliers: int
    inlier_ratio: float
    parallax_px: float  # rotation_parallax_px (logged; it does not tell along-the-view distance)
    depth_cm: Optional[float]  # the keyframe's scene depth, None if not recorded
    sigma_cm: float  # match_sigma_cm: scene depth and the keyframe's own pose sigma
    keyframe_sigma_cm: float  # the keyframe's pose sigma as used (PLACE_KEYFRAME_MAX_SIGMA_CM when not recorded)
    offset_cm: Optional[tuple] = None  # keyframe_offset_cm: (right, forward) of the query camera, None = not known


@dataclass
class _Keyframe:
    pose: tuple
    pan_deg: float
    pts: np.ndarray
    descs: np.ndarray
    depth_cm: float = math.nan  # scene_depth_cm when taken; NaN = not recorded
    pose_sigma_cm: float = math.nan  # the pose belief's position sigma when taken; NaN = not recorded


class PlaceDatabase:
    def __init__(self, path: Optional[str] = None):
        self.path = path
        self._frames: list[_Keyframe] = []
        self._stamp: Optional[tuple] = None  # (mtime_ns, size) of the file as last read or written
        self.sync()

    def __len__(self) -> int:
        return len(self._frames)

    def poses(self) -> list[tuple]:
        return [(f.pose, f.pan_deg) for f in self._frames]

    def _file_stamp(self) -> Optional[tuple]:
        try:
            st = os.stat(self.path) if self.path else None
        except FileNotFoundError:
            return None
        return None if st is None else (st.st_mtime_ns, st.st_size)

    def sync(self) -> None:
        """Follow the file: the map was cleared (gone), or loaded / replaced (changed) since we last touched it."""
        if not self.path:
            return
        stamp = self._file_stamp()
        if stamp == self._stamp:
            return
        self._frames = [] if stamp is None else self._read()
        self._stamp = stamp

    def _read(self) -> list[_Keyframe]:
        assert self.path is not None
        data = np.load(self.path)
        poses, pans, counts = data["poses"], data["pans"], data["counts"]
        pts, descs = data["pts"], data["descs"]
        depths = data["depths"] if "depths" in data else np.full(len(poses), np.nan)  # files from before depth
        sigmas = data["pose_sigmas"] if "pose_sigmas" in data else np.full(len(poses), np.nan)  # ...and pose sigma
        out, start = [], 0
        for pose, pan, n, depth, sig in zip(poses, pans, counts, depths, sigmas):
            n = int(n)
            pose_t = tuple(float(v) for v in pose)
            out.append(_Keyframe(pose_t, float(pan), pts[start:start + n], descs[start:start + n], float(depth),
                                 float(sig)))
            start += n
        return out

    def save(self) -> None:
        if not self.path:
            return
        os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
        tmp = self.path + ".tmp.npz"
        frames = self._frames
        np.savez(
            tmp,
            poses=np.array([f.pose for f in frames], np.float64).reshape(-1, 3),
            pans=np.array([f.pan_deg for f in frames], np.float64),
            depths=np.array([f.depth_cm for f in frames], np.float64),
            pose_sigmas=np.array([f.pose_sigma_cm for f in frames], np.float64),
            counts=np.array([len(f.pts) for f in frames], np.int32),
            pts=np.concatenate([f.pts for f in frames]) if frames else np.zeros((0, 2), np.float32),
            descs=np.concatenate([f.descs for f in frames]) if frames else np.zeros((0, 32), np.uint8),
        )
        os.replace(tmp, self.path)
        self._stamp = self._file_stamp()

    def add(
        self, image: np.ndarray, pose: tuple, pan_deg: float, depth_cm: Optional[float] = None,
        pose_sigma_cm: Optional[float] = None,
    ) -> int:
        """Store a keyframe with its scene depth (`scene_depth_cm`, None = no reading) and the pose belief's position
        sigma at that pose (None = unknown); returns its keypoint count (0 = featureless, not stored)."""
        self.sync()
        pts, descs = extract_features(image)
        if descs is None or len(pts) < PLACE_MIN_MATCHES:
            return 0
        depth = math.nan if depth_cm is None else float(depth_cm)
        sig = math.nan if pose_sigma_cm is None else float(pose_sigma_cm)
        self._frames.append(_Keyframe(tuple(float(v) for v in pose), float(pan_deg), pts, descs, depth, sig))
        self.save()
        return len(pts)

    def query(
        self, image: np.ndarray, camera_matrix: np.ndarray, *,
        near_xy: Optional[tuple] = None, radius_cm: Optional[float] = None,
    ) -> tuple[Optional[PlaceMatch], dict]:
        """Best verified keyframe for `image`, or None; plus a summary of what was tried. `near_xy` + `radius_cm`
        restrict the search to keyframes inside the pose gate."""
        self.sync()
        info = {"keyframes": len(self._frames), "searched": 0, "candidates": [], "reason": None}
        pts_q, descs_q = extract_features(image)
        if descs_q is None:
            info["reason"] = "featureless frame"
            return None, info
        ranked = []
        for i, f in enumerate(self._frames):
            if near_xy is not None and radius_cm is not None:
                if math.hypot(f.pose[0] - near_xy[0], f.pose[1] - near_xy[1]) > radius_cm:
                    continue
            info["searched"] += 1
            m = ratio_matches(f.descs, descs_q)
            if len(m) >= PLACE_MIN_MATCHES:
                ranked.append((len(m), i, m))
        ranked.sort(key=lambda r: r[0], reverse=True)
        best: Optional[PlaceMatch] = None
        for count, i, m in ranked[:PLACE_VERIFY_CANDIDATES]:
            f = self._frames[i]
            a = np.array([f.pts[x.queryIdx] for x in m], np.float32)
            b = np.array([pts_q[x.trainIdx] for x in m], np.float32)
            cand = {"index": i, "matches": count, "inliers": 0, "ratio": 0.0, "tilt_deg": None, "parallax_px": None}
            info["candidates"].append(cand)
            verified = verify_pair_full(a, b, camera_matrix)
            if verified is None:
                continue
            n_in, yaw, tilt, parallax = verified.inliers, verified.yaw_deg, verified.tilt_deg, verified.parallax_px
            cand.update(inliers=n_in, ratio=round(n_in / count, 2), tilt_deg=round(tilt, 1),
                        parallax_px=round(parallax, 1), depth_cm=None if not math.isfinite(f.depth_cm)
                        else round(f.depth_cm))
            if n_in < PLACE_MIN_INLIERS or n_in / count < PLACE_MIN_INLIER_RATIO or tilt > PLACE_MAX_TILT_DEG:
                continue
            # Several keyframes along one line of sight can all verify; the one with the nearest scene pins the
            # position best, then the most inliers.
            depth = None if not math.isfinite(f.depth_cm) else f.depth_cm
            kf_sigma = f.pose_sigma_cm if math.isfinite(f.pose_sigma_cm) else PLACE_KEYFRAME_MAX_SIGMA_CM
            offset = keyframe_offset_cm(verified, depth)
            if offset is not None:
                cand["offset_cm"] = [round(offset[0]), round(offset[1])]
                sigma = math.sqrt(PLACE_OFFSET_SIGMA_CM ** 2 + (PLACE_OFFSET_SIGMA_FRAC * math.hypot(*offset)) ** 2
                                  + kf_sigma ** 2)
            elif verified.baseline_dir is None:
                sigma = match_sigma_cm(depth, f.pose_sigma_cm)  # only turned: it stands on the keyframe's spot
            else:
                # Moved, by an unknown amount: anywhere a match still verifies, about a keyframe spacing.
                sigma = math.hypot(match_sigma_cm(depth, f.pose_sigma_cm), PLACE_KEYFRAME_SPACING_CM)
            if best is None or (sigma, -n_in) < (best.sigma_cm, -best.inliers):
                best = PlaceMatch(i, f.pose, f.pan_deg, yaw, count, n_in, n_in / count, parallax, depth, sigma,
                                  kf_sigma, offset)
        if best is None:
            info["reason"] = "no keyframe verified" if ranked else "no keyframe with enough matches"
        return best, info
