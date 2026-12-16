#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""
Pan/tilt head calibration for robot1: the 8x8 ToF <-> camera alignment (the video overlay) and the
head kinematics (8x8 projection, AprilTag observations). First done 2026-09-24; the full procedure,
setups, which output feeds which config constant, reference results and pitfalls are in
hardware/HEAD_CALIBRATION.md -- read that before re-running any of this.

Every capture reads the 8x8 and the camera and moves the head through the robosense daemon, with
robot.service STOPPED (it would move the head) and robosense.service running on its own:
  systemctl --user stop robot.service && systemctl --user start robosense.service
Every analysis/check works on the saved capture.json + frames and can be re-run any time, on or off the robot.

  8x8 <-> camera, left/right  capture        (pan sweep across a dark-taped vertical post)
                              analyze        -> VL53L5CX_CAM_YAW_DEG, VL53L5CX_ZONE_FOV_H_DEG
  8x8 <-> camera, up/down     capture-tilt   (tilt sweep over a horizontal edge, wall behind)
                              analyze-tilt   -> VL53L5CX_CAM_PITCH_DEG, VL53L5CX_ZONE_FOV_V_DEG
  head kinematics             capture-wall   (pan + tilt sweeps, robot squared to a flat wall)
                              analyze-wall   -> VL53L5CX_PAN_ZERO_DEG/_GAIN, tilt table (54-98),
                                                VL53L5CX_TILT_LEVER_*, VL53L5CX_PAN_LEVER_CM,
                                                VL53L5CX_RANGE_IS_DEPTH
  steep tilt / height         capture-floor  (tilt sweep looking down)
                              analyze-floor  -> tilt table (>= 114), height cross-check
  validation                  capture-check  (pan sweep at the mapping tilt, any scene)
                              check-box      (a box at a tape-measured spot)
                              check-wall     (a flat wall at a tape-measured distance)
  diagnostics                 check-wall-floor, compare-zone-grids, grab-frame (setup check)
  offline self-test           selftest       (synthetic captures with planted values; no hardware)

Post analysis, per ToF zone: the pan interval over which that zone reads the post. The interval's
midpoint is the pan at which the post centre sits on that zone's centre (the ToF's partial-coverage
threshold biases entry and exit by equal and opposite amounts, so it cancels). The camera frame at
that same pan says where the post centre is in pixels -> that pixel is where the zone centre lands in
the image at this range. Both are taken at the same head pose, so servo errors cancel.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import warnings
from pathlib import Path
from time import monotonic, sleep, time

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))
# robosense_py is built into the daemon's build tree (robot.service puts it on PYTHONPATH the same way).
sys.path.insert(1, str(REPO_ROOT / "robosense" / "build" / "python"))

import config as C  # noqa: E402

VALID_STATUSES = (5, 6, 9)
# Capture size (undistort_image and the meta intrinsics are for it). analyze*/selftest re-point these at
# the size of the run's own frames (_use_run_frame_size), so a run captured at another size still analyzes.
CAM_W, CAM_H = C.CAMERA_CAPTURE_SIZE


# ── capture ───────────────────────────────────────────────────────────────────

def _robot_service_active() -> bool:
    import subprocess
    try:
        r = subprocess.run(["systemctl", "--user", "is-active", "--quiet", "robot.service"], check=False)
    except OSError:
        return False
    return r.returncode == 0


def _tof_frames(rs, cursor: int, n: int, timeout_sec: float) -> tuple[list[dict], int]:
    """The next `n` 8x8 frames the daemon publishes after `cursor` (fewer on timeout), and the new cursor."""
    got: list[dict] = []
    deadline = monotonic() + timeout_sec
    while len(got) < n and monotonic() < deadline:
        samples, cursor, _lost = rs.since("distance_array", cursor)
        got.extend(samples)
        if len(got) < n:
            sleep(0.01)
    return got[:n], cursor


def _frame_after(frames, after_ts: float, timeout_sec: float = 2.0) -> np.ndarray:
    """The first camera frame the daemon captured after `after_ts` (time.monotonic seconds)."""
    deadline = monotonic() + timeout_sec
    while True:
        got = frames.latest()
        if got is not None and float(got[1]["ts"]) > after_ts:
            return got[0]
        if monotonic() > deadline:
            raise SystemExit(f"no new camera frame from robosense in {timeout_sec:.0f} s "
                             "(journalctl --user -u robosense.service)")
        sleep(0.005)


def capture(args) -> None:
    """One sweep: per head position, the 8x8 frames and one camera frame, all read from the robosense
    daemon (which owns the 8x8, the camera and the servo board). robot.service must be stopped so
    nothing else moves the head; robosense.service runs on its own."""
    import cv2
    import robosense_py as rs

    from drivers.servo import servoMove
    from vision.undistort import undistort_image

    if _robot_service_active():
        raise SystemExit("robot.service is running and would move the head. Stop it and run the daemon alone:\n"
                         "  systemctl --user stop robot.service && systemctl --user start robosense.service\n"
                         "and afterwards: systemctl --user restart robot.service")
    try:
        client = rs.Client()
        client.ping()
    except (OSError, rs.CommandError) as e:
        raise SystemExit(f"robosense daemon not reachable ({e}): systemctl --user start robosense.service")
    tof = rs.latest("distance_array")
    if tof is None or monotonic() - float(tof["ts"]) > 2.0:
        raise SystemExit("no fresh 8x8 frames from robosense (is [distance_array] enabled in its TOML?)")
    frames = rs.FrameReader("robosense")
    first = _frame_after(frames, monotonic() - 1.0)
    if first.shape[:2] != (CAM_H, CAM_W):
        raise SystemExit(f"robosense captures {first.shape[1]}x{first.shape[0]}, config.CAMERA_CAPTURE_SIZE is "
                         f"{CAM_W}x{CAM_H}: the intrinsics written to capture.json would not match the frames")

    out_dir = Path(args.out_dir)
    (out_dir / "frames").mkdir(parents=True, exist_ok=True)

    axis = getattr(args, "axis", "pan")
    center = args.pan_center if axis == "pan" else args.tilt_center
    positions = np.arange(center - args.half_arc, center + args.half_arc + 1e-6, args.step)
    moving = C.SERVO_PAN if axis == "pan" else C.SERVO_TILT
    # Allow 1 s per 8x8 frame (it ranges at 5 Hz) before calling a step short.
    tof_timeout = float(args.discard + args.samples) + 2.0
    steps = []
    servos = rs.ServoHat(client)
    try:
        if axis == "pan":
            servoMove(servos, C.SERVO_TILT, args.tilt)
        else:
            servoMove(servos, C.SERVO_PAN, args.pan)
        servoMove(servos, moving, float(positions[0]))
        sleep(1.0)

        fixed = f"tilt {args.tilt}" if axis == "pan" else f"pan {args.pan}"
        print(f"{axis} {positions[0]:.1f} -> {positions[-1]:.1f} step {args.step}  {fixed}  ({len(positions)} steps)")
        for i, pos in enumerate(positions):
            servoMove(servos, moving, float(pos))
            sleep(args.settle)
            # Frames published after the settle only; discard ones that may have integrated during it, keep N.
            _, cursor, _ = rs.since("distance_array", 0)
            got, cursor = _tof_frames(rs, cursor, args.discard + args.samples, tof_timeout)
            dist, stat = [], []
            for r in got[args.discard:]:
                d, s = r.get("distance_mm") or [], r.get("target_status") or []
                if r.get("valid") and len(d) == 64 and len(s) == 64:
                    dist.append(list(d))
                    stat.append(list(s))
            # meta fx/fy/cx/cy describe the undistorted image
            frame = undistort_image(_frame_after(frames, monotonic()))
            fname = f"frames/{axis}_{pos:06.2f}.png"
            cv2.imwrite(str(out_dir / fname), frame)
            steps.append({axis: float(pos), "dist_mm": dist, "status": stat, "frame": fname})
            med = _zone_medians(np.array(dist, float), np.array(stat, int)) if dist else np.full(64, np.nan)
            print(f"  [{i + 1:3d}/{len(positions)}] {axis}={pos:6.2f}  samples={len(dist)}  "
                  f"min={np.nanmin(med) / 10 if np.isfinite(med).any() else float('nan'):.1f}cm")
    finally:
        servoMove(servos, C.SERVO_PAN, C.CAM_HOME_PAN_DEG)
        servoMove(servos, C.SERVO_TILT, C.CAM_HOME_TILT_DEG)
        client.close()

    meta = {
        "created": time(),
        "source": "robosense",
        "axis": axis,
        "post_dist_cm": getattr(args, "post_dist_cm", None),
        "post_width_cm": getattr(args, "post_width_cm", None),
        "tilt": args.tilt if axis == "pan" else None,
        "pan": args.pan if axis == "tilt" else None,
        "camera_model": C.CAMERA_MODEL,
        "fx": C.CAMERA_FX, "fy": C.CAMERA_FY, "cx": C.CAMERA_CX, "cy": C.CAMERA_CY,
        "hfov_deg": C.CAMERA_HFOV_DEG, "vfov_deg": C.CAMERA_VFOV_DEG,
        "zone_fov_deg": C.VL53L5CX_ZONE_FOV_DEG,
        "steps": steps,
    }
    (out_dir / "capture.json").write_text(json.dumps(meta))
    print(f"\nSaved {len(steps)} steps -> {out_dir}/capture.json")


# ── analysis ──────────────────────────────────────────────────────────────────

def _read_gray(path: Path) -> np.ndarray:
    import cv2
    img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(path)
    return img


def _zone_medians(dist: np.ndarray, stat: np.ndarray) -> np.ndarray:
    """(samples, 64) -> (64,) median of valid samples in mm, NaN where none valid."""
    d = np.where(np.isin(stat, VALID_STATUSES) & (dist > 0), dist, np.nan)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)  # all-NaN zone -> NaN, expected
        return np.nanmedian(d, axis=0)


def _band_ys(fy: float, cy: float, zone_fov_deg: float) -> list[int]:
    """Nominal image row for each ToF row's centre (row 0 = bottom). Vertical ToF/camera alignment is
    not measured by this tool; the post is ~vertical so a band's exact height is second-order."""
    return [int(round(min(CAM_H - 21, max(20, cy - fy * math.tan(math.radians((r - 3.5) * zone_fov_deg))))))
            for r in range(8)]


def _post_center_bands(gray: np.ndarray, width_px: float, band_ys: list[int],
                       min_grad: float) -> tuple[np.ndarray, list]:
    """Post centre x per ToF-row band, from the two dark tape stripes that outline the (light) post.

    Per band, searches every (xl, xr) pair for the pattern  dark stripe | light post | dark stripe:
    xl = tape->post edge (rising), xr = post->tape edge (falling), separation = the post's light
    interior (~0.55-0.85 of the full post width, since the tape eats into it). These are the tape's
    INNER edges, which always border the light post face, so background clutter can't fake them the
    way it can the outer edges. Score = both edge gradients + light margin inside minus dark stripe
    outside. Outliers (e.g. the TV bezel) are left to the robust per-band pan fit downstream.
    Returns (x[8] NaN where not found, [(xl, xr) or None]*8)."""
    xs = np.full(8, np.nan)
    edges: list = [None] * 8
    blur = cv2_blur_rows(gray)
    m = max(3, int(0.05 * width_px))       # light margin just inside each inner edge
    t = max(3, int(0.08 * width_px))       # dark tape just outside each inner edge
    sep_lo, sep_hi = int(0.55 * width_px), int(0.85 * width_px)
    cols = np.arange(CAM_W)
    for r, y in enumerate(band_ys):
        prof = blur[y - 12:y + 12, :].mean(axis=0)
        d = np.gradient(prof)
        cs = np.concatenate([[0.0], np.cumsum(prof)])

        def box(a, b):
            a, b = np.clip(a, 0, CAM_W), np.clip(b, 0, CAM_W)
            return (cs[b] - cs[a]) / np.maximum(1, b - a)

        best, best_pair = -np.inf, None
        xl = cols[t + 1:CAM_W - sep_lo - t - 1]
        for sep in range(sep_lo, sep_hi + 1):
            xr = xl + sep
            keep = xr < CAM_W - t - 1
            a, b = xl[keep], xr[keep]
            inside = 0.5 * (box(a, a + m) + box(b - m, b))
            outside = 0.5 * (box(a - t, a) + box(b, b + t))
            score = d[a] - d[b] + (inside - outside)
            valid = (d[a] >= min_grad) & (-d[b] >= min_grad) & (inside > outside)
            if not valid.any():
                continue
            score = np.where(valid, score, -np.inf)
            j = int(np.argmax(score))
            if score[j] > best:
                best, best_pair = float(score[j]), (int(a[j]), int(b[j]))
        if best_pair is None:
            continue
        a, b = best_pair

        def _sub(i: int, sign: float) -> float:
            p0, p1, p2 = sign * d[i - 1], sign * d[i], sign * d[i + 1]
            den = p0 - 2 * p1 + p2
            return i + (0.5 * (p0 - p2) / den if den else 0.0)
        xs[r] = 0.5 * (_sub(a, 1.0) + _sub(b, -1.0))
        edges[r] = best_pair
    return xs, edges


def cv2_blur_rows(gray: np.ndarray) -> np.ndarray:
    import cv2
    return cv2.GaussianBlur(gray.astype(np.float32), (5, 1), 0)


def _near_run_idx(near: np.ndarray, max_gap: int = 1):
    """(first, last) step index of a single contiguous near-run (allowing gaps of max_gap steps), or None if
    absent, ambiguous, or touching either end of the sweep."""
    idx = np.flatnonzero(near)
    if idx.size == 0:
        return None
    if np.any(np.diff(idx) > max_gap + 1):
        return None
    a, b = int(idx[0]), int(idx[-1])
    if a == 0 or b == len(near) - 1:
        return None
    return a, b


def _near_runs(pans: np.ndarray, near: np.ndarray, max_gap: int = 1):
    """Single contiguous near-run (allowing gaps of max_gap steps). Returns (enter_pan, exit_pan)
    as half-step boundaries, or None if absent, ambiguous, or touching either end of the sweep."""
    ab = _near_run_idx(near, max_gap)
    if ab is None:
        return None
    a, b = ab
    return 0.5 * (pans[a - 1] + pans[a]), 0.5 * (pans[b] + pans[b + 1])


def _use_run_frame_size(run: Path, meta: dict) -> None:
    """Point CAM_W/CAM_H at the size of the run's frames: 640x480 runs predate the 640x400 default."""
    global CAM_W, CAM_H
    import cv2

    for s_ in meta["steps"]:
        if s_.get("frame"):
            img = cv2.imread(str(run / s_["frame"]), cv2.IMREAD_GRAYSCALE)
            if img is not None:
                CAM_H, CAM_W = img.shape[:2]
                return


def analyze(args) -> None:
    import cv2

    run = Path(args.run_dir)
    meta = json.loads((run / "capture.json").read_text())
    _use_run_frame_size(run, meta)
    steps = meta["steps"]
    fx, cx = float(meta["fx"]), float(meta["cx"])
    D = float(meta["post_dist_cm"])
    W = float(meta["post_width_cm"])
    pans = np.array([s["pan"] for s in steps])
    order = np.argsort(pans)
    pans = pans[order]
    steps = [steps[i] for i in order]

    med = np.array([
        _zone_medians(np.array(s["dist_mm"], float), np.array(s["status"], int)) if s["dist_mm"]
        else np.full(64, np.nan)
        for s in steps
    ]) / 10.0  # (n_steps, 64) cm

    tol = args.near_tol_cm
    near = np.abs(med - D) <= tol  # NaN compares False

    # Camera: post centre per frame, per ToF-row band.
    fy, cy = float(meta["fy"]), float(meta["cy"])
    band_ys = _band_ys(fy, cy, float(meta["zone_fov_deg"]))
    width_px = fx * W / D
    cam_x = np.full((len(steps), 8), np.nan)
    cam_edges: list = []
    for i, s_ in enumerate(steps):
        gray = _read_gray(run / s_["frame"])
        cam_x[i], e = _post_center_bands(gray, width_px, band_ys, args.min_grad)
        cam_edges.append(e)
    print(f"camera: expected post width {width_px:.0f}px")

    # Per band: robust fit of the post's camera ANGLE vs pan. Angle (not pixels) is ~linear in pan,
    # so a quadratic extrapolates safely a few degrees past the frames where the post is too close
    # to the image edge to detect -- which is exactly where the outer ToF columns cross it.
    cam_ang = np.degrees(np.arctan((cam_x - cx) / fx))
    ok = np.isfinite(cam_x)
    # Global RANSAC line (all bands pooled) first: false matches (the tag's own border in the tag's
    # rows, other light/dark/light structure once the post leaves the frame) are too common for a
    # least-squares start to survive. Per-band fits then only ever see consensus inliers.
    P = np.repeat(pans[:, None], 8, axis=1)[ok]
    Aa = cam_ang[ok]
    if len(P) < 2 or float(np.ptp(P)) < 5:
        raise SystemExit(f"camera found the post in {int(ok.any(axis=1).sum())} of {len(steps)} frames; the fit needs "
                         f"it across >= 5 deg of pan. Is the post lit and in view? Look at {run}/frames.")
    rng = np.random.default_rng(0)
    best_in, best_line = -1, (0.0, 0.0)
    for _ in range(2000):
        i, j = rng.choice(len(P), 2, replace=False)
        if abs(P[i] - P[j]) < 5:
            continue
        b_ = (Aa[j] - Aa[i]) / (P[j] - P[i])
        a_ = Aa[i] - b_ * P[i]
        n_in = int((np.abs(Aa - (a_ + b_ * P)) < args.ransac_tol_deg).sum())
        if n_in > best_in:
            best_in, best_line = n_in, (a_, b_)
    a_, b_ = best_line
    ok = ok & (np.abs(cam_ang - (a_ + b_ * pans[:, None])) < args.ransac_tol_deg)
    print(f"camera: RANSAC consensus {best_in}/{len(P)} band detections, {b_:+.3f} cam-deg/servo-deg")
    coefs: list = [None] * 8
    fit_rng: list = [None] * 8
    for r in range(8):
        okr = ok[:, r].copy()
        for _ in range(3):
            if okr.sum() < 6:
                break
            cf = np.polyfit(pans[okr], cam_ang[okr, r], 2)
            resid = cam_ang[:, r] - np.polyval(cf, pans)
            sd = max(0.03, 1.4826 * np.median(np.abs(resid[okr])))
            okr = okr & (np.abs(resid) < 3 * sd)
        ok[:, r] = okr
        if okr.sum() < 6:
            print(f"  band r{r} (y={band_ys[r]}): too few detections ({okr.sum()})")
            continue
        coefs[r] = np.polyfit(pans[okr], cam_ang[okr, r], 2)
        fit_rng[r] = (pans[okr].min() - args.max_extrap_deg, pans[okr].max() + args.max_extrap_deg)
        px_res = cam_x[okr, r] - (cx + fx * np.tan(np.radians(np.polyval(coefs[r], pans[okr]))))
        slope = float(np.polyval(np.polyder(coefs[r]), np.median(pans)))
        print(f"  band r{r} (y={band_ys[r]:3d}): {okr.sum():3d} frames  "
              f"pan {pans[okr].min():.1f}-{pans[okr].max():.1f}  "
              f"rms {np.sqrt(np.mean(px_res ** 2)):.2f}px  {slope:+.3f} cam-deg/servo-deg")

    def ang_at(r: int, p: float) -> float:
        return float(np.polyval(coefs[r], p))

    def px_at(r: int, p: float) -> float:
        return cx + fx * math.tan(math.radians(ang_at(r, p)))

    def measured_ang(r: int, fi: float):
        """The post's camera angle in band r at fractional step index fi, interpolated between the frames that
        detected it; None outside them. Servo-free: the head's pose is whatever the frames saw."""
        idx = np.flatnonzero(ok[:, r])
        if idx.size < 2 or not (idx[0] <= fi <= idx[-1]):
            return None
        return float(np.interp(fi, idx, cam_ang[idx, r]))

    # ToF: per-zone near run -> the post's camera angle at its entry and exit -> zone centre. The mean of the two
    # measured angles is where the post sat centred on the zone, whatever the servo did between steps (a pan
    # servo's steps are uneven). Where the camera lost the post at an edge, the fitted curve at the run's mid
    # pan stands in.
    rows = []
    n_measured = 0
    zone_x = np.full((8, 8), np.nan)
    zone_w = np.full((8, 8), np.nan)
    always = near.mean(axis=0) > 0.7
    for z in range(64):
        r, c = divmod(z, 8)
        if always[z]:
            continue
        run_ = _near_runs(pans, near[:, z])
        run_idx = _near_run_idx(near[:, z])
        if run_ is None or run_idx is None:
            continue
        a_i, b_i = run_idx
        enter, leave = measured_ang(r, a_i - 0.5), measured_ang(r, b_i + 0.5)
        if enter is not None and leave is not None:
            ang = 0.5 * (enter + leave)
            n_measured += 1
        else:
            p_mid = float(0.5 * (run_[0] + run_[1]))
            if coefs[r] is None or not (fit_rng[r][0] <= p_mid <= fit_rng[r][1]):
                continue
            ang = ang_at(r, p_mid)
        zone_x[r, c] = cx + fx * math.tan(math.radians(ang))
        zone_w[r, c] = run_[1] - run_[0]
        rows.append((r, c, ang))

    print("\nzone centre x (px) at this range -- row 7 (top) first, col 0 (physically right) first; '.' = no data")
    print("        " + "".join(f"  c{c}  " for c in range(8)))
    for r in range(7, -1, -1):
        cells = "".join(f"{zone_x[r, c]:6.0f} " if np.isfinite(zone_x[r, c]) else "     . " for c in range(8))
        tag = "  (floor/always-near)" if always[r * 8:(r + 1) * 8].all() else ""
        print(f"  row {r}: {cells}{tag}")
    print("\nnear-run width (servo deg) per zone:")
    for r in range(7, -1, -1):
        print(f"  row {r}: " + "".join(
            f"{zone_w[r, c]:6.1f} " if np.isfinite(zone_w[r, c]) else "     . " for c in range(8)))

    if len(rows) < 6:
        print("\nToo few zones with a clean post crossing to fit. Check near-tol / post distance.")
        return

    # Fit angle model: ang = yaw + k*(3.5-col) + rho*(row-3.5).
    A, y = [], []
    for r, c, ang in rows:
        A.append([1.0, 3.5 - c, r - 3.5])
        y.append(ang)
    A, y = np.array(A), np.array(y)
    sol, *_ = np.linalg.lstsq(A, y, rcond=None)
    yaw, k, rho = (float(v) for v in sol)
    res = y - A @ sol
    roll = math.degrees(math.asin(max(-1.0, min(1.0, -rho / k)))) if k else float("nan")
    print(f"\nfit over {len(rows)} zones, {n_measured} from measured entry/exit angles "
          f"(angles in camera frame, + = image right):")
    print(f"  ToF boresight yaw offset : {yaw:+.2f} deg  ({fx * math.tan(math.radians(yaw)):+.1f} px at image centre)")
    print(f"  zone pitch               : {k:.3f} deg   (config VL53L5CX_ZONE_FOV_DEG = {meta['zone_fov_deg']})")
    print(f"  roll (ToF vs camera)     : {roll:+.2f} deg")
    print(f"  residual rms             : {np.sqrt(np.mean(res ** 2)):.2f} deg")

    # Compare to what the overlay draws today (linear HFOV mapping, boresight at image centre).
    px_per_deg = CAM_W / float(meta["hfov_deg"])
    print("\ncolumn centre x: measured (row-avg) vs current overlay")
    for c in range(8):
        m = np.nanmean(zone_x[:, c]) if np.isfinite(zone_x[:, c]).any() else float("nan")
        cur = CAM_W / 2 + (3.5 - c) * meta["zone_fov_deg"] * px_per_deg
        print(f"  c{c}: measured {m:6.1f}  overlay {cur:6.1f}  err {m - cur:+6.1f}px")

    result = {"yaw_deg": yaw, "zone_pitch_deg": k, "roll_deg": roll,
              "resid_rms_deg": float(np.sqrt(np.mean(res ** 2))), "n_zones": len(rows),
              "post_dist_cm": D,
              "zone_x": [[float(v) if np.isfinite(v) else None for v in row] for row in zone_x]}
    (run / "result.json").write_text(json.dumps(result, indent=2))

    # Annotated frames for eyeballing detection + near zones.
    ann_dir = run / "annotated"
    ann_dir.mkdir(exist_ok=True)
    for i, s in enumerate(steps):
        img = cv2.cvtColor(_read_gray(run / s["frame"]), cv2.COLOR_GRAY2BGR)
        for r in range(8):
            y = band_ys[r]
            if cam_edges[i][r] is not None:
                xl, xr = cam_edges[i][r]
                col = (0, 255, 0) if ok[i, r] else (0, 0, 255)
                cv2.line(img, (xl, y - 12), (xl, y + 12), col, 1)
                cv2.line(img, (xr, y - 12), (xr, y + 12), col, 1)
                cv2.circle(img, (int(round(cam_x[i, r])), y), 3, col, -1)
        # 8x8 near-map inset (drawn as the camera sees it: col 0 right, row 0 bottom)
        for z in range(64):
            r, c = divmod(z, 8)
            x0, y0 = 10 + (7 - c) * 10, 40 + (7 - r) * 10
            v = med[i, z]
            colr = (0, 0, 255) if near[i, z] else ((80, 80, 80) if np.isfinite(v) else (0, 0, 0))
            cv2.rectangle(img, (x0, y0), (x0 + 9, y0 + 9), colr, -1)
        cv2.putText(img, f"pan={s['pan']:.2f}", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
        cv2.imwrite(str(ann_dir / Path(s["frame"]).name), img)
    print(f"\nresult -> {run}/result.json, annotated frames -> {ann_dir}/")


def _two_means_split(values: np.ndarray) -> float:
    """1-D 2-means on finite values -> midpoint between the two cluster centres."""
    v = values[np.isfinite(values)]
    lo, hi = np.percentile(v, 10), np.percentile(v, 90)
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        a, b = v[v < mid], v[v >= mid]
        if not a.size or not b.size:
            break
        lo, hi = float(a.mean()), float(b.mean())
    return 0.5 * (lo + hi)


def _rim_y(gray: np.ndarray, x0: int, x1: int, win: int = 14) -> tuple[float, float]:
    """Image row of the horizontal target edge within columns [x0, x1): plain wall ABOVE (low
    texture), patterned target BELOW (high texture). Returns (y, step strength)."""
    blur = cv2_blur_rows(gray)[:, max(0, x0):min(CAM_W, x1)]
    tex = blur.std(axis=1)
    cs = np.concatenate([[0.0], np.cumsum(tex)])
    ys = np.arange(win, CAM_H - win)
    below = (cs[ys + win] - cs[ys]) / win
    above = (cs[ys] - cs[ys - win]) / win
    step = below - above
    j = int(np.argmax(step))
    y_tex = int(ys[j])
    # The texture step lands where the pattern starts, a few px BELOW the physical rim (the ToF sees
    # the rim). Snap up to the strongest bright-wall -> darker-rim intensity edge just above it.
    prof = blur.mean(axis=1)
    k = 3
    cand = np.arange(max(k, y_tex - 25), min(CAM_H - k, y_tex + 6))
    if cand.size:
        drop = np.array([prof[y - k:y].mean() - prof[y:y + k].mean() for y in cand])
        y_edge = float(cand[int(np.argmax(drop))])
    else:
        y_edge = float(y_tex)
    return y_edge, float(step[j])


def _step_transition(pos: np.ndarray, near: np.ndarray, min_run: int = 3):
    """Single far->near step along increasing pos (tilt DOWN = scene moves up = zone moves from the
    wall onto the target). Returns the half-step boundary, or None if not one clean step."""
    n = len(pos)
    for i in range(min_run, n - min_run + 1):
        before, after = near[max(0, i - min_run):i], near[i:i + min_run]
        if not before.any() and after.all():
            # clean: essentially no near before, essentially all near after
            if near[:i].mean() <= 0.1 and near[i:].mean() >= 0.8:
                return 0.5 * (pos[i - 1] + pos[i])
            return None
    return None


def analyze_tilt(args) -> None:
    import cv2

    run = Path(args.run_dir)
    meta = json.loads((run / "capture.json").read_text())
    _use_run_frame_size(run, meta)
    steps = sorted(meta["steps"], key=lambda s_: s_["tilt"])
    tilts = np.array([s_["tilt"] for s_ in steps])
    fy, cy = float(meta["fy"]), float(meta["cy"])
    # Vertical zone size: the coverage-bias correction below is a fraction of a zone's HEIGHT.
    # (The 2026-09-24 run used the horizontal 5.85 here: -1.68 deg; with 6.07 the same data gives
    # -1.59 -- inside the +-0.6 deg uncertainty, config keeps -1.7.)
    Z = float(C.VL53L5CX_ZONE_FOV_V_DEG)

    med = np.array([
        _zone_medians(np.array(s_["dist_mm"], float), np.array(s_["status"], int)) if s_["dist_mm"]
        else np.full(64, np.nan)
        for s_ in steps
    ]) / 10.0
    split = args.split_cm if args.split_cm else _two_means_split(med.ravel())
    near = med < split  # NaN -> False
    print(f"ToF: target/background split at {split:.1f} cm")

    # Camera: rim row per ToF column band (column x from the pan calibration now in the overlay).
    from mapping.camera_overlay import _zone_pixel_rect
    col_x = [0.5 * (_zone_pixel_rect(3, c)[0] + _zone_pixel_rect(3, c)[2]) for c in range(8)]
    rim = np.full((len(steps), 8), np.nan)
    strength = np.zeros((len(steps), 8))
    for i, s_ in enumerate(steps):
        gray = _read_gray(run / s_["frame"])
        for c in range(8):
            rim[i, c], strength[i, c] = _rim_y(gray, int(col_x[c]) - 30, int(col_x[c]) + 30)
    rim_ang = np.degrees(np.arctan((cy - rim) / fy))  # + = above optical axis
    ok = np.isfinite(rim) & (strength >= args.min_texture_step) & (rim > 20) & (rim < CAM_H - 20)
    # pooled RANSAC line, then per-band quadratic on inliers (same scheme as the pan analysis)
    P = np.repeat(tilts[:, None], 8, axis=1)[ok]
    Aa = rim_ang[ok]
    rng = np.random.default_rng(0)
    best_in, best_line = -1, (0.0, 0.0)
    for _ in range(2000):
        i, j = rng.choice(len(P), 2, replace=False)
        if abs(P[i] - P[j]) < 5:
            continue
        b_ = (Aa[j] - Aa[i]) / (P[j] - P[i])
        a_ = Aa[i] - b_ * P[i]
        n_in = int((np.abs(Aa - (a_ + b_ * P)) < args.ransac_tol_deg).sum())
        if n_in > best_in:
            best_in, best_line = n_in, (a_, b_)
    a_, b_ = best_line
    ok = ok & (np.abs(rim_ang - (a_ + b_ * tilts[:, None])) < args.ransac_tol_deg)
    print(f"camera: RANSAC consensus {best_in}/{len(P)} band detections, {b_:+.3f} cam-deg/servo-deg")
    coefs: list = [None] * 8
    rngs: list = [None] * 8
    for c in range(8):
        okc = ok[:, c].copy()
        for _ in range(3):
            if okc.sum() < 6:
                break
            cf = np.polyfit(tilts[okc], rim_ang[okc, c], 2)
            resid = rim_ang[:, c] - np.polyval(cf, tilts)
            sd = max(0.03, 1.4826 * np.median(np.abs(resid[okc])))
            okc = okc & (np.abs(resid) < 3 * sd)
        ok[:, c] = okc
        if okc.sum() < 6:
            print(f"  band c{c}: too few detections ({okc.sum()})")
            continue
        coefs[c] = np.polyfit(tilts[okc], rim_ang[okc, c], 2)
        rngs[c] = (tilts[okc].min() - args.max_extrap_deg, tilts[okc].max() + args.max_extrap_deg)
        res = rim_ang[okc, c] - np.polyval(coefs[c], tilts[okc])
        print(f"  band c{c} (x={col_x[c]:3.0f}): {okc.sum():3d} frames  tilt {tilts[okc].min():.1f}-"
              f"{tilts[okc].max():.1f}  rms {np.sqrt(np.mean(res ** 2)):.3f} deg")

    # ToF: per zone, the tilt where it steps wall -> target. At that tilt the zone is only
    # ~f covered by the target (f ~= 0.10, measured from the two-edge post runs), so its
    # centre sits (0.5 - f) * Z ABOVE the rim.
    f = args.cover_frac
    zone_v = np.full((8, 8), np.nan)
    rows = []
    for z in range(64):
        r, c = divmod(z, 8)
        t = _step_transition(tilts, near[:, z])
        if t is None or coefs[c] is None or not (rngs[c][0] <= t <= rngs[c][1]):
            continue
        rim_at = float(np.polyval(coefs[c], t))
        zone_v[r, c] = rim_at + (0.5 - f) * Z
        rows.append((r, c, rim_at))
    print("\nzone centre elevation in camera (deg, + = up), f-corrected -- row 7 first, col 0 first")
    for r in range(7, -1, -1):
        print(f"  row {r}: " + "".join(
            f"{zone_v[r, c]:6.1f} " if np.isfinite(zone_v[r, c]) else "     . " for c in range(8)))
    if len(rows) < 6:
        print("\nToo few zones with a clean wall->target step to fit.")
        return
    A = np.array([[1.0, r - 3.5, 3.5 - c] for r, c, _ in rows])
    y0 = np.array([v for _, _, v in rows])
    sol, *_ = np.linalg.lstsq(A, y0, rcond=None)
    off_raw, k, rho = (float(v) for v in sol)
    res = y0 - A @ sol
    print(f"\nfit over {len(rows)} zones:")
    print(f"  zone pitch (vertical)    : {k:.3f} deg   (config VL53L5CX_ZONE_FOV_V_DEG: {Z})")
    print(f"  ToF pitch offset         : {off_raw + (0.5 - f) * Z:+.2f} deg at f={f:.2f}  "
          f"(range {off_raw + 0.3 * Z:+.2f} .. {off_raw + 0.5 * Z:+.2f} for f=0.2..0)  + = ToF aims ABOVE camera")
    off_px = fy * math.tan(math.radians(off_raw + (0.5 - f) * Z))
    print(f"                             = {off_px:+.1f} px toward image top")
    print(f"  roll term                : {rho:+.3f} deg/col")
    print(f"  residual rms             : {np.sqrt(np.mean(res ** 2)):.2f} deg")
    (run / "result.json").write_text(json.dumps({
        "pitch_offset_deg": off_raw + (0.5 - f) * Z, "cover_frac": f, "zone_pitch_v_deg": k,
        "roll_term_deg_per_col": rho, "resid_rms_deg": float(np.sqrt(np.mean(res ** 2))),
        "n_zones": len(rows), "split_cm": split}, indent=2))

    ann = run / "annotated"
    ann.mkdir(exist_ok=True)
    for i, s_ in enumerate(steps):
        img = cv2.cvtColor(_read_gray(run / s_["frame"]), cv2.COLOR_GRAY2BGR)
        for c in range(8):
            if np.isfinite(rim[i, c]):
                col = (0, 255, 0) if ok[i, c] else (0, 0, 255)
                x = int(col_x[c])
                cv2.line(img, (x - 25, int(rim[i, c])), (x + 25, int(rim[i, c])), col, 2)
        for z in range(64):
            r, c = divmod(z, 8)
            x0, y0_ = 10 + (7 - c) * 10, 40 + (7 - r) * 10
            colr = (0, 0, 255) if near[i, z] else ((80, 80, 80) if np.isfinite(med[i, z]) else (0, 0, 0))
            cv2.rectangle(img, (x0, y0_), (x0 + 9, y0_ + 9), colr, -1)
        cv2.putText(img, f"tilt={s_['tilt']:.2f}", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)
        cv2.imwrite(str(ann / Path(s_["frame"]).name), img)
    print(f"\nresult -> {run}/result.json, annotated -> {ann}/")


def _zone_dirs(kind: str = "angle") -> np.ndarray:
    """(64, 3) unit rays in the ToF's OWN frame (x forward, y left, z up) from the measured zone
    pitches. col 0 = right, row 0 = bottom (hardware-confirmed 2026-05-14). "angle" = evenly spaced
    in angle, the model mapping/sweep.py uses; "tan" = a flat-grid layout. The two fit a real wall
    equally well (compare-zone-grids: 0.471 vs 0.477 cm on 2026-09-24)."""
    zh, zv = float(C.VL53L5CX_ZONE_FOV_H_DEG), float(C.VL53L5CX_ZONE_FOV_V_DEG)
    d = np.zeros((64, 3))
    for z in range(64):
        r, c = divmod(z, 8)
        a, b = math.radians((c - 3.5) * zh), math.radians((r - 3.5) * zv)
        if kind == "tan":
            v = np.array([1.0, math.tan(a), math.tan(b)])
        else:
            v = np.array([math.cos(b) * math.cos(a), math.cos(b) * math.sin(a), math.sin(b)])
        d[z] = v / np.linalg.norm(v)
    return d


def _robust_plane(P: np.ndarray, tol_cm: float = 2.5, iters: int = 300):
    """RANSAC + SVD refine. Returns (unit normal pointing AWAY from the sensor, perpendicular distance
    sensor->plane, inlier mask, rms) or None."""
    if len(P) < 8:
        return None
    rng = np.random.default_rng(1)
    best = None
    for _ in range(iters):
        idx = rng.choice(len(P), 3, replace=False)
        n = np.cross(P[idx[1]] - P[idx[0]], P[idx[2]] - P[idx[0]])
        if np.linalg.norm(n) < 1e-6:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs((P - P[idx[0]]) @ n) < tol_cm
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < 8:
        return None
    for _ in range(3):
        Q = P[best]
        c0 = Q.mean(axis=0)
        n = np.linalg.svd(Q - c0)[2][-1]
        best = np.abs((P - c0) @ n) < tol_cm
    Q = P[best]
    c0 = Q.mean(axis=0)
    n = np.linalg.svd(Q - c0)[2][-1]
    if n @ c0 < 0:
        n = -n
    res = (Q - c0) @ n
    return n, float(n @ c0), best, float(np.sqrt(np.mean(res ** 2)))


def analyze_wall(args) -> dict:
    """Pan and tilt sweeps facing a flat vertical wall: per pose, fit the wall plane from the 64
    zones -> the ToF's yaw/elevation relative to the wall normal and its perpendicular distance.
    Across the sweep: servo gain + true zero for each axis, and the sensor's lever arm about the
    pan axis. ToF-only (no camera, no fx)."""
    run = Path(args.run_dir)
    result = {}
    for radial in (bool(args.radial), not bool(args.radial)):  # chosen model in full, then the other
        r = _wall_one(run, radial, args, verbose=(radial == bool(args.radial)))
        if r:
            result = r
    if result:
        (run / "result_wall.json").write_text(json.dumps(result, indent=2))
        print(f"\nresult -> {run}/result_wall.json")
    return result


def _wall_one(run: Path, radial: bool, args, verbose: bool) -> dict:
    dirs = _zone_dirs()
    tag = "radial" if radial else "perpendicular(z-depth)"
    out = {}
    for axis in ("pan", "tilt"):
        cap = run / axis / "capture.json"
        if not cap.exists():
            continue
        meta = json.loads(cap.read_text())
        steps = sorted(meta["steps"], key=lambda s_: s_[axis])
        pos, yaw, elev, dist, rms, nin = [], [], [], [], [], []
        floor_h = []
        for s_ in steps:
            if not s_["dist_mm"]:
                continue
            m = _zone_medians(np.array(s_["dist_mm"], float), np.array(s_["status"], int)) / 10.0
            ok = np.isfinite(m)
            if radial:
                P = dirs[ok] * m[ok, None]
            else:
                P = dirs[ok] * (m[ok] / dirs[ok, 0])[:, None]  # reported value = forward depth
            fit = _robust_plane(P)
            if fit is None:
                continue
            n, d, inl, e = fit
            if n[0] < 0.5:  # plane isn't in front of us (floor/ceiling won) -> skip this pose
                continue
            pos.append(s_[axis])
            yaw.append(-math.degrees(math.atan2(n[1], n[0])))              # + = sensor aims LEFT of wall normal
            elev.append(-math.degrees(math.atan2(n[2], math.hypot(n[0], n[1]))))  # + = sensor aims UP
            dist.append(d)
            rms.append(e)
            nin.append(int(inl.sum()))
            rest = P[~inl]
            fl = _robust_plane(rest, tol_cm=2.0) if len(rest) >= 10 else None
            floor_h.append(fl[1] if fl is not None and abs(fl[0][2]) > 0.9 else float("nan"))
        pos, yaw, elev, dist = map(np.array, (pos, yaw, elev, dist))
        out[axis] = (pos, yaw, elev, dist, np.array(rms), np.array(nin), np.array(floor_h))

    if not verbose:
        allrms = np.concatenate([o[4] for o in out.values()]) if out else np.array([np.nan])
        print(f"\n[{tag} range model, for comparison] median plane rms {np.nanmedian(allrms):.2f} cm "
              f"(lower = right model)")
        return {}
    allrms = np.concatenate([o[4] for o in out.values()]) if out else np.array([np.nan])
    print(f"[{tag} range model] median plane rms {np.nanmedian(allrms):.2f} cm")
    result: dict = {"range_model": tag, "median_plane_rms_cm": float(np.nanmedian(allrms))}

    if "pan" in out:
        pos, yaw, elev, dist, rms, nin, _ = out["pan"]
        b, a = np.polyfit(pos, yaw, 1)
        q = np.polyfit(pos, yaw, 2)
        lin_res = yaw - (a + b * pos)
        zero = -a / b
        print(f"\nPAN sweep ({len(pos)} poses, tilt fixed):")
        print(f"  yaw = {b:+.4f} * (pan - {zero:.2f})   -> gain {abs(b):.4f} deg/servo-deg, "
              f"straight-at-wall at pan {zero:.2f}  (config VL53L5CX_PAN_ZERO_DEG {C.VL53L5CX_PAN_ZERO_DEG})")
        print(f"  linear-fit residual rms {np.sqrt(np.mean(lin_res ** 2)):.2f} deg "
              f"(quadratic term {q[0]:+.5f} deg/deg^2)")
        print(f"  elevation during pan: mean {np.mean(elev):+.2f} deg, spread {np.ptp(elev):.2f} "
              f"(a sinusoid here = pan axis not vertical / sensor roll)")
        # lever arm: perpendicular distance = Dp - (L cos(phi) - e sin(phi)), phi = yaw
        ph = np.radians(yaw)
        A = np.column_stack([np.ones_like(ph), -np.cos(ph), np.sin(ph)])
        (Dp, L, e), *_ = np.linalg.lstsq(A, dist, rcond=None)
        res = dist - A @ np.array([Dp, L, e])
        print(f"  pivot->wall {Dp:.2f} cm; sensor {L:+.2f} cm AHEAD of pan axis, {e:+.2f} cm LEFT of it "
              f"(fit rms {np.sqrt(np.mean(res ** 2)):.2f} cm)")
        print(f"  => sensor->wall at straight-ahead {Dp - L:.2f} cm; plane rms median {np.median(rms):.2f} cm, "
              f"inliers median {int(np.median(nin))}/64")
        result.update({"pan_gain": float(abs(b)), "pan_zero_deg": float(zero),
                       "pan_fit_rms_deg": float(np.sqrt(np.mean(lin_res ** 2))),
                       "pan_lever_cm": float(L), "pan_lever_left_cm": float(e),
                       "sensor_to_wall_cm": float(Dp - L)})
        print("  pose table (pan, yaw, elev, dist, rms):")
        for i in range(0, len(pos), max(1, len(pos) // 12)):
            print(f"    {pos[i]:6.1f} {yaw[i]:+7.2f} {elev[i]:+6.2f} {dist[i]:6.2f} {rms[i]:5.2f}")
    if "tilt" in out:
        pos, yaw, elev, dist, rms, nin, floor_h = out["tilt"]
        b, a = np.polyfit(pos, elev, 1)
        lin_res = elev - (a + b * pos)
        print(f"\nTILT sweep ({len(pos)} poses, pan fixed):")
        print(f"  elevation = {a:+.2f} {b:+.4f}*tilt  -> gain {abs(b):.4f} deg/servo-deg, level at tilt {-a / b:.2f}, "
              f"at tilt {C.VL53L5CX_TILT_DEG:.0f}: {a + b * C.VL53L5CX_TILT_DEG:+.2f} deg "
              f"(code assumes {C.VL53L5CX_TILT_SENSOR_DEG:+.1f})")
        print(f"  linear-fit residual rms {np.sqrt(np.mean(lin_res ** 2)):.2f} deg; yaw during tilt mean "
              f"{np.mean(yaw):+.2f} spread {np.ptp(yaw):.2f}")
        ep = np.radians(elev)
        # perpendicular distance = Dt - (Lt cos(eps) - Ht sin(eps)): Lt forward, Ht up from tilt axis
        A = np.column_stack([np.ones_like(ep), -np.cos(ep), np.sin(ep)])
        (Dt, Lt, Ht), *_ = np.linalg.lstsq(A, dist, rcond=None)
        res = dist - A @ np.array([Dt, Lt, Ht])
        print(f"  tilt-axis->wall {Dt:.2f} cm; sensor {Lt:+.2f} cm ahead of / {Ht:+.2f} cm above tilt axis "
              f"(fit rms {np.sqrt(np.mean(res ** 2)):.2f} cm)")
        result.update({"tilt_gain": float(abs(b)), "tilt_level_deg": float(-a / b),
                       "tilt_elev_intercept": float(a), "tilt_elev_slope": float(b),
                       "tilt_lever_cm": float(Lt), "tilt_lever_up_cm": float(Ht),
                       "tilt_points": [[float(t_), float(e_)] for t_, e_ in zip(pos, elev)]})
        fh = floor_h[np.isfinite(floor_h)]
        if fh.size:
            print(f"  floor seen in {fh.size} poses: sensor height {np.median(fh):.2f} cm (spread {np.ptp(fh):.2f}); "
                  f"config VL53L5CX_HEIGHT_CM {C.VL53L5CX_HEIGHT_CM}")
        print("  pose table (tilt, elev, yaw, dist, rms, floor_h):")
        for i in range(0, len(pos), max(1, len(pos) // 12)):
            print(f"    {pos[i]:6.1f} {elev[i]:+7.2f} {yaw[i]:+6.2f} {dist[i]:6.2f} {rms[i]:5.2f} {floor_h[i]:6.2f}")
    return result


def analyze_floor(args) -> None:
    """Tilt sweep looking DOWN: per pose, fit the floor plane (the plane with the most vertical normal
    among the two largest planes, so a wall ahead is ignored) -> sensor elevation relative to the floor
    the robot stands on, and sensor height above it. Depth (not radial) range model."""
    run = Path(args.run_dir)
    dirs = _zone_dirs()
    meta = json.loads((run / "capture.json").read_text())
    steps = sorted(meta["steps"], key=lambda s_: s_["tilt"])
    rows = []
    for s_ in steps:
        if not s_["dist_mm"]:
            continue
        m = _zone_medians(np.array(s_["dist_mm"], float), np.array(s_["status"], int)) / 10.0
        ok = np.isfinite(m) & (m > 15.0)  # drop self-view (chassis) returns
        P = dirs[ok] * (m[ok] / dirs[ok, 0])[:, None]
        cands = []
        f1 = _robust_plane(P, tol_cm=2.0)
        if f1 is not None:
            cands.append(f1)
            rest = P[~f1[2]]
            f2 = _robust_plane(rest, tol_cm=2.0) if len(rest) >= 10 else None
            if f2 is not None:
                cands.append(f2)
        # floor normal (pointing away = down) has a large component along the sensor's own "down"
        # (-z) direction for any sane elevation; a wall's normal points along +x.
        cands = [c_ for c_ in cands if c_[0][2] < -0.5 and c_[2].sum() >= args.min_inliers]
        if not cands:
            continue
        n, d, inl, e = max(cands, key=lambda c_: -c_[0][2])
        elev = -math.degrees(math.asin(max(-1.0, min(1.0, n[0]))))
        roll = math.degrees(math.atan2(n[1], -n[2]))
        rows.append((s_["tilt"], elev, d, roll, e, int(inl.sum())))
    if len(rows) < 3:
        print("floor visible in too few poses")
        return
    t, el, h, ro, e, ni = map(np.array, zip(*rows))
    b, a = np.polyfit(t, el, 1)
    res = el - (a + b * t)
    print(f"FLOOR tilt sweep ({len(t)} poses with floor):")
    print(f"  elevation vs floor = {a:+.2f} {b:+.4f}*tilt -> gain {abs(b):.4f}, at tilt {C.VL53L5CX_TILT_DEG:.0f}: "
          f"{a + b * C.VL53L5CX_TILT_DEG:+.2f} deg (extrapolated if outside sweep), "
          f"residual rms {np.sqrt(np.mean(res ** 2)):.2f}")
    print(f"  sensor height above floor: median {np.median(h):.2f} cm, spread {np.ptp(h):.2f} "
          f"(config VL53L5CX_HEIGHT_CM {C.VL53L5CX_HEIGHT_CM})")
    print(f"  sensor roll vs floor: median {np.median(ro):+.2f} deg")
    (run / "result_floor.json").write_text(json.dumps({
        "elev_intercept": float(a), "elev_slope": float(b), "height_cm_median": float(np.median(h)),
        "roll_deg_median": float(np.median(ro)),
        "points": [[float(r_[0]), float(r_[1]), float(r_[2])] for r_ in rows]}, indent=2))
    print("  pose table (tilt, elev, height, roll, rms, inliers):")
    for row in rows:
        print("    " + "  ".join(f"{v:7.2f}" for v in row[:5]) + f"  {row[5]:3d}")
    steep = np.array([(r_[0], r_[1]) for r_ in rows if r_[0] >= args.steep_min_tilt])
    if len(steep) >= 3:
        # Only steep poses: at shallow ones the floor is seen at a grazing angle and reads tilted
        # toward the robot (a zone reports its nearest ~10%) -- see check-wall-floor.
        sb, sa = np.polyfit(steep[:, 0], steep[:, 1], 1)
        print(f"  steep end of VL53L5CX_TILT_ELEVATION_TABLE (fit over tilt >= {args.steep_min_tilt:.0f}, "
              f"{len(steep)} poses): (124.0, {sa + sb * 124:.1f}), (140.0, {sa + sb * 140:.1f})")


# ── validation checks ─────────────────────────────────────────────────────────

def _old_model_xyz(row: int, col: int, range_mm: float, pan_deg: float, servo_tilt_deg: float):
    """The projection mapping/sweep.py used BEFORE 2026-09-24, kept only for side-by-side checks:
    pan 90 = straight ahead at 1:1, tilt 100 = -10 deg at 1:1, 5.625 deg zones, range along the ray,
    sensor 10.8 cm ahead of centre at 38.74 cm, turning about its own centre."""
    b = pan_deg - 90.0
    zh = -1.0 * (3.5 - col) * 5.625
    v = -10.0 - (servo_tilt_deg - 100.0) + (row - 3.5) * 5.625
    r = range_mm / 10.0
    rh = r * math.cos(math.radians(v))
    h = math.radians(b + zh)
    return rh * math.cos(h) + 10.8, rh * math.sin(h), 38.74 + r * math.sin(math.radians(v))


def _project_capture(run: Path, model: str, z_band=(5.0, 60.0)) -> np.ndarray:
    """All valid zones of a PAN capture projected to robot-frame (x, y, z) through the current model
    (mapping/sweep.py) or the pre-2026-09-24 one. Keeps points whose height is inside z_band."""
    from mapping.sweep import sensor_elevation_deg, zone_to_robot_xyz

    meta = json.loads((run / "capture.json").read_text())
    tilt = float(meta.get("tilt") or C.VL53L5CX_TILT_DEG)
    elev = sensor_elevation_deg(tilt)
    pts = []
    for s_ in meta["steps"]:
        if not s_["dist_mm"]:
            continue
        m = _zone_medians(np.array(s_["dist_mm"], float), np.array(s_["status"], int))
        for z in range(64):
            if not np.isfinite(m[z]):
                continue
            r, c = divmod(z, 8)
            if model == "old":
                xyz = _old_model_xyz(r, c, float(m[z]), float(s_["pan"]), tilt)
            else:
                xyz = zone_to_robot_xyz(r, c, float(m[z]), float(s_["pan"]), tilt_sensor_deg=elev)
            if xyz is not None and z_band[0] <= xyz[2] <= z_band[1]:
                pts.append(xyz)
    return np.array(pts).reshape(-1, 3)


def _units(args) -> float:
    return 2.54 if args.units == "in" else 1.0


def _run_dir(path: str, sub: str = "") -> Path:
    run = Path(path)
    if sub and not (run / "capture.json").exists() and (run / sub / "capture.json").exists():
        run = run / sub
    return run


def check_box(args) -> dict:
    """A box at a tape-measured spot, seen by a pan sweep at the mapping tilt (capture-check):
    where does the model put its front face and side edges? Distances are measured the way the
    operator measures them: forward from the camera LENS (default) along the robot's centerline, and
    sideways from the centerline. 2026-09-24 reference: face +0.3 cm, near edge +0.1 cm."""
    u = _units(args)
    sgn = 1.0 if args.side == "left" else -1.0
    face_x = args.face * u + (C.CAMERA_FORWARD_OFFSET_CM if not args.from_centre else 0.0)
    y_near, y_far = sgn * args.near_edge * u, sgn * (args.near_edge + args.width) * u
    y_lo, y_hi = min(y_near, y_far), max(y_near, y_far)
    print(f"tape, robot frame: front face x={face_x:.1f} cm, box y {y_lo:.1f}..{y_hi:.1f} cm "
          f"(centre {0.5 * (y_lo + y_hi):.1f}; +y = left)")
    run = _run_dir(args.run_dir)
    out = {}
    for model in (["new", "old"] if args.compare_old else ["new"]):
        a = _project_capture(run, model)
        win = a[(a[:, 0] > face_x - 30) & (a[:, 0] < face_x + 50) & (a[:, 1] > y_lo - 25) & (a[:, 1] < y_hi + 25)]
        mid = win[(win[:, 1] > y_lo + 0.2 * (y_hi - y_lo)) & (win[:, 1] < y_hi - 0.2 * (y_hi - y_lo))]
        if len(mid) < 5:
            print(f"{model}: too few points on the box's face ({len(mid)}) -- check the capture / numbers")
            continue
        fx_ = float(np.percentile(mid[:, 0], 20))
        face_pts = win[np.abs(win[:, 0] - fx_) < 6]
        e_lo, e_hi = float(np.percentile(face_pts[:, 1], 3)), float(np.percentile(face_pts[:, 1], 97))
        label = "current model" if model == "new" else "pre-2026-09-24 model"
        print(f"{label:>22}: face x {fx_:6.1f} ({fx_ - face_x:+5.1f})   y {e_lo:6.1f} ({e_lo - y_lo:+5.1f}) .. "
              f"{e_hi:6.1f} ({e_hi - y_hi:+5.1f})   centre {0.5 * (e_lo + e_hi):6.1f} "
              f"({0.5 * (e_lo + e_hi) - 0.5 * (y_lo + y_hi):+5.1f})")
        out[model] = {"face_err_cm": fx_ - face_x, "y_lo_err_cm": e_lo - y_lo, "y_hi_err_cm": e_hi - y_hi}
        if model == "new":
            _ascii_topdown(a, face_x, y_lo, y_hi)
    print("An edge sticking OUT by a few cm is the 8x8's ~10%-coverage bleed, not a model error; an edge "
          "that continues into a side face (the one nearer the centerline) stays sharp.")
    return out


def _ascii_topdown(a: np.ndarray, face_x: float, y_lo: float, y_hi: float, cell: float = 5.0) -> None:
    x_hi_, x_lo_ = face_x + 60, max(0.0, face_x - 40)
    yl, yh = min(y_lo, 0.0) - 20, max(y_hi, 0.0) + 20
    rows_ = int((x_hi_ - x_lo_) // cell)
    cols_ = int((yh - yl) // cell)
    grid = [[" "] * cols_ for _ in range(rows_)]
    for i in range(rows_):
        x = x_hi_ - (i + 0.5) * cell
        for j in range(cols_):
            y = yh - (j + 0.5) * cell
            if face_x <= x <= face_x + cell and y_lo <= y <= y_hi:
                grid[i][j] = "."
    for x, y, _ in a:
        i, j = int((x_hi_ - x) // cell), int((yh - y) // cell)
        if 0 <= i < rows_ and 0 <= j < cols_:
            grid[i][j] = "#"
    print(f"  top-down, {cell:.0f} cm cells: x {x_hi_:.0f} -> {x_lo_:.0f} downward, y +{yh:.0f} (left) -> "
          f"{yl:.0f} (right); '.' = taped front face, '#' = hits")
    for i, row in enumerate(grid):
        print(f"  {x_hi_ - i * cell:6.0f} |" + "".join(row) + "|")


def check_wall(args) -> dict:
    """A flat wall, seen by a pan sweep (capture-check, or capture-wall's pan pass): re-project every
    zone and fit a line. A correct model gives one straight wall at the tape distance across the whole
    sweep. 2026-09-24 reference: 1.29 cm rms, +0.20 deg, 83.7 vs 83.8 cm tape (old model: 4.48 cm rms,
    -4.05 deg)."""
    u = _units(args)
    run = _run_dir(args.run_dir, "pan")
    expect = None
    if args.wall is not None:
        expect = args.wall * u + (C.CAMERA_FORWARD_OFFSET_CM if not args.from_centre else 0.0)
    out = {}
    for model in (["new", "old"] if args.compare_old else ["new"]):
        a = _project_capture(run, model, z_band=(5.0, 200.0))
        a = a[np.abs(a[:, 1]) < 120]
        ok = np.ones(len(a), bool)
        for _ in range(4):
            k, x0 = np.polyfit(a[ok, 1], a[ok, 0], 1)
            res = a[:, 0] - (x0 + k * a[:, 1])
            sd = max(0.5, 1.4826 * float(np.median(np.abs(res[ok]))))
            ok = np.abs(res) < 4 * sd
        rms = float(np.sqrt(np.mean(res ** 2)))
        label = "current model" if model == "new" else "pre-2026-09-24 model"
        msg = (f"{label:>22}: wall at x={x0:6.1f} cm, rotation {math.degrees(math.atan(k)):+.2f} deg, "
               f"scatter rms {rms:5.2f} cm (95% {np.percentile(np.abs(res), 95):5.2f}), {len(a)} points")
        if expect is not None:
            msg += f"   tape {expect:.1f} ({x0 - expect:+.1f})"
        print(msg)
        out[model] = {"wall_x_cm": float(x0), "rotation_deg": math.degrees(math.atan(k)), "rms_cm": rms}
    return out


def check_wall_floor(args) -> None:
    """In tilt poses that see BOTH the wall and the floor, the angle between the two fitted planes.
    It should be 90; it comes out 86-87 because a surface seen at a grazing angle (the floor) reads
    tilted toward the robot (a zone reports its nearest ~10%). Why walls, not the floor, are the angle
    reference -- and a quick health check of the zone model on a new robot/sensor."""
    dirs = _zone_dirs()
    for sub in args.run_dirs:
        meta = json.loads((Path(sub) / "capture.json").read_text())
        for s_ in sorted(meta["steps"], key=lambda q: q.get("tilt", 0.0)):
            if not s_["dist_mm"]:
                continue
            m = _zone_medians(np.array(s_["dist_mm"], float), np.array(s_["status"], int)) / 10.0
            ok = np.isfinite(m) & (m > 15)
            P = dirs[ok] * (m[ok] / dirs[ok, 0])[:, None]
            f1 = _robust_plane(P, tol_cm=2.0)
            if f1 is None:
                continue
            rest = P[~f1[2]]
            f2 = _robust_plane(rest, tol_cm=2.0) if len(rest) >= 8 else None
            if f2 is None or min(f1[2].sum(), f2[2].sum()) < args.min_inliers:
                continue
            ang = math.degrees(math.acos(min(1.0, abs(float(f1[0] @ f2[0])))))
            print(f"  {sub}: tilt {s_.get('tilt', float('nan')):6.1f}  planes {int(f1[2].sum()):2d}+"
                  f"{int(f2[2].sum()):2d} zones  angle {ang:6.2f} deg")


def compare_zone_grids(args) -> None:
    """Wall plane-fit rms with zones evenly spaced in angle vs on a flat (tan) grid, depth model.
    Equal on 2026-09-24 (0.471 vs 0.477 cm) -- mapping/sweep.py uses the angle layout."""
    run = Path(args.run_dir)
    for kind in ("angle", "tan"):
        D = _zone_dirs(kind)
        rms, nin = [], []
        for sub in ("pan", "tilt"):
            cap = run / sub / "capture.json"
            if not cap.exists():
                continue
            for s_ in json.loads(cap.read_text())["steps"]:
                if sub == "tilt" and s_["tilt"] > 104:  # keep the floor out of it
                    continue
                if not s_["dist_mm"]:
                    continue
                m = _zone_medians(np.array(s_["dist_mm"], float), np.array(s_["status"], int)) / 10.0
                ok = np.isfinite(m)
                fit = _robust_plane(D[ok] * (m[ok] / D[ok, 0])[:, None])
                if fit:
                    rms.append(fit[3])
                    nin.append(int(fit[2].sum()))
        print(f"  {kind:>5} grid: median plane rms {np.median(rms):.3f} cm, mean inliers {np.mean(nin):.1f}/64")


def grab_frame(args) -> None:
    """Save one frame of the live web stream (robot.service RUNNING) -- a quick look at a setup before
    stopping the service to capture: is the target in view, is the background far enough, and (with
    the overlay on) do the 8x8 ranges show a clean near/far step? The overlay resets to OFF on every
    service restart; toggle it at /overlay/toggle."""
    import urllib.request

    buf = b""
    with urllib.request.urlopen(args.url, timeout=args.timeout) as resp:
        while len(buf) < 4_000_000:
            chunk = resp.read(65536)
            if not chunk:
                break
            buf += chunk
            a = buf.find(b"\xff\xd8", 1000)  # skip a possibly-partial first frame
            b = buf.find(b"\xff\xd9", a) if a >= 0 else -1
            if a >= 0 and b > a:
                Path(args.out).write_bytes(buf[a:b + 2])
                print(f"saved {args.out} ({b + 2 - a} bytes)")
                return
    raise SystemExit("no complete JPEG frame read from the stream -- is robot.service running?")


# ── synthetic self-test (no hardware) ─────────────────────────────────────────

SYNTH_FX, SYNTH_CX, SYNTH_CY = 653.0, 320.0, 240.0
SYNTH_W, SYNTH_H = 640, 480  # the synthetic camera, whatever this robot captures at


def _synth_meta(steps, **extra) -> dict:
    meta = {"fx": SYNTH_FX, "fy": SYNTH_FX, "cx": SYNTH_CX, "cy": SYNTH_CY, "hfov_deg": 52.2, "vfov_deg": 40.4,
            "zone_fov_deg": 5.625, "camera_model": "synthetic", "steps": steps}
    meta.update(extra)
    return meta


def synth_post(out: Path, *, yaw=2.0, k=5.85, roll=1.0, dist_cm=61.0, width_cm=13.34, cover=0.10) -> dict:
    """A dark-taped light post on a noisy background, panned past 1 deg at a time; 8x8 zones flag it
    once `cover` of the zone overlaps it. Planted: yaw/k/roll of the 8x8 in the camera frame."""
    import cv2

    rng = np.random.default_rng(0)
    (out / "frames").mkdir(parents=True, exist_ok=True)
    half = math.degrees(math.atan(width_cm / 2 / dist_cm))
    steps = []
    for pan in np.arange(59.0, 127.01, 1.0):
        post = 3.0 - (pan - 93.0)  # camera angle of the post, + = image right
        x = SYNTH_CX + SYNTH_FX * math.tan(math.radians(post))
        wpx = SYNTH_FX * width_cm / dist_cm
        img = np.clip(rng.normal(120, 18, (SYNTH_H, SYNTH_W)), 0, 255)
        x0, x1 = int(x - wpx / 2), int(x + wpx / 2)
        tape = max(3, int(0.14 * wpx))
        img[:, max(0, x0):max(0, x1)] = 215
        img[:, max(0, x0):max(0, x0 + tape)] = 30
        img[:, max(0, x1 - tape):max(0, x1)] = 30
        img = np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
        fname = f"frames/pan_{pan:06.2f}.png"
        cv2.imwrite(str(out / fname), img)
        dist, stat = [], []
        for _ in range(3):
            d = []
            for z in range(64):
                r, c = divmod(z, 8)
                za = yaw + k * (3.5 - c) * math.cos(math.radians(roll)) - k * (r - 3.5) * math.sin(math.radians(roll))
                overlap = max(0.0, min(za + k / 2, post + half) - max(za - k / 2, post - half)) / k
                d.append(dist_cm * 10 + rng.normal(0, 6) if overlap >= cover else 2500 + rng.normal(0, 30))
            dist.append(d)
            stat.append([5] * 64)
        steps.append({"pan": float(pan), "dist_mm": dist, "status": stat, "frame": fname})
    (out / "capture.json").write_text(json.dumps(_synth_meta(steps, post_dist_cm=dist_cm, post_width_cm=width_cm)))
    return {"yaw_deg": yaw, "zone_pitch_deg": k, "roll_deg": roll}


def synth_tilt(out: Path, *, pitch=-1.7, kv=6.07, cover=0.10) -> dict:
    """A plain wall above a textured target, tilted past 1 deg at a time; a zone flags the target once
    `cover` of its height overlaps it. Planted: the 8x8's pitch offset and vertical zone size."""
    import cv2

    rng = np.random.default_rng(1)
    (out / "frames").mkdir(parents=True, exist_ok=True)
    yy, xx = np.mgrid[0:SYNTH_H, 0:SYNTH_W]
    texture = (((xx // 12) + (yy // 12)) % 2) * 220.0 + 15.0
    steps = []
    for tilt in np.arange(72.0, 128.01, 1.0):
        rim = -4.0 + (tilt - 100.0)  # camera angle of the rim, + = up; tilting down moves it up
        y_rim = SYNTH_CY - SYNTH_FX * math.tan(math.radians(rim))
        img = np.where(yy >= y_rim, texture, 200.0)
        img = np.clip(img + rng.normal(0, 2, img.shape), 0, 255).astype(np.uint8)
        fname = f"frames/tilt_{tilt:06.2f}.png"
        cv2.imwrite(str(out / fname), img)
        dist, stat = [], []
        for _ in range(3):
            d = []
            for z in range(64):
                r, c = divmod(z, 8)
                zv = pitch + kv * (r - 3.5)
                covered = min(1.0, max(0.0, (rim - (zv - kv / 2)) / kv))
                d.append(700 + rng.normal(0, 6) if covered >= cover else 1200 + rng.normal(0, 10))
            dist.append(d)
            stat.append([5] * 64)
        steps.append({"tilt": float(tilt), "dist_mm": dist, "status": stat, "frame": fname})
    (out / "capture.json").write_text(json.dumps(_synth_meta(steps)))
    return {"pitch_offset_deg": pitch, "zone_pitch_v_deg": kv}


def synth_wall(out: Path, *, wall_cm=80.0, lever=5.0, lever_left=0.5, gain=1.08, zero=94.0,
               tilt_gain=1.06, tilt_level=97.0, height=38.7) -> dict:
    """Pan and tilt sweeps facing a flat wall (and the floor) through a head with planted kinematics;
    the 8x8 reports forward DEPTH per zone, like the real one."""
    rng = np.random.default_rng(2)
    dirs = _zone_dirs()

    def rz(a):
        c, s_ = math.cos(a), math.sin(a)
        return np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])

    def ry(b):  # + b = nose up
        c, s_ = math.cos(b), math.sin(b)
        return np.array([[c, 0, -s_], [0, 1, 0], [s_, 0, c]])

    def frame(pan, tilt):
        ph, ep = math.radians(gain * (pan - zero)), math.radians(-tilt_gain * (tilt - tilt_level))
        S = np.array([lever * math.cos(ph) - lever_left * math.sin(ph),
                      lever * math.sin(ph) + lever_left * math.cos(ph), 0.0])
        R = rz(ph) @ ry(ep)
        d = []
        for z in range(64):
            w = R @ dirs[z]
            t = (wall_cm - S[0]) / w[0] if w[0] > 0 else 1e9
            if w[2] < 0:
                t = min(t, height / -w[2])
            d.append(t * dirs[z][0] * 10 + rng.normal(0, 5))
        return d

    for axis, values, fixed in (("pan", np.arange(46.0, 141.0, 2.0), tilt_level),
                                ("tilt", np.arange(64.0, 109.0, 2.0), zero)):
        steps = []
        for v in values:
            pan, tilt = (v, fixed) if axis == "pan" else (fixed, v)
            steps.append({axis: float(v), "dist_mm": [frame(pan, tilt) for _ in range(3)],
                          "status": [[5] * 64] * 3, "frame": ""})
        (out / axis).mkdir(parents=True, exist_ok=True)
        (out / axis / "capture.json").write_text(json.dumps({"steps": steps}))
    return {"pan_gain": gain, "pan_zero_deg": zero, "pan_lever_cm": lever, "pan_lever_left_cm": lever_left,
            "tilt_gain": tilt_gain, "tilt_level_deg": tilt_level}


SELFTEST_TOLERANCES = {
    "post": {"yaw_deg": 0.3, "zone_pitch_deg": 0.1, "roll_deg": 1.0},
    "tilt": {"pitch_offset_deg": 0.4, "zone_pitch_v_deg": 0.15},
    "wall": {"pan_gain": 0.01, "pan_zero_deg": 0.3, "pan_lever_cm": 1.0, "pan_lever_left_cm": 0.5,
             "tilt_gain": 0.02, "tilt_level_deg": 0.5},
}


def run_selftest(which: str, workdir: Path, verbose: bool = False) -> list[tuple[str, float, float, bool]]:
    """Generate one synthetic capture, run its real analysis on it, compare against the planted
    values. Returns [(name, planted, recovered, within_tolerance)]."""
    import contextlib
    import io
    from types import SimpleNamespace

    out = workdir / which
    sink = contextlib.nullcontext() if verbose else contextlib.redirect_stdout(io.StringIO())
    if which == "post":
        planted = synth_post(out)
        with sink:
            analyze(SimpleNamespace(run_dir=str(out), near_tol_cm=15.0, max_extrap_deg=6.0,
                                    ransac_tol_deg=1.5, min_grad=4.0))
        got = json.loads((out / "result.json").read_text())
    elif which == "tilt":
        planted = synth_tilt(out)
        with sink:
            analyze_tilt(SimpleNamespace(run_dir=str(out), split_cm=0.0, cover_frac=0.10,
                                         min_texture_step=3.0, ransac_tol_deg=1.5, max_extrap_deg=6.0))
        got = json.loads((out / "result.json").read_text())
    else:
        planted = synth_wall(out)
        with sink:
            got = analyze_wall(SimpleNamespace(run_dir=str(out), radial=0))
    tol = SELFTEST_TOLERANCES[which]
    return [(k_, float(v), float(got.get(k_, float("nan"))), abs(float(got.get(k_, float("nan"))) - v) <= tol[k_])
            for k_, v in planted.items()]


def selftest(args) -> None:
    """Every analysis against a synthetic capture with planted values -- run it after editing this
    tool, before trusting it on real data. Also runs in CI (test/test_tof_cam_edge_cal.py)."""
    import tempfile

    failed = False
    with tempfile.TemporaryDirectory() as tmp:
        for which in ("post", "tilt", "wall"):
            for name, planted, got, ok in run_selftest(which, Path(tmp), verbose=args.verbose):
                failed |= not ok
                verdict = "PASS" if ok else "FAIL"
                print(f"  {verdict}  {which:4s} {name:18s} planted {planted:+8.3f}  recovered {got:+8.3f}")
    if failed:
        raise SystemExit(1)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    cp = sub.add_parser("capture")
    cp.add_argument("--post-dist-cm", type=float, required=True, help="post front face to camera lens")
    cp.add_argument("--post-width-cm", type=float, required=True, help="post face width seen by the robot")
    cp.add_argument("--pan-center", type=float, default=C.CAM_HOME_PAN_DEG)
    cp.add_argument("--half-arc", type=float, default=34.0)
    cp.add_argument("--step", type=float, default=0.5)
    cp.add_argument("--tilt", type=float, default=80.0, help="servo tilt; 80 ~= 9 deg up (keeps floor out of mid rows)")
    cp.add_argument("--settle", type=float, default=0.4)
    cp.add_argument("--discard", type=int, default=1)
    cp.add_argument("--samples", type=int, default=3)
    cp.add_argument("--out-dir", default="maps/tofcal")
    ct = sub.add_parser("capture-tilt", help="tilt sweep over a horizontal edge (target below, open wall above)")
    ct.add_argument("--tilt-center", type=float, default=C.CAM_HOME_TILT_DEG)
    ct.add_argument("--half-arc", type=float, default=28.0)
    ct.add_argument("--step", type=float, default=0.5)
    ct.add_argument("--pan", type=float, default=C.CAM_HOME_PAN_DEG)
    ct.add_argument("--settle", type=float, default=0.4)
    ct.add_argument("--discard", type=int, default=1)
    ct.add_argument("--samples", type=int, default=3)
    ct.add_argument("--out-dir", default="maps/tofcal_tilt")
    at = sub.add_parser("analyze-tilt")
    at.add_argument("run_dir")
    at.add_argument("--split-cm", type=float, default=0.0, help="target/background range split (0 = auto)")
    at.add_argument("--cover-frac", type=float, default=0.10,
                    help="fraction of a zone the target must cover to read near (0.09-0.11 from post runs)")
    at.add_argument("--min-texture-step", type=float, default=3.0)
    at.add_argument("--ransac-tol-deg", type=float, default=1.5)
    at.add_argument("--max-extrap-deg", type=float, default=6.0)
    cw = sub.add_parser("capture-wall", help="pan sweep then tilt sweep facing a flat wall (calibration #2)")
    cw.add_argument("--pan-center", type=float, default=C.CAM_HOME_PAN_DEG)
    cw.add_argument("--pan-half-arc", type=float, default=48.0)
    cw.add_argument("--tilt", type=float, default=82.0, help="fixed tilt during the pan sweep (~7 deg up)")
    cw.add_argument("--tilt-min", type=float, default=54.0)
    cw.add_argument("--tilt-max", type=float, default=102.0)
    cw.add_argument("--pan", type=float, default=C.VL53L5CX_PAN_ZERO_DEG,
                    help="fixed pan during the tilt sweep (the 8x8's straight ahead)")
    cw.add_argument("--step", type=float, default=2.0)
    cw.add_argument("--settle", type=float, default=0.5)
    cw.add_argument("--discard", type=int, default=1)
    cw.add_argument("--samples", type=int, default=5)
    cw.add_argument("--out-dir", default="maps/tofcal_wall")
    aw = sub.add_parser("analyze-wall")
    aw.add_argument("run_dir")
    aw.add_argument("--radial", type=int, default=0,
                    help="0 = reported range is forward depth (measured 2026-09-24), 1 = along the ray; "
                         "the other model is always printed for comparison")
    cf = sub.add_parser("capture-floor", help="tilt sweep looking down at open floor (steep end of the tilt table)")
    cf.add_argument("--tilt-center", type=float, default=112.0)
    cf.add_argument("--half-arc", type=float, default=18.0)
    cf.add_argument("--step", type=float, default=2.0)
    cf.add_argument("--pan", type=float, default=C.VL53L5CX_PAN_ZERO_DEG)
    cf.add_argument("--settle", type=float, default=0.5)
    cf.add_argument("--discard", type=int, default=1)
    cf.add_argument("--samples", type=int, default=5)
    cf.add_argument("--out-dir", default="maps/tofcal_floor")
    ck = sub.add_parser("capture-check", help="pan sweep at the mapping tilt, for check-box / check-wall")
    ck.add_argument("--pan-center", type=float, default=C.VL53L5CX_PAN_ZERO_DEG)
    ck.add_argument("--half-arc", type=float, default=48.0)
    ck.add_argument("--step", type=float, default=2.0)
    ck.add_argument("--tilt", type=float, default=C.VL53L5CX_TILT_DEG)
    ck.add_argument("--settle", type=float, default=0.5)
    ck.add_argument("--discard", type=int, default=1)
    ck.add_argument("--samples", type=int, default=5)
    ck.add_argument("--out-dir", default="maps/tofcal_check")
    for name, hlp in (("check-box", "a box at a tape-measured spot"), ("check-wall", "a flat wall at a tape distance")):
        c_ = sub.add_parser(name, help=hlp)
        c_.add_argument("run_dir", help="a capture-check (or capture-wall) directory")
        c_.add_argument("--units", choices=("in", "cm"), default="in")
        c_.add_argument("--from-centre", action="store_true",
                        help="forward distances are from the spin centre, not the camera lens (default: lens)")
        c_.add_argument("--compare-old", action="store_true", help="also show the pre-2026-09-24 model")
        if name == "check-box":
            c_.add_argument("--face", type=float, required=True, help="forward distance to the box's front face")
            c_.add_argument("--near-edge", type=float, required=True, help="centerline to the box's nearest side edge")
            c_.add_argument("--width", type=float, required=True, help="box front-face width")
            c_.add_argument("--side", choices=("left", "right"), required=True)
        else:
            c_.add_argument("--wall", type=float, default=None, help="forward distance to the wall")
    cwf = sub.add_parser("check-wall-floor", help="wall-floor plane angle in poses seeing both (expect ~86-87)")
    cwf.add_argument("run_dirs", nargs="+", help="tilt capture directories")
    cwf.add_argument("--min-inliers", type=int, default=12)
    czg = sub.add_parser("compare-zone-grids", help="wall plane rms: angle-spaced vs flat-grid zone layout")
    czg.add_argument("run_dir", help="a capture-wall directory")
    gf = sub.add_parser("grab-frame", help="save one frame of the live web stream (service running)")
    gf.add_argument("--url", default=f"http://localhost:{C.VIDEO_STREAM_PORT}/stream")
    gf.add_argument("--out", default="maps/tofcal_setup.jpg")
    gf.add_argument("--timeout", type=float, default=5.0)
    st = sub.add_parser("selftest", help="run every analysis on synthetic data with planted values")
    st.add_argument("--verbose", action="store_true")
    af = sub.add_parser("analyze-floor")
    af.add_argument("run_dir")
    af.add_argument("--min-inliers", type=int, default=12)
    af.add_argument("--steep-min-tilt", type=float, default=114.0,
                    help="only poses at/above this tilt feed the table suggestion (floor seen steeply)")
    an = sub.add_parser("analyze")
    an.add_argument("run_dir")
    an.add_argument("--near-tol-cm", type=float, default=15.0,
                    help="zone counts as 'on the post' within this of post dist")
    an.add_argument("--max-extrap-deg", type=float, default=6.0,
                    help="how far past the camera-detected pan range the camera angle fit may extrapolate")
    an.add_argument("--ransac-tol-deg", type=float, default=1.5,
                    help="camera detections farther than this from the pooled consensus line are rejected")
    an.add_argument("--min-grad", type=float, default=4.0, help="min grey-level/px gradient for a tape edge")
    args = ap.parse_args()
    if args.cmd in ("capture-tilt", "capture-floor"):
        args.axis = "tilt"
    if args.cmd == "capture-check":
        args.axis = "pan"
    if args.cmd == "capture-wall":
        import copy
        base = args.out_dir
        a1 = copy.copy(args)
        a1.axis, a1.half_arc, a1.out_dir = "pan", args.pan_half_arc, f"{base}/pan"
        capture(a1)
        a2 = copy.copy(args)
        a2.axis, a2.out_dir = "tilt", f"{base}/tilt"
        a2.tilt_center = 0.5 * (args.tilt_min + args.tilt_max)
        a2.half_arc = 0.5 * (args.tilt_max - args.tilt_min)
        capture(a2)
        return
    {"capture": capture, "capture-tilt": capture, "capture-floor": capture, "capture-check": capture,
     "analyze": analyze, "analyze-tilt": analyze_tilt, "analyze-wall": analyze_wall,
     "analyze-floor": analyze_floor, "check-box": check_box, "check-wall": check_wall,
     "check-wall-floor": check_wall_floor, "compare-zone-grids": compare_zone_grids,
     "grab-frame": grab_frame, "selftest": selftest}[args.cmd](args)


if __name__ == "__main__":
    main()
