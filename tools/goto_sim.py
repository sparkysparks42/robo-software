#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Offline simulator for `robo goto` (Documentation/plan-archive/GOTO_PATH_PLAN.md §5 step 1). No robot, no motion.

Drives the REAL `behaviors.goto.run_goto_mode` tick loop against a simulated robot:
- motion: navigation.robotSpin / robotDriveDistance / robotArcDistance replaced by a kinematic
  model with per-run noise -- spin scale error + the controller's <~6deg spin deadband, drive
  scale error + heading creep, and arcs executed with a TRUE effective track width that differs
  from config's GOTO_ARC_EFFECTIVE_TRACK_WIDTH_CM (the slip the plan says is uncalibrated);
- estimated pose (what goto sees as mapper.pose) integrates the same motion through a biased
  encoder scale + gyro noise, and starts off by a configurable dead-reckoning error, so it
  DRIFTS from the true pose;
- safety gate: a forward drive/arc stops (status "stopped_for_safety") when the true footprint
  gets within SIM_STOP_CM of a truth-map obstacle, like the downward proximity pair;
- vision: tags are "seen" when inside the camera FOV, within range, facing the robot and in line
  of sight on the truth map; an en-route pose fix (try_pose_fix_from_visible_tags) snaps the
  estimate to truth + small noise when a known tag is seen within fix range.

Usage (from the repo root):
    python tools/goto_sim.py --map maps/current --out /tmp/goto_sim            # all tag pairs
    python tools/goto_sim.py --map DIR --pairs 12:14 --seeds 5 --out DIR
    python tools/goto_sim.py --synthetic house --out DIR
Writes one PNG per run plus summary.txt. Truth map = the planning map unless --truth is given.
"""

from __future__ import annotations

import argparse
import importlib
import math
import os
import random
import sys
import types
from dataclasses import dataclass, field
from unittest import mock

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def _import_with_stubs(name: str):
    """Import `name`, stubbing any hardware-only module that isn't installed on this machine."""
    for _ in range(50):
        try:
            return importlib.import_module(name)
        except ModuleNotFoundError as err:
            missing = err.name
            if not missing or missing.split(".")[0] in ("behaviors", "mapping", "navigation", "config"):
                raise
            parts = missing.split(".")
            for k in range(1, len(parts) + 1):
                sub = ".".join(parts[:k])
                if sub not in sys.modules:
                    sys.modules[sub] = mock.MagicMock(name=sub)
    raise RuntimeError(f"could not import {name}")


goto = _import_with_stubs("behaviors.goto")
import config  # noqa: E402
import navigation  # noqa: E402
from mapping.planner import classify_grid, normalize_deg  # noqa: E402

SIM_FOV_DEG = 31.0          # half-angle of the camera's horizontal FOV
SIM_TAG_MAX_RANGE_CM = 300.0
SIM_FIX_MAX_RANGE_CM = 130.0
SIM_STOP_CM = 11.0          # footprint-to-obstacle distance that trips the simulated safety gate
SIM_BODY_RADIUS_CM = 9.5


@dataclass
class SimPose:
    x_cm: float
    y_cm: float
    theta_deg: float


@dataclass
class Result:
    ok: bool
    status: str = "complete"
    detail: dict = field(default_factory=dict)


@dataclass
class Run:
    start_tag: int
    target_tag: int
    seed: int
    truth: list = field(default_factory=list)
    est: list = field(default_factory=list)
    plans: list = field(default_factory=list)
    events: list = field(default_factory=list)
    outcome: str = ""
    final_err_cm: float = float("nan")
    final_heading_err_deg: float = float("nan")
    distance_cm: float = 0.0
    counts: dict = field(default_factory=dict)
    arrived: bool = False
    max_drift_cm: float = 0.0
    log: list = field(default_factory=list)
    hazard_grid: np.ndarray | None = None
    replan_marks: list = field(default_factory=list)   # index into plans of each post-fix route


class World:
    def __init__(self, grid, cell_cm, origin_col, origin_row, tags, truth_grid=None):
        self.grid = grid
        self.cell_cm = cell_cm
        self.origin_col = origin_col
        self.origin_row = origin_row
        self.tags = tags
        tg = truth_grid if truth_grid is not None else grid
        occ, _free, _unk = classify_grid(tg)
        self.truth_occ = occ
        from scipy.ndimage import distance_transform_edt
        self.dist_cm = (
            np.asarray(distance_transform_edt(~occ), dtype=np.float64) * cell_cm
            if occ.any() else np.full(occ.shape, 1e6)
        )

    def cell(self, x, y):
        return int(round(self.origin_col + x / self.cell_cm)), int(round(self.origin_row - y / self.cell_cm))

    def clearance(self, x, y):
        cx, cy = self.cell(x, y)
        rows, cols = self.dist_cm.shape
        if not (0 <= cx < cols and 0 <= cy < rows):
            return 0.0
        return float(self.dist_cm[cy, cx])

    def line_of_sight(self, a, b, skip_end_cm=12.0):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(d / (self.cell_cm / 2)))
        for i in range(n + 1):
            t = i / n
            if d * (1 - t) < skip_end_cm:
                break
            cx, cy = self.cell(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            rows, cols = self.truth_occ.shape
            if 0 <= cx < cols and 0 <= cy < rows and self.truth_occ[cy, cx]:
                return False
        return True


class Sim:
    def __init__(self, world: World, run: Run, start_true: SimPose, start_est: SimPose, rng: random.Random,
                 true_track_width_cm: float, noise: float = 1.0):
        self.w = world
        self.run = run
        self.true = start_true
        self.est = start_est
        self.rng = rng
        self.noise = noise
        self.enc_scale = 1.0 + rng.gauss(0, 0.02 * noise)
        self.spin_scale = 1.0 + rng.gauss(0, 0.03)
        self.gyro_scale = 1.0 + rng.gauss(0, 0.01 * noise)
        self.gyro_drift_deg_per_cm = rng.gauss(0, 0.005 * noise)   # ~0.5deg per metre, 1 sigma
        self.true_track_width = true_track_width_cm
        self.pan_home = True
        self.localize_at_start = True
        self._record()

    # ---- pose bookkeeping ----
    def _record(self):
        self.run.truth.append((self.true.x_cm, self.true.y_cm))
        self.run.est.append((self.est.x_cm, self.est.y_cm))

    def _apply(self, dx_true, dy_true, dtheta_true):
        """Move truth by a world-frame delta; move the estimate by the same motion as the robot's
        own sensors would report it (rotated into the estimate's heading, encoder scale error,
        gyro noise)."""
        rot = math.radians(self.est.theta_deg - self.true.theta_deg)
        ex = (dx_true * math.cos(rot) - dy_true * math.sin(rot)) * self.enc_scale
        ey = (dx_true * math.sin(rot) + dy_true * math.cos(rot)) * self.enc_scale
        self.true = SimPose(self.true.x_cm + dx_true, self.true.y_cm + dy_true, self.true.theta_deg + dtheta_true)
        # Gyro: per-run scale error on actual rotation, plus a slow bias drift per cm travelled.
        travel = math.hypot(dx_true, dy_true)
        gyro = dtheta_true * self.gyro_scale + self.gyro_drift_deg_per_cm * travel
        self.est = SimPose(self.est.x_cm + ex, self.est.y_cm + ey, self.est.theta_deg + gyro)

    def _blocked(self, forward=True):
        """None when clear, else the tripped side ("left"/"right"/"both") like drivers/hazard.py."""
        if not forward:
            return None
        h = math.radians(self.true.theta_deg)
        # Forward-facing proximity pair: look-ahead points at the two front corners + center.
        # A wall merely alongside the chassis does NOT trip it (same as the real, forward/down
        # pitched sensors); physically scraping it (corner clearance < 2cm) counts as a stall.
        hit = {}
        for lat in (-8.0, 0.0, 8.0):
            fx = self.true.x_cm + 10.0 * math.cos(h) - lat * math.sin(h)
            fy = self.true.y_cm + 10.0 * math.sin(h) + lat * math.cos(h)
            hit[lat] = self.w.clearance(fx, fy)
        if hit[0.0] >= SIM_STOP_CM and min(hit[-8.0], hit[8.0]) >= 2.0:
            return None
        if abs(hit[8.0] - hit[-8.0]) < 1.0:
            return "both"
        return "left" if hit[8.0] < hit[-8.0] else "right"   # lat>0 is the robot's left

    # ---- navigation replacements ----
    def spin(self, deg, speed=None, **_):
        self.run.counts["spin"] = self.run.counts.get("spin", 0) + 1
        if abs(deg) < config.SPIN_COAST_COMP_DEG:
            return Result(True, "complete")   # controller deadband: target_inches == 0
        true_ccw = -deg * self.spin_scale + self.rng.gauss(0, 1.0)
        steps = max(1, int(abs(true_ccw) / 3))
        for _ in range(steps):
            self._apply(0.0, 0.0, true_ccw / steps)
        self._record()
        return Result(True, "complete")

    def drive(self, inches, speed=None, **_):
        self.run.counts["drive"] = self.run.counts.get("drive", 0) + 1
        dist = inches * 2.54 * (1.0 + self.rng.gauss(0, 0.02))
        creep = self.rng.gauss(0, 0.6) / 100.0   # deg per cm
        step = 2.0
        n = max(1, int(abs(dist) / step))
        for _ in range(n):
            side = self._blocked(dist > 0)
            if side:
                self._record()
                return Result(False, "stopped_for_safety", {"side": side})
            h = math.radians(self.true.theta_deg)
            d = dist / n
            self._apply(d * math.cos(h), d * math.sin(h), creep * abs(d))
            self.run.distance_cm += abs(d)
            if len(self.run.truth) % 3 == 0:
                self._record()
        self._record()
        return Result(True, "complete")

    def arc(self, inches, turn_bias, speed=None, *, safety=False, **_):
        self.run.counts["arc"] = self.run.counts.get("arc", 0) + 1
        outer_cm = abs(inches) * 2.54 * (1.0 + self.rng.gauss(0, 0.02))
        b = max(-0.999, min(0.999, turn_bias))
        half_w = self.true_track_width / 2.0
        r = half_w * (1 + abs(b)) / (1 - abs(b))
        sweep = outer_cm / (r + half_w)                  # rad, magnitude
        sweep *= -1.0 if b >= 0 else 1.0                 # bias>0: right/CW
        n = max(1, int(abs(math.degrees(sweep)) / 2))
        for _ in range(n):
            side = self._blocked(True) if safety else None
            if side:
                self._record()
                return Result(False, "stopped_for_safety", {"side": side})
            h = math.radians(self.true.theta_deg)
            dth = sweep / n
            chord = 2 * r * math.sin(abs(dth) / 2)
            mid = h + dth / 2
            self._apply(chord * math.cos(mid), chord * math.sin(mid), math.degrees(dth))
            self.run.distance_cm += r * abs(dth)
            self._record()
        return Result(True, "complete")

    # ---- vision replacements ----
    def visible_tags(self, pan_offset_deg=0.0):
        out = []
        for tid, t in self.w.tags.items():
            vx, vy = t["x_cm"] - self.true.x_cm, t["y_cm"] - self.true.y_cm
            rng_cm = math.hypot(vx, vy)
            if rng_cm > SIM_TAG_MAX_RANGE_CM or rng_cm < 10:
                continue
            cam_heading = self.true.theta_deg + pan_offset_deg
            bearing = -normalize_deg(math.degrees(math.atan2(vy, vx)) - cam_heading)
            if abs(bearing) > SIM_FOV_DEG:
                continue
            # tag faces robot?
            to_robot = math.degrees(math.atan2(-vy, -vx))
            if abs(normalize_deg(to_robot - t["theta_deg"])) > 70:
                continue
            if not self.w.line_of_sight((self.true.x_cm, self.true.y_cm), (t["x_cm"], t["y_cm"])):
                continue
            nb = normalize_deg(cam_heading - t["theta_deg"])
            out.append({
                "tag_id": tid,
                "range_cm": rng_cm * (1 + self.rng.gauss(0, 0.01)),
                "bearing_deg": bearing + self.rng.gauss(0, 0.5),
                "normal_bearing_deg": nb + self.rng.gauss(0, 3.0),
            })
        return out

    def sample(self, vision_proxy=None, *, log_label="", expected_tag_id=None):
        tags = self.visible_tags()
        if expected_tag_id is not None:
            tags = [t for t in tags if t["tag_id"] == expected_tag_id]
        if len(tags) != 1:
            return None
        t = tags[0]
        return t["tag_id"], t["range_cm"], t["bearing_deg"], t["normal_bearing_deg"]

    def reacquire(self, vision_proxy, servokit, servo_pan_channel, tag_id, *, log_label=""):
        for pan in (-20.0, 20.0, -40.0, 40.0):
            tags = [t for t in self.visible_tags(pan) if t["tag_id"] == tag_id]
            if tags:
                t = tags[0]
                # camera-frame bearing + pan offset -> chassis frame (+ = right, pan left = +deg ccw)
                return t["tag_id"], t["range_cm"], t["bearing_deg"] - pan, t["normal_bearing_deg"] - pan
        return None

    def localize(self, mapper, vision_proxy, servokit, servo_pan_channel, *a, **k):
        if not self.localize_at_start:
            return False
        return self.pose_fix(mapper, vision_proxy, servokit, servo_pan_channel, log_label="localize")

    def hazard_sweep(self, mapper, servokit, sensorHub, servo_pan_channel, *a, **k):
        """Stand-in for mapping.sweep.run_hazard_sweep: every TRUTH obstacle cell within 45cm and
        +-35deg of the true heading is marked occupied in the PLANNING grid -- at the position the
        robot BELIEVES it is (true offset re-expressed from the estimated pose), which is where the
        real sweep's raycasts land."""
        rows, cols = self.w.truth_occ.shape
        h_true = math.radians(self.true.theta_deg)
        h_est = math.radians(self.est.theta_deg)
        ys, xs = np.nonzero(self.w.truth_occ)
        for cy, cx in zip(ys, xs):
            wx = (cx - self.w.origin_col) * self.w.cell_cm
            wy = (self.w.origin_row - cy) * self.w.cell_cm
            dx, dy = wx - self.true.x_cm, wy - self.true.y_cm
            d = math.hypot(dx, dy)
            if d > 45.0:
                continue
            rel = math.atan2(dy, dx) - h_true
            if abs(normalize_deg(math.degrees(rel))) > 30.0:
                continue
            ex = self.est.x_cm + d * math.cos(h_est + rel)
            ey = self.est.y_cm + d * math.sin(h_est + rel)
            mx, my = self.w.cell(ex, ey)
            if 0 <= mx < cols and 0 <= my < rows:
                self.w.grid[my, mx] = 3.0
        self.run.events.append(("hazard", (self.true.x_cm, self.true.y_cm)))

    def pose_fix(self, mapper, vision_proxy, servokit, servo_pan_channel, *, log_label="", no_move=False,
                 expected_tag_id=None, **_):
        tags = self.visible_tags()
        if expected_tag_id is not None:
            tags = [t for t in tags if t["tag_id"] == expected_tag_id]
        tags = [t for t in tags if t["range_cm"] <= SIM_FIX_MAX_RANGE_CM]
        if not tags:
            return False
        before = (self.est.x_cm, self.est.y_cm)
        self.est = SimPose(
            self.true.x_cm + self.rng.gauss(0, 3.0 * self.noise), self.true.y_cm + self.rng.gauss(0, 3.0 * self.noise),
            self.true.theta_deg + self.rng.gauss(0, 1.5 * self.noise),
        )
        self.run.events.append(("fix", tags[0]["tag_id"], before, (self.est.x_cm, self.est.y_cm)))
        self._record()
        return True


class FakeMapper:
    def __init__(self, sim: Sim):
        self._sim = sim

    @property
    def pose(self):
        e = self._sim.est
        return SimPose(e.x_cm, e.y_cm, normalize_deg(e.theta_deg))

    def set_pose(self, x, y, th):
        self._sim.est = SimPose(x, y, th)

    def set_current_path(self, pts):
        if pts:
            self._sim.run.plans.append(list(pts))

    def save(self):
        pass


class FakeVision:
    def __init__(self, sim: Sim):
        self._sim = sim

    def set_mode(self, _m):
        pass

    def latest_tags(self):
        return self._sim.visible_tags()

    def latest_tags_age_sec(self):
        return 0.0


def standoff_pose(tag, dist_cm):
    h = math.radians(tag["theta_deg"])
    return tag["x_cm"] + dist_cm * math.cos(h), tag["y_cm"] + dist_cm * math.sin(h)


def simulate(world: World, start_tag: int, target_tag: int, seed: int, *, drift_cm: float, drift_deg: float,
             true_track_width_cm: float, localize_at_start: bool = True, noise: float = 1.0,
             max_ticks: int = 400) -> Run:
    rng = random.Random(seed * 1000 + start_tag * 37 + target_tag)
    base_grid = world.grid
    world.grid = base_grid.copy()   # hazard sweeps write into a per-run copy
    run = Run(start_tag, target_tag, seed)
    st = world.tags[start_tag]
    # Start where a previous goto to `start_tag` would have ended: ~standoff in front, facing it.
    # Pushed out until the truth footprint is clear, like goto's own free-standoff goal repair.
    for d in range(30, 121, 5):
        sx, sy = standoff_pose(st, d)
        if world.clearance(sx, sy) >= SIM_BODY_RADIUS_CM + 8:
            break
    facing = normalize_deg(st["theta_deg"] + 180.0)
    true0 = SimPose(sx, sy, facing)
    ang = rng.uniform(0, 2 * math.pi)
    est0 = SimPose(sx + drift_cm * math.cos(ang), sy + drift_cm * math.sin(ang),
                   facing + rng.choice((-1, 1)) * drift_deg)
    sim = Sim(world, run, true0, est0, rng, true_track_width_cm, noise)
    sim.localize_at_start = localize_at_start
    mapper = FakeMapper(sim)
    vision = FakeVision(sim)
    grid_tuple = (world.grid, world.cell_cm, world.origin_col, world.origin_row)

    patches = [
        mock.patch.object(navigation, "robotSpin", sim.spin),
        mock.patch.object(navigation, "robotDriveDistance", sim.drive),
        mock.patch.object(navigation, "robotArcDistance", sim.arc),
        mock.patch.object(navigation, "abort_requested", lambda: False),
        mock.patch.object(navigation, "allStop", lambda **_: None),
        mock.patch.object(goto, "read_persisted_tag_marks", lambda *a, **k: world.tags),
        mock.patch.object(goto, "read_persisted_grid", lambda *a, **k: grid_tuple),
        mock.patch.object(goto, "require_mode_hardware", lambda *a, **k: True),
        mock.patch.object(goto, "speak_status", lambda *a, **k: None),
        mock.patch.object(goto, "servoJump", lambda *a, **k: None),
        mock.patch.object(goto, "wait_for_fresh_tags", lambda *a, **k: None),
        mock.patch.object(goto, "localize_before_roaming", sim.localize),
        mock.patch.object(goto, "try_pose_fix_from_visible_tags", sim.pose_fix),
        mock.patch.object(goto, "_sample_tag_observation", sim.sample),
        mock.patch.object(goto, "_reacquire_tag", sim.reacquire),
        mock.patch.object(goto, "_hazard_sweep", sim.hazard_sweep),
        mock.patch.object(goto, "apply_measured_motion_odometry", lambda *a, **k: None),
    ]
    goto_state = {"target_tag_id": target_tag, "localize_done": False}
    metrics = types.SimpleNamespace(loop_count=1)
    log = []
    real_print = print

    def cap_print(*a, **k):
        msg = " ".join(str(x) for x in a)
        log.append(msg)
        if "replanning from the corrected pose" in msg:
            run.events.append(("fix_replan",))
            run.replan_marks.append(len(run.plans))
        if "handing off to vision" in msg:
            run.events.append(("final_handoff", (sim.true.x_cm, sim.true.y_cm)))

    import builtins
    for p in patches:
        p.start()
    builtins.print = cap_print
    try:
        state = config.STATE_GOTO
        ticks = 0
        while state == config.STATE_GOTO and ticks < max_ticks:
            state = goto.run_goto_mode(
                sensorHub=None, mapper=mapper, servokit=None, imuReader=None, encoderTracker=None,
                metrics=metrics, verbalCommand=None, servo_pan_channel=0, vision_proxy=vision,
                goto_state=goto_state,
            )
            ticks += 1
    finally:
        builtins.print = real_print
        for p in patches:
            p.stop()
    arrived = [m for m in log if "arrived at tag_id" in m]
    run.outcome = arrived[-1].split(" via ", 1)[1] if arrived else next(
        (m for m in reversed(log) if "giving up" in m or "could not" in m or "not attempting" in m or "bound" in m),
        f"timeout after {ticks} ticks",
    )
    run.log = log
    tgt = world.tags[target_tag]
    gx, gy = standoff_pose(tgt, config.PLAN_GOAL_STANDOFF_CM)
    run.final_err_cm = math.hypot(sim.true.x_cm - gx, sim.true.y_cm - gy)
    face = math.degrees(math.atan2(tgt["y_cm"] - sim.true.y_cm, tgt["x_cm"] - sim.true.x_cm))
    run.final_heading_err_deg = abs(normalize_deg(face - sim.true.theta_deg))
    run.arrived = bool(arrived)
    run.max_drift_cm = max(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(run.truth, run.est))
    run.hazard_grid = world.grid
    world.grid = base_grid
    return run


def render(world: World, run: Run, path_png: str, scale: int = 4, crop=None):
    import cv2
    grid = run.hazard_grid if run.hazard_grid is not None else world.grid
    occ, free, unk = classify_grid(grid)
    img = np.full(grid.shape + (3,), 150, np.uint8)
    img[free] = (250, 250, 250)
    img[occ] = (30, 30, 30)
    big = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)

    def px(x, y):
        return (
            int((world.origin_col + x / world.cell_cm) * scale),
            int((world.origin_row - y / world.cell_cm) * scale),
        )

    if run.plans:
        pl = run.plans[0]
        for a, b in zip(pl, pl[1:]):
            cv2.line(big, px(*a), px(*b), (0, 210, 255), 2, cv2.LINE_AA)   # first planned route: yellow
    for idx in run.replan_marks:
        if idx < len(run.plans):
            pl = run.plans[idx]
            for k, (a, b) in enumerate(zip(pl, pl[1:])):
                if k % 2 == 0:
                    cv2.line(big, px(*a), px(*b), (230, 200, 0), 2, cv2.LINE_AA)   # post-fix replan: cyan dashes
    for a, b in zip(run.est, run.est[1:]):
        cv2.line(big, px(*a), px(*b), (255, 140, 60), 1, cv2.LINE_AA)       # estimate: blue
    for a, b in zip(run.truth, run.truth[1:]):
        cv2.line(big, px(*a), px(*b), (40, 170, 40), 2, cv2.LINE_AA)        # truth: green
    for ev in run.events:
        if ev[0] == "fix":
            cv2.circle(big, px(*ev[3]), 5, (200, 0, 200), 2)
        if ev[0] == "hazard":
            cv2.drawMarker(big, px(*ev[1]), (0, 0, 255), cv2.MARKER_SQUARE, 10, 2)
        if ev[0] == "final_handoff":
            cv2.drawMarker(big, px(*ev[1]), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 12, 2)
    for tid, t in world.tags.items():
        p = px(t["x_cm"], t["y_cm"])
        h = math.radians(t["theta_deg"])
        q = px(t["x_cm"] + 25 * math.cos(h), t["y_cm"] + 25 * math.sin(h))
        col = (0, 0, 220) if tid == run.target_tag else (0, 120, 255)
        cv2.rectangle(big, (p[0] - 5, p[1] - 5), (p[0] + 5, p[1] + 5), col, -1)
        cv2.arrowedLine(big, p, q, col, 2, tipLength=0.3)
        cv2.putText(big, str(tid), (p[0] + 7, p[1] - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2, cv2.LINE_AA)
    s = run.truth[0]
    cv2.circle(big, px(*s), 6, (40, 170, 40), -1)
    e = run.truth[-1]
    cv2.circle(big, px(*e), 6, (0, 0, 0), 2)
    if crop is not None:
        r0, r1, c0, c1 = crop
        big = big[r0 * scale:r1 * scale, c0 * scale:c1 * scale]
    big = np.ascontiguousarray(big)
    title = (f"goto {run.start_tag}->{run.target_tag} seed={run.seed}: {'ARRIVED' if run.arrived else 'FAILED'} "
             f"err={run.final_err_cm:.0f}cm head={run.final_heading_err_deg:.0f}deg")
    band = np.full((52, big.shape[1], 3), 255, np.uint8)
    cv2.putText(band, title, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(band, (f"via {run.outcome[:60]} | arcs={run.counts.get('arc', 0)} spins={run.counts.get('spin', 0)} "
                       f"drives={run.counts.get('drive', 0)} fixes={sum(1 for e in run.events if e[0] == 'fix')} "
                       f"fix-replans={sum(1 for e in run.events if e[0] == 'fix_replan')}"),
                (8, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (60, 60, 60), 1, cv2.LINE_AA)
    cv2.imwrite(path_png, np.vstack([band, big]))


def occupied_bbox(world: World, pad=10):
    occ, free, _ = classify_grid(world.grid)
    ys, xs = np.nonzero(occ | free)
    return (max(0, ys.min() - pad), min(world.grid.shape[0], ys.max() + pad),
            max(0, xs.min() - pad), min(world.grid.shape[1], xs.max() + pad))


def load_map_dir(d):
    with np.load(os.path.join(d, "map.npz")) as data:
        grid = np.asarray(data["grid"], dtype=np.float32)
        cell_cm = float(data["cell_cm"])
        oc, orow = int(data["origin_col"]), int(data["origin_row"])
        tags = {
            int(t): {"tag_id": int(t), "x_cm": float(x), "y_cm": float(y), "theta_deg": float(th)}
            for t, x, y, th in zip(data["tag_ids"], data["tag_x_cm"], data["tag_y_cm"], data["tag_theta_deg"])
        }
    return grid, cell_cm, oc, orow, tags


def synthetic(kind: str):
    """Hand-drawn floor plans in log-odds (walls occupied, rooms free, outside unknown), 5cm cells."""
    L_OCC, L_FREE = 3.0, -3.0
    cell = 5.0
    H = W = 220
    g = np.zeros((H, W), np.float32)
    oc, orow = 20, 200   # world (0,0) near bottom-left

    def rect_free(x0, y0, x1, y1):
        c0, r1 = int(oc + x0 / cell), int(orow - y0 / cell)
        c1, r0 = int(oc + x1 / cell), int(orow - y1 / cell)
        g[r0:r1 + 1, c0:c1 + 1] = L_FREE

    def rect_wall(x0, y0, x1, y1):
        c0, r1 = int(oc + x0 / cell), int(orow - y0 / cell)
        c1, r0 = int(oc + x1 / cell), int(orow - y1 / cell)
        g[r0:r1 + 1, c0:c1 + 1] = L_OCC

    def room(x0, y0, x1, y1):
        rect_wall(x0 - 5, y0 - 5, x1 + 5, y1 + 5)
        rect_free(x0, y0, x1, y1)

    tags = {}
    if kind == "house":
        room(0, 0, 400, 300)          # living room
        room(0, 405, 250, 700)        # bedroom (north-west)
        room(355, 405, 700, 700)      # kitchen (north-east)
        room(505, 0, 800, 300)        # office (east)
        rect_free(150, 295, 230, 410)  # doorway living->bedroom (80cm)
        rect_free(250, 500, 360, 580)  # doorway bedroom->kitchen
        rect_free(395, 120, 510, 190)  # doorway living->office (70cm)
        rect_wall(150, 120, 230, 170)  # couch in the living room
        rect_wall(560, 520, 620, 620)  # kitchen island
        tags = {
            1: (0, 150, 0.0), 2: (200, 700, -90.0), 3: (700, 640, 180.0),
            4: (800, 150, 180.0), 5: (320, 0, 90.0), 6: (450, 405, 90.0),
        }
    elif kind == "hall":
        room(0, 0, 900, 110)            # long hallway
        room(0, 215, 300, 600)          # room A off the hall
        room(600, 215, 900, 600)        # room B off the hall
        rect_free(200, 105, 270, 220)   # doorway A (70cm)
        rect_free(650, 105, 720, 220)   # doorway B
        rect_wall(100, 350, 180, 420)   # table in room A
        tags = {1: (0, 55, 0.0), 2: (900, 55, 180.0), 3: (150, 600, -90.0), 4: (750, 600, -90.0), 5: (300, 400, 180.0)}
    else:
        raise SystemExit(f"unknown synthetic map {kind!r}")
    tag_marks = {
        t: {"tag_id": t, "x_cm": float(x), "y_cm": float(y), "theta_deg": float(th)}
        for t, (x, y, th) in tags.items()
    }
    return g, cell, oc, orow, tag_marks


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", help="directory containing map.npz")
    ap.add_argument("--truth", help="optional directory with a truth map.npz (defaults to --map)")
    ap.add_argument("--synthetic", choices=("house", "hall"))
    ap.add_argument("--pairs", default="all", help="'all' or comma list like 12:14,14:12")
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--drift-cm", type=float, default=10.0,
                    help="initial dead-reckoning position error (residual after the previous goto's final tag fix)")
    ap.add_argument("--drift-deg", type=float, default=3.0, help="initial dead-reckoning heading error")
    ap.add_argument("--true-track-width-cm", type=float, default=24.0,
                    help="effective track width the simulated arcs ACTUALLY turn with (config assumes %.1f)"
                    % config.GOTO_ARC_EFFECTIVE_TRACK_WIDTH_CM)
    ap.add_argument("--noise", type=float, default=1.0,
                    help="multiplier on encoder/gyro/tag-fix error (1.0 = default model, 0.5 = well calibrated)")
    ap.add_argument("--no-localize", action="store_true",
                    help="stress mode: skip goto's start-of-session localize, keep the initial drift")
    ap.add_argument("--images", choices=("all", "first", "none"), default="first",
                    help="render every run, only seed 0 of each pair, or none")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    if args.synthetic:
        grid, cell, oc, orow, tags = synthetic(args.synthetic)
        truth = None
        name = args.synthetic
    else:
        grid, cell, oc, orow, tags = load_map_dir(args.map)
        truth = load_map_dir(args.truth)[0] if args.truth else None
        name = os.path.basename(os.path.normpath(args.map))
    world = World(grid, cell, oc, orow, tags, truth)
    crop = occupied_bbox(world)
    os.makedirs(args.out, exist_ok=True)

    ids = sorted(tags)
    if args.pairs == "all":
        pairs = [(a, b) for a in ids for b in ids if a != b]
    else:
        pairs = [tuple(int(v) for v in p.split(":")) for p in args.pairs.split(",")]

    lines = []
    n_ok = 0
    runs = 0
    for a, b in pairs:
        for seed in range(args.seeds):
            run = simulate(world, a, b, seed, drift_cm=args.drift_cm, drift_deg=args.drift_deg,
                           true_track_width_cm=args.true_track_width_cm,
                           localize_at_start=not args.no_localize, noise=args.noise)
            runs += 1
            n_ok += int(run.arrived)
            line = (f"{name} {a:>3}->{b:<3} seed={seed} {'OK  ' if run.arrived else 'FAIL'} "
                    f"err={run.final_err_cm:5.1f}cm head={run.final_heading_err_deg:5.1f}deg "
                    f"dist={run.distance_cm:6.0f}cm arcs={run.counts.get('arc', 0):2d} "
                    f"spins={run.counts.get('spin', 0):2d} "
                    f"fix_replans={sum(1 for e in run.events if e[0] == 'fix_replan')} "
                    f"final={'Y' if any(e[0] == 'final_handoff' for e in run.events) else 'N'} "
                    f"max_drift={run.max_drift_cm:4.0f}cm via={run.outcome}")
            print(line, flush=True)
            lines.append(line)
            if args.images == "all" or (args.images == "first" and seed == 0):
                render(world, run, os.path.join(args.out, f"{name}_{a}_to_{b}_s{seed}.png"), crop=crop)
                with open(os.path.join(args.out, f"{name}_{a}_to_{b}_s{seed}.log"), "w", encoding="utf-8") as f:
                    f.write("\n".join(run.log))
    summary = f"{name}: {n_ok}/{runs} arrived"
    print(summary)
    with open(os.path.join(args.out, "summary.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines + [summary]) + "\n")


if __name__ == "__main__":
    main()
