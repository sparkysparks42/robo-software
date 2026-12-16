#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Map-to-image rendering. NAV_MAP_UPGRADE_PLAN.md Workstream F.

`render_grid_to_image` is the ONE rendering implementation, shared by `SimpleMapper.render()`
(mapping/map2d.py, the live web-facing path -- web/server.py's `/map` serves whatever it last
wrote to disk) and `render_from_json` below (the offline tools/tests path, operating on a JSON
export instead of a live SimpleMapper). Before this, the two had separate, drifting copies of the
same drawing code, both with the same bug: overlays (tag dots + id labels, robot footprint, home
marker) were drawn on the UNSCALED 1px/cell grid, then nearest-neighbour blown up by a fixed
multiplier -- illegible once the grid is more than a couple hundred cells across, which the
persistent growable map now regularly is. The fix here is the reverse order: crop to the known
extent, scale THAT crop to a pixel budget, then draw every overlay on the scaled image at fixed,
legible pixel sizes.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import numpy as np
from config import MAP_RENDER_MAX_PX, MAP_TAG_FACE_CM, MAP_TAG_HEADING_RAY_CM, ROBOT_WIDTH_CM
from robot_logging import get_logger

logger = get_logger("mapping/render_map")

# Person/dog marks (BGR): blue and purple, apart from tags (orange), path (yellow), barriers (magenta),
# robot (red) and home (green).
_PERSON_COLORS = {"person": (255, 120, 0), "dog": (160, 40, 140)}
_PERSON_RING_CM = 15.0  # roughly a standing person's footprint radius


def render_grid_to_image(
    grid: np.ndarray,
    cell_cm: float,
    origin_col: int,
    origin_row: int,
    *,
    pose: tuple[float, float, float] | None = None,
    tags=None,
    barrier_points_cm=None,
    path_world_cm=None,
    people=None,
    landmarks=None,
    objects=None,
    robot_diameter_cm: float | None = None,
    max_px: int | None = None,
    crop: bool = True,
    pad_cells: int = 3,
) -> np.ndarray:
    """Render a log-odds grid + overlays to a BGR image.

    `tags` is an iterable of dicts/mappings with at least `x_cm`/`y_cm` (and optionally `tag_id`,
    `theta_deg`) -- accepts `SimpleMapper.tag_marks.values()` directly. A tag with `theta_deg`
    is drawn as a MAP_TAG_FACE_CM line across its face plus a MAP_TAG_HEADING_RAY_CM arrow along
    its stored heading, with the heading in its label; without one, as a dot. `path_world_cm` is a list of (x_cm, y_cm)
    waypoints, for Workstream E/G's planned-path overlay. `people` is PersonMarks.to_list() (mapping/person_marks.py):
    each drawn as a ~person-sized ring with its label, id and seconds since last seen -- accepted now so those workstreams don't
    need to touch this function again, but nothing populates it yet. `objects` is the temporary-object marks, the same
    shape: a small hollow circle in the landmark colour, with label and age.

    Bounded to `max_px` (default MAP_RENDER_MAX_PX) on the longer side of the CROPPED extent, not
    the raw grid -- a mostly-empty large grid stays small; a densely-explored one gets real detail.
    """
    if robot_diameter_cm is None:
        robot_diameter_cm = ROBOT_WIDTH_CM
    if max_px is None:
        max_px = MAP_RENDER_MAX_PX
    tags = list(tags) if tags is not None else []
    barrier_points_cm = list(barrier_points_cm) if barrier_points_cm is not None else []
    path_world_cm = list(path_world_cm) if path_world_cm is not None else []
    people = list(people) if people is not None else []
    landmarks = list(landmarks) if landmarks is not None else []
    objects = list(objects) if objects is not None else []

    rows, cols = grid.shape
    prob = 1.0 / (1.0 + np.exp(-grid.astype(np.float64)))
    intensity = np.clip((1.0 - prob) * 255, 0, 255).astype(np.uint8)
    base = np.stack([intensity, intensity, intensity], axis=2)

    def w2c(x_cm: float, y_cm: float) -> tuple[int, int]:
        return int(round(origin_col + x_cm / cell_cm)), int(round(origin_row - y_cm / cell_cm))

    def in_bounds(cx: int, cy: int) -> bool:
        return 0 <= cx < cols and 0 <= cy < rows

    hx, hy = w2c(0.0, 0.0)
    robot_cell = w2c(pose[0], pose[1]) if pose is not None else None
    tag_cells = []
    for t in tags:
        tx_cm, ty_cm = float(t["x_cm"]), float(t["y_cm"])
        tcx, tcy = w2c(tx_cm, ty_cm)
        theta = t.get("theta_deg")
        tag_cells.append((tcx, tcy, t.get("tag_id", "?"), theta, tx_cm, ty_cm))
    path_cells = [w2c(x, y) for x, y in path_world_cm]
    people_cells = [w2c(float(m["x_cm"]), float(m["y_cm"])) for m in people]
    ring_cells = int(math.ceil(_PERSON_RING_CM / cell_cm))

    known_ys, known_xs = np.where(np.abs(grid) > 0.01)

    if crop:
        pts_x = known_xs.tolist()
        pts_y = known_ys.tolist()
        if in_bounds(hx, hy):
            pts_x.append(hx)
            pts_y.append(hy)
        if robot_cell is not None and in_bounds(*robot_cell):
            pts_x.append(robot_cell[0])
            pts_y.append(robot_cell[1])
        for tcx, tcy, _, _, _, _ in tag_cells:
            if in_bounds(tcx, tcy):
                pts_x.append(tcx)
                pts_y.append(tcy)
        for mcx, mcy in people_cells:  # whole ring in the crop, not just its centre
            for ccx, ccy in ((mcx - ring_cells, mcy - ring_cells), (mcx + ring_cells, mcy + ring_cells)):
                if in_bounds(ccx, ccy):
                    pts_x.append(ccx)
                    pts_y.append(ccy)
        for pcx, pcy in path_cells + people_cells:
            if in_bounds(pcx, pcy):
                pts_x.append(pcx)
                pts_y.append(pcy)
        if pts_x and pts_y:
            xmin = max(min(pts_x) - pad_cells, 0)
            xmax = min(max(pts_x) + pad_cells, cols - 1)
            ymin = max(min(pts_y) - pad_cells, 0)
            ymax = min(max(pts_y) + pad_cells, rows - 1)
        else:
            xmin, ymin, xmax, ymax = 0, 0, cols - 1, rows - 1
    else:
        xmin, ymin, xmax, ymax = 0, 0, cols - 1, rows - 1

    cropped = base[ymin:ymax + 1, xmin:xmax + 1]
    crop_h, crop_w = cropped.shape[:2]
    scale = max(1, int(max_px // max(crop_w, crop_h, 1)))
    img = cv2.resize(
        cropped, (crop_w * scale, crop_h * scale), interpolation=cv2.INTER_NEAREST
    )

    def to_px(cx: int, cy: int) -> tuple[int, int]:
        return int(round((cx - xmin + 0.5) * scale)), int(round((cy - ymin + 0.5) * scale))

    def visible(cx: int, cy: int) -> bool:
        return xmin <= cx <= xmax and ymin <= cy <= ymax

    def world_to_px(x_cm: float, y_cm: float) -> tuple[int, int]:
        """Continuous (un-snapped) world cm -> scaled-image px, same frame as to_px. For glyphs a
        few cm across (tag face/heading) -- snapping their endpoints to 5cm cells first would skew
        a 20cm arrow's angle by up to ~15deg, defeating the point of drawing it."""
        return (
            int(round((origin_col + x_cm / cell_cm - xmin + 0.5) * scale)),
            int(round((origin_row - y_cm / cell_cm - ymin + 0.5) * scale)),
        )

    # Everything below draws on the SCALED image, at fixed/legible pixel sizes -- this is the fix.
    for bx_cm, by_cm in barrier_points_cm:
        bcx, bcy = w2c(bx_cm, by_cm)
        if visible(bcx, bcy):
            cv2.circle(img, to_px(bcx, bcy), max(2, scale // 3), (255, 0, 255), -1)

    if len(path_cells) >= 2:
        pts = [to_px(pcx, pcy) for pcx, pcy in path_cells]
        for p0, p1 in zip(pts, pts[1:]):
            cv2.line(img, p0, p1, (0, 220, 220), max(3, scale // 2))

    for tcx, tcy, tag_id, tag_theta, tx_cm, ty_cm in tag_cells:
        if visible(tcx, tcy):
            px, py = world_to_px(tx_cm, ty_cm)
            tag_r = max(5, scale // 2)
            if tag_theta is not None and MAP_TAG_HEADING_RAY_CM > 0:
                # Face line across the tag (perpendicular to its heading) + arrow along the heading.
                th = math.radians(float(tag_theta))
                ux, uy = math.cos(th), math.sin(th)
                half = MAP_TAG_FACE_CM / 2.0
                cv2.line(
                    img, world_to_px(tx_cm - half * uy, ty_cm + half * ux),
                    world_to_px(tx_cm + half * uy, ty_cm - half * ux),
                    (0, 165, 255), max(3, scale // 2),
                )
                cv2.arrowedLine(
                    img, (px, py),
                    world_to_px(tx_cm + MAP_TAG_HEADING_RAY_CM * ux, ty_cm + MAP_TAG_HEADING_RAY_CM * uy),
                    (0, 165, 255), max(2, scale // 4), tipLength=0.35,
                )
            else:
                cv2.circle(img, (px, py), tag_r, (0, 165, 255), -1)
            # Offset from the circle's own (zoom-dependent) radius, not a fixed pixel amount --
            # at a high scale factor the circle's radius exceeds a small fixed offset and the label
            # lands ON the same-colour circle, invisible against it. Found live during this
            # workstream's own verification pass.
            label = str(tag_id) if tag_theta is None else "{} ({:.0f})".format(tag_id, float(tag_theta))
            cv2.putText(
                img, label, (px + tag_r + 4, py - tag_r // 2),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2,
            )

    now = time.time()
    for m, (mcx, mcy) in zip(people, people_cells):
        if not visible(mcx, mcy):
            continue
        px, py = world_to_px(float(m["x_cm"]), float(m["y_cm"]))
        color = _PERSON_COLORS.get(m.get("label"), _PERSON_COLORS["person"])
        ring_r = max(6, int(round(_PERSON_RING_CM / cell_cm * scale)))
        cv2.circle(img, (px, py), ring_r, color, max(2, scale // 4))
        cv2.circle(img, (px, py), max(3, scale // 3), color, -1)
        age = max(0.0, now - float(m.get("last_seen", now)))
        label = "{} {} {:.0f}s".format(m.get("label", "?"), m.get("id", "?"), age)
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
        tx = px + ring_r + 4 if px + ring_r + 4 + tw < img.shape[1] else max(0, px - ring_r - 4 - tw)
        ty = min(max(py + th // 2, th + 2), img.shape[0] - 4)
        cv2.putText(img, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

    # Temporary objects (mapping/person_marks.py, kind "object"): a small hollow circle, the label and its age.
    for m in objects:
        ocx, ocy = w2c(float(m["x_cm"]), float(m["y_cm"]))
        if not visible(ocx, ocy):
            continue
        px, py = world_to_px(float(m["x_cm"]), float(m["y_cm"]))
        r = max(4, scale // 2)
        cv2.circle(img, (px, py), r, (200, 200, 0), 2)
        age = max(0.0, now - float(m.get("last_seen", now)))
        cv2.putText(img, "{} {:.0f}s".format(m.get("label", "?"), age), (px + r + 3, py + r),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 0), 1)

    # Confirmed object landmarks (mapping/landmarks.py): a hollow square and the label.
    for m in landmarks:
        lcx, lcy = w2c(float(m["x_cm"]), float(m["y_cm"]))
        if not visible(lcx, lcy):
            continue
        px, py = world_to_px(float(m["x_cm"]), float(m["y_cm"]))
        half = max(5, scale // 2)
        cv2.rectangle(img, (px - half, py - half), (px + half, py + half), (200, 200, 0), 2)
        cv2.putText(img, str(m.get("label", "?")), (px + half + 3, py + half),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 0), 1)

    if visible(hx, hy):
        cv2.circle(img, to_px(hx, hy), max(4, scale // 2), (0, 255, 0), -1)

    if robot_cell is not None and visible(*robot_cell):
        px, py = to_px(*robot_cell)
        robot_r_px = max(4, int(round((robot_diameter_cm / 2.0 / cell_cm) * scale)))
        cv2.circle(img, (px, py), robot_r_px, (0, 0, 255), 2)
        cv2.circle(img, (px, py), max(3, scale // 3), (0, 0, 255), -1)
        # Heading arrow (2026-09-16, operator request): theta_deg is the same standard
        # math/CCW-from-+x convention used everywhere else in this codebase (see
        # mapping.tag_map's bearing formulas) -- forward is (cos theta, sin theta) in world cm,
        # converted through the same w2c/to_px pair as the robot dot itself so it lands exactly
        # on the rendered grid regardless of crop/scale. Tip extends a bit past the outline
        # circle so it reads as a direction, not just a radius line lost inside the marker.
        if pose is not None and len(pose) >= 3:
            theta_rad = math.radians(pose[2])
            arrow_len_cm = robot_diameter_cm * 1.15
            tip_cell = w2c(
                pose[0] + arrow_len_cm * math.cos(theta_rad),
                pose[1] + arrow_len_cm * math.sin(theta_rad),
            )
            tip_px = to_px(*tip_cell)
            cv2.arrowedLine(
                img, (px, py), tip_px, (0, 0, 255), max(2, scale // 3), tipLength=0.35,
            )

    return img


def render_from_json(
    json_path: Path, out_path: Path, max_px: int | None = None, crop: bool = True, pad_cells: int = 3
):
    """Thin wrapper around render_grid_to_image for offline JSON exports (tools/map_sweep.py,
    test/test_mark_tag.py). Keeps the legacy "binary" grid-format support (int8 -1/0/1) that
    predates the log-odds grid, for old fixtures like maps/golden_box.json -- converts to an
    equivalent log-odds array (large-magnitude +/- for occupied/free) before rendering, since
    render_grid_to_image only understands log-odds."""
    data = json.loads(json_path.read_text())
    meta = data.get("meta", {})
    grid_format = meta.get("grid_format", "binary")

    raw = np.array(data["grid"], dtype=np.float32)
    if grid_format == "log_odds":
        grid = raw
    else:
        grid = np.zeros_like(raw, dtype=np.float32)
        grid[raw == 1] = 5.0    # occupied -- comfortably past any classification threshold
        grid[raw == -1] = -5.0  # free

    rows, cols = grid.shape
    cell_cm = float(meta.get("cell_cm", 10))
    # Growable-grid origin (NAV_MAP_UPGRADE_PLAN.md Workstream A): meta carries the real origin
    # cell once SimpleMapper.to_json() writes it. Fall back to the grid centre for older exports
    # (e.g. maps/golden_box.json) that predate this field, which is exactly where the origin sat
    # before the grid could grow.
    origin_col = int(meta.get("origin_col", cols // 2))
    origin_row = int(meta.get("origin_row", rows // 2))

    pose_d = data.get("pose", {})
    pose = (
        float(pose_d.get("x_cm", 0.0)),
        float(pose_d.get("y_cm", 0.0)),
        float(pose_d.get("theta_deg", 0.0)),
    )
    tags = data.get("tags", [])
    barriers = [(b["x_cm"], b["y_cm"]) for b in data.get("barriers", [])]

    img = render_grid_to_image(
        grid, cell_cm, origin_col, origin_row,
        pose=pose, tags=tags, barrier_points_cm=barriers,
        max_px=max_px, crop=crop, pad_cells=pad_cells,
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), img)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("json", help="Input map JSON")
    ap.add_argument("-o", "--out", default="maps/rendered_map.png", help="Output PNG")
    ap.add_argument("--max-px", type=int, default=None, help="Pixel budget on the cropped extent's longer side")
    ap.add_argument("--no-crop", action="store_true")
    ap.add_argument("--pad-cells", type=int, default=3)
    args = ap.parse_args()

    render_from_json(
        Path(args.json), Path(args.out),
        max_px=args.max_px, crop=(not args.no_crop), pad_cells=args.pad_cells,
    )
    logger.info("rendered map png: %s", args.out)


if __name__ == "__main__":
    main()
