#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""
Lens intrinsics + distortion calibration from checkerboard images.

The OV9281's wide lens visibly barrels. This tool measures its intrinsics and distortion; the result goes
into CAMERA_INTRINSICS_BY_MODEL's "lens" block, which vision/undistort.py uses to undistort every frame.

Two steps:
  capture    -- robot.service STOPPED. Hold a checkerboard in view; every --interval seconds a frame is
                grabbed, and saved only if the full board is found. Vary distance, tilt and position
                so corners land near the image EDGES and CORNERS, where distortion is largest.
  calibrate  -- offline (any machine with opencv + numpy). Runs cv2.calibrateCamera on the saved
                frames and prints fx/fy/cx/cy + distortion coefficients, per-image error, image
                coverage, and how far undistortion moves points at the frame edge.

Nothing is written to config; review the printed values and apply by hand: as this robot's
CAMERA_INTRINSICS_LOCAL in config_local.py, or as a CAMERA_INTRINSICS_BY_MODEL entry for a model default.

Usage:
    systemctl --user stop robot.service
    ~/robot/robotenv/bin/python tools/lens_calibrate.py capture --out /tmp/lens --count 25
    ~/robot/robotenv/bin/python tools/lens_calibrate.py calibrate --dir /tmp/lens --square-mm 25.4
    systemctl --user start robot.service

--cols/--rows are INNER corners (a board with 10x7 squares has 9x6 inner corners, the default).
Square size only scales the board's translation; it does not affect fx/fy/cx/cy or distortion, so a
slightly-off printer scale does not matter -- board FLATNESS does.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))

FIND_FLAGS = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
SUBPIX_CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001)


def find_corners(gray, cols, rows):
    found, corners = cv2.findChessboardCorners(gray, (cols, rows), FIND_FLAGS)
    if not found:
        return None
    return cv2.cornerSubPix(gray, corners, (7, 7), (-1, -1), SUBPIX_CRITERIA)


def cmd_capture(args):
    from vision.pipeline import capture_bundle
    from vision.robotcamera import roboCamInit

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    picam = roboCamInit()
    if picam is None:
        print("ERROR: camera unavailable (is robot.service still running?)")
        sys.exit(1)
    saved = 0
    print(f"Capturing up to {args.count} frames with a {args.cols}x{args.rows} inner-corner board, "
          f"one every {args.interval:.0f}s. Ctrl-C to stop early.")
    print("Vary distance (about 25-80cm), tilt the board +-30deg, and push it toward every frame "
          "edge and corner -- edge coverage is what pins down distortion.")
    for i in range(args.delay, 0, -1):
        print(f"  starting in {i}...", flush=True)
        time.sleep(1.0)
    try:
        while saved < args.count:
            time.sleep(args.interval)
            gray = capture_bundle(picam, undistort=False).gray
            corners = find_corners(gray, args.cols, args.rows)
            if corners is None:
                print("  no full board found -- adjust and hold still")
                continue
            pts = corners.reshape(-1, 2)
            x0, y0 = pts.min(axis=0)
            x1, y1 = pts.max(axis=0)
            cv2.imwrite(str(out / f"lens_{saved:02d}.png"), gray)
            saved += 1
            print(f"  saved {saved}/{args.count}: board spans x {x0:.0f}-{x1:.0f}, y {y0:.0f}-{y1:.0f} "
                  f"({100.0 * (x1 - x0) * (y1 - y0) / gray.size:.0f}% of frame)")
    except KeyboardInterrupt:
        print("\nstopped early")
    finally:
        picam.stop()
        picam.close()
    print(f"{saved} frame(s) saved in {out}")


def coverage_report(all_corners, shape):
    h, w = shape
    grid = np.zeros((3, 4), int)
    for c in all_corners:
        for x, y in c.reshape(-1, 2):
            grid[min(2, int(3 * y / h)), min(3, int(4 * x / w))] += 1
    print("Corner counts per image region (3 rows x 4 cols); zeros = distortion unconstrained there:")
    for row in grid:
        print("   " + "  ".join(f"{n:5d}" for n in row))
    return grid


def cmd_calibrate(args):
    try:
        from config import CAMERA_CX, CAMERA_CY, CAMERA_FX, CAMERA_FY
        guess = (CAMERA_FX, CAMERA_FY, CAMERA_CX, CAMERA_CY)
    except ImportError:
        guess = None

    paths = sorted(Path(args.dir).glob("*.png"))
    objp = np.zeros((args.cols * args.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square_mm
    obj_pts, img_pts, used = [], [], []
    shape = None
    for p in paths:
        gray = cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        shape = shape or gray.shape
        corners = find_corners(gray, args.cols, args.rows)
        if corners is None:
            print(f"  skip {p.name}: no board found")
            continue
        obj_pts.append(objp)
        img_pts.append(corners)
        used.append(p.name)
    if len(used) < 10:
        print(f"Only {len(used)} usable frame(s); need at least 10 (15-25 is better).")
        sys.exit(1)
    assert shape is not None
    h, w = shape
    print(f"Using {len(used)} frames at {w}x{h}\n")

    if guess is not None:
        k0 = np.array([[guess[0], 0, guess[2]], [0, guess[1], guess[3]], [0, 0, 1.0]])
    else:
        k0 = np.array([[650.0, 0, w / 2], [0, 650.0, h / 2], [0, 0, 1.0]])
    flags = cv2.CALIB_USE_INTRINSIC_GUESS
    if not args.full:
        flags |= cv2.CALIB_FIX_K3
    rms, k, dist, rvecs, tvecs = cv2.calibrateCamera(obj_pts, img_pts, (w, h), k0, None, flags=flags)
    dist = dist.reshape(-1)

    print(f"RMS reprojection error: {rms:.3f} px   (under ~0.5 is good; over ~1.0 means a bad frame or "
          f"a non-flat board)")
    per_image = []
    for op, ip, rv, tv, name in zip(obj_pts, img_pts, rvecs, tvecs, used):
        proj, _ = cv2.projectPoints(op, rv, tv, k, dist)
        # Flatten both: cornerSubPix returns (N, 2) on some OpenCV builds and (N, 1, 2) on others, and the two
        # shapes would broadcast into an all-pairs difference.
        d = proj.reshape(-1, 2) - ip.reshape(-1, 2)
        per_image.append((float(np.sqrt(np.mean(np.sum(d ** 2, axis=1)))), name))
    worst = sorted(per_image, reverse=True)[:3]
    print("Worst frames: " + ", ".join(f"{n} {e:.2f}px" for e, n in worst))
    print()
    coverage_report(img_pts, shape)
    print()

    print(f"fx={k[0, 0]:.2f} fy={k[1, 1]:.2f} cx={k[0, 2]:.2f} cy={k[1, 2]:.2f}")
    print("dist (k1, k2, p1, p2, k3) = " + ", ".join(f"{v:+.5f}" for v in dist))
    if guess is not None:
        print(f"current config: fx={guess[0]:.2f} fy={guess[1]:.2f} cx={guess[2]:.2f} cy={guess[3]:.2f}")

    # How much undistortion matters: move of edge points, and the bearing error it implies.
    edge = np.array([[[0, h / 2]], [[w - 1, h / 2]], [[w / 2, 0]], [[w / 2, h - 1]],
                     [[0, 0]], [[w - 1, h - 1]]], np.float64)
    und = cv2.undistortPoints(edge, k, dist, P=k).reshape(-1, 2)
    print("\nUndistortion shift at frame edge points (px), and yaw-bearing change at the left/right edge:")
    names = ["left-mid", "right-mid", "top-mid", "bottom-mid", "top-left", "bottom-right"]
    for n, e, u in zip(names, edge.reshape(-1, 2), und):
        print(f"   {n:13s} ({e[0]:5.0f},{e[1]:4.0f}) -> ({u[0]:7.1f},{u[1]:6.1f})   "
              f"shift {u[0] - e[0]:+6.1f},{u[1] - e[1]:+6.1f}")
    fx = k[0, 0]
    for n, i in (("left-mid", 0), ("right-mid", 1)):
        raw = np.degrees(np.arctan2(edge[i, 0, 0] - k[0, 2], fx))
        fixed = np.degrees(np.arctan2(und[i, 0] - k[0, 2], fx))
        print(f"   {n}: pinhole bearing {raw:+.2f} deg vs undistorted {fixed:+.2f} deg")

    result = {"width": w, "height": h, "rms_px": rms, "fx": k[0, 0], "fy": k[1, 1], "cx": k[0, 2],
              "cy": k[1, 2], "dist_k1_k2_p1_p2_k3": dist.tolist(), "frames": used}
    Path(args.dir, "lens_calibration.json").write_text(json.dumps(result, indent=2))
    print(f"\nWrote {Path(args.dir) / 'lens_calibration.json'} -- config.py NOT modified.")

    from vision.undistort import smallest_borderless_f, source_extent

    lens = {"size": (w, h), "fx": float(k[0, 0]), "fy": float(k[1, 1]), "cx": float(k[0, 2]),
            "cy": float(k[1, 2]), "dist": tuple(float(v) for v in dist)}
    margin = 10.0
    f = round(smallest_borderless_f(lens, lens["cx"], lens["cy"], margin_px=margin), 1)
    pin_cx, pin_cy = round(lens["cx"], 2), round(lens["cy"], 2)
    x0, x1, y0, y1 = source_extent(lens, (f, f, pin_cx, pin_cy))
    hfov = np.degrees(np.arctan(pin_cx / f) + np.arctan((w - pin_cx) / f))
    vfov = np.degrees(np.arctan(pin_cy / f) + np.arctan((h - pin_cy) / f))
    print(f"\nUndistorted pinhole with no black border and >= {margin:.0f}px of raw-frame margin: "
          f"f={f} (samples raw x {x0:.0f}..{x1:.0f}, y {y0:.0f}..{y1:.0f}).")
    print("Paste into config_local.py CAMERA_INTRINSICS_LOCAL = {...} (this robot), or config.py "
          "CAMERA_INTRINSICS_BY_MODEL[<model>] (the model default):")
    print(f'        "fx": {f}, "fy": {f}, "cx": {pin_cx}, "cy": {pin_cy},')
    print(f'        "hfov_deg": {hfov:.1f}, "vfov_deg": {vfov:.1f},')
    print('        "lens": {')
    print(f'            "size": ({w}, {h}),')
    print(f'            "fx": {lens["fx"]!r}, "fy": {lens["fy"]!r}, "cx": {lens["cx"]!r}, "cy": {lens["cy"]!r},')
    print(f'            "dist": {lens["dist"]!r},')
    print("        },")


_LIVE_PAGE = (
    b"<html><body style='background:#111;color:#ddd;font-family:sans-serif;margin:8px'>"
    b"<img src='/stream' style='width:100%;max-width:960px'>"
    b"<pre id=s></pre><script>setInterval(()=>fetch('/status').then(r=>r.json())"
    b".then(j=>document.getElementById('s').textContent=JSON.stringify(j)),1000)</script></body></html>"
)


def _floats(text):
    return [float(v) for v in text.split(",") if v.strip()]


def cmd_live(args):
    import threading
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    from urllib.parse import parse_qs, urlparse

    import config as C
    from drivers.servo import servoMove
    from vision.pipeline import capture_bundle
    from vision.robotcamera import roboCamInit

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    picam = roboCamInit()
    if picam is None:
        print("ERROR: camera unavailable (is robot.service still running?)")
        sys.exit(1)
    time.sleep(3.0)
    from drivers.native_hub_proxy import NativeSensorHubProxy

    servos = NativeSensorHubProxy(prefix=C.ROBOSENSE_SHM_PREFIX, proximity_enable=False,
                                  distance_array_enable=False).servo_hat

    cols, rows = args.cols, args.rows
    pan0 = C.CAM_HOME_PAN_DEG if args.pan is None else args.pan
    tilt0 = C.CAM_HOME_TILT_DEG if args.tilt is None else args.tilt
    st = {"base": [pan0, tilt0], "saved": len(list(out.glob("lens_*.png"))), "jpeg": None, "gray": None,
          "ts": 0.0, "det": None, "det_ts": 0.0, "pts": [], "busy": False}
    cond = threading.Condition()
    move_lock = threading.Lock()
    stop = threading.Event()

    def set_head(pan, tilt):
        servoMove(servos, C.SERVO_TILT, tilt)
        servoMove(servos, C.SERVO_PAN, pan)

    def cam_loop():
        while not stop.is_set():
            try:
                gray = capture_bundle(picam, undistort=False).gray
            except Exception as exc:
                print(f"capture error: {exc}", flush=True)
                time.sleep(0.5)
                continue
            now = time.monotonic()
            img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            for x, y in st["pts"]:
                cv2.circle(img, (int(x), int(y)), 2, (255, 200, 0), -1)
            det = st["det"]
            found = det is not None and now - st["det_ts"] < 1.5
            if found:
                cv2.drawChessboardCorners(img, (cols, rows), det, True)
            label = "BOARD OK" if found else "no full board"
            colour = (0, 255, 0) if found else (0, 0, 255)
            cv2.putText(img, f"{label}   saved {st['saved']}", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
            with cond:
                st["gray"], st["ts"] = gray, now
                if ok:
                    st["jpeg"] = buf.tobytes()
                cond.notify_all()

    def det_loop():
        last = 0.0
        while not stop.is_set():
            with cond:
                cond.wait_for(lambda: st["ts"] > last or stop.is_set(), timeout=1.0)
                gray, last = st["gray"], st["ts"]
            if gray is None:
                continue
            found, corners = cv2.findChessboardCorners(gray, (cols, rows), FIND_FLAGS)
            st["det"] = corners if found else None
            st["det_ts"] = time.monotonic()

    def fresh_gray():
        t0 = time.monotonic() + 0.25
        with cond:
            cond.wait_for(lambda: st["ts"] > t0, timeout=5.0)
            return st["gray"]

    def save_if_board(gray):
        corners = find_corners(gray, cols, rows)
        if corners is None:
            return None
        pts = corners.reshape(-1, 2)
        cv2.imwrite(str(out / f"lens_{st['saved']:02d}.png"), gray)
        st["saved"] += 1
        st["pts"].extend(pts[::2].tolist())
        x0, y0 = pts.min(axis=0)
        x1, y1 = pts.max(axis=0)
        return [round(float(v)) for v in (x0, y0, x1, y1)]

    def do_sweep(pan_offs, tilt_offs, settle):
        results = []
        with move_lock:
            st["busy"] = True
            try:
                bp, bt = st["base"]
                for ti, dt in enumerate(tilt_offs):
                    for dp in (pan_offs if ti % 2 == 0 else pan_offs[::-1]):
                        set_head(bp + dp, bt + dt)
                        time.sleep(settle)
                        bbox = save_if_board(fresh_gray())
                        results.append({"pan": bp + dp, "tilt": bt + dt, "saved": bbox is not None, "bbox": bbox})
                        print(f"  pan {bp + dp:.1f} tilt {bt + dt:.1f}: {'saved ' + str(bbox) if bbox else 'no board'}",
                              flush=True)
                set_head(bp, bt)
            finally:
                st["busy"] = False
        return results

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _json(self, obj, code=200):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            q = {k: v[0] for k, v in parse_qs(u.query).items()}
            try:
                if u.path == "/":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.end_headers()
                    self.wfile.write(_LIVE_PAGE)
                elif u.path == "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                    self.end_headers()
                    last = 0.0
                    while not stop.is_set():
                        with cond:
                            cond.wait_for(lambda: st["ts"] > last or stop.is_set(), timeout=2.0)
                            last, jpg = st["ts"], st["jpeg"]
                        if jpg:
                            hdr = b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                            self.wfile.write(hdr % len(jpg))
                            self.wfile.write(jpg + b"\r\n")
                elif u.path == "/status":
                    self._json({"saved": st["saved"], "board_visible": st["det"] is not None,
                                "base_pan_tilt": st["base"], "busy": st["busy"]})
                elif u.path == "/snap":
                    bbox = save_if_board(fresh_gray())
                    self._json({"saved": bbox is not None, "bbox": bbox, "total": st["saved"]})
                elif u.path == "/head":
                    with move_lock:
                        st["base"] = [float(q["pan"]), float(q["tilt"])]
                        set_head(*st["base"])
                    self._json({"base_pan_tilt": st["base"]})
                elif u.path == "/sweep":
                    res = do_sweep(_floats(q.get("pan", args.pan_offsets)), _floats(q.get("tilt", args.tilt_offsets)),
                                   float(q.get("settle") or args.settle))
                    self._json({"saved_this_sweep": sum(r["saved"] for r in res), "total": st["saved"], "poses": res})
                elif u.path == "/quit":
                    self._json({"ok": True, "total": st["saved"]})
                    stop.set()
                    threading.Thread(target=server.shutdown, daemon=True).start()
                else:
                    self._json({"error": "not found"}, 404)
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as exc:
                print(f"handler error on {u.path}: {exc!r}", flush=True)
                self._json({"error": repr(exc)}, 500)

    set_head(pan0, tilt0)
    threading.Thread(target=cam_loop, daemon=True).start()
    threading.Thread(target=det_loop, daemon=True).start()
    server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    print(f"live view on http://<robot>:{args.port}/  head base pan {pan0} tilt {tilt0}  saving to {out}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        try:
            set_head(C.CAM_HOME_PAN_DEG, C.CAM_HOME_TILT_DEG)
        finally:
            time.sleep(0.5)
            picam.stop()
            picam.close()
    print(f"{st['saved']} frame(s) in {out}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("capture", "calibrate", "live"):
        sp = sub.add_parser(name)
        sp.add_argument("--cols", type=int, default=9, help="Inner corners per row. Default 9.")
        sp.add_argument("--rows", type=int, default=6, help="Inner corners per column. Default 6.")
        if name == "capture":
            sp.add_argument("--out", required=True, help="Directory to write frames into.")
            sp.add_argument("--count", type=int, default=25)
            sp.add_argument("--interval", type=float, default=4.0, help="Seconds between grabs.")
            sp.add_argument("--delay", type=int, default=8, help="Countdown before the first grab.")
            sp.set_defaults(fn=cmd_capture)
        elif name == "live":
            sp.add_argument("--out", required=True, help="Directory to write frames into (numbering continues).")
            sp.add_argument("--port", type=int, default=8099)
            sp.add_argument("--pan", type=float, default=None, help="Base pan servo angle. Default CAM_HOME_PAN_DEG.")
            sp.add_argument("--tilt", type=float, default=None,
                            help="Base tilt servo angle. Default CAM_HOME_TILT_DEG.")
            sp.add_argument("--pan-offsets", default="-10,-5,0,5,10", help="Servo-degree pan offsets per /sweep.")
            sp.add_argument("--tilt-offsets", default="-6,0,6", help="Servo-degree tilt offsets per /sweep.")
            sp.add_argument("--settle", type=float, default=0.8, help="Seconds to wait after each head move.")
            sp.set_defaults(fn=cmd_live)
        else:
            sp.add_argument("--dir", required=True, help="Directory of captured frames.")
            sp.add_argument("--square-mm", type=float, default=25.4)
            sp.add_argument("--full", action="store_true",
                            help="Also fit k3. Default fixes k3=0, which is safer for a ~52deg lens.")
            sp.set_defaults(fn=cmd_calibrate)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
