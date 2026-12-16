# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import html
import http.server
import json
import os
import re
import socket
import socketserver
import subprocess
import tempfile
import threading
import time
from pathlib import Path
from time import monotonic
from typing import Callable, Optional
from urllib.parse import parse_qs, urlparse

import cv2

import config as _config
from config import (
    BATTERY_STALE_SEC,
    IMU_ACCEL_AXIS_FORWARD,
    IMU_ACCEL_AXIS_LEFT,
    IMU_ACCEL_AXIS_UP,
    IMU_ACCEL_LSB_PER_G,
    JOG_KEEPALIVE_MS,
    MAP_DIR,
    MAP_SAVED_DIR,
    OPTICAL_FLOW_MIN_SQUAL,
    OPTICAL_FLOW_RESUME_SQUAL,
    PROXIMITY_EDGE_DISTANCE_CM,
    SCAN_STOP_DISTANCE_IN,
    STATE_MANUAL_MAP,
    WEB_HAZARD_STALE_SEC,
)
from cpu_health import get_cpu_status
from cpu_usage import CpuUsageSampler
from drivers.hazard import classify_sensor_states
from mapping.camera_overlay import draw_distance_array_overlay
from mapping.map2d import read_persisted_tag_marks
from mem_health import get_mem_status
from robot_jog import jog_allowed
from robot_logging import get_logger
from robot_speech import get_listening_flag, get_volume
from vision.edgetpu import BACKEND_CORAL, coral_present
from vision.stream_encoding import encode_stream_jpeg
from vision.undistort import undistort_image

logger = get_logger("web/server")

#: Same relative path map2d.py's SimpleMapper.save()/maybe_save() write to -- both this server and
#: the mapper assume repo root as CWD, which is how robotmain.py is started (see the skill docs).
_MAP_PNG_PATH = "maps/latest_map.png"


def _read_map_meta():
    """Read maps/current/meta.json (Workstream A's non-authoritative human-debugging sibling of
    map.npz) for the /map.json endpoint. Never raises -- returns None if no map is saved yet or the
    file can't be parsed, same fail-closed shape as read_persisted_tag_marks/read_persisted_grid.
    This process cannot read the live mapper's state directly under PROC_MAPPING_PROCESS (see
    map2d.py's D-14(a) note), and meta.json is exactly the summary a web display needs -- no reason
    to touch the (potentially large) grid array just to report cols/rows/pose."""
    meta_path = os.path.join(MAP_DIR, "meta.json")
    try:
        with open(meta_path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None

#: Directions each jog pad accepts. Validated server-side so a hand-rolled URL cannot inject an
#: arbitrary FIFO token.
_JOG_DRIVE_DIRECTIONS = ("fwd", "rev", "cw", "ccw", "stop")
_JOG_CAM_DIRECTIONS = ("up", "down", "left", "right", "center", "stop")

#: Same charset test_injector.py's MAP_NAME_ARG_RE enforces for MAP_SAVE/MAP_LOAD (which
#: robotmain.py builds a MAP_SAVED_DIR/<name> filesystem path out of) -- validated here too so a
#: hand-rolled URL can't inject an arbitrary FIFO token or a path-traversal-shaped name.
_MAP_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$")

#: Human-readable names for the main-state ids, so the UI can say WHY the pads are disabled.
#: Derived from config's STATE_<NAME> = <id> constants rather than hand-listed: the hand-written
#: table stopped at SECURITY (7), so MAP_SPACE / EXPLORE / GOTO showed as "?" in the web UI
#: (2026-09-25), and any state added later would have repeated that.
_STATE_NAMES = {
    value: name[len("STATE_"):]
    for name, value in vars(_config).items()
    if name.startswith("STATE_") and isinstance(value, int) and not isinstance(value, bool)
}


def _state_name(state) -> str:
    """Human-readable main-state name, tolerating a missing or non-int state.

    `_main_state()` returns None when robotmain supplied no getter (or the getter raised), so this
    must not assume an int key. (2026-07-31)
    """
    if state is None:
        return "?"
    try:
        return _STATE_NAMES.get(int(state), "?")
    except (TypeError, ValueError):
        return "?"


def _floor_sensor_payload(hub) -> dict:
    """Live per-sensor state of the two downward-pitched VL53L4CDs, for the web readout.

    These are the FLOOR sensors -- low, pitched 45 deg down. Their job is cliffs, plus a short-range
    obstacle backstop; they are not a wall sensor and the page must not imply otherwise. Classified
    by `drivers.hazard.classify_sensor_states`, which shares its predicates with the motion gate, so
    the readout and the gate cannot disagree about a given sensor.

    Staleness reads as no-data rather than a plausible number: a frozen sensor thread must never
    paint a confident distance. Proximity age was measured at 300-330ms under motion before it got
    its own thread (2026-08-01), so this guard is not hypothetical.
    """
    payload: dict = {"floor_ok": False, "floor": {}}
    if hub is None:
        return payload
    try:
        prox = hub.latest_proximity()
        age = hub.latest_proximity_age_sec()
    except Exception:
        return payload
    if prox is None or age is None or float(age) > float(WEB_HAZARD_STALE_SEC):
        return payload

    payload["floor_ok"] = True
    payload["floor"] = classify_sensor_states(
        prox,
        edge_distance_cm=float(PROXIMITY_EDGE_DISTANCE_CM),
        stop_distance_cm=float(SCAN_STOP_DISTANCE_IN) * 2.54,
    )
    return payload


def _battery_payload(hub) -> dict:
    """Battery status for the web readout. Not yet wired to the robot (2026-08-05) -- the driver
    disables itself if nothing answers on the bus, and this just reports `battery_ok: False` in
    that case rather than guessing.

    Staleness uses BATTERY_STALE_SEC, not WEB_HAZARD_STALE_SEC: the latter is tuned for a fast
    safety-relevant stream (floor sensors), and battery updates at BATTERY_POLL_HZ (<=1Hz), so
    reusing that threshold would flicker "--" on every ordinary poll gap.
    """
    payload: dict = {"battery_ok": False, "battery": {}}
    if hub is None:
        return payload
    try:
        battery = hub.latest_battery()
        age = hub.latest_battery_age_sec()
    except Exception:
        return payload
    if battery is None or age is None or float(age) > float(BATTERY_STALE_SEC):
        return payload
    payload["battery_ok"] = True
    payload["battery"] = {
        "voltage_v": float(battery.get("voltage_v", 0.0)),
        "voltage_raw_v": float(battery.get("voltage_raw_v", 0.0)),
        "current_a": float(battery.get("current_a", 0.0)),
        "power_w": float(battery.get("power_w", 0.0)),
        "percent": battery.get("percent"),
    }
    return payload


def _sensor_status_payload(hub) -> dict:
    """Per-device sensor health for `robo get-status` and the web page ("L", "R", "ENC", "IMU", "8x8", "SRV", and
    "FLOW" when the optical flow sensor is enabled -> bool); the battery monitor has its own readout. Empty
    when the hub can't say."""
    try:
        status = hub.sensor_status(WEB_HAZARD_STALE_SEC) if hub is not None else {}
    except Exception:
        status = {}
    return {"sensors": status}


def _flow_payload(hub, estimator) -> dict:
    """Optical flow for the web page, only when the robot's robosense TOML enables the sensor: `used` (the pose's
    travel is coming from flow right now), `for_travel` (OPTICAL_FLOW_ODOMETRY), and `squal`, the newest sample's
    surface quality (None when there is no fresh sample), with the band that gates it: flow stops below `min_squal`
    and resumes at `resume_squal`."""
    try:
        if hub is None or not hasattr(hub, "optical_flow_state") or hub.optical_flow_state() is None:
            return {}
        sample = hub.latest_optical_flow()
        age = hub.latest_optical_flow_age_sec()
        state = estimator.flow_state() if estimator is not None else {}
    except Exception:
        return {}
    fresh = sample is not None and age is not None and float(age) <= float(WEB_HAZARD_STALE_SEC)
    for_travel = bool(state.get("for_travel"))
    return {"flow": {
        "used": for_travel and bool(state.get("ok")),
        "for_travel": for_travel,
        "squal": int(sample.get("squal", 0)) if fresh and sample is not None else None,
        "min_squal": int(OPTICAL_FLOW_MIN_SQUAL),
        "resume_squal": int(OPTICAL_FLOW_RESUME_SQUAL),
    }}


def _send_fifo_token(token: str) -> bool:
    """Write a command token to the same FIFO the `robo` CLI uses, so web buttons and the CLI share
    one command path (read by test_injector -> robotmain). Non-blocking: fails cleanly if no reader
    (robotmain not running) instead of hanging the HTTP handler. (2026-07-24)"""
    path = os.getenv("ROBO_CMD_FIFO", os.path.join(tempfile.gettempdir(), "robo_cmd.pipe"))
    try:
        fd = os.open(path, os.O_WRONLY | os.O_NONBLOCK)
    except OSError:
        return False
    try:
        os.write(fd, (token + "\n").encode())
        return True
    except OSError:
        return False
    finally:
        os.close(fd)


def _git_version() -> str:
    """`branch @ short-hash` (with a trailing `*` if the working tree is dirty) for the checkout this
    code was loaded from. Read once at import, so it names the code actually running rather than
    whatever is checked out now."""
    repo = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

    def git(*args: str) -> str:
        return subprocess.run(
            ["git", *args], cwd=repo, capture_output=True, text=True, timeout=5, check=True
        ).stdout.strip()

    try:
        branch = git("rev-parse", "--abbrev-ref", "HEAD")
        short = git("rev-parse", "--short", "HEAD")
        dirty = bool(git("status", "--porcelain", "--untracked-files=no"))
    except (OSError, subprocess.SubprocessError):
        return "version unknown"
    return "%s @ %s%s" % (branch, short, "*" if dirty else "")


def _restart_service() -> bool:
    """Queue a restart of robot.service. --no-block hands the job to systemd and returns at once,
    so the restart still completes after systemd kills this process (which hosts the web server)
    as part of stopping the service."""
    try:
        subprocess.Popen(
            ["systemctl", "--user", "--no-block", "restart", "robot.service"],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
    except OSError:
        return False
    return True


def _send_relocalize() -> bool:
    """`relocalize` is one of command_catalog.py's group-3 tokens: it only dispatches while the
    robot is in the idle "waiting for a command" state, which only WAKEUP enters. Mirror the `robo
    relocalize` CLI's own WAKEUP; sleep 0.25; RELOCALIZE sequence exactly, so the web button behaves
    the same as the CLI instead of silently no-op'ing whenever the robot isn't already in that
    window."""
    if not _send_fifo_token("WAKEUP"):
        return False
    time.sleep(0.25)
    return _send_fifo_token("RELOCALIZE")


def _send_map_start() -> bool:
    """`MAP` is another of command_catalog.py's group-3 tokens: it only dispatches while the robot
    is in the idle "waiting for a command" state, which only WAKEUP enters. Mirror the `robo map`
    CLI's own WAKEUP; sleep 0.25; MAP sequence, same shape as _send_relocalize above."""
    if not _send_fifo_token("WAKEUP"):
        return False
    time.sleep(0.25)
    return _send_fifo_token("MAP")


def _send_explore_start() -> bool:
    """`EXPLORE` is another of command_catalog.py's group-3 tokens: it only dispatches while the
    robot is in the idle "waiting for a command" state, which only WAKEUP enters. Mirror the `robo
    explore` CLI's own WAKEUP; sleep 0.25; EXPLORE sequence, same shape as _send_map_start above."""
    if not _send_fifo_token("WAKEUP"):
        return False
    time.sleep(0.25)
    return _send_fifo_token("EXPLORE")


def _send_manual_map_start() -> bool:
    """`MANUAL_MAP` is a group-3 token like EXPLORE: WAKEUP; sleep 0.25; MANUAL_MAP, same as `robo
    manual-map`."""
    if not _send_fifo_token("WAKEUP"):
        return False
    time.sleep(0.25)
    return _send_fifo_token("MANUAL_MAP")


def _send_halloween_start() -> bool:
    """`HALLOWEEN` is a group-3 token like EXPLORE: WAKEUP; sleep 0.25; HALLOWEEN, same as `robo
    halloween`."""
    if not _send_fifo_token("WAKEUP"):
        return False
    time.sleep(0.25)
    return _send_fifo_token("HALLOWEEN")


def _send_follow_start(token: str) -> bool:
    """`FOLLOW_ME` / `COME_HERE` (and DANCE, SCAN, SECURITY, DOCK) are group-3 tokens like EXPLORE: WAKEUP; sleep
    0.25; token, same as `robo follow-me` / `robo come-here`."""
    if not _send_fifo_token("WAKEUP"):
        return False
    time.sleep(0.25)
    return _send_fifo_token(token)


def _list_saved_maps() -> list[str]:
    """Names under MAP_SAVED_DIR that look like a real `robo map --save <name>` snapshot (a
    directory containing map.npz), sorted -- same shape as `robo map --list`'s local directory
    read (no FIFO, no robot.service dependency), just JSON instead of stdout."""
    try:
        entries = os.listdir(MAP_SAVED_DIR)
    except OSError:
        return []
    return sorted(
        name
        for name in entries
        if os.path.exists(os.path.join(MAP_SAVED_DIR, name, "map.npz"))
    )


class VideoFrameBuffer:
    """Thread-safe container for the latest annotated camera frame."""

    def __init__(self):
        self._lock = threading.Lock()
        self._jpeg: bytes | None = None
        self._updated_at: float = 0.0
        # Optional callable(bgr) -> bgr applied to every frame before JPEG encoding.
        # The stream server sets this to inject the toggleable 8x8 ToF overlay.
        self.annotate: Optional[Callable] = None

    def put(self, frame) -> None:
        if frame is None:
            return
        bgr = _to_bgr(frame)
        annotate = self.annotate
        if annotate is not None:
            try:
                bgr = annotate(bgr)
            except Exception:
                pass
        jpeg = encode_stream_jpeg(bgr)
        if jpeg is None:
            return
        with self._lock:
            self._jpeg = jpeg
            self._updated_at = monotonic()

    def put_jpeg(self, jpeg: bytes | None) -> None:
        """Accept already-encoded JPEG bytes directly, bypassing annotate()/imencode().

        For the stage-4 vision process (see config.py PROC_VISION_PROCESS): it already composites
        its own overlays (apriltag/face boxes) and encodes before publishing, so re-encoding here
        would be redundant work with no visual benefit. NOTE: the ToF ring overlay this buffer
        normally injects via `annotate` is NOT applied to frames arriving this way in shadow mode --
        the vision process does not yet attach to the i2c metadata slot to get that data (explicit
        follow-up work, see the vision-process-split plan).
        """
        if not jpeg:
            return
        with self._lock:
            self._jpeg = jpeg
            self._updated_at = monotonic()

    def get_jpeg(self) -> bytes | None:
        with self._lock:
            return self._jpeg

    def age_sec(self) -> float:
        with self._lock:
            if self._updated_at == 0.0:
                return 1e9
            return monotonic() - self._updated_at


def _to_bgr(frame):
    if len(frame.shape) == 2:
        return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    ch = frame.shape[2]
    if ch == 4:
        return cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
    return frame


# The control page. {HOSTNAME} and {VERSION} are filled in once at import.
_HTML_TEMPLATE = (Path(__file__).parent / "static" / "index.html").read_bytes()

_HTML = _HTML_TEMPLATE.replace(b"{HOSTNAME}", socket.gethostname().encode()).replace(
    b"{VERSION}", html.escape(_git_version()).encode()
)


class MjpegStreamServer:
    def __init__(
        self,
        frame_buffer: VideoFrameBuffer,
        port: int,
        fps: float,
        picam=None,
        vision_proxy=None,
        sensor_hub=None,
        get_main_state=None,
        power_outputs=None,
        motion_estimator=None,
    ):
        self._buffer = frame_buffer
        self._port = port
        self._interval = 1.0 / max(fps, 0.1)
        self._picam = picam
        self._vision_proxy = vision_proxy
        self._sensor_hub = sensor_hub
        # Closure over robotmain's `mainState` global, same pattern as start_sensor_telemetry_loop.
        # Used only to tell the browser whether to enable the jog pads -- the AUTHORITATIVE
        # idle-only check is in the main loop, which is the only place that can safely make it.
        self._get_main_state = get_main_state
        # drivers/power_outputs.PowerOutputs, read for the laser button's state. Switching goes
        # through the FIFO like every other command.
        self._power_outputs = power_outputs
        # mapping/motion_estimator.MotionEstimator, read for whether the pose's travel comes from optical flow.
        self._motion_estimator = motion_estimator
        self._overlay_on = False
        # CPU busy % is a delta between two /proc/stat reads, so the sampler lives here and /status
        # reuses the last sample for a second rather than shrinking the interval when two pages poll.
        self._cpu_sampler = CpuUsageSampler(window_samples=1)
        self._cpu_lock = threading.Lock()
        self._cpu_sample: Optional[dict] = None
        self._cpu_sample_mono = 0.0
        # Inject the (toggleable) 8x8 ToF overlay into every frame the buffer encodes.
        frame_buffer.annotate = self._maybe_overlay

    def _main_state(self):
        getter = self._get_main_state
        if getter is None:
            return None
        try:
            return getter()
        except Exception:
            return None

    def _jog_ok(self) -> bool:
        state = self._main_state()
        if state is None:
            return False
        return jog_allowed(state)

    def _cpu_busy_percent(self) -> Optional[float]:
        with self._cpu_lock:
            now = monotonic()
            if self._cpu_sample is None or now - self._cpu_sample_mono >= 1.0:
                sample = self._cpu_sampler.sample()
                if sample is not None or self._cpu_sample is None:
                    self._cpu_sample = sample
                self._cpu_sample_mono = now
            sample = self._cpu_sample
        return None if sample is None else float(sample["avg"])  # type: ignore[arg-type]

    def _status_payload(self) -> dict:
        """Slow-changing numbers for the video status overlay (tilt/floor/battery ride on /imu)."""
        cpu = get_cpu_status()
        mem = get_mem_status()
        accel = self._vision_proxy.latest_accel() if self._vision_proxy is not None else {}
        return {
            "cpu_percent": self._cpu_busy_percent(),
            "cpu": cpu,
            "ram_percent": mem.get("used_percent"),
            "coral": {
                "on": BACKEND_CORAL in (accel.get("person"), accel.get("face")),
                "present": coral_present(),
                "person": accel.get("person"),
                "face": accel.get("face"),
            },
        }

    def _laser_state(self) -> dict:
        outputs = self._power_outputs
        if outputs is None or "laser" not in outputs.names():
            return {"present": False, "on": False}
        return {"present": True, "on": bool(outputs.states().get("laser"))}

    def _maybe_overlay(self, bgr):
        if not self._overlay_on or self._sensor_hub is None:
            return bgr
        try:
            da = self._sensor_hub.latest_distance_array()
            if da:
                return draw_distance_array_overlay(bgr, da)
        except Exception:
            pass
        return bgr

    def start(self) -> None:
        threading.Thread(target=self._idle_capture_loop, daemon=True).start()
        threading.Thread(target=self._serve, daemon=True).start()

    def _idle_capture_loop(self) -> None:
        """Refreshes the stream buffer from whichever frame source is active.

        Legacy path (self._picam set): only captures when no behavior has ALREADY pushed a fresher
        frame via frame_buffer.put() -- staleness-gated at 2x the interval so this loop doesn't
        fight a behavior that's keeping the buffer fresh on its own, and only pays for a camera
        capture when nothing else has recently.

        Stage 4 path (self._vision_proxy set): this loop is the ONLY producer -- no behavior calls
        frame_buffer.put() when vision_proxy is active (see behaviors/*.py) -- and
        latest_frame_jpeg() is a cheap shared-memory read, not a camera capture, so there is no
        reason to stagger it. Pulling every tick makes the served rate actually track
        VIDEO_STREAM_FPS; the old staleness gate applied here too and silently halved it (a
        frame was only pulled once age exceeded 2x the interval).
        """
        if self._picam is None and self._vision_proxy is None:
            return
        while True:
            try:
                if self._picam is not None:
                    if self._buffer.age_sec() > self._interval * 2:
                        self._buffer.put(undistort_image(self._picam.capture_array()))
                elif self._vision_proxy is not None:
                    self._buffer.put_jpeg(self._vision_proxy.latest_frame_jpeg())
            except Exception:
                pass
            time.sleep(self._interval)

    def _serve(self) -> None:
        buffer = self._buffer
        interval = self._interval
        srv = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def _send_json(self, obj):
                body = json.dumps(obj).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-cache, no-store")
                self.end_headers()
                self.wfile.write(body)

            def _send_jog(self, token_prefix, direction, allowed):
                """Validate a jog direction and forward it to the FIFO.

                The idle gate here is a CONVENIENCE: it gives the UI an immediate reason and avoids
                pointless FIFO traffic. It is not the guarantee -- a stale page or a hand-rolled
                curl is still refused by the authoritative check in robotmain's dispatch. A `stop`
                is always forwarded regardless of state; refusing to stop would be backwards.
                """
                if direction not in allowed:
                    self.send_response(400)
                    self.end_headers()
                    return
                if direction != "stop" and not srv._jog_ok():
                    self._send_json(
                        {"ok": False, "reason": "not_idle", "state_name": _state_name(srv._main_state())}
                    )
                    return
                self._send_json({"ok": _send_fifo_token("%s %s" % (token_prefix, direction.upper()))})

            def do_GET(self):
                parsed = urlparse(self.path)
                path = parsed.path
                query = parse_qs(parsed.query)

                if path == "/stop":
                    # Unconditional, like `robo stop` -- STOP is a group-2 (unconditional/
                    # primitive) token, runs regardless of state, no WAKEUP needed. Deliberately
                    # forwarded with no idle-gate or other check in front of it: this is the panic
                    # button, refusing to send it would be exactly backwards.
                    self._send_json({"ok": _send_fifo_token("STOP")})
                elif path in ("/", "/index.html"):
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.send_header("Content-Length", str(len(_HTML)))
                    self.end_headers()
                    self.wfile.write(_HTML)
                elif path == "/imu":
                    hub = srv._sensor_hub
                    d = hub.latest_imu() if hub is not None else None
                    state = srv._main_state()
                    common = {
                        "state": state if state is not None else -1,
                        "state_name": _state_name(state),
                        "jog_ok": srv._jog_ok(),
                        "keepalive_ms": int(JOG_KEEPALIVE_MS),
                    }
                    common.update(_floor_sensor_payload(hub))
                    common.update(_battery_payload(hub))
                    common.update(_sensor_status_payload(hub))
                    common.update(_flow_payload(hub, srv._motion_estimator))
                    if d is not None:
                        # Raw IMU heading is +=CCW (standard math convention, confirmed on hardware
                        # -- see AGENTS.md's IMU sign-convention note), while `robo spin`'s command
                        # argument and everyone's everyday notion of a compass/clock both treat
                        # +=CW. Negate here so the WEB DISPLAY (and only the web display -- nothing
                        # internal to navigation/odometry reads this endpoint) matches that
                        # intuition: turning right makes the number count up. Python's `%` on a
                        # negative dividend already returns a non-negative result against a positive
                        # divisor, so this still wraps cleanly to [0, 360). (2026-08-05)
                        total = -float(d.get("heading_deg_total", d.get("heading_deg", 0.0)))
                        payload = {
                            "ok": True,
                            "heading_deg": total % 360.0,
                            "total_deg": total,
                            # Tip-over state (report-only; it gates nothing).
                            "tip_state": str(d.get("tip_state", "unknown")),
                            "tilt_deg": float(d.get("tilt_deg", 0.0)),
                            "tip_ok": bool(d.get("tip_ok", False)),
                        }
                        payload.update(common)
                        self._send_json(payload)
                    else:
                        payload = {"ok": False, "heading_deg": 0.0, "tip_state": "unknown", "tilt_deg": 0.0}
                        payload.update(common)
                        self._send_json(payload)
                elif path == "/imu/accel":
                    # Axis-map calibration instrument: raw counts, scaled g, and the mapped chassis
                    # frame side by side. Read-only, no FIFO write, no motion. Use it to confirm the
                    # IMU_ACCEL_AXIS_* signs -- see the bench procedure in config.py.
                    hub = srv._sensor_hub
                    d = hub.latest_imu() if hub is not None else None
                    if d is None:
                        self._send_json({"ok": False})
                    else:
                        ax, ay, az = int(d.get("ax", 0)), int(d.get("ay", 0)), int(d.get("az", 0))
                        self._send_json(
                            {
                                "ok": True,
                                "ax_raw": ax,
                                "ay_raw": ay,
                                "az_raw": az,
                                "ax_g": ax / float(IMU_ACCEL_LSB_PER_G),
                                "ay_g": ay / float(IMU_ACCEL_LSB_PER_G),
                                "az_g": az / float(IMU_ACCEL_LSB_PER_G),
                                "fx": float(d.get("tip_fx", 0.0)),
                                "fy": float(d.get("tip_fy", 0.0)),
                                "fz": float(d.get("tip_fz", 0.0)),
                                "tilt_deg": float(d.get("tilt_deg", 0.0)),
                                "tip_state": str(d.get("tip_state", "unknown")),
                                "tip_ok": bool(d.get("tip_ok", False)),
                                "axis_map": {
                                    "forward": list(IMU_ACCEL_AXIS_FORWARD),
                                    "left": list(IMU_ACCEL_AXIS_LEFT),
                                    "up": list(IMU_ACCEL_AXIS_UP),
                                },
                            }
                        )
                elif path == "/imu/reset":
                    self._send_json({"ok": _send_fifo_token("IMU_RESET")})
                elif path == "/imu/recal":
                    self._send_json({"ok": _send_fifo_token("IMU_RECAL")})
                elif path == "/volume":
                    # Read straight from the mixer (like /cpu), not through the FIFO -- this is a
                    # status read, not a command, so there is no reason to round-trip through
                    # robotmain for it.
                    volume = get_volume()
                    self._send_json({"ok": volume is not None, "volume": volume if volume is not None else 0})
                elif path == "/volume/set":
                    raw = (query.get("value") or [""])[0]
                    try:
                        value = int(raw)
                    except ValueError:
                        value = None
                    if value is None or value < 0 or value > 100:
                        self._send_json({"ok": False, "reason": "bad_value"})
                    else:
                        # Through the FIFO, like every other write here: one command path shared
                        # with `robo volume` and the OpenAI voice agent, not a second implementation
                        # that could drift from it.
                        self._send_json({"ok": _send_fifo_token("VOLUME %d" % value)})
                elif path == "/listen":
                    # Status read straight from the shared flag (this server runs in robotmain's
                    # process), like /volume reads the mixer.
                    listening = get_listening_flag()
                    self._send_json(
                        {"ok": listening is not None, "listening": bool(listening and listening.enabled())}
                    )
                elif path == "/listen/set":
                    raw = (query.get("on") or [""])[0].strip().lower()
                    if raw in ("1", "on", "true"):
                        self._send_json({"ok": _send_fifo_token("LISTEN ON")})
                    elif raw in ("0", "off", "false"):
                        self._send_json({"ok": _send_fifo_token("LISTEN OFF")})
                    else:
                        self._send_json({"ok": False, "reason": "bad_value"})
                elif path == "/cpu":
                    status = get_cpu_status()
                    payload: dict[str, object] = {"ok": status.get("temp_c") is not None}
                    payload.update(status)
                    self._send_json(payload)
                elif path == "/status":
                    self._send_json(srv._status_payload())
                elif path == "/restart":
                    self._send_json({"ok": _restart_service()})
                elif path == "/relocalize":
                    self._send_json({"ok": _send_relocalize()})
                elif path == "/map/start":
                    self._send_json({"ok": _send_map_start()})
                elif path == "/map/clear":
                    self._send_json({"ok": _send_fifo_token("MAP_CLEAR")})
                elif path == "/map/save":
                    name = (query.get("name") or [""])[0]
                    if not _MAP_NAME_RE.match(name):
                        self._send_json({"ok": False, "reason": "bad_name"})
                    else:
                        self._send_json({"ok": _send_fifo_token("MAP_SAVE %s" % name)})
                elif path == "/map/load":
                    name = (query.get("name") or [""])[0]
                    if not _MAP_NAME_RE.match(name):
                        self._send_json({"ok": False, "reason": "bad_name"})
                    else:
                        self._send_json({"ok": _send_fifo_token("MAP_LOAD %s" % name)})
                elif path == "/map/list":
                    self._send_json({"ok": True, "maps": _list_saved_maps()})
                elif path == "/explore/start":
                    self._send_json({"ok": _send_explore_start()})
                elif path == "/scan/start":
                    self._send_json({"ok": _send_follow_start("SCAN")})
                elif path == "/security/start":
                    self._send_json({"ok": _send_follow_start("SECURITY")})
                elif path == "/manual-map/start":
                    self._send_json({"ok": _send_manual_map_start()})
                elif path == "/dock/start":
                    self._send_json({"ok": _send_follow_start("DOCK")})
                elif path == "/dance/start":
                    self._send_json({"ok": _send_follow_start("DANCE")})
                elif path == "/halloween/start":
                    self._send_json({"ok": _send_halloween_start()})
                elif path == "/follow-me/start":
                    self._send_json({"ok": _send_follow_start("FOLLOW_ME")})
                elif path == "/come-here/start":
                    self._send_json({"ok": _send_follow_start("COME_HERE")})
                elif path == "/scan360":
                    # Convenience gate only -- robotmain refuses SCAN360 outside manual-map itself.
                    state = srv._main_state()
                    if state is None or int(state) != int(STATE_MANUAL_MAP):
                        self._send_json({"ok": False, "reason": "not_manual_map"})
                    else:
                        self._send_json({"ok": _send_fifo_token("SCAN360")})
                elif path == "/jog/drive":
                    self._send_jog("JOG", (query.get("dir") or [""])[0].lower(), _JOG_DRIVE_DIRECTIONS)
                elif path == "/jog/cam":
                    self._send_jog("CAM", (query.get("dir") or [""])[0].lower(), _JOG_CAM_DIRECTIONS)
                elif path == "/overlay/toggle":
                    srv._overlay_on = not srv._overlay_on
                    if srv._vision_proxy is not None:
                        # Stage 4: the overlay is composited in the vision process now (it owns the
                        # frame), not here -- forward the toggle so one button controls both paths.
                        srv._vision_proxy.set_overlay(srv._overlay_on)
                    self._send_json({"on": srv._overlay_on})
                elif path == "/overlay/state":
                    self._send_json({"on": srv._overlay_on})
                elif path == "/focus":
                    proxy = srv._vision_proxy
                    focus, ts = proxy.latest_focus() if proxy is not None else (None, None)
                    self._send_json({"ok": focus is not None, "focus": focus, "ts": ts})
                elif path == "/laser/state":
                    self._send_json(srv._laser_state())
                elif path == "/laser/toggle":
                    # Unconditional, like `robo laser`: OUTPUT is a switched supply, not motion.
                    # The reply is the state asked for; /laser/state confirms it.
                    state = srv._laser_state()
                    if not state["present"]:
                        self._send_json({"ok": False, "present": False, "on": False})
                    else:
                        on = not state["on"]
                        ok = _send_fifo_token("OUTPUT laser %s" % ("on" if on else "off"))
                        self._send_json({"ok": ok, "present": True, "on": on if ok else state["on"]})
                elif path == "/map":
                    # Read-fresh-from-disk each request rather than caching in memory: the mapper
                    # (a separate thread/process) rewrites this file on its own schedule
                    # (MAP_RENDER_EVERY_SEC, atomically), and a plain re-fetched <img> is simpler and more
                    # robust than trying to push updates, at the 1Hz cadence this is polled at.
                    try:
                        with open(_MAP_PNG_PATH, "rb") as f:
                            png = f.read()
                    except OSError:
                        self.send_response(404)
                        self.end_headers()
                    else:
                        self.send_response(200)
                        self.send_header("Content-Type", "image/png")
                        self.send_header("Content-Length", str(len(png)))
                        self.send_header("Cache-Control", "no-cache, no-store")
                        self.end_headers()
                        self.wfile.write(png)
                elif path == "/map.json":
                    # Metadata for a page that wants to draw its own overlays/legend without
                    # re-parsing the PNG (Workstream F). Reads meta.json + the persisted tag marks
                    # off disk -- same D-14(a) shape as /map above, no mapper IPC.
                    meta = _read_map_meta()
                    if meta is None:
                        self._send_json({"ok": False, "reason": "no map saved yet"})
                    else:
                        tags = read_persisted_tag_marks()
                        self._send_json({
                            "ok": True,
                            "width_cm": meta.get("width_cm"),
                            "height_cm": meta.get("height_cm"),
                            "cell_cm": meta.get("cell_cm"),
                            "cols": meta.get("cols"),
                            "rows": meta.get("rows"),
                            "origin_col": meta.get("origin_col"),
                            "origin_row": meta.get("origin_row"),
                            "pose": meta.get("pose"),
                            "tags": list(tags.values()),
                            "format_version": meta.get("format_version"),
                            "timestamp": meta.get("timestamp"),
                        })
                elif path == "/stream":
                    self.send_response(200)
                    self.send_header(
                        "Content-Type", "multipart/x-mixed-replace; boundary=frame"
                    )
                    self.send_header("Cache-Control", "no-cache, no-store")
                    self.end_headers()
                    try:
                        while True:
                            jpeg = buffer.get_jpeg()
                            if jpeg is not None:
                                self.wfile.write(
                                    b"--frame\r\n"
                                    b"Content-Type: image/jpeg\r\n"
                                    b"Content-Length: " + str(len(jpeg)).encode() + b"\r\n"
                                    b"\r\n"
                                    + jpeg
                                    + b"\r\n"
                                )
                                self.wfile.flush()
                            time.sleep(interval)
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                elif path == "/snapshot.jpg":
                    # Single-frame sibling of /stream for callers that just want one JPEG
                    # (e.g. an external agent polling over HTTP) without parsing multipart
                    # MJPEG. Same buffer, same frame a /stream viewer would see right now.
                    jpeg = buffer.get_jpeg()
                    if jpeg is None:
                        self.send_response(503)
                        self.end_headers()
                    else:
                        self.send_response(200)
                        self.send_header("Content-Type", "image/jpeg")
                        self.send_header("Content-Length", str(len(jpeg)))
                        self.send_header("Cache-Control", "no-cache, no-store")
                        self.end_headers()
                        self.wfile.write(jpeg)
                else:
                    self.send_response(404)
                    self.end_headers()

        class _ReuseServer(socketserver.ThreadingTCPServer):
            allow_reuse_address = True

        try:
            with _ReuseServer(("", self._port), Handler) as server:
                server.serve_forever()
        except Exception as exc:
            logger.error("stream server failed to start on port %s: %s", self._port, exc)
