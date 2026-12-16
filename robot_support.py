# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import os
import subprocess
from datetime import datetime
from pathlib import Path
from time import monotonic

import cv2

from config import (
    BATTERY_ALERT_ENABLE,
    BATTERY_ALERT_REARM_PCT,
    BATTERY_REFUSE_COMMANDS_PERCENT,
    BATTERY_RETURN_HOME_CONSECUTIVE,
    BATTERY_RETURN_HOME_ENABLE,
    BATTERY_RETURN_HOME_PCT,
    BATTERY_SHUTDOWN_ENABLE,
    BATTERY_SHUTDOWN_PERCENT,
    BATTERY_TOO_LOW_TO_MOVE_PCT,
    NTFY_SERVER,
    SECURITY_ALERT_DIR,
    SECURITY_ALERT_HOOK,
)
from robot_logging import get_logger
from robot_speech import speak
from vision.pipeline import ImageBundle, bundle_from_image, capture_bundle

logger = get_logger("support")

REPO_ROOT = Path(__file__).resolve().parent


def print_date_time():
    date = datetime.now()
    logger.info("*******************")
    logger.info("*******************")
    logger.info("*******************")
    logger.info(date.strftime("%a %d %b %Y, %I:%M%p"))


def speak_status(text: str, piper_text: str | None = None, piper_length_scale: float | None = None):
    safe_text = str(text).replace('"', "")
    speak(safe_text, piper_text=piper_text, piper_length_scale=piper_length_scale)


def require_camera(mode_label, *, picam=None, vision_proxy=None):
    if picam is not None:
        return True
    # Stage 4 (PROC_VISION_PROCESS): the camera lives in the vision process, so picam is always
    # None here by design -- is_publishing() is the real "is the camera actually working" signal
    # (it means the child has published within the last few seconds, which it can only do if
    # roboCamInit() succeeded and capture_array() keeps working). Just checking `is not None` on
    # the proxy would fail open against a vision process whose camera never came up.
    if vision_proxy is not None and vision_proxy.is_publishing():
        return True
    logger.warning("%s: camera unavailable", mode_label)
    speak_status(f"{mode_label} unavailable")
    return False


def has_proximity_hardware(sensor_hub=None):
    return bool(sensor_hub is not None and getattr(sensor_hub, "proximity_enable", False))


def require_mode_hardware(
    mode_label,
    *,
    picam=None,
    sensorHub=None,
    vision_proxy=None,
    require_camera_hw=False,
    require_proximity_hw=False,
):
    if require_camera_hw and not require_camera(mode_label, picam=picam, vision_proxy=vision_proxy):
        return False
    if require_proximity_hw and not has_proximity_hardware(sensorHub):
        logger.warning("%s: proximity hardware unavailable", mode_label)
        speak_status(f"{mode_label} unavailable")
        return False
    return True


def battery_percent_reading(sensor_hub=None):
    """Latest valid battery percent, or None if unavailable/invalid.

    A missing or invalid sample must never be treated as 0% -- that would fail dangerously by
    refusing every motion command (or triggering a poweroff) the instant the battery monitor itself
    goes offline, rather than only when the battery genuinely is low.
    """
    if sensor_hub is None:
        return None
    battery = sensor_hub.latest_battery()
    if not battery or not battery.get("valid"):
        return None
    percent = battery.get("percent")
    return float(percent) if percent is not None else None


def battery_low_for_motion(sensor_hub=None) -> bool:
    """True only on a valid reading at/below BATTERY_REFUSE_COMMANDS_PERCENT."""
    percent = battery_percent_reading(sensor_hub)
    return percent is not None and percent <= BATTERY_REFUSE_COMMANDS_PERCENT



def battery_percent_if_monitored(sensor_hub=None):
    """battery_percent_reading for a hub that may have no battery monitor at all: None when it has none."""
    if sensor_hub is None or not hasattr(sensor_hub, "latest_battery"):
        return None
    return battery_percent_reading(sensor_hub)


def stuck_message(label, sensor_hub=None, lowest_pct=None) -> str:
    """What to say when a drive has stalled for good: "Battery too low to move" when the pack reads at/below
    BATTERY_TOO_LOW_TO_MOVE_PCT, else "I am stuck". `lowest_pct`: the lowest reading over the stalls, when the
    caller kept one (the pack recovers between stalls, so the reading now can be higher). Logs the battery case."""
    readings = [p for p in (lowest_pct, battery_percent_if_monitored(sensor_hub)) if p is not None]
    if readings and min(readings) <= BATTERY_TOO_LOW_TO_MOVE_PCT:
        logger.warning(
            "%s: battery too low to move (%.0f%%, at/below %.0f%%), not stuck",
            label, min(readings), BATTERY_TOO_LOW_TO_MOVE_PCT,
        )
        return "Battery too low to move"
    return "I am stuck"


_floor_watchdog = None


def set_floor_watchdog(watchdog) -> None:
    """robotmain registers its FloorSensorWatchdog so `require_motion_ok` refuses on its state."""
    global _floor_watchdog
    _floor_watchdog = watchdog


def floor_sensor_fault_now():
    """The floor pair's fault detail while the watchdog holds one, else None (no watchdog: None)."""
    if _floor_watchdog is None:
        return None
    return _floor_watchdog.motion_fault()


def require_motion_ok(mode_label, sensor_hub=None) -> bool:
    """Gate for any command that moves the chassis or camera servos: refuses on a low battery or a
    failing floor sensor. Mirrors `require_mode_hardware`'s pattern: log + speak once, return False
    to refuse.
    """
    percent = battery_percent_reading(sensor_hub)
    if percent is not None and percent <= BATTERY_REFUSE_COMMANDS_PERCENT:
        logger.warning("%s: battery low (%.0f%%), refusing", mode_label, percent)
        speak_status("Battery low")
        return False
    floor_fault = floor_sensor_fault_now()
    if floor_fault is not None:
        logger.warning("%s: floor sensor error (%s), refusing", mode_label, floor_fault)
        speak_status("Floor sensor error")
        return False
    return True


def check_battery_return_home(sensor_hub=None, state=None) -> bool:
    """Latching low-battery return-home trigger (NAV_MAP_UPGRADE_PLAN.md Workstream G).

    Requires `BATTERY_RETURN_HOME_CONSECUTIVE` consecutive valid readings at or below
    `BATTERY_RETURN_HOME_PCT` before firing -- a single noisy sample must not trigger an
    autonomous drive (same reasoning as the 10 s voltage moving average this reads through, see
    `SensorHub._poll_battery_once`). Latched via `state` (a plain dict the caller owns, same
    pattern as `shutdown_state`/`manual_escape_state` in robotmain.py) so it fires EXACTLY ONCE
    per service run and never un-latches on its own -- the 20%-to-poweroff window is roughly one
    motor-load sag, so an unlatched trigger would start and abandon the drive home repeatedly
    (plan §5.6). Returns True only on the tick it first fires, so the caller can preempt exactly
    once; every other tick (including all subsequent ones after firing) returns False, whether or
    not the return-home drive succeeds -- a robot that already tried to get home stays put rather
    than repeatedly re-triggering after the operator stops it or it exhausts its replan budget.
    """
    if not BATTERY_RETURN_HOME_ENABLE or state is None or state.get("triggered"):
        return False
    percent = battery_percent_reading(sensor_hub)
    if percent is None or percent > BATTERY_RETURN_HOME_PCT:
        state["consecutive"] = 0
        return False
    state["consecutive"] = state.get("consecutive", 0) + 1
    if state["consecutive"] < BATTERY_RETURN_HOME_CONSECUTIVE:
        return False
    state["triggered"] = True
    logger.warning(
        "battery low (%.0f%%, %d consecutive readings) -- returning home",
        percent, state["consecutive"],
    )
    speak_status("Battery low, going home")
    return True


def check_battery_alert(sensor_hub=None, state=None):
    """Log `battery alert: low|critical (N%, V V)` for tools/hw_alerts.py to post to the phone.

    `low` fires at BATTERY_RETURN_HOME_PCT once it has held for BATTERY_RETURN_HOME_CONSECUTIVE new readings in a row,
    `critical` at BATTERY_SHUTDOWN_PERCENT on the first reading (the battery publishes at 0.5 Hz; a repeated sample does
    not count). Each re-arms once a reading is BATTERY_ALERT_REARM_PCT above its threshold. `state` is a dict the caller
    owns. Returns the level fired on this call, else None. An invalid or missing reading changes nothing.
    """
    if not BATTERY_ALERT_ENABLE or state is None or sensor_hub is None or not hasattr(sensor_hub, "latest_battery"):
        return None
    sample = sensor_hub.latest_battery()
    if not sample or not sample.get("valid") or sample.get("percent") is None:
        return None
    ts = sample.get("ts")
    if ts is not None and ts == state.get("ts"):
        return None
    state["ts"] = ts
    percent = float(sample["percent"])
    fired = None
    levels = (("critical", BATTERY_SHUTDOWN_PERCENT, 1),
              ("low", BATTERY_RETURN_HOME_PCT, BATTERY_RETURN_HOME_CONSECUTIVE))
    for level, threshold, needed in levels:
        lvl = state.setdefault(level, {"armed": True, "below": 0})
        if percent > threshold + BATTERY_ALERT_REARM_PCT:
            lvl["armed"], lvl["below"] = True, 0
        elif percent > threshold:
            lvl["below"] = 0
        elif lvl["armed"]:
            lvl["below"] += 1
            if lvl["below"] >= needed:
                lvl["armed"] = False
                if fired is None:  # critical first: one line per reading
                    fired = level
                    logger.warning("battery alert: %s (%.0f%%, %.2f V)", level, percent,
                                   float(sample.get("voltage_v", 0.0)))
    return fired


def check_battery_shutdown(sensor_hub=None, shutdown_state=None) -> bool:
    """Poweroff the Pi once battery percent crosses BATTERY_SHUTDOWN_PERCENT.

    Latched via `shutdown_state` (a plain dict the caller owns, same pattern as
    `manual_escape_state`/`shared_scan_stuck_state` in robotmain.py) so a reading that hovers right
    at the line cannot fire `systemctl poweroff` more than once. Returns True on the tick that
    triggers, so the caller can force-stop the motors in the same beat.
    """
    if not BATTERY_SHUTDOWN_ENABLE or shutdown_state is None or shutdown_state.get("triggered"):
        return False
    percent = battery_percent_reading(sensor_hub)
    if percent is None or percent > BATTERY_SHUTDOWN_PERCENT:
        return False
    shutdown_state["triggered"] = True
    logger.error("battery critical (%.0f%%) -- shutting down", percent)
    speak_status("Battery critical, shutting down")
    try:
        subprocess.Popen(["sudo", "systemctl", "poweroff"])
    except Exception as err:
        logger.error("poweroff command failed: %s", err)
    return True


def safe_take_picture(picam, unavailable_message: str):
    bundle = capture_image_bundle(picam, unavailable_message)
    if bundle is None:
        return None
    return bundle.raw


def capture_image_bundle(picam, unavailable_message: str) -> ImageBundle | None:
    if picam is None:
        logger.warning("%s", unavailable_message)
        speak_status("Camera unavailable")
        return None
    return capture_bundle(picam)


def prepare_camera_frames(image):
    if image is None:
        return None, None
    # `image` arrives already captured by the caller with no timestamp provenance passed along,
    # so there is no real capture instant available here -- unlike capture_bundle(), which always
    # has one (see vision/pipeline.py, TIMEBASE_PLAN.md Step 2).
    bundle = bundle_from_image(image, ts=monotonic())
    return bundle.gray, bundle.rgb


def known_faces_only(names) -> bool:
    """True when faces are in view and every one was recognised (no "Unknown")."""
    names = [str(n).strip() for n in names]
    return bool(names) and all(n and n != "Unknown" for n in names)


def _security_emit_alert(image_rgb, label_text, prefix, notify=True):
    try:
        alert_dir = Path(SECURITY_ALERT_DIR)
        if not alert_dir.is_absolute():
            alert_dir = REPO_ROOT / alert_dir
        alert_dir.mkdir(parents=True, exist_ok=True)

        ts = datetime.now()
        file_ts = ts.strftime("%Y%m%d_%H%M%S")
        overlay_ts = ts.strftime("%Y-%m-%d %H:%M:%S")
        out_path = alert_dir / f"{prefix}_{file_ts}.jpg"

        frame = image_rgb.copy()
        overlay = f"{overlay_ts} {label_text}".strip()
        cv2.putText(frame, overlay, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 64, 64), 2)
        ok = cv2.imwrite(str(out_path), frame)
        if not ok:
            logger.error("security alert write failed: %s", out_path)
            return

        logger.info("security alert saved: %s labels=%s notify=%s", out_path, label_text, notify)
        hook = (SECURITY_ALERT_HOOK or "").strip()
        if hook:
            try:
                hook_path = Path(hook)
                if not hook_path.is_absolute():
                    hook_path = REPO_ROOT / hook_path
                env = dict(os.environ, NTFY_SERVER=NTFY_SERVER, SECURITY_ALERT_NOTIFY="1" if notify else "0")
                # Detached: the hook's network send never blocks the main loop.
                subprocess.Popen([str(hook_path), str(out_path), label_text], env=env, start_new_session=True)
            except Exception as hook_err:
                logger.error("security alert hook error: %s", hook_err)
    except Exception as err:
        logger.error("security alert error: %s", err)


def object_alert_sends(detections, face_names=()) -> bool:
    """A person/dog alert is sent only for a person, and not when every face in view is recognised (the dog
    lives here)."""
    return any(det.get("label") == "person" for det in detections) and not known_faces_only(face_names)


def security_face_alert(image_rgb, names):
    unique_names = sorted({str(n).strip() for n in names if str(n).strip()})
    label_text = "faces=" + (",".join(unique_names) if unique_names else "unknown")
    _security_emit_alert(image_rgb, label_text, "security_face", notify=not known_faces_only(names))


def security_object_alert(image_rgb, detections, face_names=()):
    notify = object_alert_sends(detections, face_names)
    labels = []
    for det in detections:
        label = str(det.get("label", "unknown"))
        score = float(det.get("score", 0.0))
        labels.append(f"{label}:{score:.2f}")
    label_text = "objects=" + (",".join(labels) if labels else "unknown")
    _security_emit_alert(image_rgb, label_text, "security_object", notify=notify)
