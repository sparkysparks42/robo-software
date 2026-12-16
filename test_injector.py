# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import os
import errno
import re
import tempfile
from time import monotonic, sleep

from config import (
    JOG_LOG_EVERY_SEC,
    OWW_COMMAND_ROBO,
    OWW_COMMAND_SLEEP,
    OWW_COMMAND_APRIL,
    OWW_COMMAND_LINE,
    OWW_COMMAND_SCAN,
    OWW_COMMAND_MAP,
    OWW_COMMAND_STOP,
    OWW_COMMAND_GOTO,
    OWW_COMMAND_FACE,
    OWW_COMMAND_LIST_COMMANDS,
    OWW_COMMAND_RELOCALIZE,
    OWW_COMMAND_TEST_MOVE_BOX,
    OWW_COMMAND_TEST_MOVE_CROSS,
    OWW_COMMAND_SECURITY,
    OWW_COMMAND_HALLOWEEN,
    OWW_COMMAND_DANCE,
    OWW_COMMAND_DOCK,
    OWW_COMMAND_OBSTACLE_STOP,
    OWW_COMMAND_UNDOCK,
    OWW_COMMAND_PRIMITIVE_SPIN,
    OWW_COMMAND_PRIMITIVE_DRIVE,
    OWW_COMMAND_TEST_MOTOR_DIR,
    OWW_COMMAND_TEST_MOTOR_CHANNELS,
    OWW_COMMAND_IMU_RESET,
    OWW_COMMAND_IMU_RECAL,
    OWW_COMMAND_PRIMITIVE_ARC,
    OWW_COMMAND_ESCAPE,
    OWW_COMMAND_JOG_DRIVE,
    OWW_COMMAND_JOG_CAM,
    OWW_COMMAND_MARK_TAG,
    OWW_COMMAND_MAP_CLEAR,
    OWW_COMMAND_MAP_SAVE,
    OWW_COMMAND_MAP_LOAD,
    OWW_COMMAND_EXPLORE,
    OWW_COMMAND_CAM_SET,
    OWW_COMMAND_VOLUME,
    OWW_COMMAND_LISTEN,
    OWW_COMMAND_POWER_OUTPUT,
    OWW_COMMAND_MANUAL_MAP,
    OWW_COMMAND_SCAN360,
    OWW_COMMAND_PEOPLE_CLEAR,
    OWW_COMMAND_FOLLOW_ME,
    OWW_COMMAND_COME_HERE,
)
from robot_logging import get_logger

logger = get_logger("test_injector")


COMMAND_NAME_MAP = {
    "ROBO": OWW_COMMAND_ROBO,
    "WAKEUP": OWW_COMMAND_ROBO,
    "SLEEP": OWW_COMMAND_SLEEP,
    "APRIL": OWW_COMMAND_APRIL,
    "FIND_APRIL_TAG": OWW_COMMAND_APRIL,
    "LINE": OWW_COMMAND_LINE,
    "FOLLOW_LINE": OWW_COMMAND_LINE,
    "SCAN": OWW_COMMAND_SCAN,
    "MAP": OWW_COMMAND_MAP,
    "STOP": OWW_COMMAND_STOP,
    "GOTO": OWW_COMMAND_GOTO,
    "ONE": OWW_COMMAND_FACE,
    "FACE": OWW_COMMAND_FACE,
    "FOLLOW_FACE": OWW_COMMAND_FACE,
    "LIST": OWW_COMMAND_LIST_COMMANDS,
    "LIST_COMMANDS": OWW_COMMAND_LIST_COMMANDS,
    "RELOCALIZE": OWW_COMMAND_RELOCALIZE,
    "TEST_MOVE_BOX": OWW_COMMAND_TEST_MOVE_BOX,
    "TEST_MOVE_CROSS": OWW_COMMAND_TEST_MOVE_CROSS,
    "SECURITY": OWW_COMMAND_SECURITY,
    "HALLOWEEN": OWW_COMMAND_HALLOWEEN,
    "DANCE": OWW_COMMAND_DANCE,
    "DOCK": OWW_COMMAND_DOCK,
    "UNDOCK": OWW_COMMAND_UNDOCK,
    "TEST_MOTOR_DIR": OWW_COMMAND_TEST_MOTOR_DIR,
    "TEST_MOTOR_CHANNELS": OWW_COMMAND_TEST_MOTOR_CHANNELS,
    "IMU_RESET": OWW_COMMAND_IMU_RESET,
    "IMU_RECAL": OWW_COMMAND_IMU_RECAL,
    "ESCAPE": OWW_COMMAND_ESCAPE,
    "MARK_TAG": OWW_COMMAND_MARK_TAG,
    "MAP_CLEAR": OWW_COMMAND_MAP_CLEAR,
    "EXPLORE": OWW_COMMAND_EXPLORE,
    "MANUAL_MAP": OWW_COMMAND_MANUAL_MAP,
    "SCAN360": OWW_COMMAND_SCAN360,
    "PEOPLE_CLEAR": OWW_COMMAND_PEOPLE_CLEAR,
    "FOLLOW_ME": OWW_COMMAND_FOLLOW_ME,
    "COME_HERE": OWW_COMMAND_COME_HERE,
}
MOTION_COMMAND_MAP = {
    "SPIN": OWW_COMMAND_PRIMITIVE_SPIN,
    "DRIVE": OWW_COMMAND_PRIMITIVE_DRIVE,
}

# Hold-to-move jog. These arrive several times a second while a button is held, so they are parsed
# ahead of the plain token map and are the only commands _fifo_loop rate-limits its logging for.
JOG_DRIVE_DIRECTIONS = ("FWD", "REV", "CW", "CCW", "STOP")
JOG_CAM_DIRECTIONS = ("UP", "DOWN", "LEFT", "RIGHT", "CENTER", "STOP")
JOG_COMMAND_IDS = (OWW_COMMAND_JOG_DRIVE, OWW_COMMAND_JOG_CAM)

_NUMERIC_ARG_RE = r"[-+]?(?:\d+(?:\.\d+)?|\.\d+)"
_MOTION_COMMAND_RE = re.compile(
    rf"^\s*(?P<name>SPIN|DRIVE)(?:\s+|:)(?P<value>{_NUMERIC_ARG_RE})"
    rf"(?:\s+(?P<speed>{_NUMERIC_ARG_RE}))?\s*$",
    re.IGNORECASE,
)
# ARC takes a second mandatory argument (the turn bias) that SPIN/DRIVE do not, so it needs its own
# pattern rather than another alternative in the one above.
_ARC_COMMAND_RE = re.compile(
    rf"^\s*ARC(?:\s+|:)(?P<inches>{_NUMERIC_ARG_RE})\s+(?P<bias>{_NUMERIC_ARG_RE})"
    rf"(?:\s+(?P<speed>{_NUMERIC_ARG_RE}))?\s*$",
    re.IGNORECASE,
)
# Optional explicit tag id (`MARK_TAG 5`); the bare `MARK_TAG` form falls through to
# COMMAND_NAME_MAP below and resolves against whatever tag is currently visible.
_MARK_TAG_COMMAND_RE = re.compile(
    r"^\s*MARK_TAG(?:\s+|:)(?P<tag_id>\d+)\s*$",
    re.IGNORECASE,
)
# Unlike MARK_TAG, the tag id is MANDATORY here -- there is no "whatever's currently visible"
# fallback for a destination. A bare `GOTO` still falls through to COMMAND_NAME_MAP below (arg=
# None), and behaviors/goto.py refuses cleanly rather than guessing a destination.
_GOTO_COMMAND_RE = re.compile(
    r"^\s*GOTO(?:\s+|:)(?P<tag_id>\d+)\s*$",
    re.IGNORECASE,
)
# `RELOCALIZE --no-move` / `RELOCALIZE --pan-sweep` (also accept NO_MOVE/NOMOVE and
# PAN_SWEEP/PANSWEEP, with or without the leading `--`): two diagnostic movement tiers -- see
# behaviors/relocalize.py::run_relocalize's no_move/pan_sweep docstrings for what each isolates.
# A bare `RELOCALIZE` still falls through to COMMAND_NAME_MAP below (arg=None -> full search).
_RELOCALIZE_COMMAND_RE = re.compile(
    r"^\s*RELOCALIZE(?:\s+|:)(?:--)?(?P<flag>NO[-_]?MOVE|PAN[-_]?SWEEP|PLACE[-_]?CHECK)\s*$",
    re.IGNORECASE,
)
# `MAP_SAVE <name>` / `MAP_LOAD <name>`: like GOTO, the name is MANDATORY -- there is no sensible
# default map to save/load, so neither keyword has a COMMAND_NAME_MAP bare-token entry, and a bare
# `MAP_SAVE`/`MAP_LOAD` with no name is simply unparseable (returns None) rather than falling
# through to anything. Name charset matches what robotmain.py builds a MAP_SAVED_DIR/<name>
# filesystem path out of -- letters/digits/underscore/hyphen only, must start with an
# alphanumeric, so a stray leading '-' can't be misread as a flag and '..'/'/' can never appear.
MAP_NAME_ARG_RE = r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}"
_MAP_SAVE_LOAD_COMMAND_MAP = {
    "MAP_SAVE": OWW_COMMAND_MAP_SAVE,
    "MAP_LOAD": OWW_COMMAND_MAP_LOAD,
}
_MAP_SAVE_LOAD_COMMAND_RE = re.compile(
    rf"^\s*(?P<name_cmd>MAP_SAVE|MAP_LOAD)(?:\s+|:)(?P<map_name>{MAP_NAME_ARG_RE})\s*$",
    re.IGNORECASE,
)


# Separator accepts space, ':' or '-' so `JOG FWD`, `jog:fwd` and `JOG-FWD` all work, matching the
# dash normalization COMMAND_NAME_MAP already applies to plain tokens (e.g. LIST-COMMANDS).
_JOG_COMMAND_RE = re.compile(
    r"^\s*(?P<name>JOG|CAM)(?:\s+|:|-)(?P<direction>[A-Za-z_]+)\s*$",
    re.IGNORECASE,
)
# `CAM SET <pan_deg> <tilt_deg>` -- exact absolute angles, unlike CAM's fixed-step jog directions
# above. For hardware iteration (hunting a self-obstruction angle after a mechanical rebuild) where
# the jog's fixed step is too coarse to land on a specific value.
_CAM_SET_COMMAND_RE = re.compile(
    rf"^\s*CAM(?:\s+|:|-)SET(?:\s+|:)(?P<pan>{_NUMERIC_ARG_RE})\s+(?P<tilt>{_NUMERIC_ARG_RE})\s*$",
    re.IGNORECASE,
)
# `VOLUME <0-100>` -- an integer percent, not the free-form signed float SPIN/DRIVE/ARC take, since
# this maps straight onto a 0-100 mixer level (robot_speech.set_volume). Out-of-range values (>100)
# fail the match and fall through to the rest of _parse_fifo_command, same as any other unparseable
# text -- there is no sensible default volume to clamp a bad value to, unlike, say, DRIVE's speed.
_VOLUME_COMMAND_RE = re.compile(
    r"^\s*VOLUME(?:\s+|:)(?P<value>\d{1,3})\s*$",
    re.IGNORECASE,
)


# `OUTPUT <name> <ON|OFF>` -- a PCB FET output (config.POWER_OUTPUT_GPIOS). The name is passed
# through lower-cased; robotmain rejects (and logs) one this robot doesn't have.
_POWER_OUTPUT_COMMAND_RE = re.compile(
    r"^\s*OUTPUT(?:\s+|:)(?P<name>[A-Za-z0-9_]+)\s+(?P<state>ON|OFF)\s*$",
    re.IGNORECASE,
)


# `LISTEN <ON|OFF>` -- wake-word listening (robot_speech.ListeningFlag), web mic button and
# `robo listen`.
_LISTEN_COMMAND_RE = re.compile(r"^\s*LISTEN(?:\s+|:)(?P<state>ON|OFF)\s*$", re.IGNORECASE)


# `DOCK --check` (the dock pose, no motion) / `DOCK --here` (the approach without the goto); bare `DOCK` is in
# COMMAND_NAME_MAP.
_DOCK_CHECK_COMMAND_RE = re.compile(r"^\s*DOCK(?:\s+|:)-*(?P<flag>CHECK|HERE)\s*$", re.IGNORECASE)
# `OBSTACLE_STOP <ON|OFF>` -- the drive gate's obstacle stops (robo obstacle-stop).
_OBSTACLE_STOP_COMMAND_RE = re.compile(r"^\s*OBSTACLE_STOP(?:\s+|:)(?P<state>ON|OFF)\s*$", re.IGNORECASE)


def _parse_dock_check_command(text):
    m = _DOCK_CHECK_COMMAND_RE.match(text)
    if not m:
        return None
    return (OWW_COMMAND_DOCK, (m.group("flag").lower(),))


def _parse_obstacle_stop_command(text):
    match = _OBSTACLE_STOP_COMMAND_RE.match(text)
    if not match:
        return None
    return (OWW_COMMAND_OBSTACLE_STOP, (match.group("state").upper() == "ON",))


def _parse_listen_command(text):
    match = _LISTEN_COMMAND_RE.match(text)
    if not match:
        return None
    return (OWW_COMMAND_LISTEN, (match.group("state").upper() == "ON",))


def _parse_jog_command(text):
    match = _JOG_COMMAND_RE.match(text)
    if not match:
        return None
    name = match.group("name").upper()
    direction = match.group("direction").upper().replace("-", "_")
    if name == "JOG":
        if direction not in JOG_DRIVE_DIRECTIONS:
            return None
        return (OWW_COMMAND_JOG_DRIVE, (direction.lower(),))
    if direction not in JOG_CAM_DIRECTIONS:
        return None
    return (OWW_COMMAND_JOG_CAM, (direction.lower(),))


def _parse_cam_set_command(text):
    match = _CAM_SET_COMMAND_RE.match(text)
    if not match:
        return None
    return (OWW_COMMAND_CAM_SET, (float(match.group("pan")), float(match.group("tilt"))))


def _parse_volume_command(text):
    match = _VOLUME_COMMAND_RE.match(text)
    if not match:
        return None
    value = int(match.group("value"))
    if value > 100:
        return None
    return (OWW_COMMAND_VOLUME, (value,))


def _parse_power_output_command(text):
    match = _POWER_OUTPUT_COMMAND_RE.match(text)
    if not match:
        return None
    return (
        OWW_COMMAND_POWER_OUTPUT,
        (match.group("name").lower(), match.group("state").upper() == "ON"),
    )


def _parse_motion_command(text):
    arc_match = _ARC_COMMAND_RE.match(text)
    if arc_match:
        speed = float(arc_match.group("speed")) if arc_match.group("speed") is not None else None
        return (
            OWW_COMMAND_PRIMITIVE_ARC,
            (float(arc_match.group("inches")), float(arc_match.group("bias")), speed),
        )

    match = _MOTION_COMMAND_RE.match(text)
    if not match:
        return None

    value = float(match.group("value"))
    speed = float(match.group("speed")) if match.group("speed") is not None else None
    command = MOTION_COMMAND_MAP[match.group("name").upper()]
    return (command, (value, speed))


def _parse_mark_tag_command(text):
    match = _MARK_TAG_COMMAND_RE.match(text)
    if not match:
        return None
    return (OWW_COMMAND_MARK_TAG, (int(match.group("tag_id")),))


def _parse_goto_command(text):
    match = _GOTO_COMMAND_RE.match(text)
    if not match:
        return None
    return (OWW_COMMAND_GOTO, (int(match.group("tag_id")),))


def _parse_relocalize_command(text):
    match = _RELOCALIZE_COMMAND_RE.match(text)
    if not match:
        return None
    flag = match.group("flag").upper().replace("-", "").replace("_", "")
    kind = "no_move" if flag.startswith("NO") else ("place_check" if flag.startswith("PLACE") else "pan_sweep")
    return (OWW_COMMAND_RELOCALIZE, (kind,))


def _parse_map_save_load_command(text):
    match = _MAP_SAVE_LOAD_COMMAND_RE.match(text)
    if not match:
        return None
    command = _MAP_SAVE_LOAD_COMMAND_MAP[match.group("name_cmd").upper()]
    return (command, (match.group("map_name"),))


def _parse_fifo_command(raw):
    text = (raw or "").strip()
    if not text:
        return None

    jog_command = _parse_jog_command(text)
    if jog_command is not None:
        return jog_command

    cam_set_command = _parse_cam_set_command(text)
    if cam_set_command is not None:
        return cam_set_command

    volume_command = _parse_volume_command(text)
    if volume_command is not None:
        return volume_command

    power_output_command = _parse_power_output_command(text)
    if power_output_command is not None:
        return power_output_command

    listen_command = _parse_listen_command(text)
    if listen_command is not None:
        return listen_command

    obstacle_stop_command = _parse_obstacle_stop_command(text)
    if obstacle_stop_command is not None:
        return obstacle_stop_command

    dock_check_command = _parse_dock_check_command(text)
    if dock_check_command is not None:
        return dock_check_command

    motion_command = _parse_motion_command(text)
    if motion_command is not None:
        return motion_command

    mark_tag_command = _parse_mark_tag_command(text)
    if mark_tag_command is not None:
        return mark_tag_command

    goto_command = _parse_goto_command(text)
    if goto_command is not None:
        return goto_command

    relocalize_command = _parse_relocalize_command(text)
    if relocalize_command is not None:
        return relocalize_command

    map_save_load_command = _parse_map_save_load_command(text)
    if map_save_load_command is not None:
        return map_save_load_command

    token = text.upper().replace('-', '_').replace(' ', '_')
    return COMMAND_NAME_MAP.get(token)


# Public alias for callers outside this module (command_catalog.py, the OpenAI voice agent's
# run_command tool) that want to validate/parse a token exactly the way the FIFO loop does, without
# writing it to the FIFO themselves. Same function, same validation -- this stays the one place a
# token is judged valid.
parse_fifo_command = _parse_fifo_command


def _enqueue_sequence(queue, seq, step_s, initial_s):
    if not seq:
        return
    logger.info("test injector active sequence=%s step=%ss", seq, step_s)
    sleep(initial_s)
    for token in [x.strip().upper() for x in seq.split(",") if x.strip()]:
        cmd = COMMAND_NAME_MAP.get(token)
        if cmd is None:
            logger.warning("test injector unknown token=%s", token)
            continue
        logger.info("test injector enqueue token=%s cmd=%s", token, cmd)
        queue.put(cmd)
        sleep(step_s)


def _ensure_fifo(path):
    try:
        os.mkfifo(path)
    except OSError as e:
        if e.errno != errno.EEXIST:
            raise


def _fifo_loop(queue, fifo_path):
    _ensure_fifo(fifo_path)
    logger.info("test injector fifo ready at %s", fifo_path)

    last_jog_log_ts = 0.0
    jog_suppressed = 0

    while True:
        with open(fifo_path, "r") as f:
            for raw in f:
                parsed = _parse_fifo_command(raw)
                if parsed is None:
                    continue
                if isinstance(parsed, tuple):
                    cmd, arg = parsed
                    if cmd in JOG_COMMAND_IDS:
                        # Stamp the receipt time so the main loop can discard a jog that sat in the
                        # queue behind a blocking primitive instead of acting on a button that was
                        # released seconds ago.
                        now = monotonic()
                        queue.put((cmd, arg + (now,)))
                        # A held button emits these several times a second; logging every one would
                        # bury the journal. Always log the release, throttle the rest.
                        is_stop = arg and arg[0] == "stop"
                        if is_stop or (now - last_jog_log_ts) >= JOG_LOG_EVERY_SEC:
                            suffix = " (+{} suppressed)".format(jog_suppressed) if jog_suppressed else ""
                            logger.info(
                                "test injector fifo enqueue token=%s cmd=%s arg=%s%s",
                                raw.strip(),
                                cmd,
                                arg,
                                suffix,
                            )
                            last_jog_log_ts = now
                            jog_suppressed = 0
                        else:
                            jog_suppressed += 1
                        continue
                    logger.info("test injector fifo enqueue token=%s cmd=%s arg=%s", raw.strip(), cmd, arg)
                    queue.put((cmd, arg))
                else:
                    # The parent OperatorCommandQueue applies STOP cancellation synchronously
                    # in put(), shared with voice and every other ingress path.
                    logger.info("test injector fifo enqueue token=%s cmd=%s", raw.strip(), parsed)
                    queue.put(parsed)


def commandInjectorThread(queue):
    seq = os.getenv("ROBOT_TEST_SEQUENCE", "").strip()
    step_s = float(os.getenv("ROBOT_TEST_STEP_SEC", "3"))
    initial_s = float(os.getenv("ROBOT_TEST_INITIAL_DELAY_SEC", "5"))

    _enqueue_sequence(queue, seq, step_s, initial_s)
    default_fifo = os.path.join(tempfile.gettempdir(), "robo_cmd.pipe")
    _fifo_loop(queue, os.getenv("ROBO_CMD_FIFO", default_fifo))
