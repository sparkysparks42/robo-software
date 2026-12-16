# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

# import sys
# from num2words import num2words
import os
import shutil
import socket
import sys
import time
from pathlib import Path
from importlib.metadata import version
from time import monotonic, sleep

HEADLESS_TEST = os.getenv("ROBOT_HEADLESS", "0") == "1"
import multiprocessing as mp
from threading import Thread

# `spawn` re-imports the main module in EVERY child, under the name __mp_main__, so that pickled
# references can be resolved. The `if __name__ == "__main__"` guard at the bottom stops main() from
# running -- which is what keeps children from claiming the camera, GPIO or the I2C bus (verified:
# a child holds zero hardware fds) -- but module-level side effects still execute in the child.
#
# For this file that meant every child paid the 10 s driver-load sleep and re-installed the I2C
# mutex monkeypatch it will never use. The sleep is the expensive one: it delayed the wake-word
# child's start by 10 s for nothing, and that cost is per-child.
#
# Guarding the side effects is deliberately preferred over restructuring the imports. Measured on
# robot1: a child costs ~297 MB PSS against 5.8 GB free, so the duplicated import graph is real but
# not scarce, and indenting 800 lines of module body to save it would be a far riskier change than
# the problem justifies.
IS_MP_CHILD = __name__ == "__mp_main__"

import cv2

import config
from config import *
from gc_probe import install_gc_probe
from runtime_metrics import RuntimeMetrics
from robot_power import AwakePowerState
from telemetry_service import TelemetryService
from robot_logging import LoggingSettings, configure_logging, get_logger, install_print_bridge
from robot_speech import (
    ListeningFlag,
    SpeechGate,
    VoiceSessionFlag,
    get_voice_session_flag,
    get_listening_flag,
    install_gate,
    install_listening_flag,
    install_voice_session_flag,
    set_volume,
    speak,
)

configure_logging(
    LoggingSettings(
        errors=LOG_ENABLE_ERRORS,
        warnings=LOG_ENABLE_WARNINGS,
        info=LOG_ENABLE_INFO,
        telemetry=LOG_ENABLE_TELEMETRY,
        debug=LOG_ENABLE_DEBUG,
    )
)
install_print_bridge()
logger = get_logger("main")

from behaviors.apriltag import run_apriltag_mode
from behaviors.relocalize import run_relocalize
from behaviors.scan import new_scan_state, run_scan_mode
from behaviors.map_space import run_map_mode
from behaviors.explore import run_explore_mode
from behaviors.manual_map import run_manual_map_mode
from behaviors.goto import new_goto_state, run_goto_mode
from behaviors.follow_me import FOLLOW_KIND_COME, FOLLOW_KIND_FOLLOW, new_follow_state, run_follow_me_mode
from behaviors.dock import new_dock_state, run_dock_mode, start_dock
from behaviors.dance import new_dance_state, run_dance_mode, stop_dance
from behaviors.halloween import new_halloween_state, run_halloween_mode, stop_halloween_sound
from behaviors.security import init_security_mode, run_security_mode
from behaviors.security_watch import new_security_state, stop_security_watch
from behaviors.tracking import reset_face_follow, run_face_follow_mode, run_line_follow_mode
from behaviors.common import followCamLine, followFace, run_selected_test_routine
from web.server import MjpegStreamServer, VideoFrameBuffer

from procs import sched as proc_sched
from procs.supervisor import ChildScheduling, ProcessSupervisor
from procs.wakeword import bridge_into as wakeword_bridge, wakeword_main
from mapping import SimpleMapper
from mapping.map2d import read_persisted_pose, read_persisted_tag_marks
from mapping.motion_estimator import MotionEstimator, latest_sensor_snapshot
from mapping.flow_odometry import FlowOdometry
from mapping.proc import build_remote_mapper
from mapping.person_map import PersonMapWatcher
from mapping.tag_passive_fix import PassiveTagFixer
from mapping.place_keyframes import PlaceKeyframer
from navigation.camera_obstacles import CameraObstacleMemory
from mapping.runtime import MappingWorker
from navigation.escape import run_corner_escape
from navigation.floor_watchdog import FloorSensorWatchdog
from navigation.runtime import (
    MANUAL_DRIVE_SAFETY,
    apply_test_motion_odometry,
    drain_navigation_events,
    run_primitive_arc,
    run_primitive_drive,
    run_primitive_spin,
)
from robot_support import (
    battery_low_for_motion,
    check_battery_alert,
    check_battery_return_home,
    check_battery_shutdown,
    print_date_time,
    require_motion_ok,
    set_floor_watchdog,
    require_mode_hardware,
    speak_status,
)
from robot_telemetry import (
    publish_tof_telemetry,
    publish_runtime_telemetry,
    start_sensor_telemetry_loop,
)
from drivers.pan_tilt import PanTiltJogger
from drivers.ir_lights import IrLightController
from drivers.power_outputs import PowerOutputs
from drivers.native_hub_proxy import NativeSensorHubProxy
from robot_jog import JogController, jog_allowed
from robot_commands import OperatorCommandQueue
from test_injector import commandInjectorThread
from speak_voice_commands import speakRecognizedCommands
from vision.vision_proc import MODE_IDLE, MODE_WATCH
from vision.vision_proxy import build_vision_process, tags_as_objects

# need to do this prior to loading libs because of relative file needs
REPO_ROOT = Path(__file__).resolve().parent
# Are the floor sensors (VL53L4CD pair) fitted? On unless a robot's config_local.py sets
# FLOOR_SENSORS_FITTED = False (sensors removed for testing). config.py deliberately has no entry, so a
# missing or misspelled setting keeps the floor gates on. Off, the controller has no floor hold and no
# fail-closed forward gate: nothing stops the robot at a drop.
FLOOR_SENSORS_FITTED = bool(getattr(config, "FLOOR_SENSORS_FITTED", True))


def _jog_arg(verbal_arg):
    """Split a jog command argument into (direction, rx_ts).

    Kept as a helper rather than inline so the isinstance/len narrowing stays contained: doing it
    inline narrowed `verbalArg` to an empty tuple for the REST of the main loop, which made the
    pre-existing SPIN/DRIVE/ARC blocks below fail type checking. (2026-07-31)
    """
    if not isinstance(verbal_arg, tuple) or not verbal_arg:
        return None, None
    direction = verbal_arg[0]
    rx_ts = verbal_arg[1] if len(verbal_arg) > 1 else None
    return direction, rx_ts


def _handle_get_status(sensor_hub):
    """Speak a one-line status summary: battery percent, heading, and tip state. Reuses the same
    `sensor_hub` data the web `/imu` endpoint already serves (`web/server.py`'s
    `_battery_payload`/`latest_imu`) rather than polling hardware again."""
    if sensor_hub is None:
        speak_status("Status unavailable, sensors not ready")
        return

    parts = []

    battery = sensor_hub.latest_battery()
    percent = battery.get("percent") if battery is not None else None
    if percent is not None:
        parts.append(f"battery at {float(percent):.0f} percent")
    else:
        parts.append("battery unknown")

    imu = sensor_hub.latest_imu()
    if imu is not None:
        # Same sign convention as web/server.py's /imu endpoint: raw IMU heading is
        # +=CCW, negate so a spoken "turning right increases the number" matches how a person
        # (and `robo spin`'s own +=CW argument) actually thinks about heading.
        total = -float(imu.get("heading_deg_total", imu.get("heading_deg", 0.0)))
        parts.append(f"heading {total % 360.0:.0f} degrees")
        tip_state = str(imu.get("tip_state", "unknown"))
        if tip_state not in ("unknown", "upright"):
            parts.append(tip_state.replace("_", " "))
    else:
        parts.append("heading unknown")

    speak_status(", ".join(parts))


def _handle_mark_tag(verbal_arg, mapper, vision_proxy):
    """Resolve the tag to mark (explicit id, else the one currently visible) and record its
    position at the robot's current dead-reckoning pose. Fails loudly (a journal warning, no
    mapper call) rather than guessing -- see the mark-tag plan's error-handling section."""
    tag_id = None
    if isinstance(verbal_arg, tuple):
        if verbal_arg:
            tag_id = int(verbal_arg[0])
    elif verbal_arg is not None:
        tag_id = int(verbal_arg)

    if tag_id is None:
        if vision_proxy is None:
            logger.warning("mark-tag: no vision proxy available and no id given, nothing marked")
            return
        age_sec = vision_proxy.latest_tags_age_sec()
        if age_sec is None or age_sec > MARK_TAG_STALE_SEC:
            logger.warning(
                "mark-tag: latest tag detection is stale or missing (age=%s), nothing marked",
                age_sec,
            )
            return
        tags = tags_as_objects(vision_proxy.latest_tags())
        if not tags:
            logger.warning("mark-tag: no tag visible and no id given, nothing marked")
            return
        if len(tags) > 1:
            logger.warning(
                "mark-tag: %d tags visible (ids=%s), specify one explicitly e.g. 'robo mark-tag <id>'",
                len(tags),
                [t.tag_id for t in tags],
            )
            return
        tag_id = tags[0].tag_id

    if mapper is None:
        logger.warning("mark-tag: mapper not available, nothing marked")
        return
    p = mapper.pose
    mapper.add_tag_mark(tag_id, p.x_cm, p.y_cm, p.theta_deg)
    logger.info(
        "mark-tag: marked tag_id=%s at pose x_cm=%.1f y_cm=%.1f theta_deg=%.1f",
        tag_id, p.x_cm, p.y_cm, p.theta_deg,
    )


def _archive_current_map(label):
    """Move MAP_DIR aside into a timestamped MAP_ARCHIVE_DIR entry if it holds anything, else a
    no-op. NAV_MAP_UPGRADE_PLAN.md D-13: archive, never delete -- the map is valuable and the
    commands that call this (`--clear`, `--load <name>`) will get typed by accident. Runs HERE in
    the parent, before the mapper is touched, so it is a plain filesystem op with a real return
    value rather than a queued fire-and-forget message to the mapping child. `label` is just the
    caller's command name, for the log line."""
    if os.path.isdir(MAP_DIR) and os.listdir(MAP_DIR):
        stamp = time.strftime("%Y%m%dT%H%M%S", time.localtime())
        dest = os.path.join(MAP_ARCHIVE_DIR, stamp)
        os.makedirs(MAP_ARCHIVE_DIR, exist_ok=True)
        try:
            shutil.move(MAP_DIR, dest)
            logger.info("%s: archived %s -> %s", label, MAP_DIR, dest)
        except OSError:
            logger.warning("%s: failed to archive %s, continuing anyway", label, MAP_DIR, exc_info=True)
    else:
        logger.info("%s: no existing map at %s to archive", label, MAP_DIR)


def _handle_map_clear(mapper):
    """`robo map --clear`: archive the on-disk map (if any), then wipe the live map back to a
    fresh, empty grid."""
    _archive_current_map("map --clear")

    if mapper is None:
        logger.warning("map --clear: mapper not available, nothing cleared")
        return
    mapper.reset_map()
    # Without this, maps/latest_map.png (what the web UI's /map endpoint serves) keeps showing
    # the pre-clear render -- it lives outside MAP_DIR so the archive-move above doesn't touch it,
    # and nothing else rewrites it until the next real mapping session happens to save. Deliberately
    # `render()`, NOT `save()`: save() also writes MAP_DIR/map.npz, and OWW_COMMAND_EXPLORE's
    # dispatch (formerly OWW_COMMAND_MAP's, before Documentation/TODO.md's map/explore consolidation) decides
    # fresh-vs-resume purely by checking whether that file exists -- writing one here would make
    # the very next `robo explore` think there's a real map to resume and demand localization
    # against tags that don't exist yet, exactly the scenario this command exists to avoid.
    mapper.render()
    logger.info("map --clear: live map reset to a fresh empty grid")


def _handle_map_save(name, mapper):
    """`robo map --save <name>`: copy the currently-live map to MAP_SAVED_DIR/<name>, without
    disturbing the live map or MAP_DIR at all. Lets an operator keep one named map per physical
    space and switch between them with `--load` instead of re-mapping every time the robot moves.

    Operates on whatever is currently flushed to MAP_DIR -- every mapping/explore/goto behavior
    already calls mapper.save() throughout and on exit, so by the time an operator runs this (robot
    idle) MAP_DIR is current. Same staleness NAV_MAP_UPGRADE_PLAN.md's D-14(a) already accepts
    elsewhere for a parent-side read of the persisted file, and simpler than forcing a save() here:
    that call is fire-and-forget across the PROC_MAPPING_PROCESS boundary (mapping/proc.py), so
    reading MAP_DIR back immediately after it could itself race the child's write."""
    if not (os.path.isdir(MAP_DIR) and os.listdir(MAP_DIR)):
        logger.warning("map --save %s: no live map at %s to save", name, MAP_DIR)
        return
    dest = os.path.join(MAP_SAVED_DIR, name)
    os.makedirs(MAP_SAVED_DIR, exist_ok=True)
    if os.path.isdir(dest):
        shutil.rmtree(dest)
    shutil.copytree(MAP_DIR, dest)
    logger.info("map --save %s: saved %s -> %s", name, MAP_DIR, dest)


def _handle_map_load(name, mapper):
    """`robo map --load <name>`: archive whatever map is currently live (same as `--clear`), copy
    the named MAP_SAVED_DIR snapshot into MAP_DIR, then tell the running mapper to reload from
    disk. Lets the robot resume a previously-saved space's map (grid + marked AprilTags) after
    being carried to a different room and back, instead of re-mapping it from scratch -- the very
    next `robo map` will see MAP_DIR/map.npz and localize against the resumed tags exactly like
    resuming any other persisted map (D-8/section 5.1)."""
    src = os.path.join(MAP_SAVED_DIR, name)
    if not os.path.isdir(src) or not os.path.exists(os.path.join(src, "map.npz")):
        logger.warning("map --load %s: no saved map at %s", name, src)
        return

    _archive_current_map("map --load {}".format(name))
    shutil.copytree(src, MAP_DIR)

    if mapper is None:
        logger.warning("map --load %s: mapper not available, copied to disk but not loaded live", name)
        return
    mapper.load()
    mapper.render()
    logger.info("map --load %s: loaded %s -> %s", name, src, MAP_DIR)


os.chdir(REPO_ROOT)

# Ask a GIL-holding thread to yield more often. With 36 threads in this process, the default 5 ms
# leaves a thread returning from an i2c_rdwr waiting for the GIL while it still HOLDS the bus lock,
# which turns GIL pressure into bus-lock hold time. (2026-08-02)
if PY_SWITCH_INTERVAL_SEC and float(PY_SWITCH_INTERVAL_SEC) > 0.0:
    sys.setswitchinterval(float(PY_SWITCH_INTERVAL_SEC))

if GC_PAUSE_LOG_ENABLE and not IS_MP_CHILD:
    install_gc_probe()

# my libs
from vision import apriltag
import navigation
from vision import robotcamera
from drivers import servo

if not IS_MP_CHILD:
    logger.info("waiting 10s to allow drivers to load")
    sleep(10)

    logger.info("numpy version=%s", version("numpy"))
    logger.info("openwakeword version=%s", version("openwakeword"))
    logger.info("cv2 version=%s", cv2.__version__)


# init camera and CV
picam = None

mainState = STATE_IDLE

# hack to jump into specific state
# mainState = STATE_SCAN_SPACE
# mainState = STATE_APRIL_TAG

audioQueue = OperatorCommandQueue(
    on_stop=lambda: navigation.request_abort("operator-stop"),
    on_stop_consumed=navigation.clear_abort,
)


def _on_tilt_limit(detail):
    """TILT_STOP_MAX_STOPS tilt stops within TILT_STOP_WINDOW_SEC (motor thread): end the behavior the
    way an operator STOP does, so the abort latch is released when the main loop exits it (SAF-6)."""
    logger.error("tilt stop limit reached (%s, state=%s): stopping", detail.get("reason"), mainState)
    audioQueue.put(OWW_COMMAND_STOP)
    speak_status("I am tilted")


navigation.set_on_tilt_limit(_on_tilt_limit)
telemetry = None
last_tof_telemetry_ts = 0.0


def _run_motor_diagnostic(label, steps):
    """Run a short manual motor diagnostic sequence and stop between steps."""
    navigation.allStop()
    total_steps = len(steps)
    for idx, (step_label, action) in enumerate(steps, start=1):
        logger.info("%s diagnostic: %s", label, step_label)
        action()
        sleep(1.5)
        navigation.allStop()
        if idx < total_steps:
            sleep(1.0)
    logger.info("%s diagnostic: done", label)


def _guarded(fallback, label, fn):
    """Wrap a behavior so an exception inside it cannot take the robot down.

    Before this, robotmain had NO exception handling anywhere -- one bad frame in one behavior
    unwound all the way out of main() and killed the service. That happened for real on 2026-08-03:
    face follow hit a dlib type error and the whole robot went down mid-behaviour, while driving.

    The dangerous part was not the outage, it was WHY the motors stopped. Nothing here stopped them;
    the process exited, and gpiozero's atexit cleanup happened to release the pins on the way out.
    That is a side effect of interpreter shutdown, not a safety response, and it is not something to
    rely on -- a hang, a SIGKILL, or a C-level crash would not run it at all.

    So the guard makes the stop EXPLICIT and demotes a whole-robot outage to one failed behavior:
    stop the motors, log the traceback, drop to IDLE, keep serving commands. An operator can then
    still reach the robot over FIFO/web, which is exactly what they cannot do when the service is
    dead.

    `fallback` is evaluated by the caller at the call site, so behaviors that return carried state
    (april-tag search mode, security counters) preserve it instead of resetting to defaults.
    """

    def _call(*args, **kwargs):
        try:
            return fn(*args, **kwargs)
        except Exception:
            logger.error(
                "behavior %r raised -- stopping motors and returning to IDLE (robot stays up)",
                label,
                exc_info=True,
            )
            try:
                navigation.allStop()
            except Exception:
                # If we cannot even stop, say so loudly rather than letting it pass as handled.
                logger.error("allStop() ALSO FAILED after %r -- motors may still be driving", label, exc_info=True)
            return fallback

    return _call


def _run_motor_channel_diagnostic():
    _run_motor_diagnostic(
        "motor channel",
        (
            ("channel 0 forward", lambda: navigation.test_motor_channel(0, 1.0)),
            ("channel 0 reverse", lambda: navigation.test_motor_channel(0, -1.0)),
            ("channel 1 forward", lambda: navigation.test_motor_channel(1, 1.0)),
            ("channel 1 reverse", lambda: navigation.test_motor_channel(1, -1.0)),
        ),
    )


def _run_motor_direction_diagnostic():
    _run_motor_diagnostic(
        "motor dir",
        (
            ("forward", lambda: navigation.forwardDrive(navigation.MAX_SPEED, navigation.MAX_SPEED)),
            ("reverse", lambda: navigation.reverseDrive(navigation.MAX_SPEED, navigation.MAX_SPEED)),
        ),
    )


def main():
    verbalCommand = 0
    verbalArg = None
    global picam
    global mainState
    global audioQueue
    global telemetry

    def _get_main_state():
        return mainState

    prevState = mainState
    metrics = RuntimeMetrics()

    # --- process isolation (2026-08-02) ------------------------------------------------------
    # Owns every child process: liveness, bounded restart, and shutdown on SIGTERM. That last part
    # is not optional -- daemon threads died with this process, child processes do not, so without
    # an explicit handler every `systemctl --user restart` would orphan one process per child.
    supervisor = ProcessSupervisor(
        LoggingSettings(
            errors=LOG_ENABLE_ERRORS,
            warnings=LOG_ENABLE_WARNINGS,
            info=LOG_ENABLE_INFO,
            telemetry=LOG_ENABLE_TELEMETRY,
            debug=LOG_ENABLE_DEBUG,
        )
    )
    supervisor.install_signal_handlers()
    if PROC_SCHED_ENABLE:
        # Keep the main process (navigation and state machine) off the
        # core reserved for sensors, and give it a priority edge over the worker children.
        proc_sched.apply(label="main", cpus=PROC_MAIN_CPUS, nice=PROC_MAIN_NICE)
    logger.info("main process scheduling: %s", proc_sched.describe())
    if PROC_SCHED_ENABLE:
        proc_sched.check_core_isolation(set(PROC_MAIN_CPUS) | set(PROC_WORKER_CPUS))

    telemetry = TelemetryService() if INFLUX_ENABLE else None
    if telemetry is not None:
        telemetry.start()
    else:
        logger.warning("influx logging disabled by config")
    last_runtime_telemetry_ts = 0.0
    tof_telemetry_state = {"last_tof_telemetry_ts": 0.0}
    # Stage 2 of the process migration. MappingWorker itself is unchanged either way -- only what
    # its `_mapper` IS changes. In-process it is a SimpleMapper; out-of-process it is a RemoteMapper
    # that enqueues to a child, so the pose integration, raycasting and PNG rendering leave this
    # interpreter while the odometry deadband and the dict flush_motion_estimate() returns stay
    # exactly where navigation/runtime.py and navigation/escape.py expect them.
    map_kwargs = dict(
        width_cm=MAP_INITIAL_WIDTH_CM,
        height_cm=MAP_INITIAL_HEIGHT_CM,
        cell_cm=MAP_CELL_CM,
        obstacle_threshold_cm=MAP_OBSTACLE_CM,
        robot_diameter_cm=ROBOT_WIDTH_CM,
    )
    if PROC_MAPPING_PROCESS:
        # The mapping child loads its own saved map at spawn time (mapping/proc.py::mapping_main)
        # -- it has its own filesystem access, so no round trip through RemoteMapper (fire-and-
        # forget, no return path) is needed here. The child's own log line covers the
        # loaded/starting-fresh acceptance criterion for this path.
        map_backend = build_remote_mapper(
            supervisor,
            map_kwargs,
            scheduling=ChildScheduling(cpus=PROC_WORKER_CPUS, nice=PROC_WORKER_NICE)
            if PROC_SCHED_ENABLE
            else None,
        )
        logger.info("mapping running in its own PROCESS (stage 2)")
        # Same D-14(a) read-the-persisted-file pattern as read_persisted_tag_marks/_grid: the
        # child above loads its OWN pose from this same file independently, but nothing told the
        # parent's MappingWorker pose mirror about it -- see read_persisted_pose's docstring.
        initial_pose = read_persisted_pose()
    else:
        map_backend = SimpleMapper(
            width_cm=MAP_INITIAL_WIDTH_CM,
            height_cm=MAP_INITIAL_HEIGHT_CM,
            cell_cm=MAP_CELL_CM,
            obstacle_threshold_cm=MAP_OBSTACLE_CM,
            robot_diameter_cm=ROBOT_WIDTH_CM,
        )
        if map_backend.load():
            logger.info(
                "map loaded cells_known=%s tags=%s extent=%sx%scm",
                int((map_backend.grid != 0).sum()), len(map_backend.tag_marks),
                map_backend.width_cm, map_backend.height_cm,
            )
        else:
            logger.info("map: no saved map, starting fresh")
        logger.warning("mapping running IN-PROCESS -- this is the pre-migration path")
        # In-process, map_backend IS the real mapper -- just read its pose directly, no need for
        # the persisted-file round trip the other branch needs.
        initial_pose = map_backend.pose
    mapper = MappingWorker(
        map_backend,
        proximity_edge_distance_cm=PROXIMITY_EDGE_DISTANCE_CM,
        proximity_stop_distance_cm=float(SCAN_STOP_DISTANCE_IN) * 2.54,
        proximity_left_forward_cm=PROXIMITY_LEFT_FORWARD_CM,
        proximity_left_lateral_cm=PROXIMITY_LEFT_LATERAL_CM,
        proximity_right_forward_cm=PROXIMITY_RIGHT_FORWARD_CM,
        proximity_right_lateral_cm=PROXIMITY_RIGHT_LATERAL_CM,
        proximity_sensor_pitch_down_deg=PROXIMITY_SENSOR_PITCH_DOWN_DEG,
        poll_hz=PROXIMITY_POLL_HZ,
        initial_pose=initial_pose,
        get_main_state=_get_main_state,
    )
    security_last_alert_ts = 0.0
    security_loop_count = 0
    security_state = new_security_state()
    scan_state = new_scan_state()
    halloween_state = new_halloween_state()
    dance_state = new_dance_state()
    follow_state = new_follow_state(FOLLOW_KIND_FOLLOW)
    dock_state = new_dock_state()
    shared_scan_stuck_state: dict = {}  # escape/hazard-turn memory for the tag approach, line follow, halloween
    # Direction memory for `robo escape`, so repeated manual runs alternate instead of oscillating.
    manual_escape_state = {}
    # Latches True the moment BATTERY_SHUTDOWN_PERCENT is crossed, so check_battery_shutdown() only
    # fires `systemctl poweroff` once even if the reading hovers right at the line.
    battery_shutdown_state = {"triggered": False}
    battery_alert_state: dict = {}  # check_battery_alert's levels, armed until they fire
    # Latches True the moment check_battery_return_home() fires (Workstream G) -- stays True for
    # the rest of this service run, whether the drive home succeeds, is stopped by the operator,
    # or exhausts its replan budget. See that function's own docstring for why it never un-latches.
    battery_return_home_state: dict = {"triggered": False, "consecutive": 0}
    # Session-lifetime "already auto-marked" set for `robo explore`'s AprilTag auto-detect (see
    # behaviors/localize.py::auto_mark_visible_tags) -- can't be read back from mapper.tag_marks
    # under PROC_MAPPING_PROCESS, so it's tracked here instead, same pattern as the state dicts
    # above. `robo map` used to share this set too (2026-09-10) before its own roam loop was
    # retired (Documentation/TODO.md's map/explore consolidation, 2026-09-18) -- explore is the only consumer now.
    marked_tag_ids: set = set()
    manual_map_state: dict = {}
    # Process-lifetime state for `robo explore` (Workstream D) -- same caller-owned-dict pattern
    # as every other behavior's state above. "localize_done"/"fresh" are (re)set at
    # OWW_COMMAND_EXPLORE dispatch each time `robo explore` starts (fresh=True/localize_done=False
    # for a brand-new map, fresh=False/localize_done=False to resume a persisted one -- same
    # dispatch shape `robo map` used to own, D-8/§5.1/D-9); the rest (target_cell/path/blacklist/
    # consecutive_failures/distance_in/session_start_ts/escape_state) are populated lazily by
    # run_explore_mode itself on first use -- see behaviors/explore.py.
    explore_state: dict = {"localize_done": True, "fresh": False}
    def _patrol_map_saved(label):
        """Every roaming behavior patrols the saved map (behaviors/scan.py): with none yet, its dispatch runs
        explore first, which hands back to it (_begin_explore)."""
        if os.path.exists(os.path.join(MAP_DIR, "map.npz")):
            return True
        logger.info("%s: no saved map, exploring first", label)
        return False

    def _begin_explore(handoff_state):
        """Start an explore session: `robo explore`, or a roaming behavior with no map yet (_patrol_map_saved).
        `handoff_state` is the patrol explore hands to once no frontier is reachable."""
        explore_state["handoff_state"] = handoff_state
        # D-8/§5.1, moved here from `robo map`'s own dispatch (Documentation/TODO.md's
        # map/explore consolidation, 2026-09-18): resuming a non-empty persisted
        # map must NOT reset_map() (that would destroy the very persistence
        # Workstream A added), and must not roam -- and therefore must not write a
        # single cell -- until localized against a known tag. A fresh (no saved
        # map) session has nothing to localize against, so it instead runs D-9's
        # fresh-map anchor sweep (a best-effort tag-marking-and-grid-seeding
        # attempt that, unlike the resume gate, never refuses to roam on failure)
        # -- see behaviors/explore.py's `run_explore_mode` docstring for the
        # "fresh"/"localize_done" keys reset here.
        has_saved_map = os.path.exists(os.path.join(MAP_DIR, "map.npz"))
        explore_state["localize_done"] = False
        if has_saved_map:
            explore_state["fresh"] = False
            speak_status("Exploring")
        else:
            mapper.reset_map()
            mapper.save()
            # marked_tag_ids is process-lifetime, not session-lifetime (see its own
            # comment above) -- without clearing it here, a tag already seen in an
            # EARLIER robot.service-lifetime explore session (before this fresh
            # map's reset_map() above) never counts as a "new" anchor again:
            # auto_mark_visible_tags still marks it on the freshly-reset map (so it
            # shows up on the rendered map right away), but
            # _warn_if_fresh_session_marked_no_tags wrongly announces "no tags were
            # marked this session" even though the fresh map now has a perfectly
            # good anchor. Same 2026-09-16 fix `robo map`'s own dispatch needed
            # before its roam loop was retired.
            marked_tag_ids.clear()
            explore_state["fresh"] = True
            speak_status("Starting a new map")
        # 2026-09-18 fix (operator directive): these are SESSION-scoped, unlike
        # "blacklist" (map-scoped, deliberately left alone -- see
        # OWW_COMMAND_MAP_CLEAR/_LOAD above) -- reset them on every new explore
        # session the same way "localize_done" already was, or a second `robo
        # explore` call would inherit the first session's target/failure/
        # distance/timer state instead of starting clean. Found live: without
        # this, session_start_ts in particular is set ONCE per process ever
        # (only reset here would ever clear it), so EXPLORE_MAX_SESSION_SEC
        # would silently start counting down from the process's first-ever
        # explore call, not this one.
        explore_state["target_cell"] = None
        explore_state["path"] = []
        explore_state["consecutive_failures"] = 0
        explore_state["distance_in"] = 0.0
        explore_state["session_start_ts"] = None
        explore_state["escape_state"] = {}
        explore_state["after_hazard"] = False
        if sensorHub is not None:
            sensorHub.reset_encoder_zero()
        elif encoderTracker is not None:
            encoderTracker.zero()

    # State for `robo goto <tag_id>` (Workstream E), fresh from new_goto_state each time goto starts
    # (`robo goto`, the low-battery return, `robo dock`); run_goto_mode fills in the rest -- see behaviors/goto.py.
    goto_state: dict = {"target_tag_id": None, "localize_done": True}
    april_tag_search_mode = "spin"
    april_tag_spin_accum_deg = 0.0
    april_tag_patrol_state: dict = {}  # scan's patrol state for the search (behaviors/apriltag.py)
    # Freshness cursor for the vision-process path (stage 4) -- see behaviors/apriltag.py's
    # 2026-08-09 staleness fix. Only meaningful when visionProxy is not None; harmless otherwise.
    april_tag_last_tags_ts = 0.0
    uptime_start_ts = monotonic()
    sensor_telemetry_stop_event = None
    sensor_telemetry_thread = None
    uptime_last_log_ts = uptime_start_ts

    print_date_time()

    # Stage 4, see config.py for the flag's history/status. The camera can only be opened by ONE
    # process at a time -- picamera2 holds the device exclusively, and procs/supervisor.py's
    # spawn-over-fork rationale already names a camera handle as one of the things that must never
    # be duplicated across processes. So when this flag is on, robotmain does not open the camera at
    # all; every camera-dependent behavior reads tags/faces/detections/line results from visionProxy
    # instead (see behaviors/apriltag.py, security.py, tracking.py, relocalize.py). If the vision
    # process's own camera init failed, visionProxy simply never publishes and every behavior fails
    # closed through the existing require_mode_hardware(require_camera_hw=True) check -- no new
    # failure mode, same one already used for a camera that failed to init in-process.
    visionProxy = None
    if PROC_VISION_PROCESS:
        visionProxy = build_vision_process(
            supervisor,
            scheduling=ChildScheduling(cpus=PROC_WORKER_CPUS, nice=PROC_WORKER_NICE)
            if PROC_SCHED_ENABLE
            else None,
            publish_hz=VISION_PUBLISH_HZ,
            capture_rt_priority=VISION_CAPTURE_RT_PRIORITY if PROC_SCHED_ENABLE else None,
        )
        visionProxy.wait_for_data(timeout_sec=10.0)
        logger.info("vision (camera + CV) running in its own PROCESS (stage 4)")
        picam = None
    else:
        picam = robotcamera.roboCamInit()
        if not robotcamera.camera_available(picam):
            logger.warning("camera unavailable at startup; continuing without camera-dependent modes")

    frame_buffer = None
    if VIDEO_STREAM_ENABLE:
        frame_buffer = VideoFrameBuffer()

    # sleep(10)

    navigation.start(sensor_hub=None, encoder_tracker=None)
    navigation.allStop()
    at_detector = apriltag.Init()
    # With the vision process up, the parent never runs the person detector, and only one process
    # can hold a Coral: loading it here too could grab it before the vision child does.
    if visionProxy is None:
        init_security_mode()

    # --- manual jog (hold-to-move drive + camera), available in STATE_IDLE only ---------------
    def _jog_drive(direction, ttl_sec):
        speed = JOG_SPIN_SPEED if direction in ("cw", "ccw") else JOG_DRIVE_SPEED
        if direction == "fwd":
            # The forward cliff/obstacle gate applies unless config_local sets MANUAL_DRIVE_SAFETY =
            # False. Reverse and spin are unguarded (the ToF sensors face forward and pitch down) --
            # pre-existing, hence the tighter reverse hold cap.
            navigation.forwardDrive(speed, speed, ttl_sec=ttl_sec, safety=MANUAL_DRIVE_SAFETY)
        elif direction == "rev":
            navigation.reverseDrive(speed, speed, ttl_sec=ttl_sec)
        elif direction == "cw":
            # Naming trap: spinRight submits (+s, -s), which is CW under the repo's +deg = CW
            # convention. spinLeft is CCW.
            navigation.spinRight(speed, ttl_sec=ttl_sec)
        elif direction == "ccw":
            navigation.spinLeft(speed, ttl_sec=ttl_sec)

    def _jog_log(level, message):
        getattr(logger, level, logger.info)("%s", message)

    jogController = JogController(
        drive_fn=_jog_drive,
        stop_fn=navigation.allStop,
        log_fn=_jog_log,
        ttl_sec=JOG_TTL_SEC,
        max_hold_sec=JOG_MAX_HOLD_SEC,
        reverse_max_hold_sec=JOG_REVERSE_MAX_HOLD_SEC,
        stale_sec=JOG_STALE_SEC,
        log_every_sec=JOG_LOG_EVERY_SEC,
    )

    # robosense owns acquisition and the servo board; its TOML holds device settings.
    sensorHub = NativeSensorHubProxy(
        prefix=ROBOSENSE_SHM_PREFIX,
        proximity_enable=FLOOR_SENSORS_FITTED,
        distance_array_enable=VL53L5CX_ENABLE,
    )
    sensorHub.wait_for_data(timeout_sec=30.0)
    servokit = sensorHub.servo_hat
    servo.servoJump(servokit, SERVO_PAN, CAM_HOME_PAN_DEG)
    servo.servoJump(servokit, SERVO_TILT, CAM_HOME_TILT_DEG)
    logger.info("sensors from the robosense daemon")
    encoderTracker = sensorHub.encoder_tracker
    navigation.set_encoder_tracker(encoderTracker)
    sensorHub.start()

    # Attach vision to the daemon's published ToF stream.
    if visionProxy is not None:
        sensor_hub_slot_name = getattr(sensorHub, "slot_name", None)
        if sensor_hub_slot_name:
            visionProxy.set_sensor_slot(sensor_hub_slot_name)

    # Start head jogging after the daemon servo client is available.
    panTiltJogger = PanTiltJogger(
        servokit,
        pan_channel=SERVO_PAN,
        tilt_channel=SERVO_TILT,
        step_deg=CAM_JOG_STEP_DEG,
        pan_min_deg=CAM_PAN_MIN_DEG,
        pan_max_deg=CAM_PAN_MAX_DEG,
        tilt_min_deg=CAM_TILT_MIN_DEG,
        tilt_max_deg=CAM_TILT_MAX_DEG,
        home_pan_deg=CAM_HOME_PAN_DEG,
        home_tilt_deg=CAM_HOME_TILT_DEG,
        log_fn=_jog_log,
    )
    panTiltJogger.start()

    # PCB FET outputs (fans, aux rails), all OFF until `robo output`. No shutdown hook needed: the
    # gate pull-downs turn every output off once this process lets go of its pins.
    powerOutputs = None
    if POWER_OUTPUT_GPIOS:
        try:
            powerOutputs = PowerOutputs(POWER_OUTPUT_GPIOS, pwm_hz=POWER_OUTPUT_PWM_HZ)
        except Exception as err:
            logger.error("power outputs init failed: %s", err)

    # IR LEDs at the camera head: on while the image is dark. Ticked at 5 Hz in the main loop.
    irLights = None
    irLightsNextTick = 0.0
    if IR_LED_OUTPUTS and powerOutputs is not None and visionProxy is not None:
        irLights = IrLightController(
            powerOutputs,
            IR_LED_OUTPUTS,
            duty=IR_LED_DUTY,
            dark_level=IR_LED_DARK_LEVEL,
            light_level=IR_LED_LIGHT_LEVEL,
            hold_sec=IR_LED_HOLD_SEC,
            recheck_sec=IR_LED_RECHECK_SEC,
            settle_sec=IR_LED_SETTLE_SEC,
            probe_timeout_sec=IR_LED_PROBE_TIMEOUT_SEC,
        )
        logger.info("ir lights: %s follow the camera's darkness", ", ".join(IR_LED_OUTPUTS))

    powerState = AwakePowerState(
        enabled=POWER_SAVE_ENABLE, idle_sec=POWER_SAVE_IDLE_SEC, now=monotonic(),
        set_head_power=lambda enabled: servo.set_head_power(servokit, enabled),
        release_motors=navigation.power_save, outputs=powerOutputs,
        off_outputs=tuple(IR_LED_OUTPUTS) + tuple(POWER_SAVE_OUTPUTS), ir_lights=irLights,
    )

    try:
        flowOdometry = FlowOdometry.from_config(config)
    except (ValueError, AttributeError) as err:
        # A bad OPTICAL_FLOW_* setting costs the flow sensor, never the robot: odometry stays on the encoders.
        logger.error("optical flow settings rejected (%s); odometry runs on the encoders only", err)
        flowOdometry = None
    motionEstimator = MotionEstimator(
        sensorHub,
        imu_use_for_dead_reckoning=IMU_USE_FOR_DEAD_RECKONING,
        imu_max_sample_age_sec=IMU_MAX_SAMPLE_AGE_SEC,
        encoder_track_width_cm=ENCODER_ODOMETRY_TRACK_WIDTH_CM,
        poll_hz=50.0,
        max_sample_delta_in=ENCODER_MAX_SAMPLE_DELTA_IN,
        flow_odometry=flowOdometry,
        flow_for_travel=OPTICAL_FLOW_ODOMETRY,
        flow_max_age_sec=OPTICAL_FLOW_MAX_AGE_SEC,
    )
    motionEstimator.start()
    mapper.bind_sensor_hub(sensorHub)
    mapper.bind_motion_estimator(motionEstimator)
    mapper.start()
    # Start the video stream now that the sensor hub and motion estimator exist, so the web page can serve the
    # 8x8 ToF overlay, IMU heading and optical flow use from them.
    if frame_buffer is not None:
        MjpegStreamServer(
            frame_buffer,
            port=VIDEO_STREAM_PORT,
            fps=VIDEO_STREAM_FPS,
            picam=picam,
            vision_proxy=visionProxy,
            sensor_hub=sensorHub,
            # Lets the page grey out the jog pads outside STATE_IDLE. Advisory only -- the
            # authoritative idle-only check lives in the dispatch below.
            get_main_state=_get_main_state,
            power_outputs=powerOutputs,
            motion_estimator=motionEstimator,
        ).start()
        logger.info("video stream available at http://%s:%s/", socket.gethostname(), VIDEO_STREAM_PORT)
    # Floor-sensor watchdog: a floor sensor still down after FLOOR_SENSOR_RECOVER_SEC (movement is
    # paused until then) ends whatever is running (STOP cancels motion on this thread, then the main
    # loop drops to idle) and says so; require_motion_ok refuses new motion until both read cleanly
    # again. navigation/floor_watchdog.py.
    # Started whenever there is a hub: the floor pair is always fitted, and a SensorHub whose sensors
    # failed at bring-up reports proximity_enable False -- exactly the case to report.
    if FLOOR_WATCHDOG_ENABLE and sensorHub is not None:
        def _on_floor_fault(detail):
            logger.error("floor sensor error: %s, not back after %.0f s (state=%s): stopping",
                         detail, FLOOR_SENSOR_RECOVER_SEC, mainState)
            audioQueue.put(OWW_COMMAND_STOP)
            speak_status("Floor sensor error")

        def _on_floor_clear():
            logger.info("floor sensors OK again")

        floorWatchdog = FloorSensorWatchdog(
            sensorHub,
            max_age_sec=PROXIMITY_MAX_AGE_SEC,
            poll_hz=FLOOR_WATCHDOG_POLL_HZ,
            glitch_sec=FLOOR_SENSOR_GLITCH_SEC,
            recover_sec=FLOOR_SENSOR_RECOVER_SEC,
            clear_sec=FLOOR_WATCHDOG_CLEAR_SEC,
            startup_grace_sec=FLOOR_WATCHDOG_STARTUP_GRACE_SEC,
            on_fault=_on_floor_fault,
            on_clear=_on_floor_clear,
        )
        set_floor_watchdog(floorWatchdog)
        floorWatchdog.start()
    # Person map: one thread, independent of the active behavior (mapping/person_map.py). Needs the
    # vision PROCESS -- the in-process camera path publishes no person_check.
    if PERSON_MAP_ENABLE and visionProxy is not None:
        PersonMapWatcher(
            mapper, visionProxy, sensor_hub=sensorHub,
            get_pan_tilt=lambda: (servo.last_requested_angle(SERVO_PAN), servo.last_requested_angle(SERVO_TILT)),
        ).start()
    # Passive tag fixes (mapping/tag_passive_fix.py): position from a known tag in view while the robot is still.
    if TAG_PASSIVE_FIX_ENABLE and visionProxy is not None:
        PassiveTagFixer(
            mapper, visionProxy,
            get_pan_tilt=lambda: (servo.last_requested_angle(SERVO_PAN), servo.last_requested_angle(SERVO_TILT)),
        ).start()
    # Place recognition keyframes (mapping/place_keyframes.py): mapping behaviours, still, on a trusted pose.
    if PLACE_RECOG_ENABLE and visionProxy is not None:
        PlaceKeyframer(
            mapper, visionProxy, get_main_state=_get_main_state,
            get_pan_tilt=lambda: (servo.last_requested_angle(SERVO_PAN), servo.last_requested_angle(SERVO_TILT)),
        ).start()
    # Camera obstacle memory (navigation/camera_obstacles.py): ranges the vision process's obstacle bases and
    # answers the forward-corridor check the controller and roam loop add to the 8x8's.
    camera_obstacles = None
    if CAMERA_OBSTACLE_ENABLE and visionProxy is not None:
        camera_obstacles = CameraObstacleMemory(
            mapper, visionProxy,
            get_pan_tilt=lambda: (servo.last_requested_angle(SERVO_PAN), servo.last_requested_angle(SERVO_TILT)),
        ).start()
    navigation.configure(
        sensor_hub=sensorHub, encoder_tracker=encoderTracker, motion_estimator=motionEstimator,
        camera_obstacles=camera_obstacles,
    )
    imuReader = motionEstimator

    sensor_telemetry_stop_event, sensor_telemetry_thread = start_sensor_telemetry_loop(
        telemetry,
        get_main_state=_get_main_state,
        imu_reader=imuReader,
        encoder_tracker=encoderTracker,
        sensor_hub=sensorHub,
        latest_snapshot_fn=latest_sensor_snapshot,
        edge_threshold_cm=PROXIMITY_EDGE_DISTANCE_CM,
        telemetry_log_sensors_in_sleep=TELEMETRY_LOG_SENSORS_IN_SLEEP,
        state_sleep=STATE_SLEEP,
        imu_every_sec=TELEMETRY_IMU_EVERY_SEC,
        encoder_every_sec=TELEMETRY_ENCODER_EVERY_SEC,
        tof_every_sec=TELEMETRY_TOF_EVERY_SEC,
        battery_every_sec=TELEMETRY_BATTERY_EVERY_SEC,
        cpu_every_sec=TELEMETRY_CPU_EVERY_SEC,
        mem_every_sec=TELEMETRY_MEM_EVERY_SEC,
        cpu_usage_every_sec=TELEMETRY_CPU_USAGE_EVERY_SEC,
        log_imu_every_sec=LOG_IMU_EVERY_SEC,
        log_encoder_every_sec=LOG_ENCODER_EVERY_SEC,
        log_proximity_every_sec=LOG_PROXIMITY_EVERY_SEC,
        log_battery_every_sec=LOG_BATTERY_EVERY_SEC,
        log_cpu_every_sec=LOG_CPU_EVERY_SEC,
        log_mem_every_sec=LOG_MEM_EVERY_SEC,
        log_drive_encoder_every_sec=LOG_DRIVE_ENCODER_EVERY_SEC,
        log_sensors_every_sec=LOG_SENSORS_EVERY_SEC,
        log_i2c_rates_every_sec=LOG_I2C_RATES_EVERY_SEC,
        vision_proxy=visionProxy,
        log_vision_rates_every_sec=LOG_VISION_RATES_EVERY_SEC,
        is_driving_fn=navigation.is_driving,
        get_requested_drive_state_fn=navigation.get_requested_drive_state,
        get_drive_state_fn=navigation.get_drive_state,
        get_balance_state_fn=navigation.get_balance_state,
        log_balance_every_sec=LOG_BALANCE_EVERY_SEC,
    )

    # Wake-word listening is ON as of 2026-08-03. It was off from 2026-08-02 only to protect sensor
    # sampling, and stage 1 of the process migration removed that reason -- the listener runs in its
    # own process, so its TFLite inference no longer holds the GIL the sensor threads need.
    # AUDIO_WAKEWORD_ENABLE in config.py is the single switch; ROBO_ENABLE_AUDIO=1 turns it on for
    # one run when the config default is off.
    env_enable = os.environ.get("ROBO_ENABLE_AUDIO", "").strip().lower() in ("1", "true", "yes")
    audio_enabled = AUDIO_WAKEWORD_ENABLE or env_enable

    if audio_enabled:
        from voice_command_catalog import missing_wakeword_models

        required_models = ("rowbow",) if AUDIO_INTERFACE == AUDIO_INTERFACE_OPENAI_REALTIME else None
        missing_models = missing_wakeword_models(Path(__file__).resolve().parent, required_models)
        if missing_models:
            logger.warning(
                "Voice control disabled: %d wake-word models missing; configure ROBO_WAKEWORD_MODEL_DIR "
                "with classifiers you are licensed to use. FIFO/web controls remain available.",
                len(missing_models),
            )
            audio_enabled = False

    # Shared "do not listen" deadline, so the robot cannot hear itself speak. Created even when the
    # listener is off, so every speak() path behaves identically either way.
    speechGateValue = mp.get_context("spawn").Value("d", 0.0)
    install_gate(SpeechGate(shared=speechGateValue))
    # Set for the duration of one OpenAI Realtime session (see robot_speech.py's module docstring,
    # "A SECOND, RELATED PROBLEM" section) so speak() and the STATE_WAITING_COMMAND timeout below
    # both know the Realtime session's own voice currently owns the speaker/mic. Created even when
    # AUDIO_INTERFACE is OPENWAKEWORD, same reasoning as speechGateValue: every path behaves
    # identically whether or not this interface is in use.
    voiceSessionFlagValue = mp.get_context("spawn").Value("b", 0)
    install_voice_session_flag(VoiceSessionFlag(shared=voiceSessionFlagValue))
    # Wake-word listening on/off (web mic button, `robo listen`). Starts ON every boot. Created even
    # with the listener disabled, so /listen and LISTEN behave the same either way.
    listeningValue = mp.get_context("spawn").Value("b", 1)
    install_listening_flag(ListeningFlag(shared=listeningValue))
    audioThreadObj = None
    if not audio_enabled:
        logger.info(
            "audio wake-word listener DISABLED (config AUDIO_WAKEWORD_ENABLE=%s, env enable=%s) "
            "-- voice control off, FIFO/web commands unaffected",
            AUDIO_WAKEWORD_ENABLE,
            env_enable,
        )
    elif AUDIO_INTERFACE == AUDIO_INTERFACE_OPENAI_REALTIME:
        # New audio interface (voice/openai-realtime-agent branch): same wake-word trigger, but the
        # conversation itself is an OpenAI Realtime API session instead of openwakeword's fixed
        # per-phrase models. This process never touches audioQueue -- see procs/openai_voice.py's
        # own docstring for why (it writes tokens straight to the command FIFO instead, like a
        # voice-driven `robo` CLI), so no rebuild hook is needed: nothing here holds a queue
        # reference a killed child could leave in a bad state for the replacement to inherit.
        from procs.openai_voice import openai_voice_main

        supervisor.spawn(
            "openai-voice",
            openai_voice_main,
            speechGateValue,
            None,
            voiceSessionFlagValue,
            listeningValue,
            scheduling=ChildScheduling(cpus=PROC_WORKER_CPUS, nice=PROC_WORKER_NICE)
            if PROC_SCHED_ENABLE
            else None,
        )
        logger.info("audio interface: OpenAI Realtime voice agent (wake-word-triggered)")
    elif PROC_WAKEWORD_PROCESS:
        # Stage 1 of the process migration. The listener runs in its own interpreter, so its TFLite
        # inference can no longer hold the GIL that the sensor threads need. A bridge thread moves
        # command ids from the cross-process queue into audioQueue, which means nothing downstream
        # (the drain below, the FIFO injector that shares this queue, the dispatch) changes at all.
        _wake_ctx = mp.get_context("spawn")
        # Boxed so the bridge thread and the restart hook share one mutable reference.
        wakewordQueueBox = [_wake_ctx.Queue()]
        wakewordChild = supervisor.spawn(
            "wakeword",
            wakeword_main,
            wakewordQueueBox[0],
            speechGateValue,
            listeningValue,
            scheduling=ChildScheduling(cpus=PROC_WORKER_CPUS, nice=PROC_WORKER_NICE)
            if PROC_SCHED_ENABLE
            else None,
        )

        def _rebuild_wakeword():
            # Fresh queue for the replacement: this child is the PRODUCER, and one killed while its
            # feeder thread held the queue's write lock deadlocks the replacement exactly as the
            # mapping child did on the read side.
            wakewordQueueBox[0] = _wake_ctx.Queue()
            return (wakewordQueueBox[0], speechGateValue, listeningValue)

        wakewordChild.rebuild = _rebuild_wakeword
        bridgeThread = Thread(
            target=wakeword_bridge,
            args=(lambda: wakewordQueueBox[0], audioQueue),
            name="wakeword-bridge",
            daemon=True,
        )
        bridgeThread.start()
        logger.info("wake-word listener running in its own PROCESS (stage 1)")
    else:
        from audio_pipeline import audioThread

        audioThreadObj = Thread(
            target=audioThread,
            args=(audioQueue, SpeechGate(shared=speechGateValue), ListeningFlag(shared=listeningValue)),
        )
        audioThreadObj.daemon = True
        audioThreadObj.start()
        logger.warning("wake-word listener running as a THREAD -- this is the pre-migration path")

    injectThreadObj = Thread(target=commandInjectorThread, args=(audioQueue,))
    injectThreadObj.daemon = True
    injectThreadObj.start()
    speak("Starting Up")

    while True:
        metrics.tick_loop()
        # Child liveness. Self-throttled to 1 Hz internally, so this is nearly free at 50 Hz. A
        # child that dies is otherwise SILENT -- the parent keeps running and the subsystem just
        # stops, which is a worse failure mode than the thread crashes this replaced.
        supervisor.poll()

        imu_age = None
        if imuReader is not None:
            imu_age = imuReader.latest_age_sec()
        drain_navigation_events()

        if powerState.awake and irLights is not None and visionProxy is not None and monotonic() >= irLightsNextTick:
            irLightsNextTick = monotonic() + 0.2
            brightness, frame_ts = visionProxy.latest_brightness()
            irLights.tick(monotonic(), brightness, frame_ts)

        # Phone alerts for a draining battery (tools/hw_alerts.py posts the log line). Every tick, any state.
        check_battery_alert(sensorHub, battery_alert_state)

        # Battery-critical shutdown. Unconditional -- checked every tick regardless of state, same
        # as the jog deadman below, since a behavior could be mid-run when the pack crosses the
        # line. Latched (see battery_shutdown_state), so this is a cheap dict read on every tick
        # after the first.
        if check_battery_shutdown(sensorHub, battery_shutdown_state):
            # Coast, not brake: not a hazard stop, and coasting disables the motor drivers (EN high on the MAX14870
            # PCB), which a braked stop at 0% PWM leaves enabled and drawing current.
            navigation.allStop(brake=False)
            mainState = STATE_IDLE

        # Low-battery return-to-home (Workstream G). Unconditional and edge-triggered (see
        # check_battery_return_home's own docstring), same placement/reasoning as the shutdown
        # check above -- it must be able to preempt a behavior mid-run, not just at a state's own
        # entry point. It is `robo dock` with a battery trigger instead of a CLI command
        # (behaviors/dock.py::start_dock): goto's route to the dock, then the dock approach, or the
        # approach alone when already near the dock. Deliberately does NOT call require_motion_ok() -- that gate only
        # lives in the normal CLI dispatch path, which this trigger never goes through, so the
        # exemption from BATTERY_REFUSE_COMMANDS_PERCENT is automatic and narrow by construction.
        if check_battery_return_home(sensorHub, battery_return_home_state):
            navigation.allStop(brake=False)  # coast, as the shutdown above: drivers disabled until goto drives
            mainState, home_state = start_dock(mapper, battery_return=True)
            if mainState == STATE_GOTO:
                goto_state = home_state
            else:
                dock_state = home_state
            if sensorHub is not None:
                sensorHub.reset_encoder_zero()
            elif encoderTracker is not None:
                encoderTracker.zero()

        # Jog deadman. Runs unconditionally, before dispatch and outside every state branch, so it
        # cannot be skipped by whatever the state machine is doing. This is policy (per-press hold
        # cap + logging) layered on the navigation controller's own velocity TTL, which is the hard
        # floor that survives even a stalled main loop. (2026-07-30)
        jogController.tick(monotonic())
        # Leaving idle with a button still held: stop the jog rather than let it ride into the
        # behavior that is starting.
        if jogController.active() and not jog_allowed(mainState):
            jogController.cancel(monotonic(), reason="left-idle")
        if panTiltJogger is not None and not jog_allowed(mainState):
            # Behaviors command their own pan/tilt, so any manual target we hold is now stale.
            panTiltJogger.sync_from_driver()

        # verbalCommand = CheckForAudioCommand(mic_stream, owwModel)
        verbalCommand = 0
        verbalArg = None
        while not audioQueue.empty():
            queued = audioQueue.get()
            if isinstance(queued, tuple):
                verbalCommand = queued[0]
                verbalArg = queued[1]
            else:
                verbalCommand = queued
                verbalArg = None
            # A jog that sat in the queue behind a blocking primitive describes a button that may
            # already have been released. Drop it and keep draining rather than acting on it late.
            # Everything else keeps the historical one-command-per-tick behavior.
            if verbalCommand in (OWW_COMMAND_JOG_DRIVE, OWW_COMMAND_JOG_CAM):
                _, rx_ts = _jog_arg(verbalArg)
                if rx_ts is not None and (monotonic() - float(rx_ts)) > JOG_STALE_SEC:
                    verbalCommand = 0
                    verbalArg = None
                    continue
            break
        voice_session = get_voice_session_flag()
        drive_state = navigation.get_drive_state()
        powerState.tick(
            monotonic(), command=bool(verbalCommand) or not audioQueue.empty(),
            busy=(mainState not in (STATE_IDLE, STATE_SLEEP) or navigation.is_driving()
                  or any(abs(float(drive_state.get(side, 0.0))) > 1e-6 for side in ("left", "right"))
                  or jogController.active()
                  or (voice_session is not None and voice_session.active())
                  or (servo.head_powered() and monotonic() - servo.head_moved_at() < 1.0)),
        )
        if verbalCommand:
            metrics.tick_command()
            # Jog keepalives arrive several times a second; logging each one would bury the journal.
            # The jog controller logs start/stop, and test_injector logs the FIFO side (throttled).
            if verbalCommand in (OWW_COMMAND_JOG_DRIVE, OWW_COMMAND_JOG_CAM):
                pass
            elif verbalArg is None:
                logger.info("command received id=%s state=%s", verbalCommand, mainState)
            else:
                logger.info("command received id=%s arg=%s state=%s", verbalCommand, verbalArg, mainState)

        if verbalCommand == OWW_COMMAND_STOP:
            # Ingress already canceled motion independently of this loop. Exit the behavior
            # BEFORE releasing the latch; passing STOP into another tick can start a new leg
            # before that behavior reaches its own late command check.
            _guarded(None, "stop-jog", jogController.cancel)(monotonic(), reason="operator-stop")
            if mapper is not None and mainState in (STATE_EXPLORE, STATE_GOTO, STATE_SCAN_SPACE, STATE_MAP_SPACE, STATE_MANUAL_MAP):
                _guarded(None, "stop-path-cleanup", mapper.set_current_path)([])
                _guarded(None, "stop-map-save", mapper.save)()
            mainState = STATE_IDLE
            verbalCommand = 0
            verbalArg = None
            _guarded(None, "stop-dance", stop_dance)(dance_state, powerOutputs)
            audioQueue.acknowledge_stop()

        if verbalCommand == OWW_COMMAND_TEST_MOTOR_CHANNELS:
            if require_motion_ok("motor channel test", sensorHub):
                _run_motor_channel_diagnostic()
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_TEST_MOTOR_DIR:
            if require_motion_ok("motor direction test", sensorHub):
                _run_motor_direction_diagnostic()
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_IMU_RESET:
            if sensorHub is not None:
                sensorHub.reset_imu_heading()
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_IMU_RECAL:
            if sensorHub is not None:
                sensorHub.recalibrate_imu()
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_GET_STATUS and mainState != STATE_WAITING_COMMAND:
            # get_status is produced by the always-listening wake-word process. Treat it like the
            # other voice commands: a recognition while idle is only a false-positive candidate,
            # not permission to speak. The read-only CLI uses /imu directly, so it does not need
            # this command to bypass the "Robo" wake window.
            logger.info("status command ignored outside wake window state=%s", mainState)
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_VOLUME:
            # Unconditional, like IMU_RESET/IMU_RECAL above: a mixer level, not motion, so it runs
            # regardless of mainState and never touches it.
            volume_arg = verbalArg[0] if isinstance(verbalArg, tuple) and verbalArg else None
            if volume_arg is None:
                logger.warning("volume: no value given, ignoring")
            else:
                percent = max(0, min(100, int(round(float(volume_arg)))))
                if set_volume(percent):
                    logger.info("volume set to %s%%", percent)
                else:
                    logger.warning("volume: failed to set to %s%%", percent)
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_LISTEN:
            # Unconditional, like VOLUME: a mic switch, not motion. It does not cancel a wake
            # window already open, only what the listener hears next.
            listening = get_listening_flag()
            enable = verbalArg[0] if isinstance(verbalArg, tuple) and verbalArg else None
            if listening is None or enable is None:
                logger.warning("listen: bad argument %r, ignoring", verbalArg)
            else:
                listening.set(bool(enable))
                logger.info("wake-word listening %s", "ON" if enable else "OFF")
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_OBSTACLE_STOP:
            # Unconditional, like LISTEN: a test switch on the drive gate, not motion. Takes effect on the
            # gate's next tick, mid-behavior included.
            enable = verbalArg[0] if isinstance(verbalArg, tuple) and verbalArg else None
            if enable is None:
                logger.warning("obstacle stop: bad argument %r, ignoring", verbalArg)
            else:
                navigation.set_obstacle_stop_override(0.0 if enable else OBSTACLE_STOP_OVERRIDE_SEC)
                speak_status("Obstacle stops on" if enable else "Obstacle stops off")
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_POWER_OUTPUT:
            # Unconditional, like VOLUME: a switched supply, not motion, so it runs regardless of
            # mainState and never touches it.
            if powerOutputs is None:
                logger.warning("power output: none configured on this robot (POWER_OUTPUT_GPIOS)")
            elif isinstance(verbalArg, tuple) and len(verbalArg) == 2:
                powerOutputs.set(verbalArg[0], verbalArg[1])
            else:
                logger.warning("power output: bad argument %r, ignoring", verbalArg)
            verbalCommand = 0

        if verbalCommand in (OWW_COMMAND_TEST_MOVE_BOX, OWW_COMMAND_TEST_MOVE_CROSS):
            if require_motion_ok("test routine", sensorHub):
                navigation.allStop()
                mainState = STATE_IDLE
                _guarded(None, "test-routine", run_selected_test_routine)(
                    verbalCommand,
                    mapper=mapper,
                    imuReader=imuReader,
                    encoderTracker=encoderTracker,
                    sensorHub=sensorHub,
                    apply_odometry_fn=apply_test_motion_odometry,
                )
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_PRIMITIVE_SPIN:
            if require_motion_ok("spin", sensorHub):
                spin_speed_arg = None
                if isinstance(verbalArg, tuple):
                    target_deg = float(verbalArg[0])
                    spin_speed_arg = verbalArg[1]
                else:
                    target_deg = float(verbalArg or 0.0)
                run_primitive_spin(
                    target_deg,
                    spin_speed_arg,
                    mapper,
                    imuReader,
                    encoderTracker,
                    sensorHub=sensorHub,
                )
            mainState = STATE_IDLE
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_PRIMITIVE_DRIVE:
            if require_motion_ok("drive", sensorHub):
                drive_speed_arg = None
                if isinstance(verbalArg, tuple):
                    inches = float(verbalArg[0])
                    drive_speed_arg = verbalArg[1]
                else:
                    inches = float(verbalArg or 0.0)
                run_primitive_drive(
                    inches,
                    drive_speed_arg,
                    mapper,
                    imuReader,
                    encoderTracker,
                    sensorHub=sensorHub,
                )
            mainState = STATE_IDLE
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_PRIMITIVE_ARC:
            if require_motion_ok("arc", sensorHub):
                arc_speed_arg = None
                arc_bias = 0.0
                if isinstance(verbalArg, tuple):
                    arc_inches = float(verbalArg[0])
                    arc_bias = float(verbalArg[1])
                    arc_speed_arg = verbalArg[2] if len(verbalArg) > 2 else None
                else:
                    arc_inches = float(verbalArg or 0.0)
                run_primitive_arc(
                    arc_inches,
                    arc_bias,
                    arc_speed_arg,
                    mapper,
                    imuReader,
                    encoderTracker,
                    sensorHub=sensorHub,
                )
            mainState = STATE_IDLE
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_MARK_TAG:
            _handle_mark_tag(verbalArg, mapper, visionProxy)
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_PEOPLE_CLEAR:
            logger.info("command: people clear")
            mapper.clear_people()
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_MAP_CLEAR:
            _handle_map_clear(mapper)
            # 2026-09-18 fix (operator directive): explore_state["blacklist"] is process-lifetime
            # (like marked_tag_ids/stuck_state), so it must live exactly as long as the MAP it
            # describes -- a point blacklisted because it was genuinely unreachable on THIS map is
            # still valid knowledge for the next `robo explore` session on the same map (resetting
            # it every session just re-attempts the same doomed target and re-triggers a pointless
            # corner escape), but it is meaningless the instant the map itself is wiped. Entries
            # also expire on their own after EXPLORE_BLACKLIST_EXPIRE_SEC (behaviors/explore.py::
            # _active_blacklist_cells) -- this hard reset is for the map going away, not the only
            # way a blacklisted point ever comes back into play.
            explore_state["blacklist"] = {}
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_MAP_SAVE:
            map_save_name = verbalArg[0] if isinstance(verbalArg, tuple) and verbalArg else None
            if map_save_name is None:
                logger.warning("map --save: no name given, nothing saved")
            else:
                _handle_map_save(map_save_name, mapper)
            verbalCommand = 0

        if verbalCommand == OWW_COMMAND_MAP_LOAD:
            map_load_name = verbalArg[0] if isinstance(verbalArg, tuple) and verbalArg else None
            if map_load_name is None:
                logger.warning("map --load: no name given, nothing loaded")
            else:
                _handle_map_load(map_load_name, mapper)
                # Same reasoning as OWW_COMMAND_MAP_CLEAR above -- a DIFFERENT map's unreachable
                # points are not this one's, even if some cell coordinates happen to collide.
                explore_state["blacklist"] = {}
            verbalCommand = 0

        # --- manual jog (hold-to-move), IDLE ONLY ---------------------------------------------
        # Deliberately NOT like the primitives above: a jog never preempts. If the robot is running
        # a behavior the command is refused outright -- no motion, no state change, the behavior
        # continues undisturbed. The web D-pad greys out to match. (2026-07-30)
        if verbalCommand in (OWW_COMMAND_JOG_DRIVE, OWW_COMMAND_JOG_CAM):
            jogDirection, jogRxTs = _jog_arg(verbalArg)
            jogDirection = jogDirection or "stop"
            jogRxTs = monotonic() if jogRxTs is None else jogRxTs
            # battery_low_for_motion() is silent (no speak) -- a held button re-sends several
            # keepalives a second, and require_motion_ok()'s speak_status() would spam the TTS.
            # jogController.reject() below already logs its own rate-limited line instead.
            jog_battery_low = battery_low_for_motion(sensorHub)
            if jog_allowed(mainState) and not jog_battery_low:
                if verbalCommand == OWW_COMMAND_JOG_DRIVE:
                    jogController.on_command(jogDirection, jogRxTs, monotonic())
                elif panTiltJogger is not None:
                    panTiltJogger.jog(jogDirection)
            else:
                # reject() still honours "stop" -- refusing to stop would be backwards.
                reject_reason = "battery low" if jog_battery_low else "manual control is idle-only"
                jogController.reject(jogDirection, mainState, monotonic(), reason=reject_reason)
            verbalCommand = 0

        # A 360 scan only makes sense inside manual-map; anywhere else, say so rather than ignore it.
        if verbalCommand == OWW_COMMAND_SCAN360 and mainState != STATE_MANUAL_MAP:
            logger.info("scan360: refused (state=%s, needs manual-map)", mainState)
            verbalCommand = 0

        # Exact absolute pan/tilt set (robo cam set <pan_deg> <tilt_deg>) -- same IDLE-only /
        # battery gate as the jog above, since it's the same category of command (manual camera
        # positioning, no chassis motion). Added for hardware iteration where the jog's fixed
        # step (6deg) is too coarse to hunt down a specific angle (2026-09-10, self-obstruction
        # investigation after a pan/tilt mechanical rebuild).
        if verbalCommand == OWW_COMMAND_CAM_SET:
            cam_set_battery_low = battery_low_for_motion(sensorHub)
            if jog_allowed(mainState) and not cam_set_battery_low and panTiltJogger is not None:
                if isinstance(verbalArg, tuple) and len(verbalArg) == 2:
                    pan_deg, tilt_deg = verbalArg
                    panTiltJogger.jog_to(pan_deg=float(pan_deg), tilt_deg=float(tilt_deg))
                else:
                    logger.warning("cam set: malformed arg=%s, ignoring", verbalArg)
            else:
                reason = "battery low" if cam_set_battery_low else "manual control is idle-only"
                logger.info("cam set: refused (%s)", reason)
            verbalCommand = 0

        if visionProxy is not None and mainState not in (
            STATE_APRIL_TAG,
            STATE_FOLLOW_LINE,
            STATE_FOLLOW_FACE,
            STATE_SECURITY,
            STATE_HALLOWEEN,
            STATE_FOLLOW_ME,
            STATE_DOCK,
            STATE_EXPLORE,
            STATE_GOTO,
            STATE_MANUAL_MAP,
        ):
            # Manual-map sets MODE_APRILTAG itself (continuous stationary tag marking).
            # Only these six camera-dependent behaviors ever narrow the vision process's mode
            # themselves (each calls set_mode() from inside its own run_*_mode()) -- nothing else
            # ever did, so idle, waiting-for-command and scan all left it at whatever it was last set
            # to, which at startup is MODE_ALL (every detector, including apriltag). set_mode()
            # dedupes against the last mode it actually sent, so this costs nothing once idle is
            # reached. Explore mode joined it (Workstream D) since its localize-before-roaming gate
            # needs AprilTag detection. Goto mode joined it for the same reason plus its own
            # en-route opportunistic pose fix (Workstream E). Map mode joined it 2026-08-10 for the
            # same reason as explore, back when `robo map` still roamed and auto-marked tags itself
            # -- left this list 2026-09-18 when that roam loop was retired (Documentation/TODO.md's map/explore
            # consolidation): the stub it left behind (behaviors/map_space.py) touches no vision
            # state at all.
            # Idle itself keeps watching (person + face boxes/names on the web stream) when
            # VISION_IDLE_WATCH; the vision process falls back to idle without a Coral.
            watch = VISION_IDLE_WATCH and mainState == STATE_IDLE
            visionProxy.set_mode(MODE_WATCH if watch else MODE_IDLE)
        if mainState != STATE_DANCE:
            _guarded(None, "dance-cleanup", stop_dance)(dance_state, powerOutputs)
        if mainState != STATE_HALLOWEEN:
            # Every way out of halloween mode (STOP's global handler, battery return-home, an
            # exception in _guarded) lands here, so the ghost sound can never outlive the mode.
            stop_halloween_sound()
        if mainState != STATE_SECURITY:
            # Same for security's person watch thread.
            stop_security_watch(security_state)

        if mainState == STATE_IDLE:
            # The re-centre is skipped while a manual camera jog holds the servos, otherwise it
            # would sweep the operator's aim straight back to home on the very next iteration.
            # Idle behavior is byte-identical whenever nobody has jogged. (2026-07-30)
            if powerState.awake and (panTiltJogger is None or not panTiltJogger.manual_hold_active()):
                servo.servoJump(servokit, SERVO_PAN, CAM_HOME_PAN_DEG)
                servo.servoJump(servokit, SERVO_TILT, CAM_HOME_TILT_DEG)
            if verbalCommand == OWW_COMMAND_ROBO:
                # got wake word
                if ENABLE_TEST_MODE:
                    _guarded(None, "test-routine", run_selected_test_routine)(
                        OWW_COMMAND_TEST_MOVE_BOX,
                        mapper=mapper,
                        imuReader=imuReader,
                        encoderTracker=encoderTracker,
                        sensorHub=sensorHub,
                        apply_odometry_fn=apply_test_motion_odometry,
                    )
                    mapper.save()
                    mainState = STATE_IDLE
                else:
                    mainState = STATE_WAITING_COMMAND
                    speak("Yes how Can I help You")
                    wait = 200
        elif mainState == STATE_WAITING_COMMAND:
            # wait for next command for 1 minute
            #
            # Live-tested 2026-09-11: this window is actually ~200 ticks at ~48Hz, i.e. ~4 SECONDS,
            # not 1 minute -- far shorter than a real OpenAI Realtime conversation. Held open
            # (neither counted down nor expired) for as long as a session is active, so a mode
            # command (explore/goto/...) the model sends after a longer exchange doesn't get
            # silently dropped because mainState had already reverted to idle underneath it.
            _voice_session = get_voice_session_flag()
            _session_active = _voice_session is not None and _voice_session.active()
            if wait == 0 and not _session_active:
                mainState = STATE_IDLE
                speak("Going To Sleep")
            else:
                if not _session_active:
                    wait = wait - 1
                if verbalCommand == OWW_COMMAND_APRIL:
                    if require_motion_ok("apriltag", sensorHub) and require_mode_hardware(
                        "apriltag",
                        picam=picam,
                        sensorHub=sensorHub,
                        vision_proxy=visionProxy,
                        require_camera_hw=True,
                        require_proximity_hw=True,
                    ):
                        april_tag_search_mode = "spin"
                        april_tag_spin_accum_deg = 0.0
                        april_tag_last_tags_ts = 0.0
                        april_tag_patrol_state.clear()
                        if _patrol_map_saved("apriltag search"):
                            mainState = STATE_APRIL_TAG
                            servo.servoMove(servokit, SERVO_PAN, CAM_STRAIGHT_PAN_DEG)
                            servo.servoMove(servokit, SERVO_TILT, CAM_HOME_TILT_DEG)
                            speak_status("Finding April Tag")
                        else:
                            mainState = STATE_EXPLORE
                            _begin_explore(STATE_APRIL_TAG)
                elif verbalCommand == OWW_COMMAND_LINE:
                    if require_motion_ok("line follow", sensorHub) and require_mode_hardware(
                        "line follow",
                        picam=picam,
                        sensorHub=sensorHub,
                        vision_proxy=visionProxy,
                        require_camera_hw=True,
                        require_proximity_hw=True,
                    ):
                        mainState = STATE_FOLLOW_LINE
                        servo.servoMove(servokit, SERVO_PAN, CAM_HOME_PAN_DEG)
                        servo.servoMove(servokit, SERVO_TILT, LINE_FOLLOW_TILT_DEG)
                        speak_status("Follow Line")
                elif verbalCommand == OWW_COMMAND_FACE:
                    if require_motion_ok("face follow", sensorHub) and require_mode_hardware(
                        "face follow",
                        picam=picam,
                        sensorHub=sensorHub,
                        vision_proxy=visionProxy,
                        require_camera_hw=True,
                        require_proximity_hw=True,
                    ):
                        mainState = STATE_FOLLOW_FACE
                        reset_face_follow()
                        servo.servoMove(servokit, SERVO_PAN, CAM_STRAIGHT_PAN_DEG)
                        servo.servoMove(servokit, SERVO_TILT, 50)  # aimed up at faces
                        speak_status("Follow Face")
                elif verbalCommand == OWW_COMMAND_SLEEP:
                    mainState = STATE_IDLE
                    speak("Going To Sleep")
                elif verbalCommand == OWW_COMMAND_STOP:
                    mainState = STATE_IDLE
                    speak("Going To Sleep")
                elif verbalCommand == OWW_COMMAND_SCAN:
                    if require_motion_ok("scan", sensorHub) and require_mode_hardware(
                        "scan", sensorHub=sensorHub, require_proximity_hw=True
                    ):
                        if _patrol_map_saved("scan"):
                            mainState = STATE_SCAN_SPACE
                            scan_state = new_scan_state()
                            speak_status("Scanning")
                        else:
                            mainState = STATE_EXPLORE
                            _begin_explore(STATE_SCAN_SPACE)
                elif verbalCommand == OWW_COMMAND_MAP:
                    # Stub (Documentation/TODO.md's map/explore consolidation, 2026-09-18): the old random-bounce
                    # roam loop, and the fresh/resume dispatch logic that used to live here, both
                    # retired -- `robo explore` covers everything `robo map` used to do, including
                    # bootstrapping a brand-new map (see behaviors/explore.py's `explore_state
                    # ["fresh"]` branch and the OWW_COMMAND_EXPLORE dispatch below). No hardware/
                    # battery gate needed either: run_map_mode does nothing physical, just
                    # announces itself and returns to idle -- see behaviors/map_space.py.
                    mainState = STATE_MAP_SPACE
                elif verbalCommand == OWW_COMMAND_EXPLORE:
                    if require_motion_ok("explore", sensorHub) and require_mode_hardware(
                        "explore", sensorHub=sensorHub, require_proximity_hw=True
                    ):
                        mainState = STATE_EXPLORE
                        _begin_explore(STATE_SCAN_SPACE)
                elif verbalCommand == OWW_COMMAND_MANUAL_MAP:
                    if require_motion_ok("manual map", sensorHub) and require_mode_hardware(
                        "manual map", sensorHub=sensorHub, require_proximity_hw=True
                    ):
                        # Resumes the saved map as-is (no reset, no localize): the operator is the
                        # planner. Jog is allowed in this state; the mapping worker writes the grid.
                        mainState = STATE_MANUAL_MAP
                        manual_map_state.clear()
                        servo.servoJump(servokit, SERVO_PAN, CAM_HOME_PAN_DEG)
                        servo.servoJump(servokit, SERVO_TILT, CAM_HOME_TILT_DEG)
                        speak_status("Manual mapping")
                elif verbalCommand == OWW_COMMAND_GOTO:
                    if require_motion_ok("goto", sensorHub) and require_mode_hardware(
                        "goto", sensorHub=sensorHub, require_proximity_hw=True
                    ):
                        # Like explore, goto navigates within an EXISTING map, so it always needs
                        # one already persisted -- no "fresh" case. Same localize-first
                        # confirmation `robo map`/`robo explore` require before resuming one
                        # (D-8/§5.1); the target tag itself is validated inside run_goto_mode's
                        # own first tick (behaviors/goto.py), same deferral explore uses for "no
                        # frontiers".
                        target_tag_id = verbalArg[0] if isinstance(verbalArg, tuple) and verbalArg else None
                        has_saved_map = os.path.exists(os.path.join(MAP_DIR, "map.npz"))
                        if target_tag_id is None:
                            speak_status("No destination given")
                        elif not has_saved_map:
                            speak_status("No map yet, run map first")
                        elif read_persisted_tag_marks().get(int(target_tag_id)) is None:
                            # Checked here rather than left to run_goto_mode's own first tick
                            # (behaviors/goto.py::_plan_to_tag) so the voice/CLI caller gets the
                            # specific tag number back immediately instead of the generic "I could
                            # not find a path there" _plan_to_tag falls back to for both "tag
                            # unknown" and "no map at all" -- has_saved_map above already covers
                            # the second case.
                            speak_status(f"tag {int(target_tag_id)} not found in map")
                        else:
                            mainState = STATE_GOTO
                            goto_state = new_goto_state(int(target_tag_id))
                            speak_status(f"Going to tag {int(target_tag_id)}")
                            if sensorHub is not None:
                                sensorHub.reset_encoder_zero()
                            elif encoderTracker is not None:
                                encoderTracker.zero()
                elif verbalCommand == OWW_COMMAND_SECURITY:
                    if require_motion_ok("security", sensorHub) and require_mode_hardware(
                        "security",
                        picam=picam,
                        sensorHub=sensorHub,
                        vision_proxy=visionProxy,
                        require_camera_hw=True,
                        require_proximity_hw=True,
                    ):
                        security_state = new_security_state()
                        if _patrol_map_saved("security"):
                            mainState = STATE_SECURITY
                            speak_status("Security mode")
                        else:
                            mainState = STATE_EXPLORE
                            _begin_explore(STATE_SECURITY)
                elif verbalCommand == OWW_COMMAND_DANCE:
                    if not DANCE_ENABLE:
                        logger.warning("dance disabled: enable DANCE_ENABLE locally for a supervised trial")
                        speak_status("Dance mode is disabled in configuration")
                    elif require_motion_ok("dance", sensorHub):
                        mainState = STATE_DANCE
                        dance_state = new_dance_state()
                elif verbalCommand == OWW_COMMAND_HALLOWEEN:
                    if require_motion_ok("halloween", sensorHub) and require_mode_hardware(
                        "halloween",
                        picam=picam,
                        sensorHub=sensorHub,
                        vision_proxy=visionProxy,
                        require_camera_hw=True,
                        require_proximity_hw=True,
                    ):
                        halloween_state = new_halloween_state()
                        if _patrol_map_saved("halloween"):
                            mainState = STATE_HALLOWEEN
                            speak_status("Halloween mode")
                        else:
                            mainState = STATE_EXPLORE
                            _begin_explore(STATE_HALLOWEEN)
                elif verbalCommand in (OWW_COMMAND_FOLLOW_ME, OWW_COMMAND_COME_HERE):
                    follow_kind = FOLLOW_KIND_FOLLOW if verbalCommand == OWW_COMMAND_FOLLOW_ME else FOLLOW_KIND_COME
                    if require_motion_ok("follow me", sensorHub) and require_mode_hardware(
                        "follow me",
                        picam=picam,
                        sensorHub=sensorHub,
                        vision_proxy=visionProxy,
                        require_camera_hw=True,
                        require_proximity_hw=True,
                    ):
                        mainState = STATE_FOLLOW_ME
                        follow_state = new_follow_state(follow_kind)
                        speak_status("Following you" if follow_kind == FOLLOW_KIND_FOLLOW else "Coming")
                elif verbalCommand in (OWW_COMMAND_DOCK, OWW_COMMAND_UNDOCK):
                    # `robo dock --check` carries verbalArg=("check",): no motion, so no motion gate.
                    # `robo dock --here` carries ("here",): the approach only, no goto to the dock first.
                    dock_flag = verbalArg[0] if isinstance(verbalArg, tuple) and verbalArg else None
                    dock_check = dock_flag == "check"
                    if dock_check or require_motion_ok("dock", sensorHub):
                        if verbalCommand == OWW_COMMAND_DOCK and dock_flag is None:
                            next_state, home_state = start_dock(mapper)
                        else:
                            next_state = STATE_DOCK
                            home_state = new_dock_state(check=dock_check, undock=verbalCommand == OWW_COMMAND_UNDOCK)
                        if next_state == STATE_DOCK:
                            mainState = STATE_DOCK
                            dock_state = home_state
                        elif require_mode_hardware("dock", sensorHub=sensorHub, require_proximity_hw=True):
                            speak_status("Going to the dock")
                            mainState = STATE_GOTO
                            goto_state = home_state
                            if sensorHub is not None:
                                sensorHub.reset_encoder_zero()
                            elif encoderTracker is not None:
                                encoderTracker.zero()
                elif verbalCommand == OWW_COMMAND_LIST_COMMANDS:
                    speakRecognizedCommands()
                elif verbalCommand == OWW_COMMAND_GET_STATUS:
                    _handle_get_status(sensorHub)
                elif verbalCommand == OWW_COMMAND_RELOCALIZE:
                    if require_motion_ok("relocalize", sensorHub):
                        # `robo relocalize --no-move`/`--pan-sweep` (test_injector.py::
                        # _parse_relocalize_command) carries verbalArg=("no_move",) or
                        # ("pan_sweep",); a bare `robo relocalize` carries verbalArg=None, same
                        # isinstance(tuple) pattern OWW_COMMAND_GOTO uses above for its own arg.
                        reloc_flag = verbalArg[0] if isinstance(verbalArg, tuple) and verbalArg else None
                        _guarded(None, "relocalize", run_relocalize)(
                            picam=picam, at_detector=at_detector, mapper=mapper,
                            servokit=servokit, servo_pan_channel=SERVO_PAN, vision_proxy=visionProxy,
                            no_move=(reloc_flag == "no_move"), pan_sweep=(reloc_flag == "pan_sweep"),
                            place_check=(reloc_flag == "place_check"),
                        )
                elif verbalCommand == OWW_COMMAND_ESCAPE:
                    # 2026-09-18 fix (operator directive): this used to be an unconditional,
                    # wakeword-free command (same bucket as STOP/IMU_RESET/the primitive spin-
                    # drive-arc diagnostics) -- reasonable when it was CLI/FIFO-only (added
                    # 2026-07-30, before "escape" existed as a trained OWW voice keyword), but
                    # once it became one of the few models the audio pipeline can actually
                    # produce, ambient noise/speech scoring >=0.50 on the "escape" model triggered
                    # a REAL corner-escape maneuver with no "robo" wakeword ever spoken -- live-
                    # observed running the ladder while idle in a quiet room. Every other real
                    # behavior this audio pipeline can trigger (map/scan/explore/relocalize/
                    # security/goto/find-april-tag/follow-line) already requires mainState ==
                    # STATE_WAITING_COMMAND (i.e. "robo" heard first); escape was the one
                    # exception, not a deliberate safety-command choice like STOP. `robo escape`
                    # (the CLI) now sends WAKEUP first too, matching every sibling command that
                    # already does the same (map/explore/scan/security/relocalize/...).
                    if require_motion_ok("escape", sensorHub):
                        navigation.allStop()
                        run_corner_escape(
                            "manual",
                            servokit=servokit,
                            mapper=mapper,
                            imuReader=imuReader,
                            encoderTracker=encoderTracker,
                            sensorHub=sensorHub,
                            servo_pan_channel=SERVO_PAN,
                            escape_state=manual_escape_state,
                            trigger="manual",
                        )
                    mainState = STATE_IDLE
                sleep(0.1)

        elif mainState == STATE_APRIL_TAG:
            mainState, april_tag_search_mode, april_tag_spin_accum_deg, april_tag_last_tags_ts = _guarded(
                (STATE_IDLE, april_tag_search_mode, april_tag_spin_accum_deg, april_tag_last_tags_ts),
                "april-tag",
                run_apriltag_mode,
            )(
                picam=picam,
                at_detector=at_detector,
                sensorHub=sensorHub,
                encoderTracker=encoderTracker,
                mapper=mapper,
                imuReader=imuReader,
                imu_age=imu_age,
                metrics=metrics,
                servokit=servokit,
                telemetry=telemetry,
                tof_state=tof_telemetry_state,
                verbalCommand=verbalCommand,
                headless_test=HEADLESS_TEST,
                search_mode=april_tag_search_mode,
                spin_accum_deg=april_tag_spin_accum_deg,
                stuck_state=shared_scan_stuck_state,
                servo_pan_channel=SERVO_PAN,
                proximity_left_forward_cm=PROXIMITY_LEFT_FORWARD_CM,
                proximity_left_lateral_cm=PROXIMITY_LEFT_LATERAL_CM,
                proximity_right_forward_cm=PROXIMITY_RIGHT_FORWARD_CM,
                proximity_right_lateral_cm=PROXIMITY_RIGHT_LATERAL_CM,
                proximity_sensor_pitch_down_deg=PROXIMITY_SENSOR_PITCH_DOWN_DEG,
                publish_tof_telemetry_fn=publish_tof_telemetry,
                frame_buffer=frame_buffer,
                vision_proxy=visionProxy,
                last_tags_ts=april_tag_last_tags_ts,
                patrol_state=april_tag_patrol_state,
            )

        elif mainState == STATE_FOLLOW_LINE:
            mainState = _guarded(STATE_IDLE, "follow-line", run_line_follow_mode)(
                picam=picam,
                sensorHub=sensorHub,
                mapper=mapper,
                imuReader=imuReader,
                imu_age=imu_age,
                metrics=metrics,
                servokit=servokit,
                telemetry=telemetry,
                tof_state=tof_telemetry_state,
                verbalCommand=verbalCommand,
                stuck_state=shared_scan_stuck_state,
                headless_test=HEADLESS_TEST,
                follow_line_fn=followCamLine,
                servo_pan_channel=SERVO_PAN,
                proximity_left_forward_cm=PROXIMITY_LEFT_FORWARD_CM,
                proximity_left_lateral_cm=PROXIMITY_LEFT_LATERAL_CM,
                proximity_right_forward_cm=PROXIMITY_RIGHT_FORWARD_CM,
                proximity_right_lateral_cm=PROXIMITY_RIGHT_LATERAL_CM,
                proximity_sensor_pitch_down_deg=PROXIMITY_SENSOR_PITCH_DOWN_DEG,
                publish_tof_telemetry_fn=publish_tof_telemetry,
                frame_buffer=frame_buffer,
                vision_proxy=visionProxy,
            )

        elif mainState == STATE_FOLLOW_FACE:
            mainState = _guarded(STATE_IDLE, "follow-face", run_face_follow_mode)(
                picam=picam,
                sensorHub=sensorHub,
                mapper=mapper,
                imuReader=imuReader,
                servokit=servokit,
                verbalCommand=verbalCommand,
                headless_test=HEADLESS_TEST,
                follow_face_fn=followFace,
                frame_buffer=frame_buffer,
                vision_proxy=visionProxy,
            )

        elif mainState == STATE_SECURITY:
            mainState, security_last_alert_ts, security_loop_count = _guarded(
                (STATE_IDLE, security_last_alert_ts, security_loop_count), "security", run_security_mode
            )(
                picam=picam,
                sensorHub=sensorHub,
                mapper=mapper,
                imuReader=imuReader,
                encoderTracker=encoderTracker,
                metrics=metrics,
                servokit=servokit,
                verbalCommand=verbalCommand,
                security_last_alert_ts=security_last_alert_ts,
                security_loop_count=security_loop_count,
                security_state=security_state,
                servo_pan_channel=SERVO_PAN,
                frame_buffer=frame_buffer,
                vision_proxy=visionProxy,
                marked_tag_ids=marked_tag_ids,
            )

        elif mainState == STATE_DANCE:
            mainState = _guarded(STATE_IDLE, "dance", run_dance_mode)(
                state=dance_state, servokit=servokit, outputs=powerOutputs, sensor_hub=sensorHub,
            )
            if mainState != STATE_DANCE:
                _guarded(None, "dance-cleanup", stop_dance)(dance_state, powerOutputs)

        elif mainState == STATE_HALLOWEEN:
            mainState = _guarded(STATE_IDLE, "halloween", run_halloween_mode)(
                picam=picam,
                sensorHub=sensorHub,
                mapper=mapper,
                imuReader=imuReader,
                encoderTracker=encoderTracker,
                servokit=servokit,
                verbalCommand=verbalCommand,
                stuck_state=shared_scan_stuck_state,
                halloween_state=halloween_state,
                servo_pan_channel=SERVO_PAN,
                frame_buffer=frame_buffer,
                vision_proxy=visionProxy,
            )

        elif mainState == STATE_FOLLOW_ME:
            mainState = _guarded(STATE_IDLE, "follow-me", run_follow_me_mode)(
                picam=picam,
                sensorHub=sensorHub,
                mapper=mapper,
                imuReader=imuReader,
                encoderTracker=encoderTracker,
                servokit=servokit,
                verbalCommand=verbalCommand,
                follow_state=follow_state,
                frame_buffer=frame_buffer,
                vision_proxy=visionProxy,
            )

        elif mainState == STATE_DOCK:
            mainState = _guarded(STATE_IDLE, "dock", run_dock_mode)(
                picam=picam,
                sensorHub=sensorHub,
                servokit=servokit,
                verbalCommand=verbalCommand,
                dock_state=dock_state,
                vision_proxy=visionProxy,
                mapper=mapper,
            )

        elif mainState == STATE_SCAN_SPACE:
            mainState = _guarded(STATE_IDLE, "scan", run_scan_mode)(
                sensorHub=sensorHub,
                mapper=mapper,
                servokit=servokit,
                imuReader=imuReader,
                encoderTracker=encoderTracker,
                verbalCommand=verbalCommand,
                servo_pan_channel=SERVO_PAN,
                vision_proxy=visionProxy,
                scan_state=scan_state,
                marked_tag_ids=marked_tag_ids,
            )

        elif mainState == STATE_MAP_SPACE:
            mainState = _guarded(STATE_IDLE, "map", run_map_mode)()

        elif mainState == STATE_EXPLORE:
            mainState = _guarded(STATE_IDLE, "explore", run_explore_mode)(
                sensorHub=sensorHub,
                mapper=mapper,
                servokit=servokit,
                imuReader=imuReader,
                encoderTracker=encoderTracker,
                metrics=metrics,
                verbalCommand=verbalCommand,
                servo_pan_channel=SERVO_PAN,
                vision_proxy=visionProxy,
                explore_state=explore_state,
                marked_tag_ids=marked_tag_ids,
            )
            # Explore hands off to a patrol once no frontier is reachable; it is as localized as it gets.
            if mainState == STATE_SCAN_SPACE:
                scan_state = new_scan_state(localized=True)
            elif mainState == STATE_SECURITY:
                security_state = new_security_state()
                security_state["patrol"] = new_scan_state(localized=True)
            elif mainState == STATE_HALLOWEEN:
                halloween_state = new_halloween_state()
                halloween_state["patrol"] = new_scan_state(localized=True)
            elif mainState == STATE_APRIL_TAG:
                april_tag_search_mode, april_tag_spin_accum_deg, april_tag_last_tags_ts = "spin", 0.0, 0.0
                april_tag_patrol_state.clear()

        elif mainState == STATE_MANUAL_MAP:
            mainState = _guarded(STATE_IDLE, "manual-map", run_manual_map_mode)(
                sensorHub=sensorHub,
                mapper=mapper,
                servokit=servokit,
                verbalCommand=verbalCommand,
                servo_pan_channel=SERVO_PAN,
                vision_proxy=visionProxy,
                marked_tag_ids=marked_tag_ids,
                moving_fn=jogController.active,
                mark_state=manual_map_state,
            )

        elif mainState == STATE_GOTO:
            mainState = _guarded(STATE_IDLE, "goto", run_goto_mode)(
                sensorHub=sensorHub,
                mapper=mapper,
                servokit=servokit,
                imuReader=imuReader,
                encoderTracker=encoderTracker,
                metrics=metrics,
                verbalCommand=verbalCommand,
                servo_pan_channel=SERVO_PAN,
                vision_proxy=visionProxy,
                goto_state=goto_state,
            )
            if mainState == STATE_DOCK:  # `robo dock`'s goto reached the dock's standoff
                dock_state = new_dock_state()

        if prevState != mainState:
            logger.info("state transition %s -> %s", prevState, mainState)
            if mainState == STATE_IDLE and mapper is not None:
                mapper.set_current_path([])  # no behavior's route stays on the web map once idle
            prevState = mainState

        metrics_snapshot_every_sec = min([v for v in (LOG_METRICS_EVERY_SEC, TELEMETRY_RUNTIME_EVERY_SEC) if v > 0], default=0.0)
        snapshot = metrics.maybe_snapshot(metrics_snapshot_every_sec) if metrics_snapshot_every_sec > 0 else None
        if snapshot:
            now_metrics = monotonic()
            if LOG_METRICS_EVERY_SEC > 0 and snapshot["window_sec"] >= LOG_METRICS_EVERY_SEC:
                logger.info(
                    "metrics loop_hz=%s cmd_hz=%s window=%ss",
                    snapshot["loops_per_sec"],
                    snapshot["commands_per_sec"],
                    snapshot["window_sec"],
                )
            if TELEMETRY_RUNTIME_EVERY_SEC > 0 and (now_metrics - last_runtime_telemetry_ts) >= TELEMETRY_RUNTIME_EVERY_SEC:
                if telemetry is not None:
                    publish_runtime_telemetry(telemetry, mainState, snapshot, uptime_start_ts)
                last_runtime_telemetry_ts = now_metrics

        now_uptime = monotonic()
        if LOG_UPTIME_EVERY_SEC > 0 and (now_uptime - uptime_last_log_ts) >= LOG_UPTIME_EVERY_SEC:
            uptime_sec = int(monotonic() - uptime_start_ts)
            logger.info("uptime_sec=%s", uptime_sec)
            uptime_last_log_ts = now_uptime

        sleep(MAIN_LOOP_SLEEP_SEC)

    if sensor_telemetry_stop_event is not None:
        sensor_telemetry_stop_event.set()
    if sensor_telemetry_thread is not None:
        sensor_telemetry_thread.join(timeout=1.0)
    if telemetry is not None:
        telemetry.stop()
    if audioThreadObj is not None:
        audioThreadObj.join()
    supervisor.shutdown()


if __name__ == "__main__":
    main()
