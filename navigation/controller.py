# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

from dataclasses import dataclass, field
from math import copysign
from queue import Empty, Queue
from threading import Event, Lock, RLock, Thread
from time import monotonic
from typing import Any, Callable, Optional

from config import (
    APPROACH_CREEP_SPEED,
    APPROACH_DECAY_PER_SEC,
    APPROACH_GOVERNOR_ENABLE,
    APPROACH_MAX_AGE_SEC,
    APPROACH_RELEASE_PER_SEC,
    APPROACH_TAPER_FAR_CM,
    APPROACH_TAPER_NEAR_CM,
    ARC_INNER_TRIM_ENABLE,
    ARC_INNER_TRIM_KP_PER_IN,
    BALANCE_ACCEL_FILTER_TAU_SEC,
    BALANCE_PITCH_FILTER_TAU_SEC,
    CAMERA_OBSTACLE_STOP_ENABLE,
    DRIVE_ENCODER_DESYNC_MAX_IN,
    DYNAMIC_SPEED_CONTROL_EMA_ALPHA,
    DYNAMIC_SPEED_CONTROL_ENABLE,
    DYNAMIC_SPEED_CONTROL_ENGAGE_DELAY_SEC,
    DYNAMIC_SPEED_CONTROL_FILTER_WINDOW,
    DYNAMIC_SPEED_CONTROL_LOG_EVERY_SEC,
    DYNAMIC_SPEED_CONTROL_MAX_DT_SEC,
    DYNAMIC_SPEED_CONTROL_MAX_TRIM,
    DYNAMIC_SPEED_CONTROL_MAX_VALID_IPS,
    DYNAMIC_SPEED_CONTROL_MIN_COMMAND,
    DYNAMIC_SPEED_CONTROL_MIN_DT_SEC,
    DYNAMIC_SPEED_CONTROL_PID_INTEGRAL_LIMIT,
    DYNAMIC_SPEED_CONTROL_PID_KD,
    DYNAMIC_SPEED_CONTROL_PID_KI,
    DYNAMIC_SPEED_CONTROL_PID_KP,
    DYNAMIC_SPEED_CONTROL_REVERSE_TOLERANCE_IPS,
    DYNAMIC_SPEED_CONTROL_TARGET_FULL_SPEED_IPS,
    ENCODER_FAULT_ARM_SEC,
    ENCODER_FAULT_MOVING_MIN_IN,
    ENCODER_FAULT_STUCK_MAX_IN,
    FLOOR_SENSOR_GLITCH_SEC,
    FLOOR_SENSOR_RECOVER_SEC,
    IMU_ACCEL_AXIS_FORWARD,
    IMU_ACCEL_AXIS_LEFT,
    IMU_ACCEL_AXIS_UP,
    IMU_ACCEL_LSB_PER_G,
    IMU_GYRO_AXIS_PITCH,
    IMU_GYRO_LSB_PER_DPS,
    JERK_LIMITER_ACCEL_PER_SEC,
    JERK_LIMITER_DECEL_PER_SEC,
    JERK_LIMITER_ENABLE,
    MAIN_LOOP_SLEEP_SEC,
    MOTION_LAUNCH_BREAKFREE_IN,
    MOTION_LAUNCH_ENABLE,
    MOTION_LAUNCH_RAMP_SEC,
    MOTION_LAUNCH_TIMEOUT_SEC,
    MOTION_MIN_SPEED,
    MOTION_RAMP_DOWN_IN,
    MOTION_RAMP_ENABLE,
    MOTION_RAMP_MIN_SPEED,
    MOTION_RAMP_UP_IN,
    MOTOR_MAX_V,
    MOTOR_VOLTAGE_COMP_ENABLE,
    MOTOR_VOLTAGE_COMP_MAX_GAIN,
    MOTOR_VOLTAGE_COMP_REF_V,
    MOTOR_VOLTAGE_LIMIT_ENABLE,
    MOTOR_VOLTAGE_LIMIT_UNKNOWN_V,
    POWER_SAVE_ENABLE,
    PRIMITIVE_DRIVE_EST_FULL_SPEED_IN_PER_SEC,
    PRIMITIVE_DRIVE_STALL_MIN_PROGRESS_IN,
    PRIMITIVE_DRIVE_STALL_WINDOW_SEC,
    PRIMITIVE_DRIVE_STOP_MARGIN_IN,
    PRIMITIVE_DRIVE_TIMEOUT_BUFFER_SEC,
    PRIMITIVE_DRIVE_TIMEOUT_MAX_SEC,
    PRIMITIVE_DRIVE_TIMEOUT_MIN_SEC,
    PROXIMITY_EDGE_DISTANCE_CM,
    PROXIMITY_MAX_AGE_SEC,
    SCAN_OVERHEAD_ENABLE,
    SCAN_OVERHEAD_HALF_WIDTH_CM,
    SCAN_OVERHEAD_MAX_HEIGHT_CM,
    SCAN_OVERHEAD_MIN_HEIGHT_CM,
    SCAN_OVERHEAD_MIN_ZONES,
    SCAN_OVERHEAD_STOP_DISTANCE_CM,
    SCAN_OVERHEAD_STOP_ENABLE,
    SCAN_STOP_DISTANCE_IN,
    SERVO_PAN,
    SERVO_TILT,
    SPIN_COAST_COMP_DEG,
    SPIN_ENCODER_DESYNC_MAX_IN,
    SPIN_ENCODER_EST_FULL_SPEED_IPS,
    SPIN_ENCODER_INCHES_PER_DEG_CCW,
    SPIN_ENCODER_INCHES_PER_DEG_CW,
    SPIN_ENCODER_TIMEOUT_BUFFER_SEC,
    SPIN_ENCODER_TIMEOUT_MAX_SEC,
    SPIN_ENCODER_TIMEOUT_MIN_SEC,
    SPIN_PWM,
    SPIN_RAMP_ASSIST_BOOST_PER_SEC,
    SPIN_RAMP_ASSIST_DECAY_PER_SEC,
    SPIN_RAMP_ASSIST_EMA_ALPHA,
    SPIN_RAMP_ASSIST_ENABLE,
    SPIN_RAMP_ASSIST_MAX_BOOST,
    SPIN_RAMP_ASSIST_MAX_SEC,
    SPIN_RAMP_ASSIST_MIN_IPS,
    SPIN_RAMP_ASSIST_RELEASE_IPS,
    SPIN_RAMP_ASSIST_WINDOW_SEC,
    SPIN_RAMP_DOWN_IN,
    SPIN_RAMP_UP_IN,
    SPIN_STALL_MIN_PROGRESS_IN,
    SPIN_STALL_WINDOW_SEC,
    SPIN_STOP_LEAD_SEC,
    STALL_ARM_MIN_IN,
    STALL_DEMAND_RELATIVE_ENABLE,
    STALL_PROGRESS_RATIO,
    STALL_RECENT_MIN_IN,
    STALL_RECENT_WINDOW_SEC,
    TILT_STOP_CLEAR_DEG,
    TILT_STOP_CLEAR_SEC,
    TILT_STOP_DEG,
    TILT_STOP_DWELL_SEC,
    TILT_STOP_ENABLE,
    TILT_STOP_EPISODE_SEC,
    TILT_STOP_IMU_MAX_AGE_SEC,
    TILT_STOP_MAX_STOPS,
    TILT_STOP_SIDE_MIN_ROLL_DEG,
    TILT_STOP_WINDOW_SEC,
    VELOCITY_RAMP_DRIVE_MIN_SPEED,
    VELOCITY_RAMP_DRIVE_UP_SEC,
    VELOCITY_RAMP_ENABLE,
    VELOCITY_RAMP_SPIN_MIN_SPEED,
    VELOCITY_RAMP_SPIN_UP_SEC,
)
from drivers import servo
from drivers.encoder_health import detect_straight_drive_fault
from drivers.hazard import HAZARD_OBSTACLE, FloorGlitchFilter, classify_forward_hazard
from drivers.motor_driver import DifferentialMotorDriver, build_motor_driver
from drivers.tilt import TILT_STOP_REASON, TiltStopGate, apply_axis_map
from mapping.sweep import detect_forward_overhead_hazard, forward_clearance_cm, sensor_elevation_deg
from motion_dynamics import (
    ApproachGovernor,
    JerkLimiter,
    LongitudinalAccelEstimator,
    PitchEstimator,
    StallModel,
    apply_duty_cap,
    compute_theta_eff,
    motor_voltage_duty_cap,
    voltage_compensation_gain,
)
from motion_ramp import SpinRampAssist, trapezoid_speed
from navigation.speed_control import DifferentialSpeedController, WheelSpeedEstimator
from robot_logging import get_logger
from robot_speech import speak

logger = get_logger("navigation/controller")

MAX_SPEED = 1.0


def _clamp_motion_speed(speed: float, min_speed: float = MOTION_MIN_SPEED) -> float:
    speed = min(abs(float(speed)), MAX_SPEED)
    if speed <= 0.0:
        return 0.0
    return max(float(min_speed), speed)


# The profile math lives in the top-level, dependency-free `motion_ramp` module so it can be unit
# tested on a dev box -- this file imports gpiozero and cannot be. Aliased rather than renamed at
# every call site to keep the 2026-08-03 diff to the spin path. (2026-08-03)
_ramp_speed = trapezoid_speed


@dataclass
class NavigationResult:
    ok: bool
    status: str
    reason: str = "ok"
    detail: dict[str, Any] = field(default_factory=dict)


@dataclass
class NavigationEvent:
    ts: float
    kind: str
    reason: str
    command_id: int
    command_kind: str
    detail: dict[str, Any] = field(default_factory=dict)


@dataclass
class MotionCommand:
    command_id: int
    kind: str
    params: dict[str, Any]
    blocking: bool = False
    done: Event = field(default_factory=Event)
    result: Optional[NavigationResult] = None
    issued_ts: float = field(default_factory=monotonic)
    abort_generation: int = 0


class NavigationController:
    def __init__(self):
        self._lock = Lock()
        self._command_lock = RLock()
        self._abort_event = Event()
        self._abort_pending = False
        self._abort_generation = 0
        self._abort_reason = "stop"
        self._abort_requested_ts = 0.0
        self._wake_event = Event()
        self._thread: Optional[Thread] = None
        # Floor-sensor pause (see _service_floor_hold): short dropouts ridden out on the last good
        # reading; a longer fault holds the active move until the sensor reads again.
        self._floor_filter = FloorGlitchFilter(FLOOR_SENSOR_GLITCH_SEC)
        self._floor_hold_since: Optional[float] = None
        self._floor_hold_detail = ""
        self._floor_filtered_prox: Optional[dict[str, Any]] = None
        # Tilt safety stop (TODO §1, SAF-9; TILT_STOP_* in config.py). The gate runs every tick on
        # the live IMU tilt; _detect_tilt_hazard applies it to forward motion only.
        self._tilt_stop_enabled = bool(TILT_STOP_ENABLE)
        self._tilt_gate = TiltStopGate(
            stop_deg=TILT_STOP_DEG,
            dwell_sec=TILT_STOP_DWELL_SEC,
            max_age_sec=TILT_STOP_IMU_MAX_AGE_SEC,
            side_min_roll_deg=TILT_STOP_SIDE_MIN_ROLL_DEG,
            clear_deg=TILT_STOP_CLEAR_DEG,
            clear_sec=TILT_STOP_CLEAR_SEC,
        )
        self._tilt_hazard: Optional[dict[str, Any]] = None
        self._tilt_first_sample_logged = False
        self._tilt_lock = Lock()
        self._tilt_stop_times: list[float] = []
        self._tilt_episode_start_ts: Optional[float] = None
        self._pending_tilt_stop: Optional[dict[str, Any]] = None
        self._on_tilt_limit: Optional[Callable[[dict[str, Any]], object]] = None
        self._running = False
        self._command_queue: Queue[MotionCommand] = Queue()
        self._event_queue: Queue[NavigationEvent] = Queue()
        self._next_command_id = 1
        self._motor_driver: Optional[DifferentialMotorDriver] = None
        self._sensor_hub = None
        self._last_motor_voltage_cap: Optional[float] = None
        self._encoder_tracker = None
        # Gyro-based spin accuracy (2026-09-16, operator directive). The existing SPINCONSIST
        # completion check trusts the AVERAGE of left/right encoder travel as a proxy for actual
        # chassis rotation -- true only if both wheels contribute symmetrically. Hardware finding
        # the same day: a spin can show a large left/right imbalance (encoders disagreeing with
        # each other about how far they each went) while the AVERAGE still lands right on target,
        # so the completion check passes even though the assumption behind it (symmetric
        # contra-rotation) was violated -- and the actual angle achieved is then unverified.
        # A gyro measures chassis rotation directly, independent of which wheel contributed how
        # much, so it can't be fooled by that asymmetry the way the encoder average can.
        # `_motion_estimator` is the SAME MotionEstimator instance already running continuously
        # for mapping's own dead-reckoning (mapping/motion_estimator.py, passed around elsewhere
        # as `imuReader`) -- reused here via its own per-consumer `consume_motion_delta` cursor
        # rather than adding a second IMU integration path. It already prefers IMU heading and
        # falls back to encoder-derived heading on its own if IMU data goes stale, so no separate
        # fallback logic is needed here either.
        self._motion_estimator = None
        self._camera_obstacles = None  # navigation/camera_obstacles.CameraObstacleMemory, when enabled
        # Operator override (`robo obstacle-stop off`): until this monotonic time the forward gate skips
        # obstacle stops (floor pair obstacle, 8x8 overhead, camera memory). Cliffs, floor-sensor
        # faults, stale data and tilt stay armed. 0.0 = armed.
        self._obstacle_stop_off_until = 0.0
        self._active_gyro_cw_deg = 0.0
        self._spin_rate_prev = None
        self._spin_rate_dps = 0.0
        self._requested_drive = {"left": 0.0, "right": 0.0}
        self._applied_drive = {"left": 0.0, "right": 0.0}
        self._safety_braked = False
        self._active_command: Optional[MotionCommand] = None
        self._active_started_ts: float = 0.0
        self._velocity_ramp_started_ts: Optional[float] = None
        self._active_baseline: Optional[dict[str, float]] = None
        self._active_last_progress_inches = 0.0
        self._active_last_progress_ts = 0.0
        self._last_dynamic_speed_log_ts = 0.0
        # Closed-loop floor under the spin trapezoid. Stateful across a move, reset per move in
        # _activate_command. See motion_ramp.py for why the open-loop profile alone stalls on
        # carpet. (2026-08-03)
        self._spin_ramp_assist = SpinRampAssist(
            min_ips=SPIN_RAMP_ASSIST_MIN_IPS,
            release_ips=SPIN_RAMP_ASSIST_RELEASE_IPS,
            boost_per_sec=SPIN_RAMP_ASSIST_BOOST_PER_SEC,
            decay_per_sec=SPIN_RAMP_ASSIST_DECAY_PER_SEC,
            max_boost=SPIN_RAMP_ASSIST_MAX_BOOST,
            max_assist_sec=SPIN_RAMP_ASSIST_MAX_SEC,
            min_window_sec=SPIN_RAMP_ASSIST_WINDOW_SEC,
            ema_alpha=SPIN_RAMP_ASSIST_EMA_ALPHA,
        )
        # Demand-relative stall detector (Documentation/BALANCE_PLAN.md Phase 1, 2026-09-16), feature-flagged by
        # STALL_DEMAND_RELATIVE_ENABLE (default off -- see config.py). Same per-move lifecycle as
        # _spin_ramp_assist above: constructed once, reset() in _activate_command. Inert (never
        # consulted) while the flag is off, so this carries no behavior change by default.
        self._active_stall_model = StallModel(
            STALL_PROGRESS_RATIO, STALL_ARM_MIN_IN, STALL_RECENT_WINDOW_SEC, STALL_RECENT_MIN_IN
        )
        self._active_stall_last_tick_ts = 0.0
        # Documentation/BALANCE_PLAN.md Phase 1 pitch/theta_eff estimators. SESSION-persistent (constructed once,
        # never reset per-move) -- they track chassis pitch and longitudinal accel continuously,
        # not "since this move started". Updated every control tick in _run() via
        # _update_balance_estimate(), unconditionally (cheap), regardless of BALANCE_TELEMETRY_
        # ENABLE: Phase 2's approach governor reads self._pitch_estimator.pitch_deg live and cannot
        # be gated behind a telemetry-only flag. robot_telemetry.py reads the result via
        # get_balance_state() instead of running a second, independently-updated estimator pair --
        # exactly one filter instance exists, not two that could silently disagree.
        self._pitch_estimator = PitchEstimator(BALANCE_PITCH_FILTER_TAU_SEC)
        self._accel_estimator = LongitudinalAccelEstimator(BALANCE_ACCEL_FILTER_TAU_SEC)
        self._balance_state: dict[str, float] = {
            "pitch_deg": 0.0,
            "pitch_rate_dps": 0.0,
            "accel_x_g": 0.0,
            "theta_eff_deg": 0.0,
        }
        # Documentation/BALANCE_PLAN.md Phase 2 approach governor. Also SESSION-persistent, NOT reset per-move --
        # its whole point is a cap that HOLDS across back-to-back commands (Documentation/BALANCE_PLAN.md
        # section 3's 5Hz-vs-50Hz rule); resetting it in _activate_command would snap the cap back
        # to 1.0 at the start of every new command and defeat that. Feature-flagged by
        # APPROACH_GOVERNOR_ENABLE (default off) -- see _approach_governed_speeds.
        self._last_governor_log_ts = 0.0
        self._approach_governor = ApproachGovernor(
            taper_far_cm=APPROACH_TAPER_FAR_CM,
            taper_near_cm=APPROACH_TAPER_NEAR_CM,
            creep_speed=APPROACH_CREEP_SPEED,
            release_per_sec=APPROACH_RELEASE_PER_SEC,
            decay_per_sec=APPROACH_DECAY_PER_SEC,
            max_age_sec=APPROACH_MAX_AGE_SEC,
        )
        # Documentation/BALANCE_PLAN.md Phase 3 jerk limiter. Reset in _force_stop_motors (a genuine stop), NOT
        # in _activate_command -- see that reset call's own comment for why: _activate_command also
        # fires on an autonomous re-issue of the same velocity/arc every ~100ms and resetting there
        # would restart the ramp and never let it climb. Feature-flagged by JERK_LIMITER_ENABLE
        # (default off) -- see _jerk_limited_drive.
        self._jerk_limiter = JerkLimiter(JERK_LIMITER_ACCEL_PER_SEC, JERK_LIMITER_DECEL_PER_SEC)
        self._jerk_last_tick_ts = 0.0
        # Documentation/BALANCE_PLAN.md Phase 3, extended 2026-09-17 (operator directive): a COMMANDED stop (an
        # explicit `robo stop`, allStop/jog-release, or a primitive reaching its target) decelerates
        # smoothly through here instead of snapping to zero -- see _begin_commanded_stop. This is a
        # SEPARATE state machine from the ongoing-duty limiter above: it runs in the BACKGROUND,
        # independent of any active command (the command that triggered the stop has already
        # completed by the time this ramp is servicing), and is checked at the top of _run() every
        # tick. A hazard appearing mid-ramp (_detect_hazard_for_stop_ramp) aborts it immediately via
        # the ordinary _force_stop_motors() -- invariant 1/4 do not bend for a smoother stop.
        self._stop_ramp_active = False
        self._stop_ramp_left = 0.0
        self._stop_ramp_right = 0.0
        self._stop_ramp_brake = False
        self._stop_ramp_last_tick_ts = 0.0
        self._stop_ramp_deadline_ts = 0.0
        self._stop_ramp_limiter = JerkLimiter(JERK_LIMITER_DECEL_PER_SEC, JERK_LIMITER_DECEL_PER_SEC)
        self._loop_sleep_sec = max(0.005, float(MAIN_LOOP_SLEEP_SEC))
        self._command_history: list[NavigationEvent] = []
        self._speed_controller: Optional[DifferentialSpeedController] = None
        if DYNAMIC_SPEED_CONTROL_ENABLE:
            self._speed_controller = DifferentialSpeedController(
                target_full_speed_ips=DYNAMIC_SPEED_CONTROL_TARGET_FULL_SPEED_IPS,
                engage_delay_sec=DYNAMIC_SPEED_CONTROL_ENGAGE_DELAY_SEC,
                min_command=DYNAMIC_SPEED_CONTROL_MIN_COMMAND,
                max_command=MAX_SPEED,
                max_trim=DYNAMIC_SPEED_CONTROL_MAX_TRIM,
                pid_kp=DYNAMIC_SPEED_CONTROL_PID_KP,
                pid_ki=DYNAMIC_SPEED_CONTROL_PID_KI,
                pid_kd=DYNAMIC_SPEED_CONTROL_PID_KD,
                pid_integral_limit=DYNAMIC_SPEED_CONTROL_PID_INTEGRAL_LIMIT,
                estimator=WheelSpeedEstimator(
                    min_dt_sec=DYNAMIC_SPEED_CONTROL_MIN_DT_SEC,
                    max_dt_sec=DYNAMIC_SPEED_CONTROL_MAX_DT_SEC,
                    min_command=DYNAMIC_SPEED_CONTROL_MIN_COMMAND,
                    filter_window=DYNAMIC_SPEED_CONTROL_FILTER_WINDOW,
                    ema_alpha=DYNAMIC_SPEED_CONTROL_EMA_ALPHA,
                    max_valid_ips=DYNAMIC_SPEED_CONTROL_MAX_VALID_IPS,
                    reverse_tolerance_ips=DYNAMIC_SPEED_CONTROL_REVERSE_TOLERANCE_IPS,
                ),
            )

    def start(self, sensor_hub=None, encoder_tracker=None, motion_estimator=None):
        with self._lock:
            self._sensor_hub = sensor_hub
            self._encoder_tracker = encoder_tracker
            self._motion_estimator = motion_estimator
            if self._running:
                return True
            self._running = True
            self._thread = Thread(target=self._run, name="navigation", daemon=True)
            self._thread.start()
        logger.info("navigation controller started")
        if self._tilt_stop_enabled:
            logger.info(
                "tilt stop ARMED for all forward motion: >= %.1f deg for %.2f s, IMU max age %.2f s, "
                "%d stops in %.0f s ends the behavior",
                float(TILT_STOP_DEG), float(TILT_STOP_DWELL_SEC), float(TILT_STOP_IMU_MAX_AGE_SEC),
                int(TILT_STOP_MAX_STOPS), float(TILT_STOP_WINDOW_SEC),
            )
        else:
            logger.info("tilt stop disabled (TILT_STOP_ENABLE=False): tip detection is report-only")
        return True

    # ---- tilt safety stop (TODO §1, SAF-9) --------------------------------------------------

    def set_on_tilt_limit(self, callback: Optional[Callable[[dict[str, Any]], object]]) -> None:
        """Called (motor thread) when TILT_STOP_MAX_STOPS land within TILT_STOP_WINDOW_SEC. robotmain
        wires it to an operator STOP, so the behavior exits and the latch clears the normal way."""
        self._on_tilt_limit = callback

    def pop_tilt_stop(self, max_age_sec: float) -> Optional[dict[str, Any]]:
        """The newest tilt stop not yet acted on, if it is at most `max_age_sec` old; clears it.

        Only `tilt` stops are kept here (not `tilt_imu_stale`): they are the ones a behavior backs
        off from. A stop at the retry limit is not kept either -- that one ends the behavior.
        """
        with self._tilt_lock:
            pending, self._pending_tilt_stop = self._pending_tilt_stop, None
            if pending is not None:
                self._tilt_episode_start_ts = None  # recovering: the next stop is a new episode
        if pending is None or monotonic() - float(pending.get("ts", 0.0)) > float(max_age_sec):
            return None
        return pending

    def _update_tilt_gate(self, imu: Optional[dict[str, Any]], now: float) -> None:
        if not self._tilt_stop_enabled:
            self._tilt_hazard = None
            return
        self._tilt_hazard = self._tilt_gate.update(imu, now)
        if not self._tilt_first_sample_logged and self._tilt_gate.last_tilt_deg is not None:
            self._tilt_first_sample_logged = True
            if self._tilt_gate.last_source == "fast":
                logger.info(
                    "tilt stop: first IMU tilt sample %.1f deg (fast tilt)", float(self._tilt_gate.last_tilt_deg)
                )
            else:
                logger.warning(
                    "tilt stop: no fast_tilt_deg in the IMU sample (old robosense or Python backend): using the "
                    "0.5 s tilt_deg, ~0.25 s slower; first sample %.1f deg", float(self._tilt_gate.last_tilt_deg),
                )

    def _detect_tilt_hazard(self, command: MotionCommand) -> Optional[dict[str, Any]]:
        """Forward motion only, regardless of the command's `safety` flag (escape included): the
        scope is every driving behavior. Spins and reverse are never stopped here."""
        if self._tilt_hazard is None or not self._command_requests_forward_motion(command):
            return None
        return dict(self._tilt_hazard)

    def _record_tilt_stop(self, detail: dict[str, Any]) -> None:
        now = monotonic()
        window = float(TILT_STOP_WINDOW_SEC)
        with self._tilt_lock:
            # One episode = stops within TILT_STOP_EPISODE_SEC of its FIRST stop, with no recovery in
            # between. Keyed to the start, so braking that goes on (a behavior that keeps re-sending
            # forward, a stale IMU) still counts once per TILT_STOP_EPISODE_SEC and reaches the cap.
            start = self._tilt_episode_start_ts
            same_episode = start is not None and now - start < float(TILT_STOP_EPISODE_SEC)
            if not same_episode:
                self._tilt_episode_start_ts = now
            self._tilt_stop_times = [t for t in self._tilt_stop_times if now - t <= window]
            if not same_episode:
                self._tilt_stop_times.append(now)
            count = len(self._tilt_stop_times)
            at_limit = not same_episode and count >= int(TILT_STOP_MAX_STOPS)
            record = dict(detail, ts=now, count_in_window=count, limit=at_limit)
            if at_limit:
                self._tilt_stop_times = []
                self._tilt_episode_start_ts = None
                self._pending_tilt_stop = None
            elif record.get("reason") == TILT_STOP_REASON:
                self._pending_tilt_stop = record
        if same_episode:
            return
        if record.get("reason") == TILT_STOP_REASON:
            logger.warning(
                "TILT STOP: %.1f deg (pitch %+.1f roll %+.1f, raised side %s) >= %.1f deg for %.2f s, "
                "stop %d/%d in %.0f s",
                float(record.get("tilt_deg", 0.0)), float(record.get("pitch_deg", 0.0)),
                float(record.get("roll_deg", 0.0)), record.get("side"), float(record.get("threshold_deg", 0.0)),
                float(record.get("held_sec", 0.0)), count, int(TILT_STOP_MAX_STOPS), window,
            )
        else:
            logger.error(
                "TILT STOP: IMU tilt unavailable (%s, age %.2f s, has tilt_deg=%s): forward motion stopped, "
                "stop %d/%d in %.0f s",
                record.get("reason"), float(record.get("age_sec", -1.0)), record.get("has_tilt"),
                count, int(TILT_STOP_MAX_STOPS), window,
            )
        if at_limit:
            logger.error("TILT STOP limit: %d stops in %.0f s, ending the behavior", count, window)
            callback = self._on_tilt_limit
            if callback is not None:
                # NEVER on this (motor) thread: the callback queues a STOP and speaks, and speech
                # blocks. Run inline it froze this loop for 2.15 s on hardware (2026-11-05).
                Thread(target=self._run_tilt_limit_callback, args=(callback, record), name="tilt-limit",
                       daemon=True).start()

    @staticmethod
    def _run_tilt_limit_callback(callback: Callable[[dict[str, Any]], object], record: dict[str, Any]) -> None:
        try:
            callback(record)
        except Exception as err:
            logger.error("tilt stop limit callback failed: %s", err)

    def configure(self, sensor_hub=None, encoder_tracker=None, motion_estimator=None, camera_obstacles=None):
        with self._lock:
            if camera_obstacles is not None:
                self._camera_obstacles = camera_obstacles
            if sensor_hub is not None:
                self._sensor_hub = sensor_hub
            if encoder_tracker is not None:
                self._encoder_tracker = encoder_tracker
            if motion_estimator is not None:
                self._motion_estimator = motion_estimator

    def stop(self, timeout_sec: float = 1.0):
        self._running = False
        self._submit("stop", {}, blocking=False)
        self._wake_event.set()
        t = self._thread
        if t is not None:
            t.join(timeout=timeout_sec)
        self._force_stop_motors()

    def get_requested_drive_state(self):
        with self._lock:
            return dict(self._requested_drive)

    def get_drive_state(self):
        with self._lock:
            return dict(self._applied_drive)

    def get_balance_state(self) -> dict[str, float]:
        """Documentation/BALANCE_PLAN.md Phase 1/2: the latest pitch/theta_eff sample, for telemetry and the web UI.

        Updated every control tick in `_run()` via `_update_balance_estimate`, regardless of
        `BALANCE_TELEMETRY_ENABLE` -- see that method's docstring for why the estimators cannot be
        owned by a telemetry-only loop. Read-only snapshot; never mutates the underlying estimators.
        """
        with self._lock:
            return dict(self._balance_state)

    def is_driving(self):
        with self._lock:
            return abs(self._requested_drive["left"]) > 1e-6 or abs(self._requested_drive["right"]) > 1e-6

    def latest_event(self):
        try:
            return self._command_history[-1]
        except Exception:
            return None

    def poll_event(self):
        try:
            return self._event_queue.get_nowait()
        except Empty:
            return None

    def submit_power_save(self):
        return self._submit("power_save", {"expires_ts": monotonic() + 1.0}, blocking=True, timeout_sec=1.0)

    def submit_stop(self, blocking: bool = False, brake: bool = False):
        return self._submit("stop", {"brake": bool(brake)}, blocking=blocking)

    def submit_velocity(
        self,
        left: float,
        right: float,
        *,
        safety: bool = True,
        ttl_sec: float | None = None,
        steer: bool = False,
        obstacle_stop: bool = True,
    ):
        """Open-ended velocity command.

        `ttl_sec` is an opt-in DEADMAN: with it set, the controller stops the motors `ttl_sec` after
        the last time this command was (re)submitted. It is a renewable lease -- each keepalive
        resets the clock -- and it exists for hold-to-move jog, where a lost mouseup, a closed tab or
        a dropped wifi link would otherwise leave the robot driving forever. Default None preserves
        the historical run-until-superseded behavior for every autonomous caller. (2026-07-30)
        """
        params: dict[str, Any] = {"left": float(left), "right": float(right), "safety": bool(safety)}
        if ttl_sec is not None:
            params["ttl_sec"] = float(ttl_sec)
        if steer:
            # Carries the accel ramp across a re-steer; see _is_steer_update.
            params["steer"] = True
        if not obstacle_stop:
            # This command only: cliffs, floor faults, stale data and tilt still stop it
            # (_obstacle_stop_armed). The dock's final leg drives up to the charger with it.
            params["obstacle_stop"] = False
        return self._submit("drive_velocity", params, blocking=False)

    def submit_arc(self, turn_radius: float, speed: float = MAX_SPEED, *, safety: bool = True):
        return self._submit(
            "arc", {"turn_radius": float(turn_radius), "speed": float(speed), "safety": bool(safety)}, blocking=False
        )

    def submit_drive_distance(
        self, inches: float, speed: float = MAX_SPEED, *, safety: bool = False, min_speed: float = MOTION_MIN_SPEED,
        overhead_stop_cm: Optional[float] = None, obstacle_stop: bool = True,
    ):
        params = {"inches": float(inches), "speed": float(speed), "safety": bool(safety), "min_speed": float(min_speed)}
        if overhead_stop_cm is not None:
            params["overhead_stop_cm"] = float(overhead_stop_cm)
        if not obstacle_stop:
            params["obstacle_stop"] = False  # this move only; see _obstacle_stop_armed
        return self._submit("drive_distance", params, blocking=True)

    def submit_spin(self, deg: float, speed: float = MAX_SPEED, *, min_speed: float = MOTION_MIN_SPEED):
        return self._submit(
            "spin", {"deg": float(deg), "speed": float(speed), "min_speed": float(min_speed)}, blocking=True
        )

    def submit_arc_distance(
        self,
        inches: float,
        turn_bias: float,
        speed: float = MAX_SPEED,
        *,
        safety: bool = False,
        min_speed: float = MOTION_MIN_SPEED,
        overhead_stop_cm: Optional[float] = None,
    ):
        """Encoder-terminated arc: drive both tracks at a fixed ratio for `inches` of OUTER travel.

        turn_bias is the inner-track speed fraction in [-1, 1]; its sign picks the inner side
        (positive turn_bias = right track is inner = curves right/CW when driving forward).
        Negative `inches` reverses. safety defaults False because the only caller is the corner
        escape, which arcs backwards away from a hazard it already knows about -- and the floor
        sensors face forward and pitch down, so they cannot guard a reverse anyway.
        `overhead_stop_cm` (drive_distance too): this move's 8x8 overhead stop distance in place of
        SCAN_OVERHEAD_STOP_DISTANCE_CM (halloween's costume needs more room).
        """
        params = {
            "inches": float(inches),
            "turn_bias": float(turn_bias),
            "speed": float(speed),
            "safety": bool(safety),
            "min_speed": float(min_speed),
        }
        if overhead_stop_cm is not None:
            params["overhead_stop_cm"] = float(overhead_stop_cm)
        return self._submit("arc_distance", params, blocking=True)

    def submit_test_motor(self, motor_id: int, signed_speed: float):
        return self._submit(
            "test_motor", {"motor_id": int(motor_id), "signed_speed": float(signed_speed)}, blocking=False
        )

    def apply_drive_correction(self, left: float, right: float):
        return self.submit_velocity(left, right, safety=True)

    def request_abort(self, reason: str = "stop"):
        """Cancel queued work and wake the motor owner, independent of the behavior loop."""
        with self._command_lock:
            self._abort_event.set()
            self._abort_pending = True
            self._abort_generation += 1
            self._abort_reason = reason
            self._abort_requested_ts = monotonic()
            while True:
                try:
                    command = self._command_queue.get_nowait()
                except Empty:
                    break
                self._cancel_command(command)
        self._wake_event.set()

    def abort_requested(self) -> bool:
        return self._abort_event.is_set()

    def clear_abort(self):
        with self._command_lock:
            self._abort_event.clear()
            # Do not clear _abort_pending: an idle main loop can acknowledge STOP before
            # the motor thread has serviced it. New submissions remain blocked until then.

    @staticmethod
    def _cancel_command(command: MotionCommand):
        command.result = NavigationResult(False, "canceled", reason="operator-stop")
        command.done.set()

    def _command_aborted(self, command: MotionCommand) -> bool:
        with self._command_lock:
            return (
                self._abort_event.is_set() or self._abort_pending
                or command.abort_generation != self._abort_generation
            )

    def _service_abort(self):
        """Motor-thread only: start the existing stop ramp and release an interrupted primitive."""
        with self._command_lock:
            if not self._abort_pending:
                return
            if not self._stop_ramp_active:
                self._begin_commanded_stop()
            logger.info(
                "navigation operator stop serviced latency_ms=%.1f reason=%s",
                max(0.0, monotonic() - self._abort_requested_ts) * 1000.0,
                self._abort_reason,
            )
            self._complete_active(
                False, "canceled", reason="operator-stop",
                detail={"abort_reason": self._abort_reason}, emit_kind="canceled",
            )
            self._abort_pending = False

    def _submit(self, kind: str, params: dict[str, Any], blocking: bool,
                timeout_sec: Optional[float] = None) -> NavigationResult:
        with self._command_lock:
            if self._abort_event.is_set() or self._abort_pending:
                return NavigationResult(False, "canceled", reason="operator-stop")
            command_id = self._next_command_id
            self._next_command_id += 1
            command = MotionCommand(
                command_id=command_id,
                kind=kind,
                params=dict(params),
                blocking=bool(blocking),
                abort_generation=self._abort_generation,
            )
            self._command_queue.put(command)
        if not blocking:
            return NavigationResult(True, "queued", detail={"command_id": command.command_id, "kind": kind})
        if not command.done.wait(timeout=timeout_sec):
            return NavigationResult(False, "timeout", reason="command-timeout")
        return command.result or NavigationResult(False, "error", reason="missing-result")

    def _get_motor_driver(self) -> DifferentialMotorDriver:
        if self._motor_driver is None:
            self._motor_driver = build_motor_driver()
        return self._motor_driver

    def _force_stop_motors(self, brake: bool = False, *, safety: bool = False):
        if POWER_SAVE_ENABLE:
            brake = brake or self._safety_braked
        if not brake and self._tilt_hazard is not None and self._tilt_hazard.get("reason") == TILT_STOP_REASON:
            # Tilted (TILT_STOP_*): every stop brakes. A coast lets the chassis roll on the incline;
            # on 2026-11-05 the tilt-limit STOP's ramp end coasted right after the tilt brake.
            brake = True
        if POWER_SAVE_ENABLE and brake and (safety or self._tilt_hazard is not None):
            self._safety_braked = True
        with self._lock:
            self._requested_drive["left"] = 0.0
            self._requested_drive["right"] = 0.0
            self._applied_drive["left"] = 0.0
            self._applied_drive["right"] = 0.0
        self._get_motor_driver().stop(brake=brake)
        if self._speed_controller is not None:
            self._speed_controller.reset()
        # Re-sync the Phase 3 jerk limiter's notion of "current duty" to the physical truth (0)
        # exactly when a real stop happens -- NOT in _activate_command, which also fires on an
        # autonomous re-issue of the SAME velocity/arc every loop (tag approach, line follow) and
        # would otherwise restart the ramp and never let it climb, the exact bug already found and
        # fixed for the accel ramp on 2026-08-01 (see _drain_command_queue's carry_ramp_started_ts
        # comment). _force_stop_motors is now reserved for the genuinely immediate cases (hazard,
        # TTL-deadman, faults, shutdown) plus the terminal snap at the end of a commanded-stop ramp
        # -- see _begin_commanded_stop -- never a renewal, so this is the correct hook.
        self._jerk_limiter.reset()
        # Also re-mark "now" as the last tick: _apply_drive is only called while a command is
        # ACTIVE (never during an idle gap), so without this the NEXT move's first tick would
        # compute dt against whenever the PREVIOUS move last ticked -- possibly minutes ago -- and
        # a huge dt lets the limiter's rate check pass trivially, defeating it for exactly the
        # launch transient it exists to smooth.
        self._jerk_last_tick_ts = monotonic()
        # A genuine stop always wins over an in-progress commanded-stop ramp -- there is nothing
        # left to ramp once the motors have actually been zeroed/braked.
        self._stop_ramp_active = False

    def _write_drive_state(self, left: float, right: float) -> None:
        """Record + physically apply a drive value with NO governor/jerk-limiting.

        Shared core between `_apply_drive` (which layers the governor and the ONGOING-duty jerk
        limiter on top, see below) and `_service_stop_ramp` (which does its OWN decay and must not
        be double-processed by limiters meant for a different, still-active move).
        """
        with self._lock:
            self._applied_drive["left"] = float(left)
            self._applied_drive["right"] = float(right)
        battery = self._latest_valid_battery()
        gain = self._voltage_comp_gain(battery)
        left_out, right_out = float(left) * gain, float(right) * gain
        if MOTOR_VOLTAGE_LIMIT_ENABLE:
            cap = self._motor_voltage_cap(battery)
            # cap < 1.0 only: at/below MOTOR_MAX_V this must leave the low-battery compensation
            # path exactly as it was (incl. its own driver-side saturation at 100%).
            if cap < 1.0:
                left_out, right_out = apply_duty_cap(left_out, right_out, cap)
        self._get_motor_driver().drive(left_out, right_out)
        if abs(left_out) > 1e-6 or abs(right_out) > 1e-6:
            self._safety_braked = False

    def _latest_valid_battery(self) -> Optional[dict]:
        hub = self._sensor_hub
        if hub is None:
            return None
        try:
            battery = hub.latest_battery()
        except Exception:
            return None
        if not battery or not battery.get("valid"):
            return None
        return battery

    def _voltage_comp_gain(self, battery: Optional[dict]) -> float:
        """Duty multiplier for the current (filtered) battery voltage; 1.0 when disabled/unreadable."""
        if not MOTOR_VOLTAGE_COMP_ENABLE or battery is None:
            return 1.0
        return voltage_compensation_gain(
            battery.get("voltage_v"), MOTOR_VOLTAGE_COMP_REF_V, MOTOR_VOLTAGE_COMP_MAX_GAIN
        )

    def _motor_voltage_cap(self, battery: Optional[dict]) -> float:
        """Max duty magnitude for the motors' 12V rating (MOTOR_MAX_V); see config.py. Logs on change."""
        volts = None
        if battery is not None:
            readings = [v for v in (battery.get("voltage_v"), battery.get("voltage_raw_v")) if v is not None]
            volts = max((float(v) for v in readings), default=None)
        cap = motor_voltage_duty_cap(volts, MOTOR_MAX_V, MOTOR_VOLTAGE_LIMIT_UNKNOWN_V)
        last = self._last_motor_voltage_cap
        if last is None or abs(cap - last) >= 0.02 or (cap >= 1.0) != (last >= 1.0):
            logger.info(
                "motor voltage limit: max duty %.0f%% (pack %s, motor max %.1fV)",
                cap * 100.0, "unknown" if volts is None else "%.2fV" % volts, MOTOR_MAX_V,
            )
            self._last_motor_voltage_cap = cap
        return cap

    def _apply_drive(self, left_speed: float, right_speed: float) -> tuple[float, float]:
        """The single funnel every command kind's motor output passes through.

        Documentation/BALANCE_PLAN.md Phases 2/3 hook in exactly here, in that order: the approach governor may
        only ever LOWER the requested magnitude (never raise it, never authorise motion on its
        own -- invariant 2), and the jerk limiter then bounds how fast the RESULT is allowed to
        change tick-to-tick. Both are feature-flagged and return their input unchanged when off,
        so with both flags off this method's behavior (and its return value) is byte-for-byte what
        it was before either phase existed. Returns the ACTUALLY-APPLIED (left, right) so callers
        that layer more correction on top (see `_apply_corrected_drive`) record what really went to
        the motors, not what was requested before governing/limiting.
        """
        left_speed = float(left_speed)
        right_speed = float(right_speed)
        now_ts = monotonic()
        governed_left, governed_right = self._approach_governed_speeds(left_speed, right_speed)
        applied_left, applied_right = self._jerk_limited_drive(now_ts, governed_left, governed_right)
        with self._lock:
            self._requested_drive["left"] = left_speed
            self._requested_drive["right"] = right_speed
        self._write_drive_state(applied_left, applied_right)
        return applied_left, applied_right

    def _begin_commanded_stop(self, brake: bool = False) -> None:
        """A PLANNED/commanded stop -- an explicit `robo stop`, allStop/jog-release, or a primitive
        reaching its target -- decelerates smoothly instead of snapping to zero, when
        JERK_LIMITER_ENABLE is on (operator directive, 2026-09-17, extending Documentation/BALANCE_PLAN.md Phase
        3 past its original "ongoing duty only" scope).

        Every FAULT (stall, encoder-desync, timeout, encoder-unavailable) and every SAFETY-CRITICAL
        stop (the hazard gate, the TTL deadman) calls `_force_stop_motors()` directly and is NEVER
        routed through here -- see the call sites of each for why. Only four call sites use this:
        the "stop" command (`_activate_command`) and the three primitives' on-target completions
        (`_handle_drive_distance`/`_handle_arc_distance`/`_handle_spin`). Spin's ramp-down here only
        smooths its FINAL stop after the target angle is already reached -- the mid-spin trapezoid
        (`motion_ramp.trapezoid_speed` + `SpinRampAssist`) is completely untouched, so this does not
        reopen the carpet/encoder-desync regressions Documentation/BALANCE_PLAN.md section 3 warned about for
        disturbing THAT profile.

        A hazard appearing WHILE this ramp is in progress aborts it immediately via
        `_force_stop_motors()` -- see `_service_stop_ramp`. Invariant 1/4 do not bend for a
        smoother stop.
        """
        if not JERK_LIMITER_ENABLE:
            self._force_stop_motors(brake=brake)
            return
        with self._lock:
            left = float(self._applied_drive["left"])
            right = float(self._applied_drive["right"])
        if abs(left) <= 1e-6 and abs(right) <= 1e-6:
            self._force_stop_motors(brake=brake)  # nothing to ramp -- already at rest
            return
        now_ts = monotonic()
        self._stop_ramp_left = left
        self._stop_ramp_right = right
        self._stop_ramp_brake = brake
        self._stop_ramp_limiter.reset(duty=max(abs(left), abs(right)))
        self._stop_ramp_last_tick_ts = now_ts
        # Generous (3x the theoretical full-to-zero time) wall-clock bound so this can never hang
        # indefinitely on a numerical edge case -- belt-and-suspenders, not the normal exit path.
        self._stop_ramp_deadline_ts = now_ts + 3.0 * (1.0 / max(1e-6, float(JERK_LIMITER_DECEL_PER_SEC)))
        self._stop_ramp_active = True
        with self._lock:
            self._requested_drive["left"] = 0.0
            self._requested_drive["right"] = 0.0

    def _detect_hazard_for_stop_ramp(self, prox: Optional[dict[str, Any]], tof: Optional[dict[str, Any]]):
        """The same fail-closed proximity + overhead gate `_detect_proximity_hazard`/
        `_detect_overhead_hazard` apply to a normal safety-gated command, but unconditional -- a
        commanded-stop ramp is by definition already decelerating, so checking is strictly safer
        than not, and there is no MotionCommand left to consult an opt-in `safety` flag on (the
        command that triggered this ramp has already completed). Only called for forward-
        translating ramps (see `_service_stop_ramp`) -- reverse/spin have no forward sensor
        coverage regardless.
        """
        if self._proximity_expected():
            age = self._age_from_prox_sample(prox)
            if prox is None or age is None or float(age) > float(PROXIMITY_MAX_AGE_SEC):
                return {"reason": "proximity_stale"}
        if prox is not None:
            hazard = classify_forward_hazard(
                prox,
                edge_distance_cm=float(PROXIMITY_EDGE_DISTANCE_CM),
                stop_distance_cm=float(SCAN_STOP_DISTANCE_IN) * 2.54,
            )
            if hazard is not None:
                return hazard
        # Tilt aborts a stop ramp the same way a cliff does (brake now, do not finish decelerating).
        if self._tilt_hazard is not None:
            return dict(self._tilt_hazard)
        return self._detect_overhead_hazard(tof)

    def _service_stop_ramp(self, now_ts: float, prox: Optional[dict[str, Any]], tof: Optional[dict[str, Any]]) -> None:
        """Advance an in-progress commanded-stop ramp by one control tick.

        Runs from `_run()`'s main loop whenever `self._stop_ramp_active`, independent of
        `_active_command` (which is already None/moved on by the time this services -- the command
        that triggered the stop completed its own promise the instant the stop began, per
        `_begin_commanded_stop`'s docstring). Bypasses `_apply_drive`'s governor/ongoing-jerk-
        limiter entirely (`_write_drive_state`) -- this ramp already IS the smoothing, and running
        it through limiters meant for a different, no-longer-active move would just double-process
        the same signal for no benefit.
        """
        left, right = self._stop_ramp_left, self._stop_ramp_right
        if left >= 0.0 and right >= 0.0:
            hazard = self._detect_hazard_for_stop_ramp(prox, tof)
            if hazard is not None:
                logger.warning(
                    "navigation commanded-stop-ramp aborted by hazard reason=%s", hazard.get("reason")
                )
                self._force_stop_motors(brake=True, safety=True)
                return
        magnitude = max(abs(left), abs(right))
        if magnitude <= 1e-9 or now_ts >= self._stop_ramp_deadline_ts:
            self._force_stop_motors(brake=self._stop_ramp_brake)
            return
        dt = max(0.0, now_ts - self._stop_ramp_last_tick_ts)
        self._stop_ramp_last_tick_ts = now_ts
        remaining = self._stop_ramp_limiter.update(dt, 0.0)
        if remaining <= 1e-3:
            self._force_stop_motors(brake=self._stop_ramp_brake)
            return
        scale = remaining / magnitude
        self._write_drive_state(left * scale, right * scale)

    def _apply_corrected_drive(self, requested_left: float, requested_right: float, enc: Optional[dict[str, Any]]):
        left_cmd = float(requested_left)
        right_cmd = float(requested_right)
        applied_left = left_cmd
        applied_right = right_cmd
        if self._speed_controller is not None and enc is not None:
            now_ts = monotonic()
            ctrl = self._speed_controller.update(
                ts=now_ts,
                left_position=float(enc["left_inches"]),
                right_position=float(enc["right_inches"]),
                left_cmd=left_cmd,
                right_cmd=right_cmd,
            )
            if ctrl is not None:
                if (not ctrl.get("accepted", True)) and (
                    (now_ts - self._last_dynamic_speed_log_ts) >= DYNAMIC_SPEED_CONTROL_LOG_EVERY_SEC
                ):
                    logger.warning(
                        "navigation dynamic speed reject dt=%.3fs reason=%s "
                        "left_raw_ips=%s right_raw_ips=%s left_filt_ips=%s right_filt_ips=%s",
                        float(ctrl.get("dt", 0.0)),
                        ctrl.get("reason"),
                        ctrl.get("left_raw_ips"),
                        ctrl.get("right_raw_ips"),
                        ctrl.get("left_filtered_ips"),
                        ctrl.get("right_filtered_ips"),
                    )
                    self._last_dynamic_speed_log_ts = now_ts
                elif ctrl.get("engaged"):
                    applied_left = float(ctrl["corr_left"])
                    applied_right = float(ctrl["corr_right"])
                elif (now_ts - self._last_dynamic_speed_log_ts) >= DYNAMIC_SPEED_CONTROL_LOG_EVERY_SEC:
                    logger.debug(
                        "navigation dynamic speed warmup dt=%.3fs raw_l=%.3f raw_r=%.3f "
                        "filt_l=%.3f filt_r=%.3f target_l=%.3f target_r=%.3f reason=%s",
                        float(ctrl["dt"]),
                        float(ctrl["left_raw_ips"]),
                        float(ctrl["right_raw_ips"]),
                        float(ctrl["left_filtered_ips"]),
                        float(ctrl["right_filtered_ips"]),
                        float(ctrl["left_target_ips"]),
                        float(ctrl["right_target_ips"]),
                        ctrl.get("reason"),
                    )
                    self._last_dynamic_speed_log_ts = now_ts
        applied_left, applied_right = self._apply_drive(applied_left, applied_right)
        with self._lock:
            self._requested_drive["left"] = left_cmd
            self._requested_drive["right"] = right_cmd
            self._applied_drive["left"] = applied_left
            self._applied_drive["right"] = applied_right

    def _emit_event(self, kind: str, reason: str, command: MotionCommand, detail: Optional[dict[str, Any]] = None):
        event = NavigationEvent(
            ts=monotonic(),
            kind=str(kind),
            reason=str(reason),
            command_id=int(command.command_id),
            command_kind=str(command.kind),
            detail=dict(detail or {}),
        )
        self._event_queue.put(event)
        self._command_history.append(event)
        if len(self._command_history) > 100:
            self._command_history = self._command_history[-100:]

    def _complete_active(
        self,
        ok: bool,
        status: str,
        reason: str = "ok",
        detail: Optional[dict[str, Any]] = None,
        *,
        emit_kind: Optional[str] = None,
    ):
        command = self._active_command
        if command is None:
            return
        result = NavigationResult(ok=bool(ok), status=str(status), reason=str(reason), detail=dict(detail or {}))
        command.result = result
        command.done.set()
        if emit_kind is not None:
            self._emit_event(emit_kind, reason, command, detail=detail)
        self._active_command = None
        self._active_baseline = None
        self._active_last_progress_inches = 0.0
        self._active_last_progress_ts = 0.0
        if self._speed_controller is not None:
            self._speed_controller.reset()

    def _activate_command(self, command: MotionCommand):
        with self._command_lock:
            if self._command_aborted(command):
                self._cancel_command(command)
                return
            self._activate_accepted_command(command)

    def _activate_accepted_command(self, command: MotionCommand):
        if command.kind == "power_save":
            if monotonic() > command.params.get("expires_ts", float("inf")):
                command.result = NavigationResult(False, "timeout", reason="power-save-expired")
            elif self._active_command is not None or self._stop_ramp_active or self.is_driving():
                command.result = NavigationResult(False, "busy", reason="power-save-motion")
            else:
                try:
                    self._get_motor_driver().stop(brake=False)
                except Exception as err:
                    logger.warning("motor power: coast failed", exc_info=True)
                    command.result = NavigationResult(False, "fault", reason=str(err))
                else:
                    self._safety_braked = False
                    command.result = NavigationResult(True, "power-saving")
                    logger.info("motor power: coast applied (EN high, bridges disabled)")
            command.done.set()
            return
        # A genuinely new command always preempts an in-progress commanded-stop ramp -- the
        # operator/behavior asking for something else now takes priority over finishing a
        # deceleration nothing is waiting on anymore. The new command's own handler applies
        # fresh duty on its first tick regardless, so there is no discontinuity to paper over.
        self._stop_ramp_active = False
        if command.kind == "stop":
            # Covers explicit `robo stop` AND allStop()/jog-release under normal operation -- a
            # commanded stop, per _begin_commanded_stop's own classification. The TTL deadman and
            # the hazard gate never go through the "stop" command kind at all; they call
            # _force_stop_motors() directly from _run(), so they are unaffected by this.
            self._begin_commanded_stop(brake=bool(command.params.get("brake", False)))
            self._complete_active(
                True, "stopped", reason="stop-command", detail={"command_id": command.command_id}, emit_kind="stopped"
            )
            return
        self._active_command = command
        self._active_started_ts = monotonic()
        # Separate from _active_started_ts on purpose: keepalives reset that one to renew the TTL
        # lease, so the accel ramp needs a mark that only a genuinely NEW command moves.
        self._velocity_ramp_started_ts = self._active_started_ts if command.kind == "drive_velocity" else None
        self._active_baseline = None
        self._active_last_progress_inches = 0.0
        self._active_last_progress_ts = self._active_started_ts
        self._active_gyro_cw_deg = 0.0
        self._spin_rate_prev = None
        self._spin_rate_dps = 0.0
        self._active_stall_model.reset()
        self._active_stall_last_tick_ts = self._active_started_ts
        if command.kind == "spin" and self._motion_estimator is not None:
            # Discard whatever this consumer's cursor has accumulated since it was last read
            # (e.g. heading drift during an intervening drive/arc, or idle time) -- a fresh spin
            # must start counting from zero, not from stale motion this command had no part in.
            self._motion_estimator.consume_motion_delta(consumer="nav-spin")
        # Per-move state: the boost, its budget and the speed estimate must not leak across spins.
        self._spin_ramp_assist.reset()
        if command.kind == "test_motor":
            motor_id = int(command.params["motor_id"])
            signed_speed = float(command.params["signed_speed"])
            self._force_stop_motors()
            if MOTOR_VOLTAGE_LIMIT_ENABLE:
                cap = self._motor_voltage_cap(self._latest_valid_battery())
                signed_speed = max(-cap, min(cap, signed_speed))
            self._get_motor_driver().set_motor(motor_id, signed_speed)
            with self._lock:
                self._applied_drive["left"] = 0.0
                self._applied_drive["right"] = 0.0
                self._requested_drive["left"] = 0.0
                self._requested_drive["right"] = 0.0
            self._complete_active(
                True,
                "applied",
                reason="test-motor",
                detail={"motor_id": motor_id, "signed_speed": signed_speed},
                emit_kind="diagnostic",
            )
            return
        self._emit_event("started", "accepted", command, detail=dict(command.params))

    def _drain_command_queue(self):
        self._service_abort()
        newest_nonblocking: Optional[MotionCommand] = None
        while True:
            try:
                command = self._command_queue.get_nowait()
            except Empty:
                break
            if self._command_aborted(command):
                self._cancel_command(command)
                continue
            if command.kind == "power_save" and newest_nonblocking is not None:
                # Saving must neither replace a queued move nor lose a velocity keepalive.
                command.result = NavigationResult(False, "busy", reason="power-save-queued-motion")
                command.done.set()
                continue
            if command.blocking or command.kind in ("stop", "drive_distance", "arc_distance", "spin", "test_motor"):
                # "stop" is deliberately EXCLUDED from this pre-emptive hard-zero (2026-09-17 bug
                # fix): superseding an open-ended drive_velocity/arc with a NEW primitive benefits
                # from a clean zero first (that primitive is about to track its own distance from
                # a known baseline), but "stop" has no such fresh baseline to protect -- it's
                # ABOUT TO run _activate_command's own "stop" branch one line below, which is
                # exactly where the commanded-stop ramp lives (_begin_commanded_stop). Zeroing here
                # first meant that branch always found duty already at 0 and silently skipped the
                # ramp -- this is why a web-UI jog release (which always supersedes an active
                # drive_velocity) never visibly slowed down while a CLI `robo drive` reaching its
                # own target correctly did: only the latter's on-target completion runs OUTSIDE
                # this pre-check.
                if (
                    command.kind not in ("stop", "power_save")
                    and self._active_command is not None
                    and self._active_command.kind in ("drive_velocity", "arc")
                ):
                    self._force_stop_motors()
                    self._complete_active(True, "canceled", reason="replaced-by-command", emit_kind="canceled")
                self._activate_command(command)
                return
            newest_nonblocking = command
        if newest_nonblocking is not None:
            if self._command_aborted(newest_nonblocking):
                self._cancel_command(newest_nonblocking)
                return
            # A jog keepalive re-submits an identical velocity several times a second. Treating each
            # one as a fresh command would emit a "replaced" + "started" event pair per keepalive,
            # which drain_navigation_events prints -- ~13 journal lines/sec for a held button. Renew
            # the lease in place instead. Gated on ttl_sec so autonomous callers that re-issue
            # identical velocities (tag approach, line follow, apply_drive_correction) keep exactly
            # their current event stream. (2026-07-30)
            if self._is_velocity_renewal(newest_nonblocking):
                self._active_started_ts = monotonic()
                return
            # Autonomous callers (tag approach, line follow, apply_drive_correction) re-issue an
            # identical OPEN-ENDED velocity every loop pass with ttl_sec=None, so they never match
            # _is_velocity_renewal above and fall through to _activate_command -- which restarts the
            # accel ramp. The roam loop runs at ~10 Hz (behaviors/scan.py sleeps 0.10 s), so the ramp
            # restarted every ~100 ms and NEVER CLIMBED, pinning roam drive near
            # VELOCITY_RAMP_DRIVE_MIN_SPEED whatever speed the behavior asked for. Measured on
            # hardware 2026-08-01: scan drove at ~0.5 PWM with SCAN_FORWARD_SPEED=1.0, and raising
            # that constant 0.6 -> 0.8 -> 1.0 moved the median barely at all (2.73 -> 2.79 in/s)
            # while only the p90/max rose -- the "sporadic bursts" were the loop passes that happened
            # to run long enough for the ramp to climb. _velocity_ramp_scale's own docstring warns
            # about exactly this trap; the guard against it was just gated on ttl_sec, so it covered
            # hold-to-move jog and missed the roam loop.
            #
            # Carry the ramp mark across a re-issue of the SAME velocity. Only that mark carries --
            # the replaced/started event stream and the TTL/deadman semantics are untouched. A real
            # stop clears _active_command, so the next launch still gets a fresh ramp and the
            # anti-jerk behaviour this feature exists for is preserved. (2026-08-01)
            carry_ramp_started_ts = None
            if self._active_command is not None and (
                self._is_same_velocity(self._active_command, newest_nonblocking)
                or self._is_steer_update(self._active_command, newest_nonblocking)
            ):
                carry_ramp_started_ts = self._velocity_ramp_started_ts
            if self._active_command is not None and self._active_command.kind in ("drive_velocity", "arc"):
                self._complete_active(True, "replaced", reason="superseded", emit_kind="replaced")
            self._activate_command(newest_nonblocking)
            if carry_ramp_started_ts is not None:
                self._velocity_ramp_started_ts = carry_ramp_started_ts

    @staticmethod
    def _is_same_velocity(active: MotionCommand, command: MotionCommand) -> bool:
        """True when two velocity commands request exactly the same motion.

        Deliberately ignores ttl_sec, unlike _is_velocity_renewal, because it answers a different
        question: not "is this a lease keepalive?" but "is the robot still being asked to do the
        same thing?" -- which is what decides whether the accel ramp should carry on or restart.
        """
        if active.kind != "drive_velocity" or command.kind != "drive_velocity":
            return False
        return all(active.params.get(key) == command.params.get(key) for key in ("left", "right", "safety"))

    @staticmethod
    def _is_steer_update(active: MotionCommand, command: MotionCommand) -> bool:
        """True when `command` re-steers the active velocity within the same kind of motion.

        Opt-in (`steer=True` on the new command; behaviors/follow_me.py): a follower changes its
        track ratio on every camera frame, and restarting the accel ramp on each change pinned it at
        VELOCITY_RAMP_DRIVE_MIN_SPEED, the same trap as the roam loop's re-issue above. Only within
        one kind (forward, reverse, spin CW, spin CCW): a switch between kinds still ramps afresh,
        and the jerk limiter bounds the duty step of every change.
        """
        if active.kind != "drive_velocity" or command.kind != "drive_velocity":
            return False
        if not command.params.get("steer") or active.params.get("safety") != command.params.get("safety"):
            return False

        def motion_kind(params: dict[str, Any]) -> str:
            left, right = float(params.get("left", 0.0)), float(params.get("right", 0.0))
            if left * right < 0.0:
                return "spin_cw" if left > 0.0 else "spin_ccw"
            return "forward" if left + right > 0.0 else "reverse" if left + right < 0.0 else "still"

        kind = motion_kind(command.params)
        return kind != "still" and kind == motion_kind(active.params)

    def _is_velocity_renewal(self, command: MotionCommand) -> bool:
        """True when `command` is a keepalive for the already-active TTL velocity command."""
        active = self._active_command
        if active is None or active.kind != "drive_velocity" or command.kind != "drive_velocity":
            return False
        if active.params.get("ttl_sec") is None or command.params.get("ttl_sec") is None:
            return False
        return all(
            active.params.get(key) == command.params.get(key)
            for key in ("left", "right", "safety", "ttl_sec", "obstacle_stop")
        )

    def _current_encoder_sample(self):
        hub = self._sensor_hub
        if hub is None:
            return None
        try:
            return hub.latest_encoder()
        except Exception:
            return None

    def _current_proximity_sample(self):
        hub = self._sensor_hub
        if hub is None:
            return None
        try:
            return hub.latest_proximity()
        except Exception:
            return None

    def _current_distance_array(self):
        hub = self._sensor_hub
        if hub is None:
            return None
        try:
            return hub.latest_distance_array()
        except Exception:
            return None

    def _current_imu_sample(self):
        hub = self._sensor_hub
        if hub is None:
            return None
        try:
            return hub.latest_imu()
        except Exception:
            return None

    def _distance_array_expected(self) -> bool:
        """Does this rig have the 8x8 at all? Mirrors `_proximity_expected` exactly.

        Documentation/BALANCE_PLAN.md Phase 2's approach governor must not run at all on a bench rig with no 8x8
        -- `_apply_drive`'s tof read would just always come back None, which `ApproachGovernor`
        treats as STALE (decaying toward creep), not as CLEAR. Without this check a rig that simply
        lacks the sensor would have its speed permanently capped at creep the moment the governor
        is enabled, which is not what "no data" should mean when there was never going to be any.
        """
        hub = self._sensor_hub
        if hub is None:
            return False
        try:
            return bool(getattr(hub, "distance_array_enable", False))
        except Exception:
            return False

    def _proximity_expected(self) -> bool:
        """Are the forward proximity sensors supposed to be producing data on this rig?

        Drives the fail-closed rule: only a robot that HAS these sensors is refused forward motion
        when they go quiet. A bench rig without them must still be able to drive.
        """
        hub = self._sensor_hub
        if hub is None:
            return False
        try:
            return bool(getattr(hub, "proximity_enable", False))
        except Exception:
            return False

    @staticmethod
    def _age_from_prox_sample(prox: Optional[dict[str, Any]]):
        """Age computed from the SAME sample the caller already has, not a fresh independent read.

        Root cause of a repeated forward-safety-gate false trip (2026-08-06, `proximity_stale
        age_sec=-1.0`): `_detect_proximity_hazard` used to call `hub.latest_proximity_age_sec()`,
        which does its OWN independent `ShmSlot.read()` of the parent/child shared-memory slot --
        a SECOND read, separate from the one `_run()` already did a few lines earlier to get `prox`
        itself. The two-process seqlock (procs/shm_slot.py) is honest about occasionally losing a
        read to a torn/mid-write window; doing it twice per loop tick doubled the exposure, and
        WORSE, made the failure mode "prox is perfectly fresh but age says stale" whenever the first
        read succeeded and the second one alone hit the race -- confirmed by journal evidence: the
        i2c child's own telemetry showed proximity sampling perfectly healthy (hz=19.8-20.4, no
        gaps) in every window this fired. Deriving age from `prox["ts"]` uses the one read that
        already succeeded, so there is nothing left to race against.
        """
        if not prox:
            return None
        ts = prox.get("ts")
        if ts is None:
            return None
        return max(0.0, monotonic() - float(ts))

    def _current_sensor_snapshot(self):
        hub = self._sensor_hub
        if hub is None:
            return None
        try:
            return hub.latest_snapshot()
        except Exception:
            return None

    def _maybe_capture_baseline(self, enc: Optional[dict[str, Any]]):
        if enc is None or self._active_baseline is not None:
            return
        self._active_baseline = {
            "left_inches": float(enc["left_inches"]),
            "right_inches": float(enc["right_inches"]),
        }
        self._active_last_progress_ts = monotonic()

    def _demand_relative_stall(self, now_ts: float, measured_in: float) -> Optional[dict[str, Any]]:
        """Feature-flagged demand-relative stall check (Documentation/BALANCE_PLAN.md Phase 1).

        Integrates the duty already applied on the PREVIOUS tick (`self._applied_drive`) -- that
        is what actually produced the motion `measured_in` reflects, not this tick's about-to-be-
        applied value. See `motion_dynamics.StallModel` for the ratio test itself. Returns None
        (never faults) while STALL_DEMAND_RELATIVE_ENABLE is off -- the default absolute checks in
        each handler are what run in that case.
        """
        if not STALL_DEMAND_RELATIVE_ENABLE:
            return None
        dt = max(0.0, float(now_ts) - self._active_stall_last_tick_ts)
        self._active_stall_last_tick_ts = float(now_ts)
        applied_duty = max(abs(float(self._applied_drive["left"])), abs(float(self._applied_drive["right"])))
        self._active_stall_model.update(applied_duty, DYNAMIC_SPEED_CONTROL_TARGET_FULL_SPEED_IPS, dt)
        return self._active_stall_model.check(measured_in)

    def _update_balance_estimate(
        self, now_ts: float, imu: Optional[dict[str, Any]], enc: Optional[dict[str, Any]]
    ) -> None:
        """Documentation/BALANCE_PLAN.md Phase 1/2: advance the shared pitch/accel estimators by one control tick.

        Called from `_run()` every tick, unconditionally -- see `self._pitch_estimator`'s own
        comment in `__init__` for why this cannot be gated behind BALANCE_TELEMETRY_ENABLE. Resolves
        raw IMU registers into the chassis frame using the same config axis maps `drivers/tilt.py`
        uses, then hands off to `motion_dynamics.compute_theta_eff` for the actual filter math.
        """
        if imu is None or enc is None:
            return
        ax_raw = float(imu.get("ax", 0))
        ay_raw = float(imu.get("ay", 0))
        az_raw = float(imu.get("az", 0))
        forward_g, _left_g, up_g = apply_axis_map(
            ax_raw / float(IMU_ACCEL_LSB_PER_G),
            ay_raw / float(IMU_ACCEL_LSB_PER_G),
            az_raw / float(IMU_ACCEL_LSB_PER_G),
            IMU_ACCEL_AXIS_FORWARD,
            IMU_ACCEL_AXIS_LEFT,
            IMU_ACCEL_AXIS_UP,
        )
        gyro_index, gyro_sign = IMU_GYRO_AXIS_PITCH
        gyro_raw = (float(imu.get("gx", 0)), float(imu.get("gy", 0)), float(imu.get("gz", 0)))
        gyro_pitch_dps = 0.0
        if float(IMU_GYRO_LSB_PER_DPS) > 0.0:
            gyro_pitch_dps = (gyro_raw[int(gyro_index)] * float(gyro_sign)) / float(IMU_GYRO_LSB_PER_DPS)
        sample = compute_theta_eff(
            self._pitch_estimator,
            self._accel_estimator,
            ts=now_ts,
            gyro_pitch_dps=gyro_pitch_dps,
            accel_forward_g=forward_g,
            accel_up_g=up_g,
            encoder_avg_position_in=float(enc.get("avg_inches", 0.0)),
        )
        with self._lock:
            self._balance_state = sample

    def _approach_governed_speeds(self, left_speed: float, right_speed: float) -> tuple[float, float]:
        """Documentation/BALANCE_PLAN.md Phase 2: taper speed against 8x8 forward clearance, feature-flagged.

        Scope: forward-translating motion only (both wheel speeds >= 0) -- reverse has no forward
        sensor coverage (AGENTS.md rule 6) and a spin (opposite-signed wheels) does not translate
        at all, so a "forward clearance" reading has no meaning for either.

        Always projected through the LIVE pan/tilt angles plus the live chassis pitch (Phase 1's
        estimator) -- an off-forward head does not produce wrong hits, it produces fewer, so
        coverage fails open by construction, matching the policy `_detect_overhead_hazard` already
        uses. This can only ever LOWER the requested speed (invariant 2): a caller asking for less
        than the cap gets exactly what it asked for.
        """
        if not APPROACH_GOVERNOR_ENABLE:
            return left_speed, right_speed
        active = self._active_command
        if active is not None and active.params.get("obstacle_stop") is False:
            # A move that drives up to something on purpose (the dock's steps and final leg) is not slowed
            # for it either.
            return left_speed, right_speed
        if left_speed < 0.0 or right_speed < 0.0:
            return left_speed, right_speed  # reverse: no forward sensor coverage, ungoverned
        requested_mag = max(abs(left_speed), abs(right_speed))
        if requested_mag <= 1e-9:
            return left_speed, right_speed
        if not self._distance_array_expected():
            return left_speed, right_speed  # no 8x8 on this rig -- fails open unconditionally

        now_ts = monotonic()
        tof = self._current_distance_array()
        clearance_cm: Optional[float] = None
        frame_age_sec: Optional[float] = None
        if tof:
            # Age from the sample's OWN "ts", not a second hub call -- same reasoning as
            # _age_from_prox_sample (2026-08-06): a second independent read of the shared-memory
            # slot can race the one that already succeeded.
            frame_age_sec = max(0.0, now_ts - float(tof.get("ts", 0.0)))
            pan_deg = servo.last_requested_angle(SERVO_PAN)
            tilt_deg = servo.last_requested_angle(SERVO_TILT)
            tilt_sensor_deg = sensor_elevation_deg(tilt_deg) + self._pitch_estimator.pitch_deg
            raw_clearance_cm, _info = forward_clearance_cm(
                tof,
                pan_deg=float(pan_deg) if pan_deg is not None else 90.0,
                tilt_sensor_deg=tilt_sensor_deg,
                min_height_cm=float(SCAN_OVERHEAD_MIN_HEIGHT_CM),
                max_height_cm=float(SCAN_OVERHEAD_MAX_HEIGHT_CM),
                half_width_cm=float(SCAN_OVERHEAD_HALF_WIDTH_CM),
            )
            # No hits in the corridor is CLEAR (or the head is pointed away) -- coverage fails
            # OPEN, per the operator decision in Documentation/BALANCE_PLAN.md Phase 2. This is NOT the same as
            # missing/stale data (frame_age_sec, set above, covers that separately).
            clearance_cm = raw_clearance_cm if raw_clearance_cm is not None else float("inf")

        cap = self._approach_governor.update(now_ts, clearance_cm, frame_age_sec)
        if cap >= requested_mag:
            return left_speed, right_speed
        if now_ts - self._last_governor_log_ts >= 1.0:
            self._last_governor_log_ts = now_ts
            stale = frame_age_sec is None or frame_age_sec > float(APPROACH_MAX_AGE_SEC)
            logger.info(
                "approach governor: cap %.2f of %.2f requested (%s; clearance %s, 8x8 frame age %s)",
                cap, requested_mag, "8x8 stale or missing" if stale else "obstacle ahead",
                "none" if clearance_cm is None else "%.0f cm" % clearance_cm,
                "none" if frame_age_sec is None else "%.2fs" % frame_age_sec,
            )
        scale = cap / requested_mag
        return left_speed * scale, right_speed * scale

    def _jerk_limited_drive(self, now_ts: float, left_speed: float, right_speed: float) -> tuple[float, float]:
        """Documentation/BALANCE_PLAN.md Phase 3: slew-rate-limit commanded duty at the funnel, feature-flagged.

        Scope: straight and arc drive only -- spin is excluded (Documentation/BALANCE_PLAN.md section 3), detected
        the same way the governor detects it: opposite-signed wheel speeds. `_apply_drive` is the
        single funnel for every command kind and has no other way to know which primitive called it.

        This only smooths duty changes WHILE a move is actively commanding motion; it does not
        touch `_force_stop_motors()`, so every existing "how does a move END" path stays exactly as
        immediate as it is today (invariant 3) -- see config.py's JERK_LIMITER_* comment for the
        full reasoning. `self._jerk_limiter` is re-synced to 0 in `_force_stop_motors` itself, not
        here and not in `_activate_command` (which also fires on an autonomous re-issue of the same
        velocity/arc and would otherwise restart the ramp every ~100ms and never let it climb).
        """
        if not JERK_LIMITER_ENABLE:
            return left_speed, right_speed
        if left_speed * right_speed < 0.0:
            return left_speed, right_speed  # spin: excluded, pass through unchanged

        dt = max(0.0, now_ts - self._jerk_last_tick_ts)
        self._jerk_last_tick_ts = now_ts
        magnitude = max(abs(left_speed), abs(right_speed))
        limited_magnitude = self._jerk_limiter.update(dt, magnitude)
        if magnitude <= 1e-9:
            return left_speed, right_speed
        scale = limited_magnitude / magnitude
        return left_speed * scale, right_speed * scale

    def _relative_encoder_sample(self, enc: dict[str, Any]) -> dict[str, Any]:
        baseline = self._active_baseline or {"left_inches": 0.0, "right_inches": 0.0}
        left_inches = float(enc["left_inches"]) - float(baseline["left_inches"])
        right_inches = float(enc["right_inches"]) - float(baseline["right_inches"])
        avg_inches = (left_inches + right_inches) / 2.0
        avg_abs_inches = (abs(left_inches) + abs(right_inches)) / 2.0
        return {
            "left_ticks": int(enc.get("left_ticks", 0)),
            "right_ticks": int(enc.get("right_ticks", 0)),
            "left_inches": left_inches,
            "right_inches": right_inches,
            "avg_inches": avg_inches,
            "avg_abs_inches": avg_abs_inches,
        }

    def set_obstacle_stop_override(self, off_sec: float) -> None:
        """Skip obstacle stops for `off_sec` seconds (0 or less re-arms now). See _obstacle_stop_armed."""
        off_sec = float(off_sec)
        self._obstacle_stop_off_until = monotonic() + off_sec if off_sec > 0.0 else 0.0
        if off_sec > 0.0:
            logger.warning("navigation obstacle stops OFF for %.0fs (cliff, floor fault, stale and tilt stops stay on)",
                           off_sec)
        else:
            logger.info("navigation obstacle stops ON")

    def obstacle_stop_override_remaining_sec(self) -> float:
        """Seconds left on the operator's obstacle-stop override, 0.0 when obstacle stops are armed."""
        return max(0.0, self._obstacle_stop_off_until - monotonic())

    def _obstacle_stop_armed(self, command: MotionCommand) -> bool:
        """Whether obstacle stops (floor pair obstacle, 8x8 overhead, camera memory) apply to `command`: not
        while the operator override runs, nor for a command submitted with obstacle_stop=False."""
        until = self._obstacle_stop_off_until
        if until > 0.0 and monotonic() >= until:
            self._obstacle_stop_off_until = 0.0
            logger.info("navigation obstacle stops ON (override expired)")
        if self._obstacle_stop_off_until > 0.0:
            return False
        return bool(command.params.get("obstacle_stop", True))

    def _detect_overhead_hazard(self, tof: Optional[dict[str, Any]], stop_distance_cm: Optional[float] = None):
        """The SAME 8x8 overhead guard the roam loop runs, applied to manual drive too.

        Scope, so this is not mistaken for a general obstacle sensor: the 8x8 sits at camera height
        and its job here is OVERHANGS -- a chair seat, a table edge -- which the low, 45deg-down
        proximity pair passes straight under. The downward pair remains the primary forward obstacle
        sensor. Same detector (`mapping.sweep.detect_forward_overhead_hazard`), same SCAN_OVERHEAD_*
        constants, same STOP_ENABLE arming flag as `apply_shared_proximity_safety`, so behaviour cannot
        diverge between manual and autonomous drive. (2026-08-01)

        One difference is unavoidable and deliberate: the roam loop pans the head forward before
        checking and therefore relies on the detector's `pan_deg=90` default. Manual drive never
        pans, and the camera jog can leave the head anywhere, so the REAL angle is passed instead.
        The detector transforms zones into the robot frame, so an off-forward head does not produce
        wrong hits -- it produces fewer, because the sensor is not looking where the robot is going.
        That is a real coverage limit of aiming the camera away while driving, not something this
        gate can paper over.
        """
        hazard = self._detect_tof_overhead_hazard(tof, stop_distance_cm)
        return hazard if hazard is not None else self._detect_camera_hazard()

    def _detect_camera_hazard(self):
        """A remembered camera obstacle in the forward corridor (navigation/camera_obstacles.py; PER-3). Asked only
        after the 8x8 found nothing, so it can add a stop but never replace one."""
        memory = self._camera_obstacles
        if memory is None or not CAMERA_OBSTACLE_STOP_ENABLE:
            return None
        return memory.hazard()

    def _detect_tof_overhead_hazard(self, tof: Optional[dict[str, Any]], stop_distance_cm: Optional[float] = None):
        if not SCAN_OVERHEAD_ENABLE or not SCAN_OVERHEAD_STOP_ENABLE:
            return None
        # A per-move override may only stop sooner (REQUIREMENTS BEH-7).
        stop_cm = max(float(SCAN_OVERHEAD_STOP_DISTANCE_CM), float(stop_distance_cm or 0.0))
        if tof is None:
            return None
        pan_deg = servo.last_requested_angle(SERVO_PAN)
        hazard, info = detect_forward_overhead_hazard(
            tof,
            pan_deg=float(pan_deg) if pan_deg is not None else 90.0,
            # Live tilt for the same reason the live pan is already read here: the projection needs
            # the real head angle or the overhang-vs-floor height band is computed from a lie.
            tilt_sensor_deg=sensor_elevation_deg(servo.last_requested_angle(SERVO_TILT)),
            stop_distance_cm=stop_cm,
            min_height_cm=float(SCAN_OVERHEAD_MIN_HEIGHT_CM),
            max_height_cm=float(SCAN_OVERHEAD_MAX_HEIGHT_CM),
            half_width_cm=float(SCAN_OVERHEAD_HALF_WIDTH_CM),
            min_zones=int(SCAN_OVERHEAD_MIN_ZONES),
        )
        if not hazard:
            return None
        min_x = info.get("min_x_cm")
        return {
            "reason": "overhead",
            "side": "both",
            "distance_cm": float(min_x) if min_x is not None else -1.0,
            "threshold_cm": stop_cm,
            "zone_count": int(info.get("zone_count", 0)),
        }

    def _detect_proximity_hazard(self, command: MotionCommand, prox: Optional[dict[str, Any]]):
        """Gate: should THIS command be stopped for safety right now?

        The command-shaped part (opt-in `safety`, forward-only) lives here; the sensor-shaped part
        is `drivers.hazard.classify_forward_hazard`, which the web UI calls with the same thresholds
        so its badge cannot drift from this gate. Do not reimplement the classification here.
        """
        if not bool(command.params.get("safety", False)):
            return None
        if not self._command_requests_forward_motion(command):
            return None

        # FAIL CLOSED. Until 2026-08-01 a missing sample returned None -- i.e. "no proximity data"
        # read as "no hazard" and forward motion ran completely ungated. A stale sample was worse:
        # there was no age check at all, so a cached FLOOR reading (~22cm, clear) kept authorising
        # forward motion while the robot closed on a wall. For a gate that is meant to be
        # unoverridable, no data must mean stop, not go.
        # Only enforced when proximity is actually expected: a rig with the sensors disabled would
        # otherwise be unable to drive forward at all.
        #
        # Age comes from `prox` itself (`_age_from_prox_sample`), NOT a fresh independent read --
        # see that method's docstring for the false-trip this fixed (2026-08-06).
        if self._proximity_expected():
            age = self._age_from_prox_sample(prox)
            if prox is None or age is None or float(age) > float(PROXIMITY_MAX_AGE_SEC):
                detail = {
                    "reason": "proximity_stale",
                    "side": "both",
                    "distance_cm": -1.0,
                    "threshold_cm": float(PROXIMITY_MAX_AGE_SEC),
                    "age_sec": float(age) if age is not None else -1.0,
                }
                # prox is None here means even the top-level combined snapshot read (and its
                # per-field fallback) came back empty -- rarer now that the age check no longer
                # does its own separate read, but still worth knowing why if it recurs.
                hub = self._sensor_hub
                if prox is None and hub is not None:
                    try:
                        detail["diag"] = hub.proximity_diagnose_missing()
                    except Exception:
                        pass
                return detail
        if prox is None:
            return None

        hazard = classify_forward_hazard(
            prox,
            edge_distance_cm=float(PROXIMITY_EDGE_DISTANCE_CM),
            stop_distance_cm=float(SCAN_STOP_DISTANCE_IN) * 2.54,
        )
        # The classifier reports a cliff or a sensor fault ahead of an obstacle, so dropping an obstacle
        # here never hides one of those.
        if hazard is not None and str(hazard["reason"]).startswith(HAZARD_OBSTACLE):
            if not self._obstacle_stop_armed(command):
                return None
        return hazard

    def _floor_fault(self, prox: Optional[dict[str, Any]], now: float) -> Optional[str]:
        """Why the floor pair cannot be trusted this tick, or None. Sets `_floor_filtered_prox`.

        Staleness uses the same PROXIMITY_MAX_AGE_SEC as the forward gate; per-side read errors and
        missing sides go through the glitch filter first (FLOOR_SENSOR_GLITCH_SEC). A rig without
        floor sensors never faults.
        """
        filtered, side_fault = self._floor_filter.filter(prox, now)
        self._floor_filtered_prox = filtered
        if not self._proximity_expected():
            return None
        age = self._age_from_prox_sample(prox)
        if prox is None or age is None:
            return "no data"
        if float(age) > float(PROXIMITY_MAX_AGE_SEC):
            return f"stale ({float(age):.2f} s)"
        return side_fault

    def _service_floor_hold(self, active: MotionCommand, fault: Optional[str], now: float) -> bool:
        """Pause the active move while a floor sensor is down; True while it is held.

        Every motion kind pauses, spins and reverse included: with a floor sensor down nothing about
        the floor is known. The move is not ended -- its handler resumes where it was once the sensor
        reads again (a distance move keeps its encoder baseline, so it drives only what is left) --
        unless the fault outlasts FLOOR_SENSOR_RECOVER_SEC, which ends it as stopped_for_safety
        `floor_sensor_error` (the floor-sensor watchdog ends the behavior at the same point).
        """
        if fault is None:
            if self._floor_hold_since is not None:
                logger.info(
                    "floor sensors back after %.2f s: resuming %s", now - self._floor_hold_since, active.kind
                )
                self._floor_hold_since = None
                self._resume_after_floor_hold(now)
            return False
        if self._floor_hold_since is None:
            self._floor_hold_since = now
            self._floor_hold_detail = fault
            self._force_stop_motors(brake=True, safety=True)
            logger.warning("floor sensor error (%s): pausing %s", fault, active.kind)
            self._emit_event("floor-hold", "floor_sensor_error", active, detail={"detail": fault})
            return True
        held = now - self._floor_hold_since
        if held >= float(FLOOR_SENSOR_RECOVER_SEC):
            self._floor_hold_since = None
            self._force_stop_motors(brake=True, safety=True)
            self._complete_active(
                False,
                "stopped_for_safety",
                reason="floor_sensor_error",
                detail={"detail": fault, "held_sec": held},
                emit_kind="safety-stop",
            )
        return True

    def _resume_after_floor_hold(self, now: float) -> None:
        """Restart the held move's clocks so the pause does not count as a stall or toward its
        timeout, and its accel ramp starts again from rest (the motors were braked)."""
        self._active_started_ts = now
        self._active_last_progress_ts = now
        self._active_stall_last_tick_ts = now
        if self._velocity_ramp_started_ts is not None:
            self._velocity_ramp_started_ts = now
        self._active_stall_model.reset()
        self._spin_ramp_assist.reset()
        self._spin_rate_prev = None
        self._spin_rate_dps = 0.0

    def _command_requests_forward_motion(self, command: MotionCommand) -> bool:
        if command.kind in ("drive_distance", "arc_distance"):
            return float(command.params.get("inches", 0.0)) > 1e-6
        if command.kind == "drive_velocity":
            left = float(command.params.get("left", 0.0))
            right = float(command.params.get("right", 0.0))
            return ((left + right) / 2.0) > 1e-6
        if command.kind == "arc":
            return float(command.params.get("speed", 0.0)) > 1e-6
        return False

    def _velocity_ramp_scale(self, command: MotionCommand) -> float:
        """Trapezoidal accel factor for an open-ended velocity command, in [0, 1].

        Time-based, because a hold-to-move command has no target distance for the MOTION_RAMP_*
        profile to work against. Both tracks are scaled by the SAME factor, so a turn ratio -- and a
        spin's opposite signs -- survives the ramp untouched.

        Keyed off `_velocity_ramp_started_ts`, NOT `_active_started_ts`. The latter is deliberately
        reset by every keepalive to renew the TTL lease, so a ramp keyed to it would restart every
        150ms and never climb. Same trap as the jog max-hold latch: a still-held button must not
        look like a fresh press.

        ACCEL ONLY -- see VELOCITY_RAMP_* in config.py. Every way one of these commands ends is a
        stop that must be immediate.
        """
        if not VELOCITY_RAMP_ENABLE:
            return 1.0
        left = float(command.params.get("left", 0.0))
        right = float(command.params.get("right", 0.0))
        requested = max(abs(left), abs(right))
        # Opposite track signs == in-place spin. It needs a higher floor (a spin stalls below ~0.6)
        # and a shorter ramp; straight drive starts lower and ramps longer, which is what removes
        # the jerk on a forward/backward launch. See VELOCITY_RAMP_* in config.py.
        is_spin = (left * right) < 0.0
        floor = float(VELOCITY_RAMP_SPIN_MIN_SPEED if is_spin else VELOCITY_RAMP_DRIVE_MIN_SPEED)
        if requested <= floor or requested <= 0.0:
            return 1.0
        ramp_sec = float(VELOCITY_RAMP_SPIN_UP_SEC if is_spin else VELOCITY_RAMP_DRIVE_UP_SEC)
        if ramp_sec <= 0.0:
            return 1.0
        started = self._velocity_ramp_started_ts
        if started is None:
            return 1.0
        frac = min(1.0, max(0.0, (monotonic() - started) / ramp_sec))
        return (floor + frac * (requested - floor)) / requested

    def _handle_drive_velocity(self, command: MotionCommand, enc: Optional[dict[str, Any]]):
        scale = self._velocity_ramp_scale(command)
        self._apply_corrected_drive(
            float(command.params["left"]) * scale, float(command.params["right"]) * scale, enc
        )

    def _handle_arc(self, command: MotionCommand, enc: Optional[dict[str, Any]]):
        turn_radius = float(command.params["turn_radius"])
        speed = _clamp_motion_speed(float(command.params.get("speed", MAX_SPEED)))
        if turn_radius == 0.0:
            self._force_stop_motors()
            self._complete_active(True, "stopped", reason="zero-radius", emit_kind="stopped")
            return
        if turn_radius > 0:
            if abs(turn_radius) < 1.0:
                left_speed, right_speed = speed, -speed
            else:
                ratio = max(0.0, min(1.0, (abs(turn_radius) - 1.0) / abs(turn_radius)))
                left_speed, right_speed = speed, speed * ratio
        else:
            if abs(turn_radius) < 1.0:
                left_speed, right_speed = -speed, speed
            else:
                ratio = max(0.0, min(1.0, (abs(turn_radius) - 1.0) / abs(turn_radius)))
                left_speed, right_speed = speed * ratio, speed
        self._apply_corrected_drive(left_speed, right_speed, enc)

    def _handle_drive_distance(self, command: MotionCommand, enc: Optional[dict[str, Any]]):
        inches = float(command.params["inches"])
        speed = _clamp_motion_speed(
            float(command.params.get("speed", MAX_SPEED)),
            float(command.params.get("min_speed", MOTION_MIN_SPEED)),
        )
        if abs(inches) < 1e-6:
            self._force_stop_motors()
            self._complete_active(
                True, "complete", reason="zero-distance", detail={"measured_inches": 0.0}, emit_kind="completed"
            )
            return
        if enc is None:
            self._force_stop_motors()
            self._complete_active(False, "fault", reason="encoder-unavailable", emit_kind="fault")
            return
        self._maybe_capture_baseline(enc)
        rel = self._relative_encoder_sample(enc)
        elapsed_sec = monotonic() - self._active_started_ts
        encoder_fault = detect_straight_drive_fault(
            rel,
            moving_min_in=ENCODER_FAULT_MOVING_MIN_IN,
            stuck_max_in=ENCODER_FAULT_STUCK_MAX_IN,
            arm_sec=ENCODER_FAULT_ARM_SEC,
            elapsed_sec=elapsed_sec,
        )
        if encoder_fault is not None:
            self._force_stop_motors()
            logger.error(
                "navigation drive encoder error failed_side=%s moving_side=%s left_ticks=%s "
                "right_ticks=%s left_inches=%.3f right_inches=%.3f commanded_inches=%.3f",
                encoder_fault["failed_side"],
                encoder_fault["moving_side"],
                rel["left_ticks"],
                rel["right_ticks"],
                float(rel["left_inches"]),
                float(rel["right_inches"]),
                inches,
            )
            try:
                speak("Encoder error")
            except Exception:
                pass
            self._complete_active(False, "fault", reason="encoder-fault", detail=rel, emit_kind="fault")
            return
        moved_inches = abs(float(rel["avg_abs_inches"]))
        # Encoder-desync guard: a straight drive turns both wheels ~equally, so if the two
        # progress readings diverge grossly one channel is corrupt (e.g. a wrapped/glitched
        # encoder read). Fault before the target check so a bad sample can't complete the drive
        # early on an inflated average -- the same class of bug SPIN_ENCODER_DESYNC_MAX_IN was
        # built for on 2026-07-22, just never ported here until a `robo test --move-box` leg
        # short-braked at ~4in of a commanded 24in with no fault logged. (2026-08-05)
        left_progress_inches = abs(float(rel["left_inches"]))
        right_progress_inches = abs(float(rel["right_inches"]))
        if abs(left_progress_inches - right_progress_inches) > float(DRIVE_ENCODER_DESYNC_MAX_IN):
            self._force_stop_motors()  # coast; motion is suspect, don't brake on a bad reading
            logger.error(
                "navigation drive encoder-desync left_progress_in=%.3f right_progress_in=%.3f "
                "diff_in=%.3f max_in=%.3f left_ticks=%s right_ticks=%s commanded_inches=%.3f",
                left_progress_inches,
                right_progress_inches,
                abs(left_progress_inches - right_progress_inches),
                float(DRIVE_ENCODER_DESYNC_MAX_IN),
                rel["left_ticks"],
                rel["right_ticks"],
                inches,
            )
            detail = dict(rel)
            detail["left_progress_inches"] = left_progress_inches
            detail["right_progress_inches"] = right_progress_inches
            detail["moved_inches"] = moved_inches
            self._complete_active(False, "fault", reason="encoder-desync", detail=detail, emit_kind="fault")
            return
        stop_margin_in = max(0.0, float(PRIMITIVE_DRIVE_STOP_MARGIN_IN) * max(min(speed, 1.0), 0.1))
        effective_target_inches = max(0.0, abs(inches) - stop_margin_in)
        now_ts = monotonic()
        if STALL_DEMAND_RELATIVE_ENABLE:
            stall_detail = self._demand_relative_stall(now_ts, moved_inches)
            if stall_detail is not None:
                self._force_stop_motors()
                logger.error(
                    "navigation drive stall(demand-relative) left_ticks=%s right_ticks=%s "
                    "measured_inches=%.3f expected_inches=%.3f ratio=%.3f commanded_inches=%.3f",
                    rel["left_ticks"],
                    rel["right_ticks"],
                    moved_inches,
                    stall_detail["expected_in"],
                    stall_detail["ratio"],
                    inches,
                )
                detail = dict(rel)
                detail["measured_inches"] = moved_inches
                detail.update(stall_detail)
                self._complete_active(False, "fault", reason="stall", detail=detail, emit_kind="fault")
                return
        else:
            progress_since_last = moved_inches - float(self._active_last_progress_inches)
            if progress_since_last >= float(PRIMITIVE_DRIVE_STALL_MIN_PROGRESS_IN):
                self._active_last_progress_inches = moved_inches
                self._active_last_progress_ts = now_ts
            elif (now_ts - self._active_last_progress_ts) >= float(PRIMITIVE_DRIVE_STALL_WINDOW_SEC):
                self._force_stop_motors()
                logger.error(
                    "navigation drive stall left_ticks=%s right_ticks=%s measured_inches=%.3f "
                    "commanded_inches=%.3f progress_since_last=%.3f stall_window_sec=%.3f",
                    rel["left_ticks"],
                    rel["right_ticks"],
                    rel["avg_inches"],
                    inches,
                    progress_since_last,
                    float(PRIMITIVE_DRIVE_STALL_WINDOW_SEC),
                )
                detail = dict(rel)
                detail["measured_inches"] = float(rel["avg_inches"])
                self._complete_active(False, "fault", reason="stall", detail=detail, emit_kind="fault")
                return
        est_ips = max(float(PRIMITIVE_DRIVE_EST_FULL_SPEED_IN_PER_SEC) * speed, 0.1)
        timeout_sec = min(
            float(PRIMITIVE_DRIVE_TIMEOUT_MAX_SEC),
            max(
                float(PRIMITIVE_DRIVE_TIMEOUT_MIN_SEC),
                (abs(inches) / est_ips) + float(PRIMITIVE_DRIVE_TIMEOUT_BUFFER_SEC),
            ),
        )
        if elapsed_sec >= timeout_sec:
            self._force_stop_motors()
            detail = dict(rel)
            detail["elapsed_sec"] = elapsed_sec
            detail["timeout_sec"] = timeout_sec
            self._complete_active(False, "fault", reason="timeout", detail=detail, emit_kind="fault")
            return
        if moved_inches >= effective_target_inches:
            # Commanded stop (2026-07-22; ramped 2026-09-17 when JERK_LIMITER_ENABLE is on -- see
            # _begin_commanded_stop). brake=True: the short-brake/ramp arrests the drive coast so
            # it lands on target.
            self._begin_commanded_stop(brake=True)
            # Completion instrumentation (2026-08-05), mirroring SPINCONSIST: drive previously
            # logged nothing on a normal finish, which is exactly what made the ~4in-of-24in
            # short-brake silent until dug out of scattered telemetry after the fact.
            logger.info(
                "DRIVECONSIST inches=%+.2f commanded_in=%.4f moved_in=%.4f "
                "left_in=%.4f right_in=%.4f imbalance_in=%+.4f "
                "left_ticks=%s right_ticks=%s elapsed_s=%.3f",
                inches,
                abs(inches),
                moved_inches,
                left_progress_inches,
                right_progress_inches,
                left_progress_inches - right_progress_inches,
                rel["left_ticks"],
                rel["right_ticks"],
                elapsed_sec,
            )
            detail = dict(rel)
            detail["measured_inches"] = float(rel["avg_inches"])
            detail["effective_target_inches"] = effective_target_inches
            detail["stop_margin_in"] = stop_margin_in
            self._complete_active(True, "complete", reason="target-reached", detail=detail, emit_kind="completed")
            return
        drive_mag = speed
        if MOTION_RAMP_ENABLE:
            drive_mag = _ramp_speed(
                moved_inches, abs(inches), speed, MOTION_RAMP_MIN_SPEED, MOTION_RAMP_UP_IN, MOTION_RAMP_DOWN_IN
            )
        requested = drive_mag if inches > 0 else -drive_mag
        self._apply_corrected_drive(requested, requested, enc)

    @staticmethod
    def _arc_track_speeds(magnitude: float, bias: float) -> tuple[float, float]:
        """Split an outer-track magnitude into (left, right) for a given inner-track fraction.

        bias >= 0 -> right is inner (curves right/CW when driving forward); bias < 0 -> left is
        inner. Returned speeds are unsigned; the caller applies the travel direction.

        copysign, not `bias >= 0`: the sign alone selects the inner side, and -0.0 >= 0.0 is True in
        Python, so a caller asking for a true pivot with a signed zero would silently get the wrong
        side. copysign reads the sign bit, so -0.0 correctly means "left is inner".
        """
        inner = magnitude * abs(bias)
        return (magnitude, inner) if copysign(1.0, bias) >= 0.0 else (inner, magnitude)

    def _handle_arc_distance(self, command: MotionCommand, enc: Optional[dict[str, Any]]):
        """Encoder-terminated arc, terminating on the OUTER track's travel.

        Modelled on _handle_drive_distance, with two deliberate differences: it terminates on the
        outer track rather than the two-track average (the average is meaningless when the tracks
        run at different speeds), and it does NOT run detect_straight_drive_fault, which asserts
        both tracks move together -- false by construction here. (2026-07-30)
        """
        inches = float(command.params["inches"])
        bias = max(-1.0, min(1.0, float(command.params.get("turn_bias", 0.0))))
        speed = _clamp_motion_speed(
            float(command.params.get("speed", MAX_SPEED)),
            float(command.params.get("min_speed", MOTION_MIN_SPEED)),
        )
        if abs(inches) < 1e-6:
            self._force_stop_motors()
            self._complete_active(
                True, "complete", reason="zero-distance", detail={"measured_inches": 0.0}, emit_kind="completed"
            )
            return
        if enc is None:
            self._force_stop_motors()
            self._complete_active(False, "fault", reason="encoder-unavailable", emit_kind="fault")
            return
        self._maybe_capture_baseline(enc)
        rel = self._relative_encoder_sample(enc)
        outer_side = "left" if bias >= 0.0 else "right"
        outer_inches = abs(float(rel[f"{outer_side}_inches"]))
        elapsed_sec = monotonic() - self._active_started_ts

        stop_margin_in = max(0.0, float(PRIMITIVE_DRIVE_STOP_MARGIN_IN) * max(min(speed, 1.0), 0.1))
        effective_target_inches = max(0.0, abs(inches) - stop_margin_in)

        now_ts = monotonic()
        # Launch phase, same rationale as _handle_spin: an arc is the escape manoeuvre, so it starts
        # from a robot that is by definition jammed against something. Creep the current up until the
        # outer track breaks free rather than faulting on the normal stall window.
        in_launch = bool(MOTION_LAUNCH_ENABLE) and outer_inches < float(MOTION_LAUNCH_BREAKFREE_IN)
        stall_window = float(MOTION_LAUNCH_TIMEOUT_SEC) if in_launch else float(PRIMITIVE_DRIVE_STALL_WINDOW_SEC)
        if STALL_DEMAND_RELATIVE_ENABLE:
            stall_detail = self._demand_relative_stall(now_ts, outer_inches)
            if stall_detail is not None:
                self._force_stop_motors()  # coast, not brake: the track is already held
                logger.error(
                    "navigation arc stall(demand-relative) outer=%s left_in=%.3f right_in=%.3f "
                    "outer_in=%.3f target_in=%.3f bias=%.2f expected_in=%.3f ratio=%.3f launching=%s",
                    outer_side,
                    float(rel["left_inches"]),
                    float(rel["right_inches"]),
                    outer_inches,
                    abs(inches),
                    bias,
                    stall_detail["expected_in"],
                    stall_detail["ratio"],
                    in_launch,
                )
                detail = dict(rel)
                detail["outer_inches"] = outer_inches
                detail["measured_inches"] = float(rel["avg_inches"])
                detail.update(stall_detail)
                self._complete_active(False, "fault", reason="stall", detail=detail, emit_kind="fault")
                return
        else:
            progress_since_last = outer_inches - float(self._active_last_progress_inches)
            if progress_since_last >= float(PRIMITIVE_DRIVE_STALL_MIN_PROGRESS_IN):
                self._active_last_progress_inches = outer_inches
                self._active_last_progress_ts = now_ts
            elif (now_ts - self._active_last_progress_ts) >= stall_window:
                self._force_stop_motors()  # coast, not brake: the track is already held
                logger.error(
                    "navigation arc stall outer=%s left_in=%.3f right_in=%.3f outer_in=%.3f "
                    "target_in=%.3f bias=%.2f progress_since_last=%.3f stall_window_sec=%.3f launching=%s",
                    outer_side,
                    float(rel["left_inches"]),
                    float(rel["right_inches"]),
                    outer_inches,
                    abs(inches),
                    bias,
                    progress_since_last,
                    stall_window,
                    in_launch,
                )
                detail = dict(rel)
                detail["outer_inches"] = outer_inches
                detail["measured_inches"] = float(rel["avg_inches"])
                self._complete_active(False, "fault", reason="stall", detail=detail, emit_kind="fault")
                return

        est_ips = max(float(PRIMITIVE_DRIVE_EST_FULL_SPEED_IN_PER_SEC) * speed, 0.1)
        timeout_sec = min(
            float(PRIMITIVE_DRIVE_TIMEOUT_MAX_SEC),
            max(
                float(PRIMITIVE_DRIVE_TIMEOUT_MIN_SEC),
                (abs(inches) / est_ips) + float(PRIMITIVE_DRIVE_TIMEOUT_BUFFER_SEC),
            ),
        )
        if elapsed_sec >= timeout_sec:
            self._force_stop_motors()
            detail = dict(rel)
            detail["outer_inches"] = outer_inches
            detail["elapsed_sec"] = elapsed_sec
            detail["timeout_sec"] = timeout_sec
            self._complete_active(False, "fault", reason="timeout", detail=detail, emit_kind="fault")
            return

        if outer_inches >= effective_target_inches:
            # Commanded stop; ramped when JERK_LIMITER_ENABLE is on -- see _begin_commanded_stop.
            self._begin_commanded_stop(brake=True)
            # One greppable line per arc, so the escape's arc calibration (degrees of chassis
            # rotation per inch of arc, per bias) can be measured against /imu. Tag: ARCCONSIST.
            logger.info(
                "ARCCONSIST inches=%+.2f bias=%+.2f outer=%s target_in=%.3f outer_in=%.3f "
                "left_in=%+.3f right_in=%+.3f diff_in=%+.3f inner_ratio=%.3f elapsed_s=%.3f",
                inches,
                bias,
                outer_side,
                effective_target_inches,
                outer_inches,
                float(rel["left_inches"]),
                float(rel["right_inches"]),
                float(rel["left_inches"]) - float(rel["right_inches"]),
                min(abs(float(rel["left_inches"])), abs(float(rel["right_inches"]))) / max(outer_inches, 1e-6),
                elapsed_sec,
            )
            detail = dict(rel)
            detail["outer_inches"] = outer_inches
            detail["measured_inches"] = float(rel["avg_inches"])
            detail["turn_bias"] = bias
            detail["effective_target_inches"] = effective_target_inches
            self._complete_active(True, "complete", reason="target-reached", detail=detail, emit_kind="completed")
            return

        if in_launch:
            ramp_sec = max(1e-3, float(MOTION_LAUNCH_RAMP_SEC))
            frac = min(1.0, (now_ts - self._active_started_ts) / ramp_sec)
            drive_mag = min(1.0, float(MOTION_RAMP_MIN_SPEED) + frac * (1.0 - float(MOTION_RAMP_MIN_SPEED)))
        else:
            drive_mag = speed
            if MOTION_RAMP_ENABLE:
                drive_mag = _ramp_speed(
                    outer_inches, abs(inches), speed, MOTION_RAMP_MIN_SPEED, MOTION_RAMP_UP_IN, MOTION_RAMP_DOWN_IN
                )
        left_speed, right_speed = self._arc_track_speeds(drive_mag, bias)
        if ARC_INNER_TRIM_ENABLE and not in_launch:
            inner_side = "right" if outer_side == "left" else "left"
            inner_inches = abs(float(rel[f"{inner_side}_inches"]))
            trim = float(ARC_INNER_TRIM_KP_PER_IN) * (inner_inches - abs(bias) * outer_inches)
            if inner_side == "right":
                right_speed = min(max(right_speed - trim, 0.0), drive_mag)
            else:
                left_speed = min(max(left_speed - trim, 0.0), drive_mag)
        if inches < 0:
            left_speed, right_speed = -left_speed, -right_speed
        # Raw apply: the dynamic speed controller regulates toward a single forward target and would
        # fight the intentional left/right asymmetry that makes this an arc.
        self._apply_drive(left_speed, right_speed)

    def _handle_spin(self, command: MotionCommand, enc: Optional[dict[str, Any]]):
        deg = float(command.params["deg"])
        # Honor the commanded spin speed (e.g. `robo spin 360 0.6`), falling back to SPIN_PWM
        # when none was given. submit_spin defaults params["speed"] to MAX_SPEED (==SPIN_PWM==1.0),
        # so a plain `robo spin 360` is unchanged. _clamp_motion_speed bounds it to [MOTION_MIN_SPEED,
        # MAX_SPEED]. Previously this hardcoded SPIN_PWM and ignored the caller entirely. (2026-07-22)
        speed = _clamp_motion_speed(
            float(command.params.get("speed", SPIN_PWM)),
            float(command.params.get("min_speed", MOTION_MIN_SPEED)),
        )
        if abs(deg) < 1e-6:
            self._force_stop_motors()
            self._complete_active(
                True, "complete", reason="zero-spin", detail={"moved_inches": 0.0}, emit_kind="completed"
            )
            return
        if enc is None:
            self._force_stop_motors()
            self._complete_active(False, "fault", reason="encoder-unavailable", emit_kind="fault")
            return
        self._maybe_capture_baseline(enc)
        rel = self._relative_encoder_sample(enc)
        # Stop SPIN_COAST_COMP_DEG early so the ~fixed per-spin coast/cut-overshoot carries it
        # onto target across all angles (a fixed additive correction, not a K change). (2026-07-22)
        # Per-direction inches-per-degree: positive deg = CW, negative = CCW (see robo help + the
        # motor-sign branch below). Corrects the directional over-spin measured 2026-07-24. (2026-07-24)
        inches_per_deg = float(SPIN_ENCODER_INCHES_PER_DEG_CW if deg >= 0 else SPIN_ENCODER_INCHES_PER_DEG_CCW)
        target_inches = max(0.0, abs(deg) - float(SPIN_COAST_COMP_DEG)) * inches_per_deg
        target_deg = max(0.0, abs(deg) - float(SPIN_COAST_COMP_DEG))
        left_progress_inches = abs(float(rel["left_inches"]))
        right_progress_inches = abs(float(rel["right_inches"]))
        # avg of both wheels = true chassis rotation -- ONLY IF both wheels contribute equally
        # (2026-06-13). Still used below for stall/launch/timeout and the desync fault, which are
        # legitimately encoder questions ("are the wheels moving/agreeing at all"), but no longer
        # trusted alone to decide "have we actually turned far enough" -- see gyro_moved_deg.
        moved_inches = (left_progress_inches + right_progress_inches) / 2.0
        # Gyro-based completion (2026-09-16, operator directive): the average-of-both-wheels
        # assumption above breaks exactly when it matters most -- a real left/right imbalance
        # (hardware finding the same day: 1.13in divergence on one spin, vs ~0.1-0.2in on clean
        # ones) can still average out to the calibrated target inches while the ACTUAL rotation
        # achieved is wrong, because the average silently assumes symmetric contra-rotation that
        # didn't happen. A gyro measures chassis rotation directly and can't be fooled by which
        # wheel contributed how much. `_motion_estimator.consume_motion_delta` already prefers
        # IMU heading and falls back to its own encoder-derived heading estimate on its own if
        # IMU data is stale -- no separate fallback needed here. heading_delta_deg there is
        # CCW-positive (matches mapper.pose.theta_deg); `deg` here is CW-positive (see this
        # function's own directional comment above) -- negate to compare in the same convention.
        gyro_moved_deg = None
        gyro_heading_source = None
        if self._motion_estimator is not None:
            gyro_delta = self._motion_estimator.consume_motion_delta(consumer="nav-spin")
            self._active_gyro_cw_deg += -float(gyro_delta["heading_delta_deg"])
            gyro_moved_deg = abs(self._active_gyro_cw_deg)
            rate_ts = monotonic()
            if self._spin_rate_prev is not None and rate_ts - self._spin_rate_prev[0] > 0.005:
                inst_dps = (gyro_moved_deg - self._spin_rate_prev[1]) / (rate_ts - self._spin_rate_prev[0])
                self._spin_rate_dps = 0.5 * self._spin_rate_dps + 0.5 * max(0.0, inst_dps)
            if self._spin_rate_prev is None or rate_ts - self._spin_rate_prev[0] > 0.005:
                self._spin_rate_prev = (rate_ts, gyro_moved_deg)
            gyro_heading_source = gyro_delta["heading_source"]
        # Encoder-desync guard: an in-place spin turns both wheels ~equally, so if the two
        # progress readings diverge grossly one channel is corrupt (e.g. a wrapped/glitched
        # encoder read). Fault before the target check so a bad sample can't complete the
        # spin early on an inflated average (see 2026-07-22 wraparound bug). (2026-07-22)
        if abs(left_progress_inches - right_progress_inches) > float(SPIN_ENCODER_DESYNC_MAX_IN):
            self._force_stop_motors()  # coast; motion is suspect, don't brake on a bad reading
            logger.error(
                "navigation spin encoder-desync left_progress_in=%.3f right_progress_in=%.3f "
                "diff_in=%.3f max_in=%.3f left_ticks=%s right_ticks=%s",
                left_progress_inches,
                right_progress_inches,
                abs(left_progress_inches - right_progress_inches),
                float(SPIN_ENCODER_DESYNC_MAX_IN),
                rel["left_ticks"],
                rel["right_ticks"],
            )
            detail = dict(rel)
            detail["left_progress_inches"] = left_progress_inches
            detail["right_progress_inches"] = right_progress_inches
            detail["moved_inches"] = moved_inches
            detail["target_inches"] = target_inches
            self._complete_active(False, "fault", reason="encoder-desync", detail=detail, emit_kind="fault")
            return
        elapsed_sec = monotonic() - self._active_started_ts
        est_ips = max(float(SPIN_ENCODER_EST_FULL_SPEED_IPS) * speed, 0.1)
        timeout_sec = min(
            float(SPIN_ENCODER_TIMEOUT_MAX_SEC),
            max(
                float(SPIN_ENCODER_TIMEOUT_MIN_SEC), (target_inches / est_ips) + float(SPIN_ENCODER_TIMEOUT_BUFFER_SEC)
            ),
        )
        # Gyro-authoritative when available (see gyro_moved_deg's own comment above); falls back
        # to the encoder-average check only when no motion estimator is wired (e.g. some test
        # contexts) -- same shape as every other IMU-preferred/encoder-fallback path in this repo.
        # Stop early by the turn the tracks will still make after the cut (gyro + brake latency x current rate),
        # so a fast 90 and a slow 3 both land on target instead of sharing one fixed comp.
        lead_deg = self._spin_rate_dps * float(SPIN_STOP_LEAD_SEC)
        spin_complete = (
            gyro_moved_deg + lead_deg >= target_deg if gyro_moved_deg is not None else moved_inches >= target_inches
        )
        if spin_complete:
            # Commanded stop (2026-07-22; ramped 2026-09-17 when JERK_LIMITER_ENABLE is on --
            # see _begin_commanded_stop). This only smooths the FINAL stop after the target angle
            # is already reached -- the mid-spin trapezoid (motion_ramp.trapezoid_speed +
            # SpinRampAssist) is completely untouched, so this does not reopen the carpet/encoder-
            # desync regressions Documentation/BALANCE_PLAN.md section 3 warned about for disturbing THAT profile.
            # Hard brake, not the jerk-limited ramp-down: the ramp keeps the tracks powered ~0.3 s past the
            # cut, which coasted spins ~20 deg past target (2026-10-08); a spin has no pitch to protect.
            self._force_stop_motors(brake=True)
            # Encoder-consistency instrumentation (2026-07-24, gyro fields added 2026-09-16): one
            # greppable line per spin so a repeated-spin batch can quantify left/right balance,
            # overshoot-past-target, and duration, PLUS how the encoder-average estimate compared
            # to the gyro-measured (now authoritative) actual rotation. Cheap; safe to leave in.
            # Tag: SPINCONSIST.
            logger.info(
                "SPINCONSIST deg=%.1f dir=%s target_in=%.4f moved_in=%.4f "
                "overshoot_in=%.4f left_in=%.4f right_in=%.4f imbalance_in=%+.4f "
                "left_ticks=%s right_ticks=%s elapsed_s=%.3f "
                "assist_peak=%.2f assist_s=%.2f assist_ips=%s "
                "gyro_deg=%s gyro_source=%s enc_implied_deg=%.1f",
                deg,
                "CW" if deg >= 0 else "CCW",
                target_inches,
                moved_inches,
                moved_inches - target_inches,
                left_progress_inches,
                right_progress_inches,
                left_progress_inches - right_progress_inches,
                rel["left_ticks"],
                rel["right_ticks"],
                elapsed_sec,
                # assist_peak=0.00 means the surface never needed help and this spin ran the
                # pure open-loop profile -- the expected reading on hardwood. (2026-08-03)
                self._spin_ramp_assist.peak_boost,
                self._spin_ramp_assist.assist_sec,
                "n/a" if self._spin_ramp_assist.measured_ips is None else
                "{:.2f}".format(self._spin_ramp_assist.measured_ips),
                "n/a" if gyro_moved_deg is None else "{:.1f}".format(gyro_moved_deg),
                "n/a" if gyro_heading_source is None else gyro_heading_source,
                moved_inches / inches_per_deg if inches_per_deg > 1e-9 else 0.0,
            )
            detail = dict(rel)
            detail["left_progress_inches"] = left_progress_inches
            detail["right_progress_inches"] = right_progress_inches
            detail["moved_inches"] = moved_inches
            detail["target_inches"] = target_inches
            detail["gyro_moved_deg"] = gyro_moved_deg
            detail["gyro_heading_source"] = gyro_heading_source
            detail["target_deg"] = target_deg
            self._complete_active(True, "complete", reason="target-reached", detail=detail, emit_kind="completed")
            return
        if elapsed_sec >= timeout_sec:
            self._force_stop_motors()
            detail = dict(rel)
            detail["left_progress_inches"] = left_progress_inches
            detail["right_progress_inches"] = right_progress_inches
            detail["moved_inches"] = moved_inches
            detail["target_inches"] = target_inches
            detail["timeout_sec"] = timeout_sec
            self._complete_active(False, "fault", reason="timeout", detail=detail, emit_kind="fault")
            return
        now_ts = monotonic()
        # Launch phase: on a high-friction surface (a rug) the low ramp soft-start can't break
        # static friction and the spin stalls out. Until the wheels break free (avg travel <
        # MOTION_LAUNCH_BREAKFREE_IN), creep the applied current up over time (below) and give
        # the stall guard an EXTENDED window so it doesn't fault before the current is high
        # enough to move it. Wood breaks free at the floor almost instantly, so in_launch is
        # true for only a blink there and both the current and the window revert to normal.
        in_launch = bool(MOTION_LAUNCH_ENABLE) and moved_inches < float(MOTION_LAUNCH_BREAKFREE_IN)
        stall_window = float(MOTION_LAUNCH_TIMEOUT_SEC) if in_launch else float(SPIN_STALL_WINDOW_SEC)
        if STALL_DEMAND_RELATIVE_ENABLE:
            stall_detail = self._demand_relative_stall(now_ts, moved_inches)
            if stall_detail is not None:
                # coast, not brake: the motor is already stalled, don't short-brake into a held rotor
                self._force_stop_motors()
                logger.error(
                    "navigation spin stall(demand-relative) left_ticks=%s right_ticks=%s "
                    "measured_inches=%.3f target_inches=%.3f expected_inches=%.3f ratio=%.3f "
                    "launching=%s assist_boost=%.2f assist_s=%.2f assist_ips=%s",
                    rel["left_ticks"],
                    rel["right_ticks"],
                    moved_inches,
                    target_inches,
                    stall_detail["expected_in"],
                    stall_detail["ratio"],
                    in_launch,
                    self._spin_ramp_assist.boost,
                    self._spin_ramp_assist.assist_sec,
                    "n/a" if self._spin_ramp_assist.measured_ips is None else
                    "{:.2f}".format(self._spin_ramp_assist.measured_ips),
                )
                detail = dict(rel)
                detail["moved_inches"] = moved_inches
                detail["target_inches"] = target_inches
                detail.update(stall_detail)
                self._complete_active(False, "fault", reason="stall", detail=detail, emit_kind="fault")
                return
        else:
            progress_since_last = moved_inches - float(self._active_last_progress_inches)
            if progress_since_last >= float(SPIN_STALL_MIN_PROGRESS_IN):
                self._active_last_progress_inches = moved_inches
                self._active_last_progress_ts = now_ts
            elif (now_ts - self._active_last_progress_ts) >= stall_window:
                # coast, not brake: the motor is already stalled, don't short-brake into a held rotor
                self._force_stop_motors()
                logger.error(
                    "navigation spin stall left_ticks=%s right_ticks=%s measured_inches=%.3f "
                    "target_inches=%.3f progress_since_last=%.3f stall_window_sec=%.3f "
                    "launching=%s assist_boost=%.2f assist_s=%.2f assist_ips=%s",
                    rel["left_ticks"],
                    rel["right_ticks"],
                    moved_inches,
                    target_inches,
                    progress_since_last,
                    stall_window,
                    in_launch,
                    # A stall with assist_boost already at SPIN_RAMP_ASSIST_MAX_BOOST means the
                    # assist did all it could and this is a real stall, not an under-powered ramp.
                    self._spin_ramp_assist.boost,
                    self._spin_ramp_assist.assist_sec,
                    "n/a" if self._spin_ramp_assist.measured_ips is None else
                    "{:.2f}".format(self._spin_ramp_assist.measured_ips),
                )
                detail = dict(rel)
                detail["moved_inches"] = moved_inches
                detail["target_inches"] = target_inches
                self._complete_active(False, "fault", reason="stall", detail=detail, emit_kind="fault")
                return
        if in_launch:
            # Creep the current up from the ramp floor toward full PWM over MOTION_LAUNCH_RAMP_SEC
            # until it breaks free. Full PWM is reached at RAMP_SEC and held only until the launch
            # stall window (TIMEOUT_SEC) faults+coasts -- bounds the driver-stressing held stall.
            ramp_sec = max(1e-3, float(MOTION_LAUNCH_RAMP_SEC))
            frac = min(1.0, (now_ts - self._active_started_ts) / ramp_sec)
            spin_mag = min(1.0, float(MOTION_RAMP_MIN_SPEED) + frac * (1.0 - float(MOTION_RAMP_MIN_SPEED)))
        else:
            spin_mag = speed
            if MOTION_RAMP_ENABLE:
                spin_mag = _ramp_speed(
                    moved_inches, target_inches, speed, MOTION_RAMP_MIN_SPEED, SPIN_RAMP_UP_IN, SPIN_RAMP_DOWN_IN
                )
        # Closed-loop floor under the open-loop trapezoid. The profile above commands a DUTY;
        # 0.6 turns the tracks at ~3.6 in/s on hardwood and at ~0 on deep pile, so on carpet the
        # decel leg cuts duty on schedule while the chassis grinds to a halt (measured 2026-08-03:
        # a -360 spin reached 99.9% of target and could not finish the last 0.02 in). The assist
        # raises the floor only while measured encoder rate says the chassis is not tracking, is
        # capped at the COMMANDED speed, and is time-budgeted so the stall guard still wins.
        # It stays engaged=False during launch so it warms its rate estimate without fighting the
        # breakaway ramp, and is a no-op on hardwood, where the rate never drops that low.
        if SPIN_RAMP_ASSIST_ENABLE:
            spin_mag = self._spin_ramp_assist.update(
                now_ts,
                moved_inches,
                spin_mag,
                float(MOTION_RAMP_MIN_SPEED),
                speed,
                engaged=not in_launch,
            )
        if deg < 0:
            left_speed, right_speed = -spin_mag, spin_mag
        else:
            left_speed, right_speed = spin_mag, -spin_mag
        self._apply_corrected_drive(left_speed, right_speed, enc)

    def _run(self):
        while self._running:
            self._wake_event.clear()
            self._drain_command_queue()
            active = self._active_command
            snapshot = self._current_sensor_snapshot()
            if snapshot is not None:
                enc = snapshot.get("encoder")
                prox = snapshot.get("proximity")
                tof = snapshot.get("distance_array")
                imu = snapshot.get("imu")
            else:
                enc = self._current_encoder_sample()
                prox = self._current_proximity_sample()
                tof = None
                imu = self._current_imu_sample()
            if tof is None:
                tof = self._current_distance_array()
            # Every tick, so the glitch filter's last-good cache is current when a move starts. From
            # here on `prox` has short dropouts filled from the last good reading.
            floor_fault = self._floor_fault(prox, monotonic())
            prox = self._floor_filtered_prox
            # Every tick, like the floor filter, so a tilt already under way stops the next forward
            # command within one tick instead of restarting the dwell.
            self._update_tilt_gate(imu, monotonic())
            # Documentation/BALANCE_PLAN.md Phase 1/2: unconditional, every tick, regardless of whether a
            # command is active -- see _update_balance_estimate's docstring.
            self._update_balance_estimate(monotonic(), imu, enc)
            # A commanded-stop ramp runs independent of _active_command (the command that
            # triggered it has already completed its own promise -- see _begin_commanded_stop).
            # _drain_command_queue above already let a genuinely new command cancel it via
            # _activate_command, so reaching here with the flag still set means nothing new has
            # taken over and the ramp should keep decelerating.
            if self._stop_ramp_active:
                self._service_stop_ramp(monotonic(), prox, tof)
                self._wake_event.wait(self._loop_sleep_sec)
                continue
            if active is None:
                if self._speed_controller is not None:
                    self._speed_controller.reset()
                self._floor_hold_since = None
                self._wake_event.wait(self._loop_sleep_sec)
                continue
            # Deadman for jog-style velocity commands. Checked BEFORE the hazard test and before
            # re-applying drive, so an expired lease can never put another tick of power down. This
            # is the hard floor that survives a stalled main loop -- the jog controller's own
            # watchdog is policy on top of it, not a substitute. (2026-07-30)
            if active.kind == "drive_velocity":
                ttl_sec = active.params.get("ttl_sec")
                if ttl_sec is not None and (monotonic() - self._active_started_ts) > float(ttl_sec):
                    self._force_stop_motors()
                    self._complete_active(
                        True,
                        "stopped",
                        reason="velocity-ttl",
                        detail={"ttl_sec": float(ttl_sec)},
                        emit_kind="stopped",
                    )
                    self._wake_event.wait(self._loop_sleep_sec)
                    continue

            if active.kind in ("drive_velocity", "arc", "drive_distance", "arc_distance", "spin") and (
                self._service_floor_hold(active, floor_fault, monotonic())
            ):
                self._wake_event.wait(self._loop_sleep_sec)
                continue

            hazard = None
            if active.kind in ("drive_velocity", "arc", "drive_distance", "arc_distance"):
                hazard = self._detect_tilt_hazard(active)
                if hazard is None:
                    hazard = self._detect_proximity_hazard(active, prox)
                # Overhead guard runs under the same conditions as the proximity gate: opt-in
                # `safety` and forward motion only. That keeps escape (which passes safety=False on
                # purpose) free to nose into tight spots, and leaves the roam loop's own check
                # in place -- same detector and thresholds, so the two agree by construction.
                if (
                    hazard is None
                    and bool(active.params.get("safety", False))
                    and self._command_requests_forward_motion(active)
                    and self._obstacle_stop_armed(active)
                ):
                    hazard = self._detect_overhead_hazard(tof, active.params.get("overhead_stop_cm"))
            if hazard is not None:
                # BRAKE, do not coast. 2026-08-01: this path coasted, which is why a jog into a wall
                # kept moving after the gate had already fired. Detection was never the problem --
                # measured on hardware, the downward pair reads 10.3-11.4cm (under the ~12cm
                # threshold) with the wall still 3.9in / ~9.9cm off the chassis, which is real
                # standoff -- but a coasting tracked chassis at full PWM eats it before settling.
                # The TB6612 short-brake arrests the wheels near-instantly and was ALREADY used by
                # three other stop paths; the one stop where distance is a SAFETY property was the
                # only one not using it.
                self._force_stop_motors(brake=True, safety=True)
                detail = dict(hazard)
                if enc is not None:
                    detail["left_inches"] = float(enc.get("left_inches", 0.0))
                    detail["right_inches"] = float(enc.get("right_inches", 0.0))
                self._complete_active(
                    False, "stopped_for_safety", reason=str(hazard["reason"]), detail=detail, emit_kind="safety-stop"
                )
                if str(hazard["reason"]).startswith(TILT_STOP_REASON):
                    self._record_tilt_stop(detail)
                self._wake_event.wait(self._loop_sleep_sec)
                continue
            if active.kind == "drive_velocity":
                self._handle_drive_velocity(active, enc)
            elif active.kind == "arc":
                self._handle_arc(active, enc)
            elif active.kind == "drive_distance":
                self._handle_drive_distance(active, enc)
            elif active.kind == "arc_distance":
                self._handle_arc_distance(active, enc)
            elif active.kind == "spin":
                self._handle_spin(active, enc)
            self._wake_event.wait(self._loop_sleep_sec)
        self._force_stop_motors()
