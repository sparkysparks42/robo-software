# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import math
from threading import Lock, Thread
from time import monotonic, sleep
from typing import Optional

from config import (
    LOG_MAPPING_ODOM_EVERY_SEC,
    POSE_FIX_TAG_SIGMA_CM,
    POSE_FIX_TAG_SIGMA_DEG,
    POSE_SIGMA_UNKNOWN_CM,
    POSE_SIGMA_UNKNOWN_DEG,
    STATE_EXPLORE,
    STATE_MANUAL_MAP,
    STATE_MAP_SPACE,
    STATE_SCAN_SPACE,
)
from drivers.hazard import is_floor_sensor_error
from mapping.map2d import Pose, integrate_pose, read_persisted_pose
from mapping.pose_belief import FixResult, PoseBelief
from robot_logging import get_logger

logger = get_logger("mapping/runtime")

# The only mainState values a `robo` session is actually supposed to be growing the persisted
# occupancy grid in. Everything else -- STATE_IDLE, STATE_WAITING_COMMAND, being carried around
# between wake-word commands, goto, security, follow-line/face, april-tag search -- must leave the
# grid alone. Found live 2026-09-22: the background poll thread below ran unconditionally in every
# state (proven by floor-edge events landing in the journal before any `robo explore` had even been
# dispatched), so simply picking the robot up and setting it down elsewhere painted a ring of
# phantom floor-sensor obstacle hits around the new spot (IMU heading churns while held, floor
# sensors see whatever's in front of them) -- which then walled the robot into its own map and
# `robo explore` declared "exploration complete" with 23 real, unreachable frontiers still on the
# grid. Pose fusion (_apply_motion_estimate) is deliberately NOT gated the same way -- goto/
# security/follow/april-tag all need continuous pose tracking to drive at all, and pose fusion
# alone never writes an occupied cell.
_MAP_WRITE_STATES = frozenset((STATE_MAP_SPACE, STATE_EXPLORE, STATE_SCAN_SPACE, STATE_MANUAL_MAP))


class MappingWorker:
    def __init__(
        self,
        mapper,
        sensor_hub=None,
        motion_estimator=None,
        *,
        proximity_edge_distance_cm: float,
        proximity_stop_distance_cm: float,
        proximity_left_forward_cm: float,
        proximity_left_lateral_cm: float,
        proximity_right_forward_cm: float,
        proximity_right_lateral_cm: float,
        proximity_sensor_pitch_down_deg: float,
        poll_hz: float = 5.0,
        heading_deadband_deg: float = 0.25,
        initial_pose: Optional[Pose] = None,
        get_main_state=None,
    ):
        self._mapper = mapper
        self._sensor_hub = sensor_hub
        self._get_main_state = get_main_state
        self._motion_estimator = motion_estimator
        self._proximity_edge_distance_cm = float(proximity_edge_distance_cm)
        self._proximity_stop_distance_cm = float(proximity_stop_distance_cm)
        self._proximity_left_forward_cm = float(proximity_left_forward_cm)
        self._proximity_left_lateral_cm = float(proximity_left_lateral_cm)
        self._proximity_right_forward_cm = float(proximity_right_forward_cm)
        self._proximity_right_lateral_cm = float(proximity_right_lateral_cm)
        self._proximity_sensor_pitch_down_deg = float(proximity_sensor_pitch_down_deg)
        self._heading_deadband_deg = abs(float(heading_deadband_deg))
        self._poll_sleep_sec = 1.0 / max(float(poll_hz), 0.2)
        self._lock = Lock()
        self._running = False
        self._thread: Optional[Thread] = None
        self._last_snapshot_seq = -1
        self._pending_idle_heading_deg = 0.0
        # Parent-side pose mirror -- see the `pose` property for why this cannot be forwarded.
        # Seeded from the caller-supplied `initial_pose` (robotmain.py reads it off the same
        # persisted map.npz the mapping backend itself loads) rather than always starting at
        # (0,0,0) -- see `mapping.map2d.read_persisted_pose`'s docstring for the bug this fixes.
        self._pose = initial_pose if initial_pose is not None else Pose()
        # How sure the pose is (LOC-2): unknown at startup, since the robot may have been carried while off.
        self._belief = PoseBelief(POSE_SIGMA_UNKNOWN_CM, POSE_SIGMA_UNKNOWN_DEG)
        self._writes_localized: Optional[bool] = None  # last value _localized() logged
        self.last_pose_fix: Optional[tuple[Pose, Pose]] = None  # (pose before, pose after) the latest fix
        self.last_fix_mono: Optional[float] = None  # monotonic time the pose was last set by a fix or a reset

    def start(self):
        if self._running:
            return True
        self._running = True
        self._thread = Thread(target=self._run, name="mapping-worker", daemon=True)
        self._thread.start()
        logger.info("mapping worker started")
        return True

    def bind_sensor_hub(self, sensor_hub):
        self._sensor_hub = sensor_hub

    def bind_motion_estimator(self, motion_estimator):
        self._motion_estimator = motion_estimator

    def stop(self, timeout_sec: float = 1.0):
        self._running = False
        t = self._thread
        if t is not None:
            t.join(timeout=timeout_sec)

    def reset_map(self):
        with self._lock:
            self._pose = Pose()
            self._belief.set(POSE_FIX_TAG_SIGMA_CM, POSE_FIX_TAG_SIGMA_DEG)  # the origin is where it stands
            self.last_fix_mono = monotonic()
            return self._mapper.reset_map()

    def reset_home_pose(self):
        with self._lock:
            self._pose = Pose()
            self._belief.set(POSE_FIX_TAG_SIGMA_CM, POSE_FIX_TAG_SIGMA_DEG)
            self.last_fix_mono = monotonic()
            return self._mapper.reset_home_pose()

    def set_pose(self, x_cm: float, y_cm: float, theta_deg: float):
        """Replace the pose: a tag fix (behaviors/localize.py), trusted to POSE_FIX_TAG_SIGMA_CM / _DEG."""
        with self._lock:
            before = self._pose
            self._pose = Pose(float(x_cm), float(y_cm), float(theta_deg))
            self.last_pose_fix = (before, self._pose)
            self.last_fix_mono = monotonic()
            self._belief.set(POSE_FIX_TAG_SIGMA_CM, POSE_FIX_TAG_SIGMA_DEG)
            return self._mapper.set_pose(x_cm, y_cm, theta_deg)

    def apply_pose_fix(
        self, x_cm: float, y_cm: float, theta_deg: Optional[float], *, sigma_cm: float, sigma_deg: float,
        source: str, lost: bool = False, blend: bool = True,
    ) -> FixResult:
        """The one way a measured pose corrects the pose (LOC-2): the fix moves the pose by how sure each side is.
        `theta_deg` None = position only. `lost` skips the pose gate (startup relocalization, after a carry);
        `blend=False` replaces the pose outright, the tag-fix behaviour."""
        with self._lock:
            p = self._pose
            r = self._belief.fuse(
                p.x_cm, p.y_cm, p.theta_deg, float(x_cm), float(y_cm), theta_deg, float(sigma_cm), float(sigma_deg),
                gate=not lost, blend=blend,
            )
            if r.applied:
                self._pose = Pose(r.x_cm, r.y_cm, r.theta_deg)
                self.last_pose_fix = (p, self._pose)
                self.last_fix_mono = monotonic()
                self._mapper.set_pose(r.x_cm, r.y_cm, r.theta_deg)
        if r.applied:
            logger.info(
                "pose fix (%s): fix (%.1f, %.1f, %s) sigma %.0f cm / %.0f deg; pose (%.1f, %.1f, %.1f) -> "
                "(%.1f, %.1f, %.1f), now sigma %.0f cm / %.1f deg",
                source, float(x_cm), float(y_cm), "-" if theta_deg is None else f"{float(theta_deg):.1f}",
                float(sigma_cm), float(sigma_deg), p.x_cm, p.y_cm, p.theta_deg, r.x_cm, r.y_cm, r.theta_deg,
                self._belief.sigma_cm, self._belief.sigma_deg,
            )
        else:
            logger.info(
                "pose fix (%s) refused: %s (%.0f cm away, gate %.0f cm)", source, r.reason, r.distance_cm, r.gate_cm,
            )
        return r

    @property
    def pose_sigma(self) -> tuple[float, float]:
        """(position sigma cm, heading sigma deg) of the current pose."""
        with self._lock:
            return self._belief.sigma_cm, self._belief.sigma_deg

    def load(self):
        """`robo map --load <name>`: robotmain.py has already copied the named snapshot over
        MAP_DIR by the time this is called -- reload from there.

        Mirrors the parent-side pose the same way reset_map/set_pose do, for the same reason (see
        the `pose` property's docstring): under PROC_MAPPING_PROCESS the real load happens in the
        child and RemoteMapper cannot read anything back, so the pose to mirror is re-read directly
        off the just-copied map.npz via `read_persisted_pose` -- the same D-14(a) "read the
        persisted file" pattern robotmain.py already uses to seed this mirror at startup.
        """
        with self._lock:
            self._pose = read_persisted_pose() or Pose()
            self._belief.set(POSE_SIGMA_UNKNOWN_CM, POSE_SIGMA_UNKNOWN_DEG)
            self.last_fix_mono = None
            return self._mapper.load()

    @property
    def pose(self) -> Pose:
        """Snapshot of the robot pose, mirrored in the PARENT process.

        Added 2026-08-03 to fix a silent failure, then CORRECTED the same day -- the first attempt
        forwarded to `self._mapper.pose`, which does not exist under PROC_MAPPING_PROCESS.

        The failure it was written for: navigation.runtime read `getattr(mapper, "pose", None)` and
        every behavior holds a MappingWorker, so without a pose here it silently saw the origin. The
        hazard-thrash detector that exposed this was removed on 2026-08-03, but the parent still
        needs a pose to tell "this escape did not hold" from "robo escaped, drove off, and got stuck
        somewhere new" -- see _travelled_since_last_escape_in.

        Why forwarding cannot work: with mapping in its own process the real SimpleMapper lives in
        the CHILD, and `mapping.proc.RemoteMapper` is deliberately fire-and-forget -- it enqueues and
        returns None from everything, with no request/response path. The parent genuinely has no
        pose to forward to. So it keeps its own, integrating the SAME fused deltas it already
        forwards to the child, via the shared `integrate_pose`.

        This is dead reckoning for a displacement bound, not a map pose: it is exactly as good as
        what the child holds (identical inputs, identical math) but it is not authoritative and
        nothing should render from it.

        Returns a COPY so callers outside mapping cannot mutate it, read under the lock so it is
        self-consistent while the worker thread is integrating.
        """
        with self._lock:
            p = self._pose
            return Pose(float(p.x_cm), float(p.y_cm), float(p.theta_deg))

    def _mirror_pose(self, inches: float, heading_delta_deg: float = 0.0, lateral_inches: float = 0.0) -> None:
        """Apply one delta to the parent-side pose. Call wherever the child is sent the same one."""
        self._pose = integrate_pose(self._pose, float(inches), float(heading_delta_deg), float(lateral_inches))
        self._belief.grow(math.hypot(float(inches), float(lateral_inches)) * 2.54, float(heading_delta_deg))

    def update_from_floor_sensor(self, *args, **kwargs):
        # Same _MAP_WRITE_STATES gate as the background poll: the shared roam loop
        # (navigation/runtime.py) calls this directly every tick for security, apriltag search and
        # halloween too, so gating only the poll still let those modes paint floor hits into the
        # grid (found 2026-10-15 while making halloween mode leave the map alone).
        if not self._map_writes_allowed():
            return
        with self._lock:
            return self._mapper.update_from_floor_sensor(*args, **kwargs)

    def update_from_point_cloud(self, points, robot_pose=None):
        """Raycast a sweep's points into the map at the mapper's CURRENT pose.

        No pose mirroring needed here (unlike apply_odometry_delta_inches) -- this marks obstacle
        data at wherever the robot already is, it does not move it. Dropped while not localized (LOC-5).
        """
        if not self._localized():
            return None
        with self._lock:
            return self._mapper.update_from_point_cloud(points, robot_pose=robot_pose)

    def add_tag_mark(
        self, tag_id: int, x_cm: float, y_cm: float, theta_deg: float, quality: float | None = None,
    ):
        if not self._localized():  # a tag placed from an unknown pose would anchor every later fix wrongly (LOC-5)
            logger.warning("tag mark %s refused: not localized", tag_id)
            return None
        with self._lock:
            return self._mapper.add_tag_mark(tag_id, x_cm=x_cm, y_cm=y_cm, theta_deg=theta_deg, quality=quality)

    def observe_people(self, obs: dict) -> None:
        """One person-detector frame (mapping/person_map.py). Session-only display data: a wrong mark is
        cleared by the next look at that spot."""
        with self._lock:
            return self._mapper.observe_people(obs)

    def observe_objects(self, obs: dict) -> None:
        """One detector frame's temporary-object sightings, session-only like observe_people."""
        with self._lock:
            return self._mapper.observe_objects(obs)

    def observe_landmarks(self, obs: dict) -> None:
        with self._lock:
            return self._mapper.observe_landmarks(obs)

    def clear_people(self) -> None:
        with self._lock:
            return self._mapper.clear_people()

    def set_current_path(self, path_cm) -> None:
        with self._lock:
            return self._mapper.set_current_path(path_cm)

    def apply_travel_inches(self, inches: float):
        with self._lock:
            self._mirror_pose(inches, 0.0)
            return self._mapper.apply_travel_inches(inches)

    def apply_odometry_delta_inches(self, inches: float, heading_delta_deg: float = 0.0):
        localized = self._localized()  # the path is marked only on a localized pose (LOC-5); the pose moves anyway
        with self._lock:
            self._mirror_pose(inches, heading_delta_deg)
            return self._mapper.apply_odometry_delta_inches(
                inches=inches, heading_delta_deg=heading_delta_deg, mark_path=localized,
            )

    def maybe_save(self, every_sec: float, out_png: str = "maps/latest_map.png"):
        with self._lock:
            return self._mapper.maybe_save(every_sec, out_png=out_png)

    def save(self, out_png: str = "maps/latest_map.png"):
        with self._lock:
            return self._mapper.save(out_png=out_png)

    def render(self, out_png: str = "maps/latest_map.png"):
        with self._lock:
            return self._mapper.render(out_png)

    def _run(self):
        while self._running:
            try:
                self._poll_once()
                self._render_if_due()
            except Exception as err:
                logger.warning("mapping worker warning: %s", err)
            sleep(self._poll_sleep_sec)

    def _render_if_due(self):
        """Web-map render on the mapper's own clock (see SimpleMapper.render_if_due). Only for an
        in-process SimpleMapper: under PROC_MAPPING_PROCESS the RemoteMapper has no such method and
        the mapping child runs this same clock itself (mapping/proc.py::mapping_main)."""
        render_if_due = getattr(self._mapper, "render_if_due", None)
        if render_if_due is not None:
            with self._lock:
                render_if_due()

    def _poll_once(self):
        self._apply_motion_estimate()

        hub = self._sensor_hub
        if hub is None:
            return
        snapshot = hub.latest_snapshot()
        if snapshot is None:
            return
        seq = int(snapshot.get("seq", -1))
        if seq <= self._last_snapshot_seq:
            return
        self._last_snapshot_seq = seq
        proximity = snapshot.get("proximity")
        if proximity is None:
            return
        sensors = proximity.get("sensors") or {str(proximity.get("sensor", "front")): proximity}
        if self._map_writes_allowed():
            self._apply_floor_snapshot(sensors)

    def _map_writes_allowed(self) -> bool:
        """A mapping behaviour is running and the pose is localized (REQUIREMENTS LOC-5)."""
        state_ok = self._get_main_state is None or self._get_main_state() in _MAP_WRITE_STATES
        return state_ok and self._localized()

    @property
    def localized(self) -> bool:
        """A tag or place fix (or a map reset) since the pose was last unknown: startup, a map load, or drift that has
        grown the position sigma back to POSE_SIGMA_UNKNOWN_CM."""
        return self._belief.sigma_cm < POSE_SIGMA_UNKNOWN_CM

    def _localized(self) -> bool:
        """`localized`, logging each change: no map write lands on a pose that is not (REQUIREMENTS LOC-5)."""
        ok = self.localized
        if ok != self._writes_localized:
            self._writes_localized = ok
            if ok:
                logger.info("map writes resumed: localized (pose sigma %.0f cm)", self._belief.sigma_cm)
            else:
                logger.warning("map writes held: not localized (pose sigma %.0f cm)", self._belief.sigma_cm)
        return ok

    def flush_motion_estimate(self, mode_label: str = "mapping"):
        return self._apply_motion_estimate(mode_label=mode_label)

    def _apply_motion_estimate(self, mode_label: str = "mapping"):
        estimator = self._motion_estimator
        if estimator is None:
            return {
                "travel_inches": 0.0,
                "progress_inches": 0.0,
                "heading_delta_deg": 0.0,
                "heading_source": "none",
                "odom_applied": False,
            }
        odom = estimator.consume_motion_delta(consumer="mapping")
        travel_inches = float(odom.get("travel_inches", 0.0))
        lateral_inches = float(odom.get("lateral_inches", 0.0))
        progress_inches = float(odom.get("progress_inches", 0.0))
        heading_delta_deg = float(odom.get("heading_delta_deg", 0.0))
        heading_source = str(odom.get("heading_source", "none"))

        if (
            heading_source == "imu"
            and abs(travel_inches) <= 1e-6
            and abs(progress_inches) <= 1e-6
            and abs(heading_delta_deg) > 0.0
        ):
            self._pending_idle_heading_deg += heading_delta_deg
            if abs(self._pending_idle_heading_deg) < self._heading_deadband_deg:
                return {
                    **odom,
                    "heading_delta_deg": 0.0,
                    "odom_applied": False,
                }
            heading_delta_deg = self._pending_idle_heading_deg
            self._pending_idle_heading_deg = 0.0
        elif abs(heading_delta_deg) > 0.0 and abs(self._pending_idle_heading_deg) > 0.0:
            heading_delta_deg += self._pending_idle_heading_deg
            self._pending_idle_heading_deg = 0.0

        if abs(travel_inches) > 0.0 or abs(lateral_inches) > 0.0 or abs(heading_delta_deg) > 0.0:
            with self._lock:
                # Mirror BEFORE forwarding, and note this path calls the wrapped mapper directly
                # rather than the public apply_odometry_delta_inches above -- so it needs its own
                # _mirror_pose call. This is the main odometry path: most of the parent pose comes
                # from here.
                self._mirror_pose(travel_inches, heading_delta_deg, lateral_inches)
                self._mapper.apply_odometry_delta_inches(
                    inches=travel_inches,
                    heading_delta_deg=heading_delta_deg,
                    mark_path=self._map_writes_allowed(),
                    lateral_inches=lateral_inches,
                )
            _odom_log_now = monotonic()
            if _odom_log_now - getattr(self, "_last_odom_log_ts", 0.0) >= LOG_MAPPING_ODOM_EVERY_SEC:
                self._last_odom_log_ts = _odom_log_now
                logger.info(
                    "%s odom fused travel_in=%.3f progress_in=%.3f heading_delta_deg=%.2f source=%s",
                    mode_label,
                    travel_inches,
                    progress_inches,
                    heading_delta_deg,
                    heading_source,
                )
            return {
                **odom,
                "heading_delta_deg": heading_delta_deg,
                "odom_applied": True,
            }
        return {
            **odom,
            "heading_delta_deg": heading_delta_deg,
            "odom_applied": False,
        }

    def _apply_floor_snapshot(self, sensors):
        left = sensors.get("left")
        right = sensors.get("right")
        if left is not None:
            self._update_named_floor_sensor(
                reading=left,
                sensor_forward_cm=self._proximity_left_forward_cm,
                sensor_lateral_cm=self._proximity_left_lateral_cm,
                sensor_name="left",
            )
        if right is not None:
            self._update_named_floor_sensor(
                reading=right,
                sensor_forward_cm=self._proximity_right_forward_cm,
                sensor_lateral_cm=self._proximity_right_lateral_cm,
                sensor_name="right",
            )

    def _update_named_floor_sensor(
        self,
        reading,
        *,
        sensor_forward_cm: float,
        sensor_lateral_cm: float,
        sensor_name: str,
    ):
        """Write one floor-sensor reading to the persisted map.

        A failed read (status < 0, drivers/hazard.py) carries no information about the floor and is
        skipped: a sensor with a recurring I2C fault once pinned one cell at the occupied clamp with
        226 hits. The motion gate reads the sensor hub directly and is unaffected.

        An invalid reading with a range status (>= 0) is a working sensor that got no return, which
        is what a drop-off looks like and what the motion gate stops on as a cliff. It is mapped as
        an edge at the edge distance, so the planner does not route back to the cliff.
        """
        if is_floor_sensor_error(reading):
            return
        if bool(reading.get("valid", False)):
            distance_cm = float(reading.get("distance_cm", -1.0))
        else:
            distance_cm = self._proximity_edge_distance_cm
        if distance_cm < 0.0:
            return
        hit_edge = distance_cm >= self._proximity_edge_distance_cm
        hit_obstacle = distance_cm <= self._proximity_stop_distance_cm
        with self._lock:
            self._mapper.update_from_floor_sensor(
                distance_cm=distance_cm,
                sensor_forward_cm=float(sensor_forward_cm),
                sensor_lateral_cm=float(sensor_lateral_cm),
                pitch_down_deg=self._proximity_sensor_pitch_down_deg,
                sensor_yaw_deg=0.0,
                hit_edge=bool(hit_edge),
                hit_obstacle=bool(hit_obstacle),
                max_distance_cm=self._proximity_edge_distance_cm,
                sensor_name=str(sensor_name),
            )
