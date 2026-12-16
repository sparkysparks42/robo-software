# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import math
from threading import Lock, Thread
from time import monotonic, sleep
from typing import Any, Dict, Optional

from robot_logging import get_logger

logger = get_logger("mapping/motion_estimator")


def estimate_encoder_heading_delta_deg(enc, track_width_cm):
    if enc is None:
        return 0.0
    track_width_cm = abs(float(track_width_cm))
    if track_width_cm <= 1e-6:
        return 0.0
    left_in = float(enc.get("left_inches", 0.0))
    right_in = float(enc.get("right_inches", 0.0))
    turn_radians = ((right_in - left_in) * 2.54) / track_width_cm
    return math.degrees(turn_radians)


def latest_sensor_snapshot(sensor_hub):
    if sensor_hub is None:
        return None
    try:
        return sensor_hub.latest_snapshot()
    except Exception:
        return None


def apply_fused_roam_odometry(
    mode_label,
    mapper,
    imuReader,
    imu_age,
    encoderTracker,
    *,
    sensorHub=None,
    imu_use_for_dead_reckoning=True,
    imu_max_sample_age_sec=0.25,
    encoder_track_width_cm=0.0,
    consumer="robotmain",
):
    if hasattr(imuReader, "consume_motion_delta"):
        odom = imuReader.consume_motion_delta(consumer=consumer)
        if bool(odom.get("odom_applied", False)):
            flow = ""
            if odom.get("flow_ok") is not None:
                # Flow stream present: both travels side by side (their gap is track slip).
                flow = " travel_src=%s enc_in=%.3f flow_in=%.3f flow_lat_in=%.3f" % (
                    odom.get("travel_source", "enc"),
                    float(odom.get("encoder_travel_inches", 0.0)),
                    float(odom.get("flow_travel_inches", 0.0)),
                    float(odom.get("flow_lateral_inches", 0.0)),
                )
            logger.info(
                "%s odom fused travel_in=%.3f progress_in=%.3f heading_delta_deg=%.2f source=%s%s",
                mode_label,
                float(odom.get("travel_inches", 0.0)),
                float(odom.get("progress_inches", 0.0)),
                float(odom.get("heading_delta_deg", 0.0)),
                odom.get("heading_source", "none"),
                flow,
            )
        return odom

    heading_delta_deg = 0.0
    heading_source = "none"
    use_imu_heading = bool(
        imu_use_for_dead_reckoning
        and imuReader is not None
        and imu_age is not None
        and imu_age <= imu_max_sample_age_sec
    )
    snapshot = latest_sensor_snapshot(sensorHub)
    enc = snapshot.get("encoder") if snapshot is not None else None
    if enc is None and encoderTracker is not None:
        enc = encoderTracker.sample_travel()
    travel_inches = 0.0
    progress_inches = 0.0
    if enc is not None:
        travel_inches = float(enc.get("avg_inches", 0.0))
        progress_inches = float(enc.get("avg_abs_inches", abs(travel_inches)))

    if use_imu_heading and imuReader is not None:
        heading_delta_deg = imuReader.pop_heading_delta_deg(max_abs_deg=1e9)
        heading_source = "imu"
    elif enc is not None:
        heading_delta_deg = estimate_encoder_heading_delta_deg(enc, encoder_track_width_cm)
        heading_source = "enc"

    odom_applied = False
    if abs(travel_inches) > 0.0 or abs(heading_delta_deg) > 0.0:
        mapper.apply_odometry_delta_inches(inches=travel_inches, heading_delta_deg=heading_delta_deg)
        odom_applied = True
        left_ticks = int(enc.get("left_ticks", 0)) if enc is not None else 0
        right_ticks = int(enc.get("right_ticks", 0)) if enc is not None else 0
        logger.info(
            "%s odom fused travel_in=%.3f progress_in=%.3f heading_delta_deg=%.2f "
            "source=%s left_ticks=%s right_ticks=%s",
            mode_label,
            travel_inches,
            progress_inches,
            heading_delta_deg,
            heading_source,
            left_ticks,
            right_ticks,
        )

    if enc is not None:
        if sensorHub is not None:
            sensorHub.reset_encoder_zero()
        elif encoderTracker is not None:
            encoderTracker.zero()

    return {
        "travel_inches": travel_inches,
        "progress_inches": progress_inches,
        "heading_delta_deg": heading_delta_deg,
        "heading_source": heading_source,
        "encoder_sample": enc,
        "odom_applied": odom_applied,
    }


class MotionEstimator:
    def __init__(
        self,
        sensor_hub=None,
        *,
        imu_use_for_dead_reckoning: bool = True,
        imu_max_sample_age_sec: float = 0.25,
        encoder_track_width_cm: float = 0.0,
        poll_hz: float = 50.0,
        max_sample_delta_in: float = 3.0,
        flow_odometry=None,
        flow_for_travel: bool = False,
        flow_max_age_sec: float = 0.1,
    ):
        self._sensor_hub = sensor_hub
        # Optical flow (mapping/flow_odometry.FlowOdometry). Its travel is always accumulated beside the
        # encoders' while its data is good; with flow_for_travel it is the travel the pose gets. Without
        # a flow stream (sensor off, missing, or a hub that has none) everything runs on the encoders.
        self._flow = flow_odometry
        self._flow_for_travel = bool(flow_for_travel) and flow_odometry is not None
        self._flow_max_age_sec = float(flow_max_age_sec)
        self._flow_cursor: Optional[int] = None
        self._flow_ok = False         # the flow data in the latest poll was good (fresh, all trusted)
        self._flow_present = False    # a flow stream has published since start
        self._cum_encoder_travel_inches = 0.0
        self._cum_flow_travel_inches = 0.0
        self._cum_flow_lateral_inches = 0.0
        self._cum_lateral_inches = 0.0  # the pose's sideways travel: flow's while it carries travel, else none
        self._imu_use_for_dead_reckoning = bool(imu_use_for_dead_reckoning)
        self._imu_max_sample_age_sec = float(imu_max_sample_age_sec)
        self._encoder_track_width_cm = abs(float(encoder_track_width_cm))
        # Largest per-sample wheel movement to believe. Anything bigger is a re-baseline or a bad
        # read, not travel: at 50 Hz and ~10 in/s top track speed a real step is ~0.2 in, so this is
        # an order of magnitude of headroom and still catches a missed reset_encoder_zero().
        self._max_sample_delta_in = abs(float(max_sample_delta_in))
        self._poll_sleep_sec = 1.0 / max(float(poll_hz), 1.0)

        self._lock = Lock()
        self._running = False
        self._thread: Optional[Thread] = None
        self._last_snapshot_seq = -1
        self._last_imu_heading_deg: Optional[float] = None
        self._last_encoder_sample = None
        self._cum_travel_inches = 0.0
        self._cum_progress_inches = 0.0
        self._cum_imu_heading_deg = 0.0
        self._cum_encoder_heading_deg = 0.0
        self._motion_cursors: Dict[str, Dict[str, float]] = {}
        self._heading_cursors: Dict[str, Dict[str, float]] = {}

    def bind_sensor_hub(self, sensor_hub):
        self._sensor_hub = sensor_hub

    def start(self):
        if self._running:
            return True
        self._running = True
        self._thread = Thread(target=self._run, name="motion-estimator", daemon=True)
        self._thread.start()
        logger.info("motion estimator started")
        return True

    def stop(self, timeout_sec: float = 1.0):
        self._running = False
        t = self._thread
        if t is not None:
            t.join(timeout=timeout_sec)

    def latest(self):
        hub = self._sensor_hub
        if hub is None:
            return None
        return hub.latest()

    def latest_age_sec(self):
        hub = self._sensor_hub
        if hub is None:
            return None
        return hub.latest_age_sec()

    def latest_imu_age_sec(self):
        return self.latest_age_sec()

    def pop_tip_events(self):
        """Passthrough so telemetry (which is handed the estimator as `imu_reader`) can drain
        tip-over transitions without reaching around it to the hub. (2026-07-30)"""
        hub = self._sensor_hub
        if hub is None or not hasattr(hub, "pop_tip_events"):
            return []
        return hub.pop_tip_events()

    def consume_motion_delta(self, consumer: str = "default"):
        with self._lock:
            cursor = self._motion_cursors.setdefault(
                str(consumer),
                {
                    "travel_inches": self._cum_travel_inches,
                    "lateral_inches": self._cum_lateral_inches,
                    "progress_inches": self._cum_progress_inches,
                    "imu_heading_deg": self._cum_imu_heading_deg,
                    "encoder_heading_deg": self._cum_encoder_heading_deg,
                    "encoder_travel_inches": self._cum_encoder_travel_inches,
                    "flow_travel_inches": self._cum_flow_travel_inches,
                    "flow_lateral_inches": self._cum_flow_lateral_inches,
                },
            )
            encoder_travel_inches = self._cum_encoder_travel_inches - float(cursor["encoder_travel_inches"])
            flow_travel_inches = self._cum_flow_travel_inches - float(cursor["flow_travel_inches"])
            flow_lateral_inches = self._cum_flow_lateral_inches - float(cursor["flow_lateral_inches"])
            cursor["encoder_travel_inches"] = self._cum_encoder_travel_inches
            cursor["flow_travel_inches"] = self._cum_flow_travel_inches
            cursor["flow_lateral_inches"] = self._cum_flow_lateral_inches
            flow_ok = self._flow_ok
            flow_present = self._flow_present
            travel_inches = self._cum_travel_inches - float(cursor["travel_inches"])
            lateral_inches = self._cum_lateral_inches - float(cursor.get("lateral_inches", self._cum_lateral_inches))
            cursor["lateral_inches"] = self._cum_lateral_inches
            progress_inches = self._cum_progress_inches - float(cursor["progress_inches"])
            imu_heading_delta_deg = self._cum_imu_heading_deg - float(cursor["imu_heading_deg"])
            encoder_heading_delta_deg = self._cum_encoder_heading_deg - float(cursor["encoder_heading_deg"])
            cursor["travel_inches"] = self._cum_travel_inches
            cursor["progress_inches"] = self._cum_progress_inches
            cursor["imu_heading_deg"] = self._cum_imu_heading_deg
            cursor["encoder_heading_deg"] = self._cum_encoder_heading_deg

        imu_age = self.latest_age_sec()
        use_imu_heading = bool(
            self._imu_use_for_dead_reckoning
            and imu_age is not None
            and float(imu_age) <= self._imu_max_sample_age_sec
        )
        heading_delta_deg = imu_heading_delta_deg if use_imu_heading else encoder_heading_delta_deg
        heading_source = "imu" if use_imu_heading else "enc"
        out = {
            "travel_inches": float(travel_inches),
            "lateral_inches": float(lateral_inches),
            "progress_inches": float(progress_inches),
            "heading_delta_deg": float(heading_delta_deg),
            "heading_source": heading_source,
            "imu_heading_delta_deg": float(imu_heading_delta_deg),
            "encoder_heading_delta_deg": float(encoder_heading_delta_deg),
            "odom_applied": abs(float(travel_inches)) > 0.0 or abs(float(heading_delta_deg)) > 0.0,
        }
        if flow_present:
            # Both travels over this interval. flow_* only counts the time the flow data was good, so
            # compare them (slip = encoder - flow) only over an interval where flow_ok held throughout.
            out.update(
                {
                    "encoder_travel_inches": float(encoder_travel_inches),
                    "flow_travel_inches": float(flow_travel_inches),
                    "flow_lateral_inches": float(flow_lateral_inches),
                    "flow_ok": bool(flow_ok),
                    "travel_source": "flow" if (self._flow_for_travel and flow_ok) else "enc",
                }
            )
        return out

    def flow_state(self) -> Dict[str, Any]:
        """Whether flow data is arriving and good, and whether it is carrying the pose's travel."""
        with self._lock:
            return {
                "present": self._flow_present,
                "ok": self._flow_ok,
                "for_travel": self._flow_for_travel,
            }

    def pop_heading_delta_deg(self, max_abs_deg: float = 8.0, consumer: str = "default") -> float:
        with self._lock:
            cursor = self._heading_cursors.setdefault(
                str(consumer),
                {
                    "imu_heading_deg": self._cum_imu_heading_deg,
                    "encoder_heading_deg": self._cum_encoder_heading_deg,
                },
            )
            imu_heading_delta_deg = self._cum_imu_heading_deg - float(cursor["imu_heading_deg"])
            encoder_heading_delta_deg = self._cum_encoder_heading_deg - float(cursor["encoder_heading_deg"])

        imu_age = self.latest_age_sec()
        use_imu_heading = bool(
            self._imu_use_for_dead_reckoning
            and imu_age is not None
            and float(imu_age) <= self._imu_max_sample_age_sec
        )
        delta = imu_heading_delta_deg if use_imu_heading else encoder_heading_delta_deg
        if delta > max_abs_deg:
            delta = max_abs_deg
        elif delta < -max_abs_deg:
            delta = -max_abs_deg

        with self._lock:
            cursor = self._heading_cursors.setdefault(
                str(consumer),
                {
                    "imu_heading_deg": self._cum_imu_heading_deg,
                    "encoder_heading_deg": self._cum_encoder_heading_deg,
                },
            )
            if use_imu_heading:
                cursor["imu_heading_deg"] = float(cursor["imu_heading_deg"]) + float(delta)
            else:
                cursor["encoder_heading_deg"] = float(cursor["encoder_heading_deg"]) + float(delta)
        return float(delta)

    def _run(self):
        while self._running:
            try:
                self._poll_once()
            except Exception as err:
                logger.warning("motion estimator warning: %s", err)
            sleep(self._poll_sleep_sec)

    def _poll_once(self):
        hub = self._sensor_hub
        if hub is None:
            return
        flow = self._read_flow(hub)
        if flow is not None:
            with self._lock:
                self._ingest_flow(*flow)
        snapshot = hub.latest_snapshot()
        if snapshot is None:
            return
        with self._lock:
            self._ingest_imu(snapshot.get("imu"))
        seq = int(snapshot.get("seq", -1))
        if seq <= self._last_snapshot_seq:
            return
        self._last_snapshot_seq = seq
        with self._lock:
            self._ingest_encoder(snapshot.get("encoder"))

    def _ingest_imu(self, imu_sample):
        if imu_sample is None:
            return
        heading_deg = float(imu_sample.get("heading_deg", 0.0))
        if self._last_imu_heading_deg is None:
            self._last_imu_heading_deg = heading_deg
            return
        delta_deg = heading_deg - self._last_imu_heading_deg
        self._last_imu_heading_deg = heading_deg
        self._cum_imu_heading_deg += float(delta_deg)

    def _ingest_encoder(self, enc_sample):
        if enc_sample is None:
            return
        enc = {
            "left_inches": float(enc_sample.get("left_inches", 0.0)),
            "right_inches": float(enc_sample.get("right_inches", 0.0)),
            "avg_inches": float(enc_sample.get("avg_inches", 0.0)),
            "left_ticks": int(enc_sample.get("left_ticks", 0)),
            "right_ticks": int(enc_sample.get("right_ticks", 0)),
        }
        prev = self._last_encoder_sample
        self._last_encoder_sample = enc
        if prev is None:
            return

        left_delta_in = enc["left_inches"] - float(prev["left_inches"])
        right_delta_in = enc["right_inches"] - float(prev["right_inches"])

        # Discontinuity, not motion. Two ways a re-baseline shows up:
        #
        # 1. An exact (0, 0) tick reading right after reset_encoder_zero(). This was the ONLY test
        #    until 2026-08-04, and it almost never matched: the encoder samples at 50 Hz while robo
        #    is moving, so the first sample after a reset has already picked up a few ticks.
        # 2. A jump larger than the wheels could physically have travelled between samples -- which
        #    is what a missed reset actually looks like, because the cumulative reading falls back to
        #    ~0 from wherever it had climbed to.
        #
        # Missing this fed the whole accumulation into one delta. Measured on hardware: a commanded
        # 2 in backup logged `odom fused travel_in=-41.791` because robo had driven ~42 in forward
        # since the previous zero. That lands straight in the map pose, and the map pose is what
        # decides whether robo has travelled since its last escape.
        #
        # Skipping one sample costs at most a fraction of an inch of odometry; accepting a bogus one
        # costs the entire accumulation, so the trade is heavily one-sided.
        reset_detected = (
            (enc["left_ticks"] == 0 and enc["right_ticks"] == 0)
            and (prev["left_ticks"] != 0 or prev["right_ticks"] != 0)
        )
        implausible = (
            abs(left_delta_in) > self._max_sample_delta_in
            or abs(right_delta_in) > self._max_sample_delta_in
        )
        if reset_detected or implausible:
            if implausible and not reset_detected:
                logger.warning(
                    "motion estimator skipped implausible encoder step left_in=%+.2f "
                    "right_in=%+.2f limit_in=%.1f -- treated as a re-baseline, not travel",
                    left_delta_in, right_delta_in, self._max_sample_delta_in,
                )
            return

        travel_delta_in = (left_delta_in + right_delta_in) / 2.0
        progress_delta_in = (abs(left_delta_in) + abs(right_delta_in)) / 2.0
        encoder_heading_delta_deg = self._estimate_encoder_heading_delta_deg(left_delta_in, right_delta_in)
        self._cum_encoder_travel_inches += float(travel_delta_in)
        if not (self._flow_for_travel and self._flow_ok):
            self._cum_travel_inches += float(travel_delta_in)
        self._cum_progress_inches += float(progress_delta_in)
        self._cum_encoder_heading_deg += float(encoder_heading_delta_deg)

    def _read_flow(self, hub):
        """(new flow samples, lost count, newest sample age) or None when there is no flow stream."""
        if self._flow is None or not hasattr(hub, "optical_flow_since"):
            return None
        if self._flow_cursor is None:
            # Start from now: samples from before this estimator existed are not travel it saw.
            _samples, self._flow_cursor, _lost = hub.optical_flow_since(1 << 62)
        samples, self._flow_cursor, lost = hub.optical_flow_since(self._flow_cursor)
        latest = samples[-1] if samples else hub.latest_optical_flow()
        if latest is None:
            # Never published: no flow here. Published before and gone now: flow data is not good.
            return ([], 0, float("inf")) if self._flow_present else None
        return samples, int(lost), max(0.0, monotonic() - float(latest.get("ts", 0.0)))

    def _ingest_flow(self, samples, lost: int, newest_age_sec: float):
        if self._flow is None:  # _read_flow returns nothing without it
            return
        self._flow_present = True
        ok = lost == 0 and newest_age_sec <= self._flow_max_age_sec
        fwd_cm = 0.0
        left_cm = 0.0
        for sample in samples:
            d = self._flow.displacement_cm(sample)
            if d is None:
                ok = False
                continue
            fwd_cm += d[0]
            left_cm += d[1]
        fwd_in = fwd_cm / 2.54
        if ok:
            self._cum_flow_travel_inches += fwd_in
            self._cum_flow_lateral_inches += left_cm / 2.54
            if self._flow_for_travel:
                self._cum_travel_inches += fwd_in
                self._cum_lateral_inches += left_cm / 2.54
        if ok != self._flow_ok and self._flow_for_travel:
            logger.info(
                "motion estimator travel source -> %s (%s)",
                "flow" if ok else "encoders",
                "flow data good" if ok else ("flow samples lost" if lost else
                                             ("flow stale" if newest_age_sec > self._flow_max_age_sec
                                              else "low surface quality")),
            )
        self._flow_ok = ok

    def _estimate_encoder_heading_delta_deg(self, left_delta_in: float, right_delta_in: float) -> float:
        if self._encoder_track_width_cm <= 1e-6:
            return 0.0
        turn_radians = ((float(right_delta_in) - float(left_delta_in)) * 2.54) / self._encoder_track_width_cm
        return math.degrees(turn_radians)
