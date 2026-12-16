# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""SensorHub stand-in backed by the native robosense daemon (Documentation/plan-archive/NATIVE_SENSOR_PLAN.md).

Published sensor methods and return shapes for robot consumers, so they do not
change. Data comes from the daemon's shared-memory streams through robosense_py (no syscall per
read); commands go over its socket.

The rules that make SensorHubProxy safe carry over:

1. Ages are recomputed here from each sample's own `ts`, never taken from the daemon, so a dead
   daemon reads as stale data, which every safety consumer already refuses.
2. pop_heading_delta_deg() differences the free-running `heading_deg_total` against a local
   cursor, with the same clamp-and-remainder contract; the cursor restarts when the daemon's
   `heading_epoch` changes (reset_imu_heading).
3. reset_encoder_zero() is synchronous: the daemon replies with the zeroed sample.
4. The ToF sensors are read on the daemon's schedule (floor pair 20 Hz, 8x8 on each frame), so
   refresh_proximity_now() / refresh_distance_array_now() return the newest sample instead of
   forcing a read; its age says how fresh it is, as before.
"""

from __future__ import annotations

from time import monotonic, sleep
from typing import Any, Dict, List, Optional

from robot_logging import get_logger

logger = get_logger("drivers/native_hub_proxy")


class NativeServoHat:
    """The pi_servo_hat object drivers/servo.py drives, on the daemon's servo_set command."""

    minimum_pulse_width = 1.0
    maximum_pulse_width = 2.0

    def __init__(self, client):
        self._client = client

    def move_servo_position(self, index, angle, *args, **kwargs):
        self._client.servo_set(int(index), float(angle))

    def disable_servo(self, index):
        self._client.servo_off(int(index))

    # Init-time calls; the daemon configured the board.
    def set_pwm_frequency(self, *_args, **_kwargs):
        return None

    def get_pwm_frequency(self):
        return None

    def restart(self):
        return None


def _ms(us: Any) -> float:
    return float(us or 0.0) / 1000.0


def _task_norm(task: Optional[dict]) -> Optional[dict]:
    """A daemon scheduler task's stats in drivers/rate_stats' shape (format_stats)."""
    if not task or not task.get("configured_hz"):
        return None
    window = float(task.get("window_sec", 0.0))
    runs = int(round(float(task.get("achieved_hz", 0.0)) * window))
    return {
        "samples": runs,
        "elapsed_sec": window,
        "hz": float(task.get("achieved_hz", 0.0)),
        "nominal_hz": float(task.get("configured_hz", 0.0)),
        "mean_dt_ms": _ms(task.get("interval_mean_us")),
        "p50_dt_ms": _ms(task.get("interval_p50_us")),
        "p95_dt_ms": _ms(task.get("interval_p95_us")),
        "p99_dt_ms": _ms(task.get("interval_p99_us")),
        "max_dt_ms": _ms(task.get("interval_max_us")),
        "late": int(task.get("gaps_ge_2x", 0)),
        "reads": runs,
        "mean_dur_ms": _ms(task.get("dur_mean_us")),
        "max_dur_ms": _ms(task.get("dur_max_us")),
    }


def _tof_norm(tof: Optional[dict]) -> Optional[dict]:
    """The daemon's 8x8 stats in rate_stats' shape: cadence between frames, rd= the frame read."""
    if not tof:
        return None
    frames = int(tof.get("frames", 0))
    return {
        "samples": frames,
        "elapsed_sec": float(tof.get("window_sec", 0.0)),
        "hz": float(tof.get("achieved_hz", 0.0)),
        "nominal_hz": float(tof.get("configured_hz", 0.0)),
        "mean_dt_ms": _ms(tof.get("interval_mean_us")),
        "p50_dt_ms": _ms(tof.get("interval_p50_us")),
        "p95_dt_ms": _ms(tof.get("interval_p95_us")),
        "p99_dt_ms": _ms(tof.get("interval_p99_us")),
        "max_dt_ms": _ms(tof.get("interval_max_us")),
        "late": int(tof.get("gaps_ge_2x", 0)),
        "reads": frames,
        "mean_dur_ms": _ms(tof.get("read_mean_us")),
        "max_dur_ms": _ms(tof.get("read_max_us")),
    }


def _reads_norm(reads: int, mean_us: Any, max_us: Any) -> dict:
    return {"reads": int(reads), "mean_dur_ms": _ms(mean_us), "max_dur_ms": _ms(max_us)}


def _imu_norm(imu: Optional[dict]) -> Optional[dict]:
    if not imu:
        return None
    return {
        "samples": int(imu.get("samples", 0)),
        "elapsed_sec": float(imu.get("window_sec", 0.0)),
        "hz": float(imu.get("achieved_hz", 0.0)),
        "nominal_hz": float(imu.get("configured_hz", 0.0)),
        "mean_dt_ms": _ms(imu.get("interval_mean_us")),
        "p50_dt_ms": _ms(imu.get("interval_p50_us")),
        "p95_dt_ms": _ms(imu.get("interval_p95_us")),
        "p99_dt_ms": _ms(imu.get("interval_p99_us")),
        "max_dt_ms": _ms(imu.get("interval_max_us")),
        "late": int(imu.get("gaps_ge_2x", 0)),
        "reads": int(imu.get("samples", 0)),
        "mean_dur_ms": _ms(imu.get("read_mean_us")),
        "max_dur_ms": _ms(imu.get("read_max_us")),
    }


class EncoderTrackerProxy:
    """Encoder travel and zeroing adapter using published data and daemon commands."""

    def __init__(self, proxy):
        self._proxy = proxy

    def sample_travel(self) -> Optional[dict]:
        return self._proxy.latest_encoder()

    def zero(self):
        return self._proxy.reset_encoder_zero()


class NativeSensorHubProxy:
    def __init__(
        self,
        *,
        prefix: str = "robosense",
        client=None,
        rs=None,
        proximity_enable: bool = True,
        distance_array_enable: bool = True,
    ):
        if rs is None:
            import robosense_py as rs  # type: ignore  # built from robosense/, not a requirements.txt package
        self._rs = rs
        self._prefix = prefix
        self._client = client if client is not None else rs.Client()
        self.proximity_enable = bool(proximity_enable)
        self.distance_array_enable = bool(distance_array_enable)

        self._heading_cursor = 0.0
        self._imu_epoch: Optional[int] = None
        # Tip events from before this proxy existed are not replayed.
        _, self._tip_cursor, _ = rs.since("tip", 1 << 62, prefix)
        # proximity_rate_stats() keeps its own window from the stream itself, so the 1 Hz sensors
        # line does not reset the daemon's stats window that the i2c line reads.
        self._prox_cursor = 0
        self._prox_last_ts: Optional[float] = None
        self._prox_dts: List[float] = []
        self._stats_cache: Optional[dict] = None
        self._stats_reset_pending = False
        self._servo_up: Optional[bool] = None
        self._flow_state: Optional[Dict[str, Any]] = None
        self._status_stats_ts = 0.0

        self.encoder_tracker = EncoderTrackerProxy(self)
        self.servo_hat = NativeServoHat(self._client)

    @property
    def slot_name(self) -> str:
        """The vision child's name for the daemon's 8x8 stream (vision_proc.ROBOSENSE_SENSOR_SOURCE)."""
        return "robosense:" + self._prefix

    # ---- transport -------------------------------------------------------------------------

    def _latest(self, stream: str) -> Optional[dict]:
        return self._rs.latest(stream, self._prefix)

    @staticmethod
    def _age_of(sample: Optional[dict]) -> Optional[float]:
        """Age from the sample's OWN timestamp. Never trust an age computed elsewhere."""
        if not sample:
            return None
        ts = sample.get("ts")
        if ts is None:
            return None
        return max(0.0, monotonic() - float(ts))

    def _call(self, label: str, fn, *args):
        try:
            return fn(*args)
        except Exception as err:
            logger.error("robosense %s failed: %s", label, err)
            return None

    # ---- IMU -------------------------------------------------------------------------------

    def latest_imu(self):
        return self._latest("imu")

    def latest(self):
        return self.latest_imu()

    def latest_imu_age_sec(self):
        return self._age_of(self.latest_imu())

    def latest_age_sec(self):
        return self.latest_imu_age_sec()

    def pop_heading_delta_deg(self, max_abs_deg: float = 8.0) -> float:
        imu = self.latest_imu()
        if not imu:
            return 0.0
        epoch = int(imu.get("heading_epoch", 0))
        if epoch != self._imu_epoch:
            # First read, or the daemon zeroed the heading: difference from wherever it is now.
            first = self._imu_epoch is None
            self._imu_epoch = epoch
            self._heading_cursor = float(imu.get("heading_deg_total", 0.0)) if first else 0.0
        total = float(imu.get("heading_deg_total", 0.0))
        delta = total - self._heading_cursor
        if delta > max_abs_deg:
            delta = max_abs_deg
        elif delta < -max_abs_deg:
            delta = -max_abs_deg
        # Advance by exactly what was returned, leaving any remainder for the next call.
        self._heading_cursor += delta
        return delta

    def reset_imu_heading(self) -> bool:
        return self._call("reset_imu_heading", self._client.reset_imu_heading) is not None

    def recalibrate_imu(self) -> bool:
        return self._call("recalibrate_imu", self._client.recalibrate_imu) is not None

    def pop_tip_events(self) -> List[Dict[str, Any]]:
        events, self._tip_cursor, lost = self._rs.since("tip", self._tip_cursor, self._prefix)
        if lost:
            logger.warning("robosense: %d tip events overwritten before they were read", lost)
        return list(events)

    # ---- encoder ---------------------------------------------------------------------------

    def latest_encoder(self):
        return self._latest("encoder")

    def latest_encoder_age_sec(self):
        return self._age_of(self.latest_encoder())

    def reset_encoder_zero(self):
        # Synchronous: the daemon replies after the zero landed, with the zeroed sample.
        sample = self._call("reset_encoder_zero", self._client.reset_encoder_zero)
        return sample if sample is not None else self.latest_encoder()

    # ---- proximity -------------------------------------------------------------------------

    def latest_proximity(self):
        if not self.proximity_enable:
            return None
        return self._latest("proximity")

    def latest_proximities(self):
        prox = self.latest_proximity()
        if not prox:
            return {}
        return dict(prox.get("sensors") or {})

    def latest_proximity_age_sec(self):
        return self._age_of(self.latest_proximity())

    def proximity_diagnose_missing(self) -> str:
        """Which link broke when latest_proximity() is None or stale (navigation/controller.py)."""
        if not self.proximity_enable:
            return "proximity_disabled"
        reader = self._rs.reader("proximity", self._prefix)
        if reader is None:
            return "native:no_proximity_stream"
        if reader.rate_hz() <= 0.0:
            return "native:proximity_stream_disabled"
        if reader.heartbeat_age_sec() > 1.0:
            return "native:daemon_not_running"
        prox = reader.latest()
        if not prox:
            return "native:no_proximity_sample"
        if prox.get("ts") is None:
            return "proximity_sample_missing_ts"
        return "sample_present_but_aged_out"

    def refresh_proximity_now(self):
        return self.latest_proximity()

    def proximity_rate_stats(self, reset: bool = False):
        """SensorHub.proximity_rate_stats(): gaps between published samples, in seconds."""
        if not self.proximity_enable:
            return None
        samples, self._prox_cursor, _lost = self._rs.since("proximity", self._prox_cursor, self._prefix)
        for sample in samples:
            if not sample:
                continue
            ts = float(sample.get("poll_ts", sample.get("ts", 0.0)))
            if self._prox_last_ts is not None and ts > self._prox_last_ts:
                self._prox_dts.append(ts - self._prox_last_ts)
            self._prox_last_ts = ts
        dts = self._prox_dts
        span = sum(dts)
        out = {
            "samples": len(dts),
            "hz": (len(dts) / span) if span > 0 else 0.0,
            "mean_dt": (span / len(dts)) if dts else 0.0,
            "max_dt": max(dts) if dts else 0.0,
        }
        if reset:
            self._prox_dts = []
        return out

    # ---- 8x8 ToF ---------------------------------------------------------------------------

    def latest_distance_array(self):
        if not self.distance_array_enable:
            return None
        return self._latest("distance_array")

    def latest_distance_array_age_sec(self):
        return self._age_of(self.latest_distance_array())

    def refresh_distance_array_now(self):
        return self.latest_distance_array()

    # ---- optical flow (PMW3901 on SPI; only when the robot's robosense TOML enables it) --------

    def latest_optical_flow(self):
        return self._latest("optical_flow")

    def latest_optical_flow_age_sec(self):
        return self._age_of(self.latest_optical_flow())

    def optical_flow_since(self, cursor: int):
        """(samples after `cursor`, new cursor, lost). Nothing (and the cursor back) without a stream."""
        return self._rs.since("optical_flow", cursor, self._prefix)

    def optical_flow_state(self) -> Optional[Dict[str, Any]]:
        """The daemon's view of the flow sensor (enabled, up, down_reason, squal, ...), or None when it
        is not enabled in this robot's config. Read from the same cached stats reply as the servo state."""
        self._refresh_status_stats()
        return self._flow_state

    # ---- battery ---------------------------------------------------------------------------

    def latest_battery(self):
        return self._latest("battery")

    def latest_battery_age_sec(self):
        return self._age_of(self.latest_battery())

    # ---- aggregate -------------------------------------------------------------------------

    def latest_snapshot(self):
        imu = self.latest_imu()
        encoder = self.latest_encoder()
        battery = self.latest_battery()
        proximity = self.latest_proximity()
        distance_array = self.latest_distance_array()
        if all(v is None for v in (imu, encoder, battery, proximity, distance_array)):
            return None
        # SensorHub's seq grows with each new encoder, floor, 8x8 or battery sample, and
        # mapping/runtime.py and mapping/motion_estimator.py act on a snapshot only when it grows.
        # The newest of those samples' monotonic stamps (in µs) grows the same way.
        samples = (encoder, proximity, distance_array, battery)
        stamps = [float(s["ts"]) for s in samples if s and s.get("ts") is not None]
        return {
            "seq": int(max(stamps) * 1e6) if stamps else 0,
            "ts": monotonic(),
            "imu": imu,
            "imu_age_sec": self._age_of(imu),
            "encoder": encoder,
            "encoder_age_sec": self._age_of(encoder),
            "proximity": proximity,
            "proximity_age_sec": self._age_of(proximity),
            "distance_array": distance_array,
            "distance_array_age_sec": self._age_of(distance_array),
            "battery": battery,
            "battery_age_sec": self._age_of(battery),
        }

    # ---- sensor status ---------------------------------------------------------------------

    def _refresh_status_stats(self) -> None:
        """Servo and flow sensor state from a stats reply, at most every 2 s (no window reset)."""
        now = monotonic()
        if self._servo_up is not None and now - self._status_stats_ts < 2.0:
            return
        reply = self._call("stats", self._client.stats, False) or {}
        self._servo_up = bool(reply.get("servo_up"))
        flow = reply.get("optical_flow")
        self._flow_state = dict(flow) if isinstance(flow, dict) and flow.get("enabled") else None
        self._status_stats_ts = now

    def sensor_status(self, stale_sec: float) -> Dict[str, bool]:
        """Is each sensor device working? {"L", "R", "ENC", "IMU", "8x8", "SRV"[, "FLOW"]} -> True/False. A
        stream device works while its sample is fresh (stale_sec) and not a failed read; the floor pair's
        out-of-range readings still count as working. The servo board works while the daemon brought it
        up. FLOW (the SPI optical flow sensor) is listed only when the robot's robosense TOML enables it,
        and works while the daemon has it up and its samples are fresh."""
        def fresh(sample):
            age = self._age_of(sample)
            return age is not None and age <= stale_sec

        prox = self.latest_proximities()
        out = {}
        for key, side in (("L", "left"), ("R", "right")):
            s = prox.get(side)
            out[key] = bool(s) and fresh(s) and int(s.get("status", -1)) >= 0
        out["ENC"] = fresh(self.latest_encoder())
        out["IMU"] = fresh(self.latest_imu())
        da = self.latest_distance_array()
        out["8x8"] = da is not None and fresh(da) and bool(da.get("valid"))
        self._refresh_status_stats()
        out["SRV"] = bool(self._servo_up)
        if self._flow_state is not None:
            out["FLOW"] = bool(self._flow_state.get("up")) and fresh(self.latest_optical_flow())
        return out

    # ---- stats -----------------------------------------------------------------------------

    def _stats(self, reset: bool) -> Optional[dict]:
        """One daemon stats reply per telemetry window, as SensorHubProxy._stat(): the first
        stream asked with reset=True closes the daemon's window, the rest of that line read the
        same reply, and i2c_rate_stats() (read last) clears the pending flag."""
        if reset and self._stats_reset_pending and self._stats_cache is not None:
            return self._stats_cache
        reply = self._call("stats", self._client.stats, bool(reset))
        if reset:
            self._stats_reset_pending = True
        self._stats_cache = reply
        return reply

    def _task(self, reply: Optional[dict], name: str) -> Optional[dict]:
        for t in (reply or {}).get("tasks") or []:
            if t.get("name") == name:
                return t
        return None

    def imu_rate_stats(self, reset: bool = False):
        norm = _imu_norm((self._stats(reset) or {}).get("imu"))
        if norm is None:
            return None
        # ICM20948Reader.imu_rate_stats() names for the fields consumers read.
        return {**norm, "achieved_hz": norm["hz"], "gaps_ge_20ms": norm["late"], "errors": 0}

    def encoder_rate_stats(self, reset: bool = False):
        return _task_norm(self._task(self._stats(reset), "encoder"))

    def battery_rate_stats(self, reset: bool = False):
        return _task_norm(self._task(self._stats(reset), "battery"))

    def i2c_rate_stats(self, reset: bool = False):
        reply = self._stats(reset)
        if reset:
            self._stats_reset_pending = False
        if reply is None:
            return None
        out = {
            "imu": _imu_norm(reply.get("imu")),
            "enc": _task_norm(self._task(reply, "encoder")),
            "batt": _task_norm(self._task(reply, "battery")),
            "prox": _task_norm(self._task(reply, "proximity")),
            "tof": _tof_norm(reply.get("distance_array")),
            "tofchk": self._tof_check(reply),
        }
        sides = reply.get("proximity") or {}
        for key, name in (("proxL", "left"), ("proxR", "right")):
            side = sides.get(name)
            if side:
                out[key] = _reads_norm(
                    int(side.get("readings", 0)) + int(side.get("not_ready", 0)),
                    side.get("read_mean_us"),
                    side.get("read_max_us"),
                )
        return out

    @staticmethod
    def _tof_check(reply: Optional[dict]) -> Optional[dict]:
        tof = (reply or {}).get("distance_array")
        if not tof:
            return None
        return _reads_norm(int(tof.get("checks", 0)), tof.get("check_mean_us"), tof.get("check_max_us"))

    def distance_array_rate_stats(self, reset: bool = False):
        return _tof_norm((self._stats(reset) or {}).get("distance_array"))

    def distance_array_txn_stats(self, reset: bool = False):
        # Frames are read in fixed chunks with the IMU served between them; no per-transaction
        # bus-lock accounting exists to report.
        return None

    def distance_array_check_rate_stats(self, reset: bool = False):
        return self._tof_check(self._stats(reset))

    def canary_rate_stats(self, reset: bool = False):
        return None

    def cmd_rate_stats(self, reset: bool = False):
        return None

    def cmd_lock_rate_stats(self, reset: bool = False):
        return None

    def cmd_name_stats(self, reset: bool = False):
        return None

    def bus_hold_stats(self, reset: bool = False):
        # One thread owns the bus in the daemon; there is no lock to attribute holds to.
        return {"holds": 0}

    # ---- lifecycle -------------------------------------------------------------------------

    def start(self) -> bool:
        return True

    def stop(self, timeout_sec: float = 1.0) -> None:
        pass

    def wait_for_data(self, timeout_sec: float = 20.0) -> bool:
        deadline = monotonic() + timeout_sec
        while monotonic() < deadline:
            if self.latest_imu() is not None or self.latest_encoder() is not None:
                return True
            sleep(0.1)
        logger.error("robosense published nothing within %.0fs -- sensors will read stale", timeout_sec)
        return False

    def is_publishing(self, max_age_sec: float = 5.0) -> bool:
        for stream in ("imu", "encoder"):
            reader = self._rs.reader(stream, self._prefix)
            if reader is not None and reader.heartbeat_age_sec() <= max_age_sec:
                return True
        return False

    def build_hub_state(self) -> Dict[str, Any]:
        return {"backend": "native", "publishing": self.is_publishing()}
