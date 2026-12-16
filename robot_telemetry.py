# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import os
from threading import Event, Thread
from time import monotonic, sleep

from config import (
    BALANCE_TELEMETRY_ENABLE,
    IMU_GYRO_LSB_PER_DPS,
    TELEMETRY_BALANCE_EVERY_SEC,
)
from cpu_health import format_cpu_status, get_cpu_status
from cpu_usage import CpuUsageSampler
from drivers.rate_stats import format_stats as format_rate_stats
from drivers.tilt import TIP_ABNORMAL, TIP_UNKNOWN
from drivers.tof_status import VALID_TARGET_STATUSES
from gc_probe import format_gc_stats, get_gc_probe
from mem_health import format_mem_status, get_mem_status
from robot_logging import get_logger

telemetry_logger = get_logger("telemetry")
sensor_logger = get_logger("sensors")


def publish_runtime_telemetry(telemetry, main_state, snapshot, uptime_start_ts):
    telemetry.publish(
        "robot_runtime",
        {
            "loops_per_sec": float(snapshot["loops_per_sec"]),
            "commands_per_sec": float(snapshot["commands_per_sec"]),
            "window_sec": float(snapshot["window_sec"]),
            "uptime_sec": int(monotonic() - uptime_start_ts),
            "queue_size": int(telemetry.stats()["queue_size"]),
            "dropped_points": int(telemetry.stats()["dropped_points"]),
            "failed_flushes": int(telemetry.stats()["failed_flushes"]),
        },
        tags={"state": str(main_state)},
    )


def publish_imu_telemetry(telemetry, imu_reader, main_state):
    imu_sample = imu_reader.latest()
    if imu_sample is None:
        return
    # The DMP reader computes its own rate (delta-yaw/dt each sample, already sign-corrected)
    # and puts it straight in latest() -- it has no gz register to derive one from. The raw
    # reader has no such key, so this falls back to the gz-based calc unchanged for that path.
    # Before this, DMP mode silently published heading_rate_dps=0.0 always (gz defaults to 0),
    # even mid-spin. (2026-08-05)
    if "heading_rate_dps" in imu_sample:
        heading_rate_dps = float(imu_sample["heading_rate_dps"])
    else:
        heading_rate_dps = 0.0
        if float(IMU_GYRO_LSB_PER_DPS) > 0.0:
            heading_rate_dps = (
                float(imu_sample.get("gz", 0.0)) - float(imu_sample.get("gz_bias_raw", 0.0))
            ) / float(IMU_GYRO_LSB_PER_DPS)
    sample_age_sec = imu_reader.latest_age_sec()
    telemetry.publish(
        "imu",
        {
            # heading_deg_total is the free-running integral -- the real orientation. The
            # driver also has "heading_deg", but that key is a consuming accumulator drained
            # to 0 by nav/motion-estimator polls (pop_heading_delta_deg), so it sawtooths and
            # is not a valid orientation signal for a time-series dashboard. (2026-09-14)
            "heading_deg": float(imu_sample.get("heading_deg_total", 0.0)),
            "heading_rate_dps": float(heading_rate_dps),
            "sample_age_sec": float(sample_age_sec if sample_age_sec is not None else -1.0),
            "sample_dt_sec": float(imu_sample.get("dt", 0.0)),
            "ax_raw": int(imu_sample.get("ax", 0)),
            "ay_raw": int(imu_sample.get("ay", 0)),
            "az_raw": int(imu_sample.get("az", 0)),
            "gx_raw": int(imu_sample.get("gx", 0)),
            "gy_raw": int(imu_sample.get("gy", 0)),
            "gz_raw": int(imu_sample.get("gz", 0)),
            "mx_raw": int(imu_sample.get("mx", 0)),
            "my_raw": int(imu_sample.get("my", 0)),
            "mz_raw": int(imu_sample.get("mz", 0)),
            "gz_bias_raw": float(imu_sample.get("gz_bias_raw", 0.0)),
            # Only present when IMU_STATIONARY_ENABLE is on (audits/2026-09-20-heading.md option
            # 1) -- absent (reads as the given defaults) otherwise, same posture as the DMP-only
            # quaternion fields below.
            "bias_stationary": 1 if bool(imu_sample.get("stationary", False)) else 0,
            "bias_needs_recal": 1 if bool(imu_sample.get("bias_needs_recal", False)) else 0,
            "bias_stale_sec": float(imu_sample.get("bias_stale_sec", 0.0)),
            # Only meaningful under IMU_USE_DMP (drivers/icm20948_dmp_reader.py); the raw gyro
            # path has no quaternion, and these read as an all-zero (invalid, unambiguous "not
            # available") quaternion under that path rather than a plausible-looking identity
            # one. (2026-08-05)
            "q0": float(imu_sample.get("q0", 0.0)),
            "q1": float(imu_sample.get("q1", 0.0)),
            "q2": float(imu_sample.get("q2", 0.0)),
            "q3": float(imu_sample.get("q3", 0.0)),
            # Die temp (degC), DMP path only. Lets IMU_DMP_YAW_SCALE's fixed 1.014 correction be
            # checked against real spin data across temperature instead of assumed constant. (2026-08-05)
            "temp_c": float(imu_sample.get("temp_c", 0.0)),
            "error_count": int(imu_sample.get("error_count", 0)),
            # Tip-over detection (report-only). tilt_deg is measured against the upright reference;
            # tip_code is the numeric state, per drivers.tilt.TIP_CODES:
            #   -1 unknown  0 upright  1 tilted  2 on_back  3 on_front  4 left_side  5 right_side
            #    6 inverted
            # Query "when was it tipped" as `tip_code > 0` (or `tilt_deg > IMU_TILT_TIPPED_MIN_DEG`).
            "tilt_deg": float(imu_sample.get("tilt_deg", 0.0)),
            "tip_code": int(imu_sample.get("tip_code", -1)),
            "tip_ok": 1 if bool(imu_sample.get("tip_ok", False)) else 0,
        },
        # DO NOT add tip_state (or any new label) as a tag here. An InfluxDB tag is part of the
        # series key, so every added tag multiplies EVERY field in this measurement into one series
        # per value -- ax_raw, ay_raw, gz_raw, heading_deg and the rest all fork, and existing
        # dashboard panels fragment into "ay_raw upright" / "ay_raw unknown" / ... It also compounds
        # with the `state` tag already here (main states x tip states per field). tip_state was
        # briefly a tag on 2026-07-30 and was removed on 2026-07-31 for exactly this reason: the
        # cardinality is small, but the series-splitting is what actually hurts. Use the numeric
        # tip_code field instead. (2026-07-31)
        tags={"state": str(main_state)},
    )


def publish_encoder_telemetry(telemetry, encoder_sample, main_state):
    if encoder_sample is None:
        return
    telemetry.publish(
        "encoders",
        {
            "left_ticks": int(encoder_sample.get("left_ticks", 0)),
            "right_ticks": int(encoder_sample.get("right_ticks", 0)),
            "left_inches": float(encoder_sample.get("left_inches", 0.0)),
            "right_inches": float(encoder_sample.get("right_inches", 0.0)),
            "avg_inches": float(encoder_sample.get("avg_inches", 0.0)),
            "avg_abs_inches": float(encoder_sample.get("avg_abs_inches", 0.0)),
        },
        tags={"state": str(main_state)},
    )


def publish_balance_telemetry(
    telemetry,
    main_state,
    *,
    pitch_deg: float,
    pitch_rate_dps: float,
    accel_x_g: float,
    theta_eff_deg: float,
    applied_left: float,
    applied_right: float,
):
    """Documentation/BALANCE_PLAN.md Phase 1/2: theta_eff and its inputs, at (near) control-loop rate.

    REPORT ONLY, same posture as `publish_imu_telemetry`'s tip-over fields -- nothing here gates
    motion. The estimators themselves live in `navigation.controller.NavigationController` (Phase
    2's approach governor reads them live, every tick, so they cannot be owned by a telemetry-only
    loop that only runs when `BALANCE_TELEMETRY_ENABLE` is on) -- this function only shapes the
    controller's already-computed `get_balance_state()` snapshot for InfluxDB.
    """
    telemetry.publish(
        "balance",
        {
            "pitch_deg": float(pitch_deg),
            "pitch_rate_dps": float(pitch_rate_dps),
            "accel_x_g": float(accel_x_g),
            "theta_eff_deg": float(theta_eff_deg),
            "applied_left": float(applied_left),
            "applied_right": float(applied_right),
        },
        tags={"state": str(main_state)},
    )


def publish_tof_telemetry(telemetry, mode_label, sensor_name, reading, edge_threshold_cm):
    if reading is None:
        return
    telemetry.publish(
        "proximity",
        {
            "distance_cm": float(reading.get("distance_cm", -1.0)),
            "status": int(reading.get("status", -1)),
            "valid": 1 if bool(reading.get("valid", False)) else 0,
            "edge_threshold_cm": float(edge_threshold_cm),
        },
        tags={"mode": str(mode_label), "sensor": str(sensor_name)},
    )


def publish_proximity_telemetry(telemetry, mode_label, proximity_sample, edge_threshold_cm):
    if proximity_sample is None:
        return
    sensors = proximity_sample.get("sensors") or {}
    if sensors:
        for sensor_name, reading in sorted(sensors.items()):
            publish_tof_telemetry(telemetry, mode_label, sensor_name, reading, edge_threshold_cm)
        return
    sensor_name = str(proximity_sample.get("sensor", "front"))
    publish_tof_telemetry(telemetry, mode_label, sensor_name, proximity_sample, edge_threshold_cm)


def publish_distance_array_telemetry(telemetry, main_state, distance_array_sample):
    if distance_array_sample is None:
        return
    fields = {
        "resolution": int(distance_array_sample.get("resolution", 0)),
        "valid": 1 if bool(distance_array_sample.get("valid", False)) else 0,
        "valid_zones": int(distance_array_sample.get("valid_zones", 0)),
        "min_distance_mm": int(distance_array_sample.get("min_distance_mm", -1)),
        "max_distance_mm": int(distance_array_sample.get("max_distance_mm", -1)),
    }
    distances = list(distance_array_sample.get("distance_mm", []) or [])
    statuses = list(distance_array_sample.get("target_status", []) or [])
    for idx, value in enumerate(distances):
        status = int(statuses[idx]) if idx < len(statuses) else -1
        zone_value = int(value) if status in VALID_TARGET_STATUSES and int(value) >= 0 else -1
        fields[f"zone_{idx:02d}_mm"] = zone_value
    telemetry.publish(
        "vl53l5cx",
        fields,
        tags={
            "state": str(main_state),
            "sensor": str(distance_array_sample.get("sensor", "vl53l5cx")),
        },
    )


def publish_battery_telemetry(telemetry, main_state, battery_sample):
    if battery_sample is None:
        return
    telemetry.publish(
        "battery",
        {
            "voltage_v": float(battery_sample.get("voltage_v", 0.0)),
            "voltage_raw_v": float(battery_sample.get("voltage_raw_v", 0.0)),
            "current_a": float(battery_sample.get("current_a", 0.0)),
            "power_w": float(battery_sample.get("power_w", 0.0)),
            "percent": float(battery_sample.get("percent") or -1.0),
            "valid": 1 if bool(battery_sample.get("valid", False)) else 0,
        },
        tags={"state": str(main_state)},
    )


def publish_cpu_telemetry(telemetry, cpu_status):
    if cpu_status is None:
        return
    temp_c = cpu_status.get("temp_c")
    telemetry.publish(
        "cpu",
        {
            "temp_c": float(temp_c) if temp_c is not None else -1.0,
            "throttled_raw": int(cpu_status.get("throttled_raw") or 0),
            "under_voltage_now": 1 if cpu_status.get("under_voltage_now") else 0,
            "freq_capped_now": 1 if cpu_status.get("freq_capped_now") else 0,
            "throttled_now": 1 if cpu_status.get("throttled_now") else 0,
            "temp_limit_now": 1 if cpu_status.get("temp_limit_now") else 0,
            "under_voltage_occurred": 1 if cpu_status.get("under_voltage_occurred") else 0,
            "freq_capped_occurred": 1 if cpu_status.get("freq_capped_occurred") else 0,
            "throttled_occurred": 1 if cpu_status.get("throttled_occurred") else 0,
            "temp_limit_occurred": 1 if cpu_status.get("temp_limit_occurred") else 0,
        },
    )


def publish_mem_telemetry(telemetry, mem_status):
    if mem_status is None:
        return
    used_percent = mem_status.get("used_percent")
    telemetry.publish(
        "mem",
        {
            "total_mb": float(mem_status.get("total_mb") or -1.0),
            "available_mb": float(mem_status.get("available_mb") or -1.0),
            "free_mb": float(mem_status.get("free_mb") or -1.0),
            "used_mb": float(mem_status.get("used_mb") or -1.0),
            "used_percent": float(used_percent) if used_percent is not None else -1.0,
        },
    )


def publish_cpu_usage_telemetry(telemetry, usage):
    if usage is None:
        return
    fields = {"avg": float(usage["avg"]), "avg_1m": float(usage["avg_1m"])}
    for idx, pct in enumerate(usage["cores"]):
        fields["core%d" % idx] = float(pct)
    telemetry.publish("cpu_usage", fields)


def log_imu_sample(imu_reader):
    imu_sample = imu_reader.latest()
    if imu_sample is None:
        return
    sample_age_sec = imu_reader.latest_age_sec()
    sensor_logger.telemetry(
        "imu age=%.3fs gz=%s bias=%.1f heading=%.1f heading_total=%.1f err=%s",
        sample_age_sec if sample_age_sec is not None else -1.0,
        imu_sample.get("gz", 0),
        imu_sample.get("gz_bias_raw", 0.0),
        imu_sample.get("heading_deg", 0.0),
        imu_sample.get("heading_deg_total", 0.0),
        imu_sample.get("error_count", 0),
    )


def log_encoder_sample(encoder_sample):
    if encoder_sample is None:
        return
    sensor_logger.telemetry(
        "encoders left_ticks=%s right_ticks=%s left_in=%.3f right_in=%.3f avg_in=%.3f",
        encoder_sample.get("left_ticks", 0),
        encoder_sample.get("right_ticks", 0),
        float(encoder_sample.get("left_inches", 0.0)),
        float(encoder_sample.get("right_inches", 0.0)),
        float(encoder_sample.get("avg_inches", 0.0)),
    )


def log_drive_encoder_sample(encoder_sample, request_drive, applied_drive):
    if encoder_sample is None:
        return
    sensor_logger.telemetry(
        (
            "encoders drive left_ticks=%s right_ticks=%s left_in=%.3f right_in=%.3f avg_in=%.3f "
            "req_left=%.2f req_right=%.2f app_left=%.2f app_right=%.2f"
        ),
        encoder_sample.get("left_ticks", 0),
        encoder_sample.get("right_ticks", 0),
        float(encoder_sample.get("left_inches", 0.0)),
        float(encoder_sample.get("right_inches", 0.0)),
        float(encoder_sample.get("avg_inches", 0.0)),
        float(request_drive.get("left", 0.0)),
        float(request_drive.get("right", 0.0)),
        float(applied_drive.get("left", 0.0)),
        float(applied_drive.get("right", 0.0)),
    )


def log_balance_sample(balance_sample: dict, applied_left: float, applied_right: float):
    """Documentation/BALANCE_PLAN.md Phase 1: local journal line for theta_eff, for a hands-on validation
    session where checking InfluxDB/Grafana mid-drive isn't practical. Gated by
    LOG_BALANCE_EVERY_SEC, independent of the InfluxDB publish cadence."""
    sensor_logger.telemetry(
        "balance pitch_deg=%.2f pitch_rate_dps=%.1f accel_x_g=%.3f theta_eff_deg=%.2f app_left=%.2f app_right=%.2f",
        float(balance_sample.get("pitch_deg", 0.0)),
        float(balance_sample.get("pitch_rate_dps", 0.0)),
        float(balance_sample.get("accel_x_g", 0.0)),
        float(balance_sample.get("theta_eff_deg", 0.0)),
        float(applied_left),
        float(applied_right),
    )


def log_proximity_sample(reading):
    if reading is None:
        return
    distance = float(reading.get("distance_cm", -1.0))
    range_status = int(reading.get("status", -1))
    range_valid = bool(reading.get("valid", False))
    sensor_name = str(reading.get("sensor", "front"))
    sensor_details = reading.get("sensors") or {}
    if isinstance(sensor_details, dict) and sensor_details:
        parts = []
        for name in sorted(sensor_details.keys()):
            sample = sensor_details[name]
            parts.append(
                "{}:{:.2f}/s{}/v{}".format(
                    name,
                    float(sample.get("distance_cm", -1.0)),
                    int(sample.get("status", -1)),
                    bool(sample.get("valid", False)),
                )
            )
        sensor_logger.telemetry("proximity sensor=[%s]", ", ".join(parts))
        return
    sensor_logger.telemetry(
        "proximity sensor=%s distance_cm=%.2f status=%s valid=%s",
        sensor_name,
        distance,
        range_status,
        range_valid,
    )


def log_distance_array_sample(distance_array_sample):
    if distance_array_sample is None:
        return
    sensor_logger.telemetry(
        "vl53l5cx sensor=%s valid=%s zones=%s/%s min_mm=%s max_mm=%s",
        distance_array_sample.get("sensor", "vl53l5cx"),
        bool(distance_array_sample.get("valid", False)),
        int(distance_array_sample.get("valid_zones", 0)),
        int(distance_array_sample.get("resolution", 0)),
        int(distance_array_sample.get("min_distance_mm", -1)),
        int(distance_array_sample.get("max_distance_mm", -1)),
    )


def log_battery_sample(battery_sample):
    if battery_sample is None:
        return
    percent = battery_sample.get("percent")
    sensor_logger.telemetry(
        "battery voltage=%.2fV raw=%.2fV current=%.3fA power=%.2fW percent=%s",
        float(battery_sample.get("voltage_v", 0.0)),
        float(battery_sample.get("voltage_raw_v", 0.0)),
        float(battery_sample.get("current_a", 0.0)),
        float(battery_sample.get("power_w", 0.0)),
        ("%.0f%%" % float(percent)) if percent is not None else "?",
    )


def log_cpu_sample(cpu_status):
    if cpu_status is None:
        return
    sensor_logger.telemetry("%s", format_cpu_status(cpu_status))


def log_mem_sample(mem_status):
    if mem_status is None:
        return
    sensor_logger.telemetry("%s", format_mem_status(mem_status))


def log_tip_events(imu_reader):
    """One journal line per COMMITTED tip-state transition -- never per tick.

    Logged at info (not telemetry) level because a tip-over is an event, not a periodic sample, and
    it should survive LOG_ENABLE_TELEMETRY=False. Report-only: nothing acts on this. (2026-07-30)
    """
    if not hasattr(imu_reader, "pop_tip_events"):
        return
    for event in imu_reader.pop_tip_events() or []:
        to_state = str(event.get("to", TIP_UNKNOWN))
        message = "tip %s -> %s tilt=%.1f held=%.1fs fx=%.2f fy=%.2f fz=%.2f" % (
            event.get("from", TIP_UNKNOWN),
            to_state,
            float(event.get("tilt_deg", 0.0)),
            float(event.get("held_sec", 0.0)),
            float(event.get("fx", 0.0)),
            float(event.get("fy", 0.0)),
            float(event.get("fz", 0.0)),
        )
        if to_state in TIP_ABNORMAL:
            sensor_logger.warning("%s", message)
        else:
            sensor_logger.info("%s", message)


def log_sensors_combined(
    imu_reader, encoder_sample, proximity_sample, distance_array_sample, sensor_hub=None, battery_sample=None
):
    """One consolidated [TELEMETRY][sensors] line at the log cadence, so the journal shows a single
    line per tick instead of one per sensor stream (imu+enc+prox+tof). InfluxDB publishing is
    unchanged and stays on its own faster cadence. (2026-07-24)"""
    parts = []
    if imu_reader is not None:
        imu_sample = imu_reader.latest()
        if imu_sample is not None:
            age = imu_reader.latest_age_sec()
            parts.append(
                "imu(age=%.3f gz=%s bias=%.1f hd=%.1f tip=%s tilt=%.1f err=%s)"
                % (
                    age if age is not None else -1.0,
                    imu_sample.get("gz", 0),
                    imu_sample.get("gz_bias_raw", 0.0),
                    imu_sample.get("heading_deg", 0.0),
                    imu_sample.get("tip_state", TIP_UNKNOWN),
                    float(imu_sample.get("tilt_deg", 0.0)),
                    imu_sample.get("error_count", 0),
                )
            )
    if encoder_sample is not None:
        parts.append(
            "enc(L=%.2f R=%.2f avg=%.2f)"
            % (
                float(encoder_sample.get("left_inches", 0.0)),
                float(encoder_sample.get("right_inches", 0.0)),
                float(encoder_sample.get("avg_inches", 0.0)),
            )
        )
    if proximity_sample is not None:
        details = proximity_sample.get("sensors") or {}
        if isinstance(details, dict) and details:
            prox = " ".join(
                "%s=%.1f/v%s"
                % (name, float(details[name].get("distance_cm", -1.0)), bool(details[name].get("valid", False)))
                for name in sorted(details)
            )
            # age/max_dt are the SAFETY numbers, not decoration: the forward gate has only ~10cm of
            # standoff, so one long gap is the whole detection window. Measured 2026-08-01 at
            # 300-330ms while proximity shared a thread with the 8x8. (See _run_proximity.)
            if sensor_hub is not None:
                try:
                    age = sensor_hub.latest_proximity_age_sec()
                    rate = sensor_hub.proximity_rate_stats(reset=True)
                except Exception:
                    age, rate = None, None
                if rate is not None:
                    prox += " age=%.3f hz=%.1f max_dt=%.3f" % (
                        float(age) if age is not None else -1.0,
                        float(rate.get("hz", 0.0)),
                        float(rate.get("max_dt", 0.0)),
                    )
            parts.append("prox(%s)" % prox)
    if distance_array_sample is not None:
        parts.append(
            "tof(valid=%s zones=%s/%s min=%s)"
            % (
                bool(distance_array_sample.get("valid", False)),
                int(distance_array_sample.get("valid_zones", 0)),
                int(distance_array_sample.get("resolution", 0)),
                int(distance_array_sample.get("min_distance_mm", -1)),
            )
        )
    if battery_sample is not None:
        percent = battery_sample.get("percent")
        parts.append(
            "batt(v=%.2f raw=%.2f i=%.3f p=%.2f pct=%s)"
            % (
                float(battery_sample.get("voltage_v", 0.0)),
                float(battery_sample.get("voltage_raw_v", 0.0)),
                float(battery_sample.get("current_a", 0.0)),
                float(battery_sample.get("power_w", 0.0)),
                ("%.0f" % float(percent)) if percent is not None else "?",
            )
        )
    if parts:
        sensor_logger.telemetry("sensors %s", " ".join(parts))


def log_i2c_rates(sensor_hub, main_state=None, is_driving=None):
    """One `[TELEMETRY][i2c]` line per window covering every stream on the shared bus.

    Exists because until 2026-08-02 only two of the four I2C streams were instrumented at all (IMU
    and proximity), so "is there still latency on the bus?" could not be answered for the encoder or
    the 8x8 -- the two most likely to be starved and the two whose starvation shows up as motion
    error rather than as a log line.

    Read it as three columns for every stream (`imu`/`enc`/`prox`/`tof`). Cadence
    (`hz/mean/p95/max/late`) says whether a stream kept its schedule; `rd=mean/max` is the WHOLE
    read call (queue-wait for the bus lock + actually holding it + any non-locked Python in the same
    call -- for prox that also covers both sensors in the pair, for tof it covers
    `get_ranging_data()`'s decode too); `wt=mean/max` is only the queue-wait portion, taken from
    `drivers/i2c_mutex.py`'s own wait/call split; `cl=mean/max`, where present (all four streams as
    of 2026-08-26), is the complementary after-lock portion -- the real transfer time -- also read
    directly off that split rather than derived as `rd - wt`, since `rd` also includes time outside
    the lock entirely. `state=`/`drive=` are on the line so an idle window and a driving window can
    be separated after the fact without correlating timestamps by hand. Every window is reset on
    read, so each line stands alone.
    """
    if sensor_hub is None:
        return
    # i2c_rate_stats() can genuinely return None -- SensorHubProxy._stat() does this whenever the
    # child's published payload hasn't landed yet or the "i2c" key is momentarily absent from it
    # (e.g. right after a restart) -- unlike every other stats dict read in this function, this one
    # was read with a bare stats.get(key) below and crashed the whole call. Found live 2026-09-09:
    # a recurring, intermittent "i2c rate log error: 'NoneType' object has no attribute 'get'".
    stats = sensor_hub.i2c_rate_stats(reset=True) or {}
    parts = []
    for key in ("tick", "canary", "imu", "enc", "prox", "tof", "batt"):
        if stats.get(key) is not None:
            parts.append("%s(%s)" % (key, format_rate_stats(stats[key])))
    # prox(...) above is both sensors SUMMED per refresh cycle; these two split it per sensor so a
    # slow/contended individual sensor can't hide behind the pair's combined number. No dt/hz here
    # (that's what the combined prox(...) is for) -- just the same rd=/wt=/cl= split, manually
    # rendered rather than via format_rate_stats() to skip the meaningless hz=0.0 prefix that would
    # otherwise show since these two never record dt=. (2026-08-26)
    for key in ("proxL", "proxR"):
        entry = stats.get(key)
        if entry is None or int(entry.get("reads", 0)) <= 0:
            continue
        text = "%s(rd=%.1f/%.1f" % (key, float(entry["mean_dur_ms"]), float(entry["max_dur_ms"]))
        if int(entry.get("waits", 0)) > 0:
            text += " wt=%.1f/%.1f" % (float(entry["mean_wait_ms"]), float(entry["max_wait_ms"]))
        if int(entry.get("extras", 0)) > 0:
            text += " cl=%.1f/%.1f" % (float(entry["mean_extra_ms"]), float(entry["max_extra_ms"]))
        parts.append(text + ")")
    # Where the 8x8's frame read goes: bus = inside i2c_rdwr, xfer = the whole chunked transfer
    # loop. tof rd= minus xfer is the ST library's pure-Python decode, which costs CPU but holds
    # nothing -- that difference is what tells a bus problem apart from a CPU one.
    for key in ("tofbus", "tofxfer", "tofcpu"):
        entry = stats.get(key)
        if entry is not None and int(entry.get("reads", 0)) > 0:
            parts.append(
                "%s(rd=%.1f/%.1f)" % (key, float(entry["mean_dur_ms"]), float(entry["max_dur_ms"]))
            )
    txn = stats.get("toftxn")
    if txn is not None and int(txn.get("frames", 0)) > 0:
        # n = chunks per frame; mean/max are per SINGLE transaction -- the real bound on how long
        # the 8x8 can block another reader in one go.
        parts.append(
            "toftxn(n=%.1f hold=%.1f/%.1f wt=%.1f)"
            % (
                float(txn["txns_per_frame"]),
                float(txn["mean_txn_ms"]),
                float(txn["max_txn_ms"]),
                float(txn["mean_wait_ms"]),
            )
        )
    check = stats.get("tofchk")
    if check is not None and int(check.get("reads", 0)) > 0:
        # Not-ready polls: no sample, but real bus transactions at >=25Hz.
        parts.append(
            "tofchk(n=%d rd=%.1f/%.1f)"
            % (int(check["reads"]), float(check["mean_dur_ms"]), float(check["max_dur_ms"]))
        )
    # Diagnostic for the IMU_POLL_HZ investigation (2026-08-25): the i2c-commands thread
    # (drivers/i2c_proc.py) is the lowest-priority SCHED_FIFO thread on the i2c child's core, so a
    # higher IMU rate could starve it enough to blow the parent's 500ms ack timeout (`did not ack
    # refresh_proximity_now`). wt= is queue time before the thread got to run (scheduling delay);
    # rd= is how long the command took once running.
    # A SEPARATE call, not `stats.get("cmd")` -- `cmd` is a sibling of the "i2c" dict `stats` IS
    # (see `_collect_stats` in drivers/i2c_proc.py), not a key inside it. Same reason bus_hold
    # below is its own call rather than read off `stats`.
    if hasattr(sensor_hub, "cmd_rate_stats"):
        cmd = sensor_hub.cmd_rate_stats(reset=True)
        if cmd is not None and int(cmd.get("reads", 0)) > 0:
            parts.append(
                "cmd(n=%d wt=%.1f/%.1f rd=%.1f/%.1f)"
                % (
                    int(cmd["reads"]),
                    float(cmd.get("mean_wait_ms", 0.0)),
                    float(cmd.get("max_wait_ms", 0.0)),
                    float(cmd["mean_dur_ms"]),
                    float(cmd["max_dur_ms"]),
                )
            )
    # cmd(...)'s rd= is measured AROUND every _BUS_LOCK acquire/release a command does internally
    # (e.g. one servo move = up to 4), so it cannot separate "queued behind another thread for the
    # bus lock" from "actually holding it doing real work" -- both just raise rd=. cmdlock(...) is
    # that breakdown: wt= is lock-wait summed across this window's commands' sub-transactions,
    # cl= is time actually holding the lock (the real smbus2/ioctl calls). oh= is what's left after
    # both of those -- the command was RUNNING but touching the lock at all, i.e. ordinary Python
    # between transactions that got preempted by the GIL. Without it, cmd's rd= and wt=+cl= here
    # didn't add up and the gap looked unexplained. (2026-08-26)
    if hasattr(sensor_hub, "cmd_lock_rate_stats"):
        cmdlock = sensor_hub.cmd_lock_rate_stats(reset=True)
        if cmdlock is not None and (int(cmdlock.get("reads", 0)) > 0 or int(cmdlock.get("waits", 0)) > 0):
            parts.append(
                "cmdlock(n=%d wt=%.1f/%.1f cl=%.1f/%.1f oh=%.1f/%.1f)"
                % (
                    int(cmdlock.get("waits", 0)),
                    float(cmdlock.get("mean_wait_ms", 0.0)),
                    float(cmdlock.get("max_wait_ms", 0.0)),
                    float(cmdlock.get("mean_dur_ms", 0.0)),
                    float(cmdlock.get("max_dur_ms", 0.0)),
                    float(cmdlock.get("mean_extra_ms", 0.0)),
                    float(cmdlock.get("max_extra_ms", 0.0)),
                )
            )
    # WHICH command actually ran, not just the aggregate timing -- cmd()/cmdlock() above cannot
    # tell "nine refresh_proximity_now calls this window" apart from "one slow servo_move", and
    # that ambiguity is exactly what hid unexplained idle-time command traffic once the 8x8 was
    # disabled. Sorted by count, most frequent first. (2026-08-26)
    if hasattr(sensor_hub, "cmd_name_stats"):
        names = sensor_hub.cmd_name_stats(reset=True)
        if names:
            ordered = sorted(names.items(), key=lambda kv: -kv[1])
            parts.append(
                "cmdnames(%s)" % " ".join("%s=%d" % (name, count) for name, count in ordered)
            )
    if not parts:
        return
    try:
        load1 = os.getloadavg()[0]
    except (OSError, AttributeError):
        load1 = -1.0
    # GC pauses are stop-the-world across every thread, so they belong on the same line as the
    # per-stream gaps they would explain.
    # Via the hub, not the module function: the bus lives in its own process now, so its hold
    # counters do too. Calling the imported module function here would read this process's copy,
    # which is permanently empty. Falls back for any hub that predates the method.
    if hasattr(sensor_hub, "bus_hold_stats"):
        hold = sensor_hub.bus_hold_stats(reset=True)
    else:
        hold = {}
    if int(hold.get("holds", 0)) > 0:
        parts.append(
            "hold(n=%d mean=%.2f max=%.1f by=%s)"
            % (
                int(hold["holds"]),
                float(hold["mean_hold_ms"]),
                float(hold["max_hold_ms"]),
                hold["max_hold_thread"] or "?",
            )
        )
    probe = get_gc_probe()
    if probe is not None:
        gc_text = format_gc_stats(probe.stats(reset=True))
        if gc_text:
            parts.append(gc_text)
    sensor_logger.telemetry(
        "i2c state=%s drive=%s load=%.2f %s",
        "?" if main_state is None else main_state,
        "?" if is_driving is None else int(bool(is_driving)),
        load1,
        " ".join(parts),
    )


def log_vision_rates(vision_proxy, main_state=None):
    """One `[TELEMETRY][vision]` line per window -- the stage-4 measurement harness (see
    config.py PROC_VISION_PROCESS and vision/vision_proc.py).

    Mirrors log_i2c_rates() above. `frame` is the only tracker with a real inter-sample gap (the
    end-to-end capture-to-capture period, i.e. the effective fps this process actually achieves), so
    it's the only one rendered with format_stats()'s hz=/late= columns. Every other tracker only
    measures one stage's DURATION (capture call, each detector, JPEG encode) -- rendered as
    `name(dur=mean/max)`, the same convention log_i2c_rates() uses above for tofbus/tofxfer/tofcpu.
    """
    if vision_proxy is None:
        return
    stats = vision_proxy.all_rate_stats(reset=True)
    if not stats:
        return
    parts = []
    frame_stats = stats.get("frame")
    if frame_stats is not None:
        parts.append("frame(%s)" % format_rate_stats(frame_stats))
    for key in ("capture", "apriltag", "face", "person", "line", "floor", "encode"):
        entry = stats.get(key)
        if entry is not None and int(entry.get("reads", 0)) > 0:
            parts.append(
                "%s(dur=%.1f/%.1f)" % (key, float(entry["mean_dur_ms"]), float(entry["max_dur_ms"]))
            )
    if not parts:
        return
    sensor_logger.telemetry(
        "vision state=%s %s",
        "?" if main_state is None else main_state,
        " ".join(parts),
    )


def start_sensor_telemetry_loop(
    telemetry,
    *,
    get_main_state,
    imu_reader,
    encoder_tracker,
    sensor_hub,
    latest_snapshot_fn,
    edge_threshold_cm,
    telemetry_log_sensors_in_sleep,
    state_sleep,
    imu_every_sec,
    encoder_every_sec,
    tof_every_sec,
    battery_every_sec=0.0,
    cpu_every_sec=0.0,
    mem_every_sec=0.0,
    cpu_usage_every_sec=0.0,
    log_imu_every_sec=0.0,
    log_encoder_every_sec=0.0,
    log_proximity_every_sec=0.0,
    log_battery_every_sec=0.0,
    log_cpu_every_sec=0.0,
    log_mem_every_sec=0.0,
    log_drive_encoder_every_sec=0.0,
    log_distance_array_every_sec=None,
    log_sensors_every_sec=0.0,
    log_i2c_rates_every_sec=0.0,
    vision_proxy=None,
    log_vision_rates_every_sec=0.0,
    is_driving_fn=None,
    get_requested_drive_state_fn=None,
    get_drive_state_fn=None,
    get_balance_state_fn=None,
    log_balance_every_sec=0.0,
):
    if log_distance_array_every_sec is None:
        log_distance_array_every_sec = log_proximity_every_sec

    local_logging_enabled = any(
        float(value) > 0.0
        for value in (
            log_imu_every_sec,
            log_encoder_every_sec,
            log_proximity_every_sec,
            log_battery_every_sec,
            log_cpu_every_sec,
            log_mem_every_sec,
            log_drive_encoder_every_sec,
            log_distance_array_every_sec,
            log_sensors_every_sec,
            log_i2c_rates_every_sec,
            log_vision_rates_every_sec,
            log_balance_every_sec,
        )
    )
    if telemetry is None and not local_logging_enabled:
        return None, None

    stop_event = Event()

    def run():
        last_imu_publish_ts = 0.0
        last_encoder_publish_ts = 0.0
        last_tof_publish_ts = 0.0
        last_imu_log_ts = 0.0
        last_encoder_log_ts = 0.0
        last_proximity_log_ts = 0.0
        last_distance_array_log_ts = 0.0
        last_battery_publish_ts = 0.0
        last_battery_log_ts = 0.0
        last_cpu_publish_ts = 0.0
        last_cpu_log_ts = 0.0
        last_mem_publish_ts = 0.0
        last_cpu_usage_publish_ts = 0.0
        cpu_usage_sampler = CpuUsageSampler()
        last_mem_log_ts = 0.0
        last_drive_encoder_log_ts = 0.0
        last_sensors_log_ts = 0.0
        last_i2c_rates_log_ts = 0.0
        last_vision_rates_log_ts = 0.0
        last_balance_publish_ts = 0.0
        last_balance_log_ts = 0.0
        while not stop_event.is_set():
            now = monotonic()
            main_state = get_main_state()
            sensor_telemetry_enabled = bool(telemetry_log_sensors_in_sleep or main_state != state_sleep)
            snapshot = None

            # Tip-over transitions are drained ABOVE the sleep gate on purpose: a robot that gets
            # knocked over while idle/asleep is exactly when you most want the journal to say so.
            # Report-only -- nothing here inhibits motion. (2026-07-30)
            if imu_reader is not None:
                try:
                    log_tip_events(imu_reader)
                except Exception as tip_log_err:
                    sensor_logger.error("tip log error: %s", tip_log_err)

            def get_snapshot():
                nonlocal snapshot
                if snapshot is None and sensor_hub is not None:
                    snapshot = latest_snapshot_fn(sensor_hub)
                return snapshot

            if (
                sensor_telemetry_enabled
                and imu_reader is not None
                and float(imu_every_sec) > 0.0
                and telemetry is not None
                and (now - last_imu_publish_ts) >= float(imu_every_sec)
            ):
                try:
                    publish_imu_telemetry(telemetry, imu_reader, main_state)
                except Exception as imu_telemetry_err:
                    telemetry_logger.error("imu telemetry publish error: %s", imu_telemetry_err)
                last_imu_publish_ts = now

            if (
                sensor_telemetry_enabled
                and imu_reader is not None
                and float(log_imu_every_sec) > 0.0
                and (now - last_imu_log_ts) >= float(log_imu_every_sec)
            ):
                try:
                    log_imu_sample(imu_reader)
                except Exception as imu_log_err:
                    sensor_logger.error("imu log error: %s", imu_log_err)
                last_imu_log_ts = now

            if sensor_telemetry_enabled and callable(get_balance_state_fn) and (
                (
                    BALANCE_TELEMETRY_ENABLE
                    and telemetry is not None
                    and (now - last_balance_publish_ts) >= float(TELEMETRY_BALANCE_EVERY_SEC)
                )
                or (
                    float(log_balance_every_sec) > 0.0
                    and (now - last_balance_log_ts) >= float(log_balance_every_sec)
                )
            ):
                try:
                    # get_balance_state() always reflects live data -- navigation/controller.py's
                    # estimators update every control tick unconditionally, regardless of either
                    # gate below (see _update_balance_estimate's docstring). BALANCE_TELEMETRY_
                    # ENABLE/log_balance_every_sec only gate whether this loop PUBLISHES/LOGS it.
                    balance_sample = get_balance_state_fn()
                    applied_drive = get_drive_state_fn() if callable(get_drive_state_fn) else {}
                    if (
                        BALANCE_TELEMETRY_ENABLE
                        and telemetry is not None
                        and (now - last_balance_publish_ts) >= float(TELEMETRY_BALANCE_EVERY_SEC)
                    ):
                        publish_balance_telemetry(
                            telemetry,
                            main_state,
                            applied_left=float(applied_drive.get("left", 0.0)),
                            applied_right=float(applied_drive.get("right", 0.0)),
                            **balance_sample,
                        )
                        last_balance_publish_ts = now
                    if (
                        float(log_balance_every_sec) > 0.0
                        and (now - last_balance_log_ts) >= float(log_balance_every_sec)
                    ):
                        log_balance_sample(
                            balance_sample,
                            float(applied_drive.get("left", 0.0)),
                            float(applied_drive.get("right", 0.0)),
                        )
                        last_balance_log_ts = now
                except Exception as balance_err:
                    telemetry_logger.error("balance telemetry publish/log error: %s", balance_err)

            if sensor_telemetry_enabled and encoder_tracker is not None and (
                (
                    telemetry is not None
                    and float(encoder_every_sec) > 0.0
                    and (now - last_encoder_publish_ts) >= float(encoder_every_sec)
                )
                or (float(log_encoder_every_sec) > 0.0 and (now - last_encoder_log_ts) >= float(log_encoder_every_sec))
                or (
                    float(log_drive_encoder_every_sec) > 0.0
                    and callable(is_driving_fn)
                    and bool(is_driving_fn())
                    and (now - last_drive_encoder_log_ts) >= float(log_drive_encoder_every_sec)
                )
            ):
                try:
                    current_snapshot = get_snapshot()
                    encoder_sample = current_snapshot.get("encoder") if current_snapshot is not None else None
                    if encoder_sample is None and encoder_tracker is not None:
                        encoder_sample = encoder_tracker.sample_travel()
                    if (
                        telemetry is not None
                        and float(encoder_every_sec) > 0.0
                        and (now - last_encoder_publish_ts) >= float(encoder_every_sec)
                    ):
                        publish_encoder_telemetry(telemetry, encoder_sample, main_state)
                        last_encoder_publish_ts = now
                    if (
                        float(log_encoder_every_sec) > 0.0
                        and (now - last_encoder_log_ts) >= float(log_encoder_every_sec)
                    ):
                        log_encoder_sample(encoder_sample)
                        last_encoder_log_ts = now
                    if (
                        float(log_drive_encoder_every_sec) > 0.0
                        and callable(is_driving_fn)
                        and bool(is_driving_fn())
                        and (now - last_drive_encoder_log_ts) >= float(log_drive_encoder_every_sec)
                    ):
                        request_drive = get_requested_drive_state_fn() if callable(get_requested_drive_state_fn) else {}
                        applied_drive = get_drive_state_fn() if callable(get_drive_state_fn) else {}
                        log_drive_encoder_sample(encoder_sample, request_drive, applied_drive)
                        last_drive_encoder_log_ts = now
                except Exception as encoder_err:
                    sensor_logger.error("encoder sensor log/publish error: %s", encoder_err)

            need_proximity = (
                sensor_telemetry_enabled
                and sensor_hub is not None
                and (
                    (
                        telemetry is not None
                        and float(tof_every_sec) > 0.0
                        and (now - last_tof_publish_ts) >= float(tof_every_sec)
                    )
                    or (
                        float(log_proximity_every_sec) > 0.0
                        and (now - last_proximity_log_ts) >= float(log_proximity_every_sec)
                    )
                    or (
                        float(log_distance_array_every_sec) > 0.0
                        and (now - last_distance_array_log_ts) >= float(log_distance_array_every_sec)
                    )
                )
            )
            if need_proximity:
                try:
                    current_snapshot = get_snapshot()
                    proximity_sample = current_snapshot.get("proximity") if current_snapshot is not None else None
                    if proximity_sample is None:
                        proximity_sample = sensor_hub.latest_proximity()
                    if proximity_sample is None:
                        proximity_sample = sensor_hub.refresh_proximity_now()

                    distance_array_sample = (
                        current_snapshot.get("distance_array") if current_snapshot is not None else None
                    )
                    if distance_array_sample is None:
                        distance_array_sample = sensor_hub.latest_distance_array()
                    if distance_array_sample is None:
                        distance_array_sample = sensor_hub.refresh_distance_array_now()

                    if (
                        telemetry is not None
                        and float(tof_every_sec) > 0.0
                        and (now - last_tof_publish_ts) >= float(tof_every_sec)
                    ):
                        publish_proximity_telemetry(telemetry, main_state, proximity_sample, float(edge_threshold_cm))
                        publish_distance_array_telemetry(telemetry, main_state, distance_array_sample)
                        last_tof_publish_ts = now

                    if (
                        float(log_proximity_every_sec) > 0.0
                        and (now - last_proximity_log_ts) >= float(log_proximity_every_sec)
                    ):
                        log_proximity_sample(proximity_sample)
                        last_proximity_log_ts = now

                    if (
                        float(log_distance_array_every_sec) > 0.0
                        and (now - last_distance_array_log_ts) >= float(log_distance_array_every_sec)
                    ):
                        log_distance_array_sample(distance_array_sample)
                        last_distance_array_log_ts = now
                except Exception as proximity_err:
                    sensor_logger.error("proximity sensor log/publish error: %s", proximity_err)

            need_battery = (
                sensor_telemetry_enabled
                and sensor_hub is not None
                and (
                    (
                        telemetry is not None
                        and float(battery_every_sec) > 0.0
                        and (now - last_battery_publish_ts) >= float(battery_every_sec)
                    )
                    or (
                        float(log_battery_every_sec) > 0.0
                        and (now - last_battery_log_ts) >= float(log_battery_every_sec)
                    )
                )
            )
            if need_battery:
                try:
                    current_snapshot = get_snapshot()
                    battery_sample = current_snapshot.get("battery") if current_snapshot is not None else None
                    if battery_sample is None:
                        battery_sample = sensor_hub.latest_battery()

                    if (
                        telemetry is not None
                        and float(battery_every_sec) > 0.0
                        and (now - last_battery_publish_ts) >= float(battery_every_sec)
                    ):
                        publish_battery_telemetry(telemetry, main_state, battery_sample)
                        last_battery_publish_ts = now

                    if (
                        float(log_battery_every_sec) > 0.0
                        and (now - last_battery_log_ts) >= float(log_battery_every_sec)
                    ):
                        log_battery_sample(battery_sample)
                        last_battery_log_ts = now
                except Exception as battery_err:
                    sensor_logger.error("battery sensor log/publish error: %s", battery_err)

            if (
                sensor_telemetry_enabled
                and float(log_sensors_every_sec) > 0.0
                and (now - last_sensors_log_ts) >= float(log_sensors_every_sec)
            ):
                try:
                    current_snapshot = get_snapshot()
                    enc = current_snapshot.get("encoder") if current_snapshot is not None else None
                    prox = current_snapshot.get("proximity") if current_snapshot is not None else None
                    tof = current_snapshot.get("distance_array") if current_snapshot is not None else None
                    batt = current_snapshot.get("battery") if current_snapshot is not None else None
                    if prox is None and sensor_hub is not None:
                        prox = sensor_hub.latest_proximity()
                    if tof is None and sensor_hub is not None:
                        tof = sensor_hub.latest_distance_array()
                    if batt is None and sensor_hub is not None:
                        batt = sensor_hub.latest_battery()
                    log_sensors_combined(imu_reader, enc, prox, tof, sensor_hub=sensor_hub, battery_sample=batt)
                except Exception as sensors_log_err:
                    sensor_logger.error("combined sensor log error: %s", sensors_log_err)
                last_sensors_log_ts = now

            # NOT gated on sensor_telemetry_enabled: bus health is worth having in the journal even
            # in sleep, and the streams are polling regardless of whether their values are logged.
            if (
                sensor_hub is not None
                and float(log_i2c_rates_every_sec) > 0.0
                and (now - last_i2c_rates_log_ts) >= float(log_i2c_rates_every_sec)
            ):
                try:
                    driving = bool(is_driving_fn()) if callable(is_driving_fn) else None
                    log_i2c_rates(sensor_hub, main_state=main_state, is_driving=driving)
                except Exception as i2c_log_err:
                    sensor_logger.error("i2c rate log error: %s", i2c_log_err)
                last_i2c_rates_log_ts = now

            # NOT gated on sensor_telemetry_enabled either, same reasoning as the i2c block above:
            # the vision process's measurement harness is worth having in the journal regardless of
            # whether the robot is asleep, and it costs nothing extra to poll.
            if (
                vision_proxy is not None
                and float(log_vision_rates_every_sec) > 0.0
                and (now - last_vision_rates_log_ts) >= float(log_vision_rates_every_sec)
            ):
                try:
                    log_vision_rates(vision_proxy, main_state=main_state)
                except Exception as vision_log_err:
                    sensor_logger.error("vision rate log error: %s", vision_log_err)
                last_vision_rates_log_ts = now

            # NOT gated on sensor_telemetry_enabled either, same reasoning as the i2c block above:
            # thermal throttling can happen while the robot is asleep and is exactly the kind of
            # thing you want the journal/dashboard to show regardless of state.
            need_cpu = (
                (
                    telemetry is not None
                    and float(cpu_every_sec) > 0.0
                    and (now - last_cpu_publish_ts) >= float(cpu_every_sec)
                )
                or (
                    float(log_cpu_every_sec) > 0.0
                    and (now - last_cpu_log_ts) >= float(log_cpu_every_sec)
                )
            )
            if need_cpu:
                try:
                    cpu_status = get_cpu_status()
                    if (
                        telemetry is not None
                        and float(cpu_every_sec) > 0.0
                        and (now - last_cpu_publish_ts) >= float(cpu_every_sec)
                    ):
                        publish_cpu_telemetry(telemetry, cpu_status)
                        last_cpu_publish_ts = now
                    if (
                        float(log_cpu_every_sec) > 0.0
                        and (now - last_cpu_log_ts) >= float(log_cpu_every_sec)
                    ):
                        log_cpu_sample(cpu_status)
                        last_cpu_log_ts = now
                except Exception as cpu_err:
                    sensor_logger.error("cpu sensor log/publish error: %s", cpu_err)

            # NOT gated on sensor_telemetry_enabled either, same reasoning as cpu/i2c above: memory
            # pressure can build while the robot is asleep and is exactly the kind of thing you want
            # the journal/dashboard to show regardless of state.
            need_mem = (
                (
                    telemetry is not None
                    and float(mem_every_sec) > 0.0
                    and (now - last_mem_publish_ts) >= float(mem_every_sec)
                )
                or (
                    float(log_mem_every_sec) > 0.0
                    and (now - last_mem_log_ts) >= float(log_mem_every_sec)
                )
            )
            if need_mem:
                try:
                    mem_status = get_mem_status()
                    if (
                        telemetry is not None
                        and float(mem_every_sec) > 0.0
                        and (now - last_mem_publish_ts) >= float(mem_every_sec)
                    ):
                        publish_mem_telemetry(telemetry, mem_status)
                        last_mem_publish_ts = now
                    if (
                        float(log_mem_every_sec) > 0.0
                        and (now - last_mem_log_ts) >= float(log_mem_every_sec)
                    ):
                        log_mem_sample(mem_status)
                        last_mem_log_ts = now
                except Exception as mem_err:
                    sensor_logger.error("mem sensor log/publish error: %s", mem_err)

            # Not gated on sensor_telemetry_enabled, same reasoning as cpu/mem above. The sampler is
            # stateful (deltas between reads), so it is only read when a publish is actually due.
            if (
                telemetry is not None
                and float(cpu_usage_every_sec) > 0.0
                and (now - last_cpu_usage_publish_ts) >= float(cpu_usage_every_sec)
            ):
                try:
                    publish_cpu_usage_telemetry(telemetry, cpu_usage_sampler.sample())
                except Exception as usage_err:
                    sensor_logger.error("cpu usage publish error: %s", usage_err)
                last_cpu_usage_publish_ts = now

            sleep(0.01)

    thread = Thread(target=run, name="sensor-telemetry", daemon=True)
    thread.start()
    return stop_event, thread
