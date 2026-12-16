# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from statistics import median


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(value)))


@dataclass
class PidTerms:
    p: float
    i: float
    d: float
    output: float


class PidController:
    def __init__(self, kp: float, ki: float, kd: float, integral_limit: float, output_limit: float):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.integral_limit = abs(float(integral_limit))
        self.output_limit = abs(float(output_limit))
        self.integral = 0.0
        self.prev_error = None

    def reset(self):
        self.integral = 0.0
        self.prev_error = None

    def update(self, error: float, dt: float) -> PidTerms:
        error = float(error)
        dt = max(float(dt), 1e-6)
        self.integral = _clamp(self.integral + (error * dt), -self.integral_limit, self.integral_limit)
        derivative = 0.0 if self.prev_error is None else (error - self.prev_error) / dt
        p = self.kp * error
        i = self.ki * self.integral
        d = self.kd * derivative
        output = _clamp(p + i + d, -self.output_limit, self.output_limit)
        self.prev_error = error
        return PidTerms(p=p, i=i, d=d, output=output)


@dataclass
class SpeedEstimate:
    accepted: bool
    reason: str
    dt: float
    left_raw_ips: float | None
    right_raw_ips: float | None
    left_filtered_ips: float | None
    right_filtered_ips: float | None


class WheelSpeedEstimator:
    def __init__(
        self,
        *,
        min_dt_sec: float,
        max_dt_sec: float,
        min_command: float,
        filter_window: int,
        ema_alpha: float,
        max_valid_ips: float,
        reverse_tolerance_ips: float,
    ):
        self.min_dt_sec = float(min_dt_sec)
        self.max_dt_sec = float(max_dt_sec)
        self.min_command = float(min_command)
        self.filter_window = max(1, int(filter_window))
        self.ema_alpha = _clamp(float(ema_alpha), 0.0, 1.0)
        self.max_valid_ips = abs(float(max_valid_ips))
        self.reverse_tolerance_ips = abs(float(reverse_tolerance_ips))
        self.reset()

    def reset(self):
        self.last_ts = None
        self.last_left_position = None
        self.last_right_position = None
        self.left_history = deque(maxlen=self.filter_window)
        self.right_history = deque(maxlen=self.filter_window)
        self.left_filtered = None
        self.right_filtered = None

    def _validate_speed(self, ips: float, cmd_ips: float) -> str | None:
        if abs(float(ips)) > self.max_valid_ips:
            return f"speed>{self.max_valid_ips:.2f}ips"
        cmd_ips = float(cmd_ips)
        if abs(cmd_ips) >= self.min_command and abs(float(ips)) >= self.reverse_tolerance_ips and (float(ips) * cmd_ips) < 0.0:
            return "wrong-sign"
        return None

    def _filter(self, history: deque, previous_filtered: float | None, raw_ips: float) -> float:
        history.append(float(raw_ips))
        median_ips = float(median(history))
        if previous_filtered is None:
            return median_ips
        alpha = self.ema_alpha
        return (alpha * median_ips) + ((1.0 - alpha) * previous_filtered)

    def update(self, *, ts: float, left_position: float, right_position: float, left_cmd_ips: float, right_cmd_ips: float) -> SpeedEstimate | None:
        ts = float(ts)
        left_position = float(left_position)
        right_position = float(right_position)
        if self.last_ts is None:
            self.last_ts = ts
            self.last_left_position = left_position
            self.last_right_position = right_position
            return None

        dt = ts - self.last_ts
        if dt < self.min_dt_sec:
            return None
        if dt > self.max_dt_sec:
            self.last_ts = ts
            self.last_left_position = left_position
            self.last_right_position = right_position
            return SpeedEstimate(False, 'dt-too-large', dt, None, None, self.left_filtered, self.right_filtered)

        if self.last_left_position is None or self.last_right_position is None:
            self.last_ts = ts
            self.last_left_position = left_position
            self.last_right_position = right_position
            return None

        left_raw_ips = float(left_position - self.last_left_position) / dt
        right_raw_ips = float(right_position - self.last_right_position) / dt

        left_reason = self._validate_speed(left_raw_ips, left_cmd_ips)
        right_reason = self._validate_speed(right_raw_ips, right_cmd_ips)
        if left_reason or right_reason:
            reason = ','.join(part for part in [left_reason, right_reason] if part)
            return SpeedEstimate(False, reason, dt, left_raw_ips, right_raw_ips, self.left_filtered, self.right_filtered)

        left_filtered = self._filter(self.left_history, self.left_filtered, left_raw_ips)
        right_filtered = self._filter(self.right_history, self.right_filtered, right_raw_ips)
        self.left_filtered = left_filtered
        self.right_filtered = right_filtered
        self.last_ts = ts
        self.last_left_position = left_position
        self.last_right_position = right_position
        return SpeedEstimate(True, 'ok', dt, left_raw_ips, right_raw_ips, left_filtered, right_filtered)


class DifferentialSpeedController:
    def __init__(
        self,
        *,
        target_full_speed_ips: float,
        engage_delay_sec: float,
        min_command: float,
        max_command: float,
        max_trim: float,
        pid_kp: float,
        pid_ki: float,
        pid_kd: float,
        pid_integral_limit: float,
        estimator: WheelSpeedEstimator,
    ):
        self.target_full_speed_ips = max(abs(float(target_full_speed_ips)), 1e-6)
        self.engage_delay_sec = max(float(engage_delay_sec), 0.0)
        self.min_command = abs(float(min_command))
        self.max_command = abs(float(max_command))
        self.max_trim = abs(float(max_trim))
        self.estimator = estimator
        self.left_pid = PidController(pid_kp, pid_ki, pid_kd, pid_integral_limit, self.max_trim)
        self.right_pid = PidController(pid_kp, pid_ki, pid_kd, pid_integral_limit, self.max_trim)
        self.reset()

    def reset(self):
        self.request_signature = None
        self.request_start_ts = None
        self.left_pid.reset()
        self.right_pid.reset()
        self.estimator.reset()

    def update(self, *, ts: float, left_position: float, right_position: float, left_cmd: float, right_cmd: float) -> dict | None:
        left_cmd = _clamp(left_cmd, -self.max_command, self.max_command)
        right_cmd = _clamp(right_cmd, -self.max_command, self.max_command)
        signature = (round(left_cmd, 4), round(right_cmd, 4))
        if signature != self.request_signature:
            self.request_signature = signature
            self.request_start_ts = float(ts)
            self.left_pid.reset()
            self.right_pid.reset()
            self.estimator.reset()

        left_target_ips = left_cmd * self.target_full_speed_ips
        right_target_ips = right_cmd * self.target_full_speed_ips
        sample = self.estimator.update(
            ts=ts,
            left_position=left_position,
            right_position=right_position,
            left_cmd_ips=left_target_ips,
            right_cmd_ips=right_target_ips,
        )
        if sample is None:
            return None
        if not sample.accepted:
            return {
                'accepted': False,
                'reason': sample.reason,
                'dt': sample.dt,
                'left_raw_ips': sample.left_raw_ips,
                'right_raw_ips': sample.right_raw_ips,
                'left_filtered_ips': sample.left_filtered_ips,
                'right_filtered_ips': sample.right_filtered_ips,
            }

        engaged = (float(ts) - float(self.request_start_ts or ts)) >= self.engage_delay_sec
        if (not engaged) or (abs(left_cmd) < self.min_command) or (abs(right_cmd) < self.min_command):
            self.left_pid.reset()
            self.right_pid.reset()
            return {
                'accepted': True,
                'engaged': False,
                'reason': 'warmup-or-low-command',
                'dt': sample.dt,
                'left_raw_ips': sample.left_raw_ips,
                'right_raw_ips': sample.right_raw_ips,
                'left_filtered_ips': sample.left_filtered_ips,
                'right_filtered_ips': sample.right_filtered_ips,
                'left_target_ips': left_target_ips,
                'right_target_ips': right_target_ips,
            }

        if sample.left_filtered_ips is None or sample.right_filtered_ips is None:
            return None
        left_error_cmd = (left_target_ips - float(sample.left_filtered_ips)) / self.target_full_speed_ips
        right_error_cmd = (right_target_ips - float(sample.right_filtered_ips)) / self.target_full_speed_ips
        left_terms = self.left_pid.update(left_error_cmd, sample.dt)
        right_terms = self.right_pid.update(right_error_cmd, sample.dt)
        corr_left = _clamp(left_cmd + left_terms.output, -self.max_command, self.max_command)
        corr_right = _clamp(right_cmd + right_terms.output, -self.max_command, self.max_command)
        return {
            'accepted': True,
            'engaged': True,
            'reason': 'pid',
            'dt': sample.dt,
            'left_raw_ips': sample.left_raw_ips,
            'right_raw_ips': sample.right_raw_ips,
            'left_filtered_ips': sample.left_filtered_ips,
            'right_filtered_ips': sample.right_filtered_ips,
            'left_target_ips': left_target_ips,
            'right_target_ips': right_target_ips,
            'left_error_cmd': left_error_cmd,
            'right_error_cmd': right_error_cmd,
            'left_pid': left_terms,
            'right_pid': right_terms,
            'corr_left': corr_left,
            'corr_right': corr_right,
        }
