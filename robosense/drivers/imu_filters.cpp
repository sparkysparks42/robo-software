// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "drivers/imu_filters.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace robosense {
namespace {

constexpr double kRadToDeg = 180.0 / std::numbers::pi;

double pick(const std::array<double, 3>& v, const AxisSpec& spec) {
  return v[static_cast<size_t>(spec.index)] * spec.sign;
}

}  // namespace

std::pair<TipState, double> classify_orientation(double fx, double fy, double fz, double upright_max_deg,
                                                 double tipped_min_deg, double inverted_min_deg) {
  const double magnitude = std::sqrt(fx * fx + fy * fy + fz * fz);
  if (magnitude <= 1e-9) {
    return {TipState::kUnknown, 0.0};
  }
  const double cos_tilt = std::clamp(fz / magnitude, -1.0, 1.0);
  const double tilt_deg = std::acos(cos_tilt) * kRadToDeg;
  if (tilt_deg <= upright_max_deg) {
    return {TipState::kUpright, tilt_deg};
  }
  if (tilt_deg >= inverted_min_deg) {
    return {TipState::kInverted, tilt_deg};
  }
  if (tilt_deg < tipped_min_deg) {
    return {TipState::kTilted, tilt_deg};
  }
  // Past the tip threshold: whichever horizontal axis carries more of gravity names the face.
  if (std::abs(fx) >= std::abs(fy)) {
    return {fx > 0.0 ? TipState::kOnBack : TipState::kOnFront, tilt_deg};
  }
  return {fy > 0.0 ? TipState::kRightSide : TipState::kLeftSide, tilt_deg};
}

// ---- TiltTracker --------------------------------------------------------------------------------

TiltTracker::TiltTracker(const TiltConfig& cfg, double lsb_per_g)
    : lsb_per_g_(lsb_per_g > 0.0 ? lsb_per_g : 16384.0),
      forward_(cfg.axis_forward),
      left_(cfg.axis_left),
      up_(cfg.axis_up),
      tau_sec_(std::max(0.0, cfg.tau_sec)),
      gravity_tol_g_(std::max(0.01, cfg.gravity_tol_g)),
      upright_max_deg_(cfg.upright_max_deg),
      tipped_min_deg_(std::max(cfg.tipped_min_deg, cfg.upright_max_deg)),
      hysteresis_deg_(std::max(0.0, cfg.hysteresis_deg)),
      inverted_min_deg_(cfg.inverted_min_deg),
      dwell_sec_(std::max(0.0, cfg.dwell_sec)),
      unknown_after_sec_(std::max(0.0, cfg.unknown_after_sec)),
      fast_tau_sec_(std::max(0.0, cfg.fast_tau_sec)) {
  // Rotation that takes the measured upright gravity vector onto +Z, so a level robot reads ~0 deg
  // despite the board's mounting offset.
  if (cfg.upright_ref_raw.size() == 3) {
    const auto f = axis_map(cfg.upright_ref_raw[0] / lsb_per_g_, cfg.upright_ref_raw[1] / lsb_per_g_,
                            cfg.upright_ref_raw[2] / lsb_per_g_);
    if (std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]) > 1e-9) {
      ref_pitch_rad_ = std::atan2(f[0], f[2]);
      ref_roll_rad_ = std::atan2(f[1], f[2]);
    }
  }
}

std::array<double, 3> TiltTracker::axis_map(double ax, double ay, double az) const {
  const std::array<double, 3> v{ax, ay, az};
  return {pick(v, forward_), pick(v, left_), pick(v, up_)};
}

std::optional<TipTransition> TiltTracker::update(double ax_raw, double ay_raw, double az_raw, double dt) {
  dt = std::max(0.0, dt);
  auto [fx, fy, fz] = axis_map(ax_raw / lsb_per_g_, ay_raw / lsb_per_g_, az_raw / lsb_per_g_);
  if (ref_pitch_rad_ != 0.0 || ref_roll_rad_ != 0.0) {
    // Small-angle de-rotation: planar rotations about left, then forward.
    const double cp = std::cos(ref_pitch_rad_);
    const double sp = std::sin(ref_pitch_rad_);
    const double fx1 = fx * cp - fz * sp;
    const double fz1 = fx * sp + fz * cp;
    const double cr = std::cos(ref_roll_rad_);
    const double sr = std::sin(ref_roll_rad_);
    const double fy2 = fy * cr - fz1 * sr;
    const double fz2 = fy * sr + fz1 * cr;
    fx = fx1;
    fy = fy2;
    fz = fz2;
  }

  // Fast tilt for the motion stop: same de-rotated vector, a short EMA, recomputed every sample
  // whatever the gravity gate says (fast_ok_ reports the gate on this vector; the consumer decides).
  if (!fast_ || fast_tau_sec_ <= 0.0 || dt <= 0.0) {
    fast_ = std::array<double, 3>{fx, fy, fz};
  } else {
    const double alpha = dt / (fast_tau_sec_ + dt);
    auto& q = *fast_;
    q = {q[0] + alpha * (fx - q[0]), q[1] + alpha * (fy - q[1]), q[2] + alpha * (fz - q[2])};
  }
  {
    const auto& q = *fast_;
    const double mag = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
    fast_ok_ = mag > 1e-9 && std::abs(mag - 1.0) <= gravity_tol_g_;
    fast_tilt_deg_ = mag > 1e-9 ? std::acos(std::clamp(q[2] / mag, -1.0, 1.0)) * kRadToDeg : 0.0;
  }

  // dt-aware EMA: the IMU rate sags under load and a fixed alpha would move the filter's corner.
  if (!filtered_ || tau_sec_ <= 0.0 || dt <= 0.0) {
    filtered_ = std::array<double, 3>{fx, fy, fz};
  } else {
    const double alpha = dt / (tau_sec_ + dt);
    auto& p = *filtered_;
    p = {p[0] + alpha * (fx - p[0]), p[1] + alpha * (fy - p[1]), p[2] + alpha * (fz - p[2])};
  }

  const auto& g = *filtered_;
  const double magnitude = std::sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
  gravity_ok_ = std::abs(magnitude - 1.0) <= gravity_tol_g_;
  held_sec_ += dt;

  if (!gravity_ok_) {
    // Linear acceleration contaminates the reading: hold the committed state, give up only after a
    // sustained stretch.
    reject_sec_ += dt;
    candidate_.reset();
    candidate_sec_ = 0.0;
    if (state_ != TipState::kUnknown && reject_sec_ >= unknown_after_sec_) {
      return commit(TipState::kUnknown);
    }
    return std::nullopt;
  }
  reject_sec_ = 0.0;

  double upright_max = upright_max_deg_;
  double inverted_min = inverted_min_deg_;
  if (state_ == TipState::kUpright) {
    upright_max += hysteresis_deg_;  // sticky upright
  } else if (state_ == TipState::kInverted) {
    inverted_min -= hysteresis_deg_;
  }
  const auto [candidate, tilt_deg] =
      classify_orientation(g[0], g[1], g[2], upright_max, tipped_min_deg_, inverted_min);
  tilt_deg_ = tilt_deg;

  if (candidate == state_) {
    candidate_.reset();
    candidate_sec_ = 0.0;
    return std::nullopt;
  }
  if (candidate_ != candidate) {
    candidate_ = candidate;
    candidate_sec_ = 0.0;
  }
  candidate_sec_ += dt;
  if (candidate_sec_ < dwell_sec_) {
    return std::nullopt;
  }
  return commit(candidate);
}

TipTransition TiltTracker::commit(TipState next) {
  const TipTransition t{state_, next, tilt_deg_, held_sec_, filtered()[0], filtered()[1], filtered()[2]};
  state_ = next;
  held_sec_ = 0.0;
  candidate_.reset();
  candidate_sec_ = 0.0;
  return t;
}

// ---- StationaryGate -----------------------------------------------------------------------------

StationaryGate::StationaryGate(const StationaryConfig& cfg, double gyro_lsb_per_dps, double accel_lsb_per_g)
    : gyro_lsb_per_dps_(gyro_lsb_per_dps > 0.0 ? gyro_lsb_per_dps : 131.0),
      accel_lsb_per_g_(accel_lsb_per_g > 0.0 ? accel_lsb_per_g : 16384.0),
      gyro_std_dps_(std::max(0.0, cfg.gyro_std_dps)),
      accel_std_g_(std::max(0.0, cfg.accel_std_g)),
      variance_tau_sec_(std::max(0.0, cfg.variance_tau_sec)),
      enter_dwell_sec_(std::max(0.0, cfg.enter_dwell_sec)),
      exit_dwell_sec_(std::max(0.0, cfg.exit_dwell_sec)) {}

void StationaryGate::update(double ax_raw, double ay_raw, double az_raw, double gz_raw, double dt,
                            std::optional<double> gz_bias_raw) {
  dt = std::max(0.0, dt);
  const bool first = !gz_mean_.has_value();
  const double alpha = (variance_tau_sec_ <= 0.0 || dt <= 0.0) ? 0.0 : dt / (variance_tau_sec_ + dt);

  const double gz_dps = gz_raw / gyro_lsb_per_dps_;
  const double accel_g = std::sqrt(ax_raw * ax_raw + ay_raw * ay_raw + az_raw * az_raw) / accel_lsb_per_g_;

  // EMA of x and x^2 for both signals; variance = E[x^2] - E[x]^2.
  if (first) {
    gz_mean_ = gz_dps;
    gz_sq_mean_ = gz_dps * gz_dps;
    accel_mean_ = accel_g;
    accel_sq_mean_ = accel_g * accel_g;
  } else {
    *gz_mean_ += alpha * (gz_dps - *gz_mean_);
    gz_sq_mean_ += alpha * (gz_dps * gz_dps - gz_sq_mean_);
    accel_mean_ += alpha * (accel_g - accel_mean_);
    accel_sq_mean_ += alpha * (accel_g * accel_g - accel_sq_mean_);
  }
  const double gz_mean = *gz_mean_;
  gyro_std_now_ = std::sqrt(std::max(0.0, gz_sq_mean_ - gz_mean * gz_mean));
  accel_std_now_ = std::sqrt(std::max(0.0, accel_sq_mean_ - accel_mean_ * accel_mean_));

  if (first) {
    // One sample cannot establish variance.
    candidate_.reset();
    candidate_sec_ = 0.0;
    return;
  }

  bool quiet = gyro_std_now_ <= gyro_std_dps_ && accel_std_now_ <= accel_std_g_;
  if (quiet && gz_bias_raw) {
    // Once a bias exists, a smooth constant-rate turn (zero variance) must not look stationary.
    const double corrected_rate_dps = gz_mean - *gz_bias_raw / gyro_lsb_per_dps_;
    if (std::abs(corrected_rate_dps) > gyro_std_dps_) {
      quiet = false;
    }
  }

  if (quiet == stationary_) {
    candidate_.reset();
    candidate_sec_ = 0.0;
    return;
  }
  if (candidate_ != quiet) {
    candidate_ = quiet;
    candidate_sec_ = 0.0;
  }
  candidate_sec_ += dt;
  // Enter slow, exit fast: a false "still stationary" during real motion is the dangerous error.
  const double dwell = quiet ? enter_dwell_sec_ : exit_dwell_sec_;
  if (candidate_sec_ < dwell) {
    return;
  }
  stationary_ = quiet;
  candidate_.reset();
  candidate_sec_ = 0.0;
}

// ---- ImuIntegrator ------------------------------------------------------------------------------

ImuIntegrator::ImuIntegrator(const ImuConfig& cfg)
    : gyro_lsb_per_dps_(cfg.gyro_lsb_per_dps),
      bias_samples_(std::max(10, cfg.bias_samples)),
      max_abs_dt_sec_(std::max(0.02, cfg.max_abs_dt_sec)),
      heading_sign_(cfg.heading_sign >= 0.0 ? 1.0 : -1.0),
      yaw_scale_cw_(std::max(0.01, cfg.yaw_scale_cw)),
      yaw_scale_ccw_(std::max(0.01, cfg.yaw_scale_ccw)),
      gyro_deadband_dps_(std::max(0.0, cfg.gyro_deadband_dps)),
      bias_track_tau_sec_(std::max(0.0, cfg.stationary.bias_tau_sec)),
      bias_track_max_rate_(std::max(0.0, cfg.stationary.bias_max_rate_dps_per_sec)),
      bias_recal_motion_sec_(std::max(0.0, cfg.stationary.recal_motion_sec)),
      bias_recal_max_age_sec_(std::max(0.0, cfg.stationary.recal_max_age_sec)) {
  if (cfg.tilt.enable) {
    tilt_.emplace(cfg.tilt, cfg.accel_lsb_per_g);
  }
  if (cfg.stationary.enable) {
    gate_.emplace(cfg.stationary, cfg.gyro_lsb_per_dps, cfg.accel_lsb_per_g);
    // The stationary deadband only exists alongside the gate (it applies when the gate says still).
    if (cfg.stationary.deadband_dps >= 0.0) {
      stationary_deadband_dps_ = cfg.stationary.deadband_dps;
    }
  }
}

void ImuIntegrator::nudge_bias(double gz_raw, double dt) {
  // Slow, rate-bounded bias adjustment while stationary. Never touches heading.
  if (dt <= 0.0) {
    return;
  }
  const double alpha = bias_track_tau_sec_ > 0.0 ? dt / (bias_track_tau_sec_ + dt) : 1.0;
  const double max_step = bias_track_max_rate_ * gyro_lsb_per_dps_ * dt;
  gz_bias_raw_ += std::clamp(alpha * (gz_raw - gz_bias_raw_), -max_step, max_step);
}

std::optional<TipTransition> ImuIntegrator::update(int64_t t_ns, const ImuRaw& raw) {
  dt_ = 0.0;
  if (have_prev_) {
    const double raw_dt = static_cast<double>(t_ns - prev_t_ns_) / 1e9;
    dt_ = std::max(0.0, std::min(raw_dt, max_abs_dt_sec_));
  }
  have_prev_ = true;
  prev_t_ns_ = t_ns;
  t_ns_ = t_ns;
  raw_ = raw;
  const double gz = raw.gz;

  if (gate_) {
    // No bias reference during bootstrap: the gate then decides from variance alone.
    const std::optional<double> bias_ref =
        bias_count_ >= bias_samples_ ? std::optional<double>(gz_bias_raw_) : std::nullopt;
    gate_->update(raw.ax, raw.ay, raw.az, gz, dt_, bias_ref);
  }

  if (bias_count_ < bias_samples_) {
    if (!gate_ || gate_->is_stationary()) {
      bias_sum_ += gz;
      ++bias_count_;
      gz_bias_raw_ = bias_sum_ / bias_count_;
      if (gate_ && bias_count_ >= bias_samples_) {
        last_bias_update_ns_ = t_ns;
        motion_sec_since_bias_update_ = 0.0;
      }
      // Heading does not integrate until the bias is calibrated.
    } else if (bias_count_ > 0) {
      // Motion interrupted a calibration in progress: restart clean.
      bias_count_ = 0;
      bias_sum_ = 0.0;
    }
  } else if (dt_ > 0.0 && gyro_lsb_per_dps_ > 0.0) {
    const double signed_dps = heading_sign_ * (gz - gz_bias_raw_) / gyro_lsb_per_dps_;
    const bool gate_stationary = gate_ && gate_->is_stationary();
    const double deadband =
        gate_stationary && stationary_deadband_dps_ ? *stationary_deadband_dps_ : gyro_deadband_dps_;
    if (std::abs(signed_dps) >= deadband) {
      const double scale = signed_dps >= 0.0 ? yaw_scale_ccw_ : yaw_scale_cw_;
      heading_deg_total_ += signed_dps * scale * dt_;
    }
    if (gate_) {
      if (gate_stationary) {
        nudge_bias(gz, dt_);
        last_bias_update_ns_ = t_ns;
        motion_sec_since_bias_update_ = 0.0;
      } else {
        motion_sec_since_bias_update_ += dt_;
      }
    }
  }

  if (tilt_) {
    return tilt_->update(raw.ax, raw.ay, raw.az, dt_);
  }
  return std::nullopt;
}

shm::ImuSample ImuIntegrator::sample(int64_t read_done_ns, uint64_t error_count) const {
  shm::ImuSample s{};
  s.t_ns = t_ns_;
  s.read_done_ns = read_done_ns;
  s.dt = dt_;
  s.ax = raw_.ax;
  s.ay = raw_.ay;
  s.az = raw_.az;
  s.gx = raw_.gx;
  s.gy = raw_.gy;
  s.gz = raw_.gz;
  s.mx = raw_.mx;
  s.my = raw_.my;
  s.mz = raw_.mz;
  s.bias_count = static_cast<uint32_t>(bias_count_);
  s.gz_bias_raw = gz_bias_raw_;
  s.heading_deg = heading_deg_total_;
  s.heading_deg_total = heading_deg_total_;
  s.heading_epoch = heading_epoch_;
  s.error_count = error_count;
  s.bias_converged = bias_count_ >= bias_samples_ ? 1 : 0;
  s.tip_code = static_cast<int32_t>(TipState::kUnknown);
  if (tilt_) {
    s.features |= shm::kImuHasTilt;
    s.tip_code = static_cast<int32_t>(tilt_->state());
    s.tilt_deg = tilt_->tilt_deg();
    s.tip_ok = tilt_->gravity_ok() ? 1 : 0;
    s.tip_held_sec = tilt_->held_sec();
    const auto f = tilt_->filtered();
    s.tip_fx = f[0];
    s.tip_fy = f[1];
    s.tip_fz = f[2];
    s.fast_tilt_deg = tilt_->fast_tilt_deg();
    s.fast_tilt_ok = tilt_->fast_gravity_ok() ? 1 : 0;
    const auto q = tilt_->fast_filtered();
    s.fast_fx = q[0];
    s.fast_fy = q[1];
    s.fast_fz = q[2];
  }
  if (gate_) {
    s.features |= shm::kImuHasStationary;
    s.stationary = gate_->is_stationary() ? 1 : 0;
    s.stationary_gyro_std_dps = gate_->gyro_std_dps();
    s.stationary_accel_std_g = gate_->accel_std_g();
    if (last_bias_update_ns_) {
      s.bias_stale_sec = std::max(0.0, static_cast<double>(t_ns_ - *last_bias_update_ns_) / 1e9);
      s.bias_needs_recal = (motion_sec_since_bias_update_ >= bias_recal_motion_sec_ ||
                            s.bias_stale_sec >= bias_recal_max_age_sec_)
                               ? 1
                               : 0;
    }
  }
  return s;
}

void ImuIntegrator::reset_heading() {
  heading_deg_total_ = 0.0;
  ++heading_epoch_;
}

void ImuIntegrator::recalibrate_bias() {
  bias_count_ = 0;
  bias_sum_ = 0.0;
}

}  // namespace robosense
