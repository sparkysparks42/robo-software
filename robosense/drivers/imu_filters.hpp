// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// IMU sample processing, ported from the Python reader so the same raw stream gives the same
// numbers (tests/test_imu_parity.cpp replays Python's output):
//   TiltTracker      drivers/tilt.py            tip-over detection (report only), plus the fast
//                                               tilt the Python tilt safety stop reads
//   StationaryGate   drivers/imu_stationary.py  "confidently at rest" from variance
//   ImuIntegrator    drivers/ICM20948.py        gyro bias, heading integration, both of the above
// Pure math: no bus, no clock. Time comes in as each sample's timestamp.
#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "core/config.hpp"
#include "robosense/shm_layout.hpp"

namespace robosense {

// drivers/tilt.py TIP_CODES.
enum class TipState : int32_t {
  kUnknown = -1,
  kUpright = 0,
  kTilted = 1,
  kOnBack = 2,
  kOnFront = 3,
  kLeftSide = 4,
  kRightSide = 5,
  kInverted = 6,
};

struct TipTransition {
  TipState from;
  TipState to;
  double tilt_deg;
  double held_sec;
  double fx, fy, fz;
};

// classify_orientation(): returns the label and the tilt in degrees.
std::pair<TipState, double> classify_orientation(double fx, double fy, double fz, double upright_max_deg,
                                                 double tipped_min_deg, double inverted_min_deg);

class TiltTracker {
 public:
  TiltTracker(const TiltConfig& cfg, double lsb_per_g);
  std::optional<TipTransition> update(double ax_raw, double ay_raw, double az_raw, double dt);

  [[nodiscard]] TipState state() const { return state_; }
  [[nodiscard]] double tilt_deg() const { return tilt_deg_; }
  [[nodiscard]] bool gravity_ok() const { return gravity_ok_; }
  [[nodiscard]] double held_sec() const { return held_sec_; }
  [[nodiscard]] std::array<double, 3> filtered() const { return filtered_.value_or(std::array<double, 3>{}); }
  // Fast tilt (fast_tau_sec EMA, no dwell, no hold): for the motion stop, never for classification.
  [[nodiscard]] double fast_tilt_deg() const { return fast_tilt_deg_; }
  [[nodiscard]] bool fast_gravity_ok() const { return fast_ok_; }
  [[nodiscard]] std::array<double, 3> fast_filtered() const { return fast_.value_or(std::array<double, 3>{}); }

 private:
  [[nodiscard]] std::array<double, 3> axis_map(double ax, double ay, double az) const;
  TipTransition commit(TipState next);

  double lsb_per_g_;
  AxisSpec forward_, left_, up_;
  double tau_sec_, gravity_tol_g_, upright_max_deg_, tipped_min_deg_, hysteresis_deg_;
  double inverted_min_deg_, dwell_sec_, unknown_after_sec_, fast_tau_sec_;
  double ref_pitch_rad_ = 0.0;
  double ref_roll_rad_ = 0.0;

  std::optional<std::array<double, 3>> filtered_;
  std::optional<std::array<double, 3>> fast_;
  double fast_tilt_deg_ = 0.0;
  bool fast_ok_ = false;
  TipState state_ = TipState::kUnknown;
  double tilt_deg_ = 0.0;
  bool gravity_ok_ = false;
  double held_sec_ = 0.0;
  std::optional<TipState> candidate_;
  double candidate_sec_ = 0.0;
  double reject_sec_ = 0.0;
};

class StationaryGate {
 public:
  StationaryGate(const StationaryConfig& cfg, double gyro_lsb_per_dps, double accel_lsb_per_g);
  void update(double ax_raw, double ay_raw, double az_raw, double gz_raw, double dt,
              std::optional<double> gz_bias_raw);

  [[nodiscard]] bool is_stationary() const { return stationary_; }
  [[nodiscard]] double gyro_std_dps() const { return gyro_std_now_; }
  [[nodiscard]] double accel_std_g() const { return accel_std_now_; }

 private:
  double gyro_lsb_per_dps_, accel_lsb_per_g_, gyro_std_dps_, accel_std_g_;
  double variance_tau_sec_, enter_dwell_sec_, exit_dwell_sec_;

  std::optional<double> gz_mean_;
  double gz_sq_mean_ = 0.0;
  double accel_mean_ = 0.0;
  double accel_sq_mean_ = 0.0;
  double gyro_std_now_ = 0.0;
  double accel_std_now_ = 0.0;
  bool stationary_ = false;
  std::optional<bool> candidate_;
  double candidate_sec_ = 0.0;
};

struct ImuRaw {
  int16_t ax, ay, az, gx, gy, gz, mx, my, mz;
};

// The sample path of ICM20948Reader.poll_once(): dt, the stationary gate, bias calibration and
// tracking, heading integration and the tilt tracker, in that order.
class ImuIntegrator {
 public:
  explicit ImuIntegrator(const ImuConfig& cfg);

  // Returns a tip transition when this sample committed one.
  std::optional<TipTransition> update(int64_t t_ns, const ImuRaw& raw);

  [[nodiscard]] shm::ImuSample sample(int64_t read_done_ns, uint64_t error_count) const;

  void reset_heading();     // zero heading, keep the bias; bumps heading_epoch
  void recalibrate_bias();  // re-average the next bias_samples samples; keeps heading
  [[nodiscard]] uint64_t heading_epoch() const { return heading_epoch_; }
  [[nodiscard]] bool bias_converged() const { return bias_count_ >= bias_samples_; }

 private:
  void nudge_bias(double gz_raw, double dt);

  double gyro_lsb_per_dps_;
  int bias_samples_;
  double max_abs_dt_sec_;
  double heading_sign_;
  double yaw_scale_cw_, yaw_scale_ccw_;
  double gyro_deadband_dps_;
  std::optional<double> stationary_deadband_dps_;
  double bias_track_tau_sec_, bias_track_max_rate_;
  double bias_recal_motion_sec_, bias_recal_max_age_sec_;

  std::optional<TiltTracker> tilt_;
  std::optional<StationaryGate> gate_;

  bool have_prev_ = false;
  int64_t prev_t_ns_ = 0;
  int64_t t_ns_ = 0;
  double dt_ = 0.0;
  ImuRaw raw_{};

  double gz_bias_raw_ = 0.0;
  int bias_count_ = 0;
  double bias_sum_ = 0.0;
  std::optional<int64_t> last_bias_update_ns_;
  double motion_sec_since_bias_update_ = 0.0;
  double heading_deg_total_ = 0.0;
  uint64_t heading_epoch_ = 0;
};

}  // namespace robosense
