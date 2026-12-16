// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// The daemon's PMW3901 stream: turning motion bursts into published samples, with the IMU yaw measured over
// the same interval, and telling a live chip from a missing one.
#pragma once

#include <cmath>
#include <cstdint>

#include "core/config.hpp"
#include "drivers/pmw3901.hpp"
#include "robosense/shm_layout.hpp"

namespace robosense {

// SPI has no acknowledge: a chip that is unplugged, unpowered or not selected reads back whatever the
// floating MISO line settles to, all zeros or all ones, without an error. A live chip never reports
// zero shutter with a black image, nor a saturated burst with every byte 0xFF.
inline bool pmw3901_burst_is_dead(const Pmw3901Sample& s) {
  const bool zeros = s.shutter == 0 && s.squal == 0 && s.raw_max == 0 && s.raw_sum == 0;
  const bool ones = s.shutter == 0xFFFF && s.squal == 0xFF && s.raw_max == 0xFF && s.raw_min == 0xFF;
  return zeros || ones;
}

// Robot-frame yaw integrated between two flow bursts, from the IMU samples published in between, so a consumer
// can take out the sideways sweep of an off-centre sensor during a turn. The up axis is imu.tilt's (the gyro
// shares the accelerometer's axes); the bias is the heading integrator's own (gz_bias_raw).
class FlowGyro {
 public:
  explicit FlowGyro(const ImuConfig& imu) : imu_(imu) {}

  void add(const shm::ImuSample& s) {
    if (!(s.dt > 0.0)) {
      return;
    }
    const double raw[3] = {static_cast<double>(s.gx), static_cast<double>(s.gy),
                           static_cast<double>(s.gz) - s.gz_bias_raw};
    const AxisSpec& up = imu_.tilt.axis_up;
    const int i = up.index >= 0 && up.index <= 2 ? up.index : 2;
    yaw_ += up.sign * raw[i] / imu_.gyro_lsb_per_dps * (M_PI / 180.0) * s.dt;
    ++samples_;
  }

  // Starts the next interval.
  void clear() {
    yaw_ = 0.0;
    samples_ = 0;
  }

  [[nodiscard]] double yaw() const { return yaw_; }
  [[nodiscard]] uint32_t samples() const { return samples_; }

 private:
  const ImuConfig& imu_;
  double yaw_ = 0.0;
  uint32_t samples_ = 0;
};

// `prev_t_ns` 0 = the first sample after bring-up (dt 0).
inline shm::OpticalFlowSample make_flow_sample(const Pmw3901Sample& b, const FlowGyro& g, int64_t prev_t_ns,
                                               uint64_t errors, uint64_t recoveries) {
  shm::OpticalFlowSample s{};
  s.t_ns = b.t_ns;
  s.dt = prev_t_ns > 0 && b.t_ns > prev_t_ns ? static_cast<double>(b.t_ns - prev_t_ns) / 1e9 : 0.0;
  s.gyro_yaw_rad = g.yaw();
  s.dx = b.dx;
  s.dy = b.dy;
  s.shutter = b.shutter;
  s.squal = b.squal;
  s.raw_sum = b.raw_sum;
  s.raw_max = b.raw_max;
  s.raw_min = b.raw_min;
  s.motion = b.motion ? 1 : 0;
  s.surface_ok = !(b.squal < 0x19 && (b.shutter >> 8) == 0x1F) ? 1 : 0;
  s.gyro_samples = g.samples();
  s.error_count = errors;
  s.recoveries = recoveries;
  return s;
}

}  // namespace robosense
