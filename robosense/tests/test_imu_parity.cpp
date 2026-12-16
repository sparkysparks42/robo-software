// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Replays tests/data/imu_parity.csv (written by tests/parity/gen_imu_parity.py from the Python
// reader) through ImuIntegrator and checks every output field of every sample.
#include <gtest/gtest.h>

#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "drivers/imu_filters.hpp"

namespace robosense {
namespace {

// Matches the constants at the top of gen_imu_parity.py.
ImuConfig parity_config() {
  ImuConfig c;
  c.gyro_lsb_per_dps = 131.0;
  c.accel_lsb_per_g = 16384.0;
  c.bias_samples = 100;
  c.gyro_deadband_dps = 0.08;
  c.heading_sign = 1.0;
  c.yaw_scale_cw = 1.0043;
  c.yaw_scale_ccw = 1.0042;
  c.max_abs_dt_sec = 0.2;
  c.tilt = TiltConfig{};
  c.tilt.upright_ref_raw = {800.0, -600.0, 16270.0};
  c.stationary = StationaryConfig{};
  c.stationary.recal_motion_sec = 4.0;
  return c;
}

std::vector<std::vector<std::string>> read_csv(const std::string& path) {
  std::ifstream in(path);
  EXPECT_TRUE(in.good()) << path;
  std::vector<std::vector<std::string>> rows;
  std::string line;
  std::getline(in, line);  // header
  while (std::getline(in, line)) {
    std::vector<std::string> cells;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) {
      cells.push_back(cell);
    }
    rows.push_back(std::move(cells));
  }
  return rows;
}

const char* tip_name(int32_t code) {
  static constexpr const char* kNames[] = {"unknown",  "upright",   "tilted",     "on_back",
                                           "on_front", "left_side", "right_side", "inverted"};
  return kNames[code + 1];
}

TEST(ImuParity, MatchesPythonReader) {
  const auto rows = read_csv(std::string(ROBOSENSE_SOURCE_DIR) + "/tests/data/imu_parity.csv");
  const auto tips = read_csv(std::string(ROBOSENSE_SOURCE_DIR) + "/tests/data/imu_parity_tips.csv");
  ASSERT_GT(rows.size(), 1000U);
  ASSERT_GE(tips.size(), 3U);

  ImuIntegrator integ(parity_config());
  size_t tip_i = 0;
  constexpr double kTol = 1e-9;
  for (size_t i = 0; i < rows.size(); ++i) {
    const auto& r = rows[i];
    ASSERT_EQ(r.size(), 28U) << "row " << i;
    const int64_t t_ns = std::stoll(r[0]);
    auto i16 = [&r](size_t k) { return static_cast<int16_t>(std::stoi(r[k])); };
    const ImuRaw raw{i16(1), i16(2), i16(3), i16(4), i16(5), i16(6), i16(7), i16(8), i16(9)};
    const int op = std::stoi(r[10]);
    if (op == 1) {
      integ.reset_heading();
    } else if (op == 2) {
      integ.recalibrate_bias();
    }
    const auto transition = integ.update(t_ns, raw);
    const shm::ImuSample s = integ.sample(t_ns, 0);
    auto d = [&r](size_t k) { return std::stod(r[k]); };
    SCOPED_TRACE("row " + std::to_string(i));
    EXPECT_NEAR(s.dt, d(11), kTol);
    EXPECT_NEAR(s.gz_bias_raw, d(12), kTol);
    EXPECT_NEAR(s.heading_deg_total, d(13), kTol);
    EXPECT_NEAR(s.tilt_deg, d(14), kTol);
    EXPECT_NEAR(s.tip_held_sec, d(15), kTol);
    EXPECT_NEAR(s.tip_fx, d(16), kTol);
    EXPECT_NEAR(s.tip_fy, d(17), kTol);
    EXPECT_NEAR(s.tip_fz, d(18), kTol);
    EXPECT_NEAR(s.stationary_gyro_std_dps, d(19), kTol);
    EXPECT_NEAR(s.stationary_accel_std_g, d(20), kTol);
    EXPECT_NEAR(s.bias_stale_sec, d(21), kTol);
    EXPECT_EQ(s.bias_count, static_cast<uint32_t>(std::stoi(r[22])));
    EXPECT_EQ(s.bias_converged, std::stoi(r[23]));
    EXPECT_EQ(s.tip_code, std::stoi(r[24]));
    EXPECT_EQ(s.tip_ok, std::stoi(r[25]));
    EXPECT_EQ(s.stationary, std::stoi(r[26]));
    EXPECT_EQ(s.bias_needs_recal, std::stoi(r[27]));

    if (transition) {
      ASSERT_LT(tip_i, tips.size());
      const auto& e = tips[tip_i++];
      EXPECT_EQ(std::stoll(e[0]), t_ns);
      EXPECT_STREQ(tip_name(static_cast<int32_t>(transition->from)), e[1].c_str());
      EXPECT_STREQ(tip_name(static_cast<int32_t>(transition->to)), e[2].c_str());
      EXPECT_NEAR(transition->tilt_deg, std::stod(e[3]), kTol);
      EXPECT_NEAR(transition->held_sec, std::stod(e[4]), kTol);
    }
    if (HasFailure()) {
      return;  // one row's mismatch is enough to read
    }
  }
  EXPECT_EQ(tip_i, tips.size());
}

}  // namespace
}  // namespace robosense
