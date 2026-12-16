// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

#include "core/config.hpp"

namespace robosense {
namespace {

std::string error_of(const std::string& text) {
  try {
    parse_config(text);
  } catch (const std::runtime_error& e) {
    return e.what();
  }
  return "";
}

TEST(Config, RobotFilesParse) {
  for (const char* robot : {"pi5-example", "pi4-example"}) {
    const Config c = load_config_file(std::string(ROBOSENSE_SOURCE_DIR) + "/config/" + robot + ".toml");
    EXPECT_EQ(c.battery.address, 0x41);
    EXPECT_DOUBLE_EQ(c.battery.rate_hz, 0.5);
    ASSERT_EQ(c.battery.soc_curve_per_cell.size(), 4U);
    EXPECT_DOUBLE_EQ(c.battery.soc_curve_per_cell[2].first, 1.23);
    EXPECT_EQ(c.encoder.address, 0x73);
    EXPECT_EQ(c.encoder.left_sign, -1);
    EXPECT_EQ(c.daemon.bus.cpus, std::vector<int>{3});
    EXPECT_EQ(c.daemon.bus.fifo_priority, 10);
    EXPECT_EQ(c.imu.address, 0x69);
    EXPECT_DOUBLE_EQ(c.imu.rate_hz, 225.0);
    EXPECT_EQ(c.imu.bias_samples, 2250);
    EXPECT_EQ(c.imu.int_gpio_line, 7);
    EXPECT_EQ(c.imu.tilt.upright_ref_raw, (std::vector<double>{800.0, -600.0, 16270.0}));
    EXPECT_DOUBLE_EQ(c.imu.stationary.deadband_dps, 7.0);
    EXPECT_EQ(c.servo.position_max, (std::vector<double>{185.0, 130.0}));
    // pi5-example captures the OV9281's native 1280x800 (413a9f2); pi4-example keeps 640x400.
    const bool pi5 = std::string(robot) == "pi5-example";
    EXPECT_EQ(c.camera.width, pi5 ? 1280U : 640U);
    EXPECT_EQ(c.camera.height, pi5 ? 800U : 400U);
    EXPECT_EQ(c.camera.frame_duration_us, 8000);
    EXPECT_EQ(c.camera.model, "ov9281");
    EXPECT_EQ(c.proximity.left_address, 0x30);
    EXPECT_EQ(c.proximity.left_xshut_line, 21);
    EXPECT_EQ(c.proximity.right_xshut_line, 20);
    EXPECT_EQ(c.distance_array.address, 0x32);
    EXPECT_EQ(c.distance_array.xshut_line, 16);
    EXPECT_TRUE(c.distance_array.xshut_reset_high);
    EXPECT_EQ(c.distance_array.ranging_hz, 5);
  }
}

TEST(Config, TofChecks) {
  EXPECT_NE(error_of("[proximity]\nleft_address = 0x31\n").find("must differ"), std::string::npos);
  EXPECT_NE(error_of("[proximity]\nright_address = 0x29\n").find("0x29"), std::string::npos);
  EXPECT_NE(error_of("[proximity]\nleft_xshut_line = 20\n").find("XSHUT lines"), std::string::npos);
  EXPECT_NE(error_of("[distance_array]\naddress = 0x30\n").find("collides"), std::string::npos);
  EXPECT_NE(error_of("[distance_array]\nresolution = 32\n").find("16 (4x4) or 64"), std::string::npos);
  EXPECT_NE(error_of("[distance_array]\nsettle_sec = 0.0\n").find("settle_sec"), std::string::npos);
  EXPECT_NE(error_of("[proximity]\nstall_sec = 0.0\n").find("stall_sec"), std::string::npos);
  EXPECT_EQ(error_of("[proximity]\nenable = false\n[distance_array]\naddress = 0x30\n"), "");
}

TEST(Config, CameraAndServoChecks) {
  EXPECT_NE(error_of("[camera]\nwidth = 642\n").find("multiple of 8"), std::string::npos);
  EXPECT_NE(error_of("[camera]\nrestart_timeout_sec = 0.5\n").find("restart_timeout_sec"), std::string::npos);
  EXPECT_NE(error_of("[servo]\nposition_min = [0.0]\n").find("one entry per channel"), std::string::npos);
  EXPECT_NE(error_of("[servo]\nmin_pulse_ms = 2.5\n").find("min_pulse_ms < max_pulse_ms"), std::string::npos);
}

TEST(Config, ImuAxes) {
  const Config c = parse_config("[imu.tilt]\naxis_forward = [1, -1.0]\naxis_left = [0, 1]\n");
  EXPECT_EQ(c.imu.tilt.axis_forward.index, 1);
  EXPECT_DOUBLE_EQ(c.imu.tilt.axis_forward.sign, -1.0);
  EXPECT_NE(error_of("[imu.tilt]\naxis_up = [0, 1.0]\n").find("each of 0, 1, 2 once"), std::string::npos);
  EXPECT_NE(error_of("[imu.tilt]\naxis_up = [2, 0.5]\n").find("axis 0-2"), std::string::npos);
  EXPECT_NE(error_of("[imu.tilt]\nupright_ref_raw = [1.0, 2.0]\n").find("3 values"), std::string::npos);
}

TEST(Config, EmptyFileGivesDefaults) {
  const Config c = parse_config("");
  EXPECT_EQ(c.daemon.i2c_bus, "/dev/i2c-1");
  EXPECT_FALSE(c.daemon.log_every_failure);
  EXPECT_TRUE(c.encoder.enable);
  EXPECT_DOUBLE_EQ(c.encoder.rate_hz, 50.0);
}

TEST(Config, LogEveryFailure) {
  EXPECT_TRUE(parse_config("[daemon]\nlog_every_failure = true\n").daemon.log_every_failure);
}

TEST(Config, IntegerAcceptedForFloat) {
  EXPECT_DOUBLE_EQ(parse_config("[encoder]\nrate_hz = 100\n").encoder.rate_hz, 100.0);
}

TEST(Config, UnknownKeyIsAnError) {
  EXPECT_NE(error_of("[encoder]\nrate_hx = 10.0\n").find("encoder.rate_hx: unknown key"), std::string::npos);
  EXPECT_NE(error_of("[bogus]\n").find("bogus: unknown key"), std::string::npos);
}

TEST(Config, WrongTypeAndRange) {
  EXPECT_NE(error_of("[battery]\nenable = 1\n").find("battery.enable"), std::string::npos);
  EXPECT_NE(error_of("[battery]\naddress = 0x80\n").find("out of range"), std::string::npos);
  EXPECT_NE(error_of("[encoder]\nleft_sign = 0\n").find("signs"), std::string::npos);
  EXPECT_NE(error_of("[encoder]\nrate_hz = -1\n").find("rate_hz"), std::string::npos);
  EXPECT_NE(error_of("[daemon.bus]\nfifo_priority = 120\n").find("out of range"), std::string::npos);
}

TEST(Config, CurveMustIncrease) {
  EXPECT_NE(error_of("[battery]\nsoc_curve_per_cell = [[1.2, 0.0], [1.1, 50.0]]\n").find("strictly increasing"),
            std::string::npos);
  EXPECT_NE(error_of("[battery]\nsoc_curve_per_cell = [[1.2, 0.0]]\n").find("two points"), std::string::npos);
}

TEST(Config, SyntaxErrorNamesLine) {
  EXPECT_NE(error_of("[encoder]\nrate_hz = = 3\n").find("line 2"), std::string::npos);
}

}  // namespace
}  // namespace robosense
