// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <cmath>

#include "drivers/battery.hpp"
#include "fake_bus.hpp"

namespace robosense {
namespace {

const std::vector<std::pair<double, double>> kCurve{{1.00, 0.0}, {1.15, 10.0}, {1.23, 90.0}, {1.40, 100.0}};

// Expected values computed with drivers/ina226.py::battery_percent_curve / battery_percent.
TEST(BatteryPercent, CurveMatchesPython) {
  EXPECT_NEAR(*battery_percent_curve(12.0, 10, kCurve), 60.0, 1e-9);
  EXPECT_NEAR(*battery_percent_curve(11.0, 10, kCurve), 6.666666666666667, 1e-9);
  EXPECT_DOUBLE_EQ(*battery_percent_curve(14.5, 10, kCurve), 100.0);
  EXPECT_DOUBLE_EQ(*battery_percent_curve(9.0, 10, kCurve), 0.0);
  EXPECT_FALSE(battery_percent_curve(12.0, 0, kCurve).has_value());
  EXPECT_FALSE(battery_percent_curve(12.0, 10, {{1.2, 0.0}, {1.1, 5.0}}).has_value());
}

TEST(BatteryPercent, LinearMatchesPython) {
  EXPECT_NEAR(*battery_percent_linear(12.05, 10.5, 13.6), 50.0, 1e-9);
  EXPECT_DOUBLE_EQ(*battery_percent_linear(9.0, 10.5, 13.6), 0.0);
  EXPECT_DOUBLE_EQ(*battery_percent_linear(14.0, 10.5, 13.6), 100.0);
  EXPECT_FALSE(battery_percent_linear(12.0, 13.6, 10.5).has_value());
}

TEST(BatteryFilter, BoxcarOverWindowSamples) {
  BatteryConfig cfg;
  cfg.rate_hz = 0.5;
  cfg.filter_window_sec = 6.0;  // 3 samples
  cfg.soc_curve_per_cell = kCurve;
  BatteryFilter f(cfg);
  auto s = f.update(1, {12.0, 0.5, 6.0, 0.05});
  EXPECT_DOUBLE_EQ(s.voltage_v, 12.0);
  f.update(2, {12.3, 0.5, 6.0, 0.05});
  s = f.update(3, {12.6, 0.5, 6.0, 0.05});
  EXPECT_NEAR(s.voltage_v, 12.3, 1e-12);
  s = f.update(4, {13.2, 0.5, 6.0, 0.05});  // 12.0 drops out
  EXPECT_NEAR(s.voltage_v, 12.7, 1e-12);
  EXPECT_DOUBLE_EQ(s.voltage_raw_v, 13.2);
  EXPECT_NEAR(s.percent, *battery_percent_curve(12.7, 10, kCurve), 1e-12);
  EXPECT_EQ(s.valid, 1U);
  EXPECT_EQ(s.t_ns, 4);
}

TEST(BatteryFilter, NoValidPercentIsNan) {
  BatteryConfig cfg;
  cfg.soc_curve_per_cell.clear();
  cfg.voltage_full_v = 10.0;
  cfg.voltage_empty_v = 12.0;
  BatteryFilter f(cfg);
  EXPECT_TRUE(std::isnan(f.update(1, {12.0, 0, 0, 0}).percent));
}

TEST(BatteryFilter, ZeroWindowIsUnfiltered) {
  BatteryConfig cfg;
  cfg.filter_window_sec = 0.0;
  BatteryFilter f(cfg);
  f.update(1, {11.0, 0, 0, 0});
  EXPECT_DOUBLE_EQ(f.update(2, {12.0, 0, 0, 0}).voltage_v, 12.0);
}

TEST(Ina226, ReadsMsbFirstRegisters) {
  test::FakeBus bus;
  auto& d = bus.devices[0x41];
  d.regs[ina226::kRegDieId] = 0x2260;
  d.regs[ina226::kRegBusVoltage] = 9600;     // 12.0 V
  d.regs[ina226::kRegShuntVoltage] = 0xFF38;  // -200 * 2.5 uV = -0.5 mV
  Ina226 ina(bus, 0x41, 0.1);
  EXPECT_EQ(ina.probe(), 0);
  EXPECT_EQ(ina.configure(0x4527), 0);
  EXPECT_EQ(d.regs[ina226::kRegConfig], 0x4527);
  Ina226Reading r{};
  ASSERT_EQ(ina.read(r), 0);
  EXPECT_DOUBLE_EQ(r.voltage_v, 12.0);
  EXPECT_NEAR(r.shunt_v, -0.0005, 1e-12);
  EXPECT_NEAR(r.current_a, -0.005, 1e-12);
  EXPECT_NEAR(r.power_w, -0.06, 1e-12);
}

TEST(Ina226, ProbeRejectsOtherChips) {
  test::FakeBus bus;
  bus.devices[0x41].regs[ina226::kRegDieId] = 0x2190;
  Ina226 ina(bus, 0x41, 0.1);
  EXPECT_EQ(ina.probe(), ENODEV);
  Ina226 missing(bus, 0x44, 0.1);
  EXPECT_EQ(missing.probe(), ENXIO);
}

}  // namespace
}  // namespace robosense
