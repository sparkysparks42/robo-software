// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// INA226 battery monitor (port of drivers/ina226.py) and the battery processing from
// drivers/sensor_hub.py::_poll_battery_once: boxcar voltage filter, then percent from the per-cell
// curve or the linear empty/full map.
#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <utility>
#include <vector>

#include "core/config.hpp"
#include "drivers/i2c_bus.hpp"
#include "robosense/shm_layout.hpp"

namespace robosense {

namespace ina226 {
inline constexpr uint8_t kRegConfig = 0x00;
inline constexpr uint8_t kRegShuntVoltage = 0x01;
inline constexpr uint8_t kRegBusVoltage = 0x02;
inline constexpr uint8_t kRegDieId = 0xFF;
inline constexpr uint16_t kDieIdIna226 = 0x226;  // upper 12 bits; the low 4 are the revision
inline constexpr double kShuntLsbV = 2.5e-6;
inline constexpr double kBusLsbV = 1.25e-3;

inline double shunt_voltage_v(uint16_t raw) { return static_cast<int16_t>(raw) * kShuntLsbV; }
inline double bus_voltage_v(uint16_t raw) { return (raw & 0x7FFF) * kBusLsbV; }
inline bool die_id_matches(uint16_t raw) { return (raw >> 4) == kDieIdIna226; }
}  // namespace ina226

struct Ina226Reading {
  double voltage_v;
  double current_a;
  double power_w;
  double shunt_v;
};

class Ina226 {
 public:
  Ina226(I2cBus& bus, uint8_t address, double shunt_ohms) : bus_(bus), addr_(address), shunt_ohms_(shunt_ohms) {}
  // 0 or errno. ENODEV when something answers but is not an INA226.
  int probe();
  int configure(uint16_t config);
  int read(Ina226Reading& out);

 private:
  // The INA226 sends registers MSB first (the opposite of SMBus word reads).
  int read_reg16(uint8_t reg, uint16_t& out);

  I2cBus& bus_;
  uint8_t addr_;
  double shunt_ohms_;
};

// Percent from pack voltage through a per-cell (volts, percent) table, linear between points and
// clamped to its ends. nullopt for a bad cell count or table.
std::optional<double> battery_percent_curve(double voltage_v, int cells_series,
                                            const std::vector<std::pair<double, double>>& curve);
// Linear map clamped to [0, 100]; nullopt when full <= empty.
std::optional<double> battery_percent_linear(double voltage_v, double empty_v, double full_v);

class BatteryFilter {
 public:
  explicit BatteryFilter(const BatteryConfig& cfg) : cfg_(cfg) { resize(cfg.rate_hz); }
  // The window is sized in samples (window_sec * rate), so a rate change resizes it.
  void resize(double rate_hz);
  shm::BatterySample update(int64_t t_ns, const Ina226Reading& reading);

 private:
  BatteryConfig cfg_;
  size_t window_ = 1;
  std::deque<double> volts_;
};

}  // namespace robosense
