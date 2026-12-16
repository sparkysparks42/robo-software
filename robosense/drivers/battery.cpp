// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "drivers/battery.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <numeric>

namespace robosense {

int Ina226::read_reg16(uint8_t reg, uint16_t& out) {
  const std::array<uint8_t, 1> wr{reg};
  std::array<uint8_t, 2> rd{};
  const int err = bus_.write_read(addr_, wr, rd);
  if (err == 0) {
    out = static_cast<uint16_t>((rd[0] << 8) | rd[1]);
  }
  return err;
}

int Ina226::probe() {
  uint16_t id = 0;
  const int err = read_reg16(ina226::kRegDieId, id);
  if (err != 0) {
    return err;
  }
  return ina226::die_id_matches(id) ? 0 : ENODEV;
}

int Ina226::configure(uint16_t config) {
  const std::array<uint8_t, 3> wr{ina226::kRegConfig, static_cast<uint8_t>(config >> 8),
                                  static_cast<uint8_t>(config & 0xFF)};
  return bus_.write(addr_, wr);
}

int Ina226::read(Ina226Reading& out) {
  uint16_t shunt_raw = 0;
  uint16_t bus_raw = 0;
  if (int err = read_reg16(ina226::kRegShuntVoltage, shunt_raw); err != 0) {
    return err;
  }
  if (int err = read_reg16(ina226::kRegBusVoltage, bus_raw); err != 0) {
    return err;
  }
  out.shunt_v = ina226::shunt_voltage_v(shunt_raw);
  out.voltage_v = ina226::bus_voltage_v(bus_raw);
  out.current_a = out.shunt_v / shunt_ohms_;
  out.power_w = out.voltage_v * out.current_a;
  return 0;
}

std::optional<double> battery_percent_curve(double voltage_v, int cells_series,
                                            const std::vector<std::pair<double, double>>& curve) {
  if (cells_series <= 0 || curve.size() < 2) {
    return std::nullopt;
  }
  for (size_t i = 1; i < curve.size(); ++i) {
    if (curve[i].first <= curve[i - 1].first) {
      return std::nullopt;
    }
  }
  const double v = voltage_v / cells_series;
  if (v <= curve.front().first) {
    return curve.front().second;
  }
  for (size_t i = 1; i < curve.size(); ++i) {
    const auto [v0, p0] = curve[i - 1];
    const auto [v1, p1] = curve[i];
    if (v <= v1) {
      return p0 + (p1 - p0) * (v - v0) / (v1 - v0);
    }
  }
  return curve.back().second;
}

std::optional<double> battery_percent_linear(double voltage_v, double empty_v, double full_v) {
  if (full_v <= empty_v) {
    return std::nullopt;
  }
  return std::clamp((voltage_v - empty_v) / (full_v - empty_v) * 100.0, 0.0, 100.0);
}

void BatteryFilter::resize(double rate_hz) {
  window_ = static_cast<size_t>(std::max<long>(1, std::lround(cfg_.filter_window_sec * rate_hz)));
  while (volts_.size() > window_) {
    volts_.pop_front();
  }
}

shm::BatterySample BatteryFilter::update(int64_t t_ns, const Ina226Reading& reading) {
  volts_.push_back(reading.voltage_v);
  if (volts_.size() > window_) {
    volts_.pop_front();
  }
  const double filtered = std::accumulate(volts_.begin(), volts_.end(), 0.0) / static_cast<double>(volts_.size());
  const std::optional<double> percent =
      cfg_.soc_curve_per_cell.empty()
          ? battery_percent_linear(filtered, cfg_.voltage_empty_v, cfg_.voltage_full_v)
          : battery_percent_curve(filtered, cfg_.cells_series, cfg_.soc_curve_per_cell);
  shm::BatterySample s{};
  s.t_ns = t_ns;
  s.voltage_v = filtered;
  s.voltage_raw_v = reading.voltage_v;
  s.current_a = reading.current_a;
  s.power_w = reading.power_w;
  s.percent = percent.value_or(std::nan(""));
  s.valid = 1;
  return s;
}

}  // namespace robosense
