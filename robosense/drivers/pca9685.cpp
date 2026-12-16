// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "drivers/pca9685.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <thread>

namespace robosense {

uint8_t pca_prescale(double pwm_hz) {
  return static_cast<uint8_t>(std::clamp(std::nearbyint(pca::kOscHz / (4096.0 * pwm_hz)) - 1.0, 3.0, 255.0));
}

uint16_t pca_off_count(double position, double pwm_hz, double min_pulse_ms, double max_pulse_ms) {
  const double pulse_sec = ((position / 90.0) * (max_pulse_ms - min_pulse_ms) + min_pulse_ms) / 1000.0;
  const double resolution_sec = 1.0 / pwm_hz / 4096.0;
  return static_cast<uint16_t>(std::clamp(std::nearbyint(pulse_sec / resolution_sec), 0.0, 4095.0));
}

int Pca9685::read_reg(uint8_t reg, uint8_t& out) {
  const std::array<uint8_t, 1> wr{reg};
  std::array<uint8_t, 1> rd{};
  const int err = bus_.write_read(addr_, wr, rd);
  out = rd[0];
  return err;
}

int Pca9685::write_reg(uint8_t reg, uint8_t value) {
  const std::array<uint8_t, 2> wr{reg, value};
  return bus_.write(addr_, wr);
}

int Pca9685::probe() {
  uint8_t mode1 = 0;
  return read_reg(pca::kMode1, mode1);
}

int Pca9685::configure(double pwm_hz, bool& changed) {
  changed = false;
  const uint8_t want = pca_prescale(pwm_hz);
  uint8_t mode1 = 0;
  uint8_t prescale = 0;
  int err = read_reg(pca::kMode1, mode1);
  err = err != 0 ? err : read_reg(pca::kPreScale, prescale);
  if (err != 0) {
    return err;
  }
  const bool awake = (mode1 & pca::kMode1Sleep) == 0;
  const bool ai = (mode1 & pca::kMode1AutoIncrement) != 0;
  if (prescale == want && awake && ai) {
    return 0;
  }
  changed = true;
  // PRE_SCALE is writable only while asleep. Keep the other MODE1 bits; never write RESTART here.
  const auto base = static_cast<uint8_t>(mode1 & ~(pca::kMode1Restart | pca::kMode1Sleep));
  if (prescale != want) {
    err = write_reg(pca::kMode1, static_cast<uint8_t>(base | pca::kMode1Sleep));
    err = err != 0 ? err : write_reg(pca::kPreScale, want);
    if (err != 0) {
      return err;
    }
  }
  err = write_reg(pca::kMode1, static_cast<uint8_t>(base | pca::kMode1AutoIncrement));
  std::this_thread::sleep_for(std::chrono::microseconds(500));  // oscillator start-up
  return err;
}

int Pca9685::set_off_count(int channel, uint16_t off) {
  // LEDn_ON_L, ON_H, OFF_L, OFF_H in one auto-increment write; ON = 0 also clears full-on, and
  // off < 4096 clears full-off.
  const std::array<uint8_t, 5> wr{static_cast<uint8_t>(pca::kLed0OnL + 4 * channel), 0, 0,
                                  static_cast<uint8_t>(off & 0xFF), static_cast<uint8_t>(off >> 8)};
  return bus_.write(addr_, wr);
}

}  // namespace robosense
