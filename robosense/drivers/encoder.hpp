// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Dual encoder reader on the SparkFun Auto pHAT (Qwiic Dual Encoder Reader
// register map; port of drivers/encoders.py).
//
// The COUNT registers are signed 16-bit and wrap; EncoderCounter folds wrap-safe deltas into an
// unbounded count, and zero() only moves a software baseline (no bus write), as in the Python
// EncoderTracker.
#pragma once

#include <cstdint>

#include "core/config.hpp"
#include "drivers/i2c_bus.hpp"
#include "robosense/shm_layout.hpp"

namespace robosense {

namespace qder {
inline constexpr uint8_t kRegId = 0x00;
inline constexpr uint8_t kRegCount1 = 0x05;
inline constexpr uint8_t kRegCount2 = 0x09;
inline constexpr uint8_t kRegLimit = 0x12;
}  // namespace qder

class EncoderCounter {
 public:
  explicit EncoderCounter(const EncoderConfig& cfg);
  void update(uint16_t left_word, uint16_t right_word);
  void zero();
  [[nodiscard]] shm::EncoderSample sample(int64_t t_ns) const;
  [[nodiscard]] double ticks_to_inches(int64_t ticks) const;

  static int64_t wrap16_delta(uint16_t current, uint16_t prev) {
    return static_cast<int16_t>(static_cast<uint16_t>(current - prev));
  }

 private:
  int left_sign_;
  int right_sign_;
  double inches_per_tick_;
  bool primed_ = false;
  uint16_t left_prev_ = 0;
  uint16_t right_prev_ = 0;
  int64_t left_cum_ = 0;
  int64_t right_cum_ = 0;
  int64_t left_base_ = 0;
  int64_t right_base_ = 0;
};

class QwiicEncoder {
 public:
  QwiicEncoder(I2cBus& bus, uint8_t address) : bus_(bus), addr_(address) {}
  int probe();
  // SMBus word reads, low byte first, as the Python driver's readWord().
  int read_counts(uint16_t& left, uint16_t& right);
  int read_limit(uint16_t& limit);
  int write_limit(uint16_t limit);

 private:
  int read_word(uint8_t reg, uint16_t& out);

  I2cBus& bus_;
  uint8_t addr_;
};

}  // namespace robosense
