// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "drivers/encoder.hpp"

#include <array>
#include <numbers>

namespace robosense {

EncoderCounter::EncoderCounter(const EncoderConfig& cfg)
    : left_sign_(cfg.left_sign >= 0 ? 1 : -1),
      right_sign_(cfg.right_sign >= 0 ? 1 : -1),
      inches_per_tick_(cfg.drive_diameter_mm * std::numbers::pi / 25.4 / cfg.ticks_per_rev) {}

void EncoderCounter::update(uint16_t left_word, uint16_t right_word) {
  if (primed_) {
    left_cum_ += wrap16_delta(left_word, left_prev_);
    right_cum_ += wrap16_delta(right_word, right_prev_);
  }
  // The first read only sets the baseline: there is no previous word to take a delta from.
  primed_ = true;
  left_prev_ = left_word;
  right_prev_ = right_word;
}

void EncoderCounter::zero() {
  left_base_ = left_cum_ * left_sign_;
  right_base_ = right_cum_ * right_sign_;
}

double EncoderCounter::ticks_to_inches(int64_t ticks) const {
  return static_cast<double>(ticks) * inches_per_tick_;
}

shm::EncoderSample EncoderCounter::sample(int64_t t_ns) const {
  shm::EncoderSample s{};
  s.t_ns = t_ns;
  s.left_ticks = left_cum_ * left_sign_ - left_base_;
  s.right_ticks = right_cum_ * right_sign_ - right_base_;
  s.left_in = ticks_to_inches(s.left_ticks);
  s.right_in = ticks_to_inches(s.right_ticks);
  s.left_raw_word = left_prev_;
  s.right_raw_word = right_prev_;
  return s;
}

int QwiicEncoder::read_word(uint8_t reg, uint16_t& out) {
  const std::array<uint8_t, 1> wr{reg};
  std::array<uint8_t, 2> rd{};
  const int err = bus_.write_read(addr_, wr, rd);
  if (err == 0) {
    out = static_cast<uint16_t>(rd[0] | (rd[1] << 8));
  }
  return err;
}

int QwiicEncoder::probe() {
  uint16_t id = 0;
  return read_word(qder::kRegId, id);
}

int QwiicEncoder::read_counts(uint16_t& left, uint16_t& right) {
  if (int err = read_word(qder::kRegCount1, left); err != 0) {
    return err;
  }
  return read_word(qder::kRegCount2, right);
}

int QwiicEncoder::read_limit(uint16_t& limit) { return read_word(qder::kRegLimit, limit); }

int QwiicEncoder::write_limit(uint16_t limit) {
  const std::array<uint8_t, 3> wr{qder::kRegLimit, static_cast<uint8_t>(limit & 0xFF),
                                  static_cast<uint8_t>(limit >> 8)};
  return bus_.write(addr_, wr);
}

}  // namespace robosense
