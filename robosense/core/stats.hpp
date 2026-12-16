// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Timing statistics shared by the scheduler and the IMU: a fixed ring of recent samples in
// nanoseconds, read out as microsecond percentiles.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace robosense {

inline double percentile_us(std::vector<int64_t> v, double q) {
  if (v.empty()) {
    return 0.0;
  }
  const auto k = static_cast<size_t>(std::lround(q * static_cast<double>(v.size() - 1)));
  std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(k), v.end());
  return static_cast<double>(v[k]) / 1000.0;
}

inline double max_us(const std::vector<int64_t>& v) {
  return v.empty() ? 0.0 : static_cast<double>(*std::max_element(v.begin(), v.end())) / 1000.0;
}

class History {
 public:
  explicit History(size_t capacity = 2048) : cap_(capacity) { v_.reserve(capacity); }

  void add(int64_t ns) {
    if (v_.size() < cap_) {
      v_.push_back(ns);
    } else {
      v_[pos_] = ns;
    }
    pos_ = (pos_ + 1) % cap_;
  }
  void clear() {
    v_.clear();
    pos_ = 0;
  }
  [[nodiscard]] double p_us(double q) const { return percentile_us(v_, q); }
  [[nodiscard]] double max_us() const { return robosense::max_us(v_); }
  [[nodiscard]] double mean_us() const {
    if (v_.empty()) {
      return 0.0;
    }
    double sum = 0.0;
    for (const int64_t x : v_) {
      sum += static_cast<double>(x);
    }
    return sum / static_cast<double>(v_.size()) / 1000.0;
  }

 private:
  size_t cap_;
  size_t pos_ = 0;
  std::vector<int64_t> v_;
};

}  // namespace robosense
