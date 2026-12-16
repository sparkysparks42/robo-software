// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#pragma once

#include <time.h>

#include <cstdint>

namespace robosense {

inline constexpr int64_t kNsPerSec = 1'000'000'000;

// CLOCK_MONOTONIC in nanoseconds: the same clock as Python's time.monotonic().
inline int64_t monotonic_ns() {
  timespec ts{};
  ::clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * kNsPerSec + ts.tv_nsec;
}

inline timespec to_timespec(int64_t ns) {
  return timespec{static_cast<time_t>(ns / kNsPerSec), static_cast<long>(ns % kNsPerSec)};
}

}  // namespace robosense
