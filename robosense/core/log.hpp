// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Minimal leveled logging to stderr, which systemd puts in the journal. One line per call,
// written with a single write() so lines from different threads never interleave.
#pragma once

#include <cstdarg>
#include <cstdio>
#include <unistd.h>

namespace robosense::log {

enum class Level { kDebug = 0, kInfo = 1, kWarn = 2, kError = 3 };

inline Level& threshold() {
  static Level level = Level::kInfo;
  return level;
}

[[gnu::format(printf, 2, 3)]] inline void write(Level level, const char* fmt, ...) {
  if (level < threshold()) {
    return;
  }
  static constexpr const char* kTags[] = {"DEBUG", "INFO", "WARN", "ERROR"};
  char buf[1024];
  int n = std::snprintf(buf, sizeof(buf), "%s ", kTags[static_cast<int>(level)]);
  va_list ap;
  va_start(ap, fmt);
  n += std::vsnprintf(buf + n, sizeof(buf) - static_cast<size_t>(n) - 1, fmt, ap);
  va_end(ap);
  if (n > static_cast<int>(sizeof(buf)) - 2) {
    n = static_cast<int>(sizeof(buf)) - 2;
  }
  buf[n++] = '\n';
  [[maybe_unused]] auto r = ::write(STDERR_FILENO, buf, static_cast<size_t>(n));
}

}  // namespace robosense::log

#define RS_DEBUG(...) ::robosense::log::write(::robosense::log::Level::kDebug, __VA_ARGS__)
#define RS_INFO(...) ::robosense::log::write(::robosense::log::Level::kInfo, __VA_ARGS__)
#define RS_WARN(...) ::robosense::log::write(::robosense::log::Level::kWarn, __VA_ARGS__)
#define RS_ERROR(...) ::robosense::log::write(::robosense::log::Level::kError, __VA_ARGS__)
