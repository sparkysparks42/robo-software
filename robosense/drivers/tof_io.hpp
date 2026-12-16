// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// The bus side of ST's ULD platform layers (drivers/st_platform/<sensor>/platform.h).
//
// The ULDs address registers with 16-bit big-endian indices and hand over long transfers: the
// VL53L5CX firmware upload is ~84 kB and a ranging frame a few hundred bytes. RsTofIo splits every
// transfer into chunk_bytes pieces and runs `between` after each one, and the ULDs' own delays go
// through `wait`, so the bus thread keeps serving the IMU interrupt through a firmware upload or a
// frame read (as drivers/vl53l5cx.py's chunked reads did for the Python bus lock).
//
// It lives in the global namespace because the C platform headers name it (struct RsTofIo).
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

#include "drivers/i2c_bus.hpp"

struct RsTofIo {
  robosense::I2cBus* bus = nullptr;
  std::function<void()> between;           // after each chunk; may use the bus itself
  std::function<void(int64_t ns)> wait;    // a ULD delay; empty = plain sleep
  size_t chunk_bytes = 128;
  int last_err = 0;          // errno of the most recent failed transfer, 0 after take_error()
  uint64_t transactions = 0;

  // `addr7` is the 7-bit bus address. 0 or an errno.
  int read(uint8_t addr7, uint16_t reg, uint8_t* data, size_t n);
  int write(uint8_t addr7, uint16_t reg, const uint8_t* data, size_t n);
  void sleep_ns(int64_t ns) const;

  // The errno behind a failed ULD call, or `fallback` when the bus never failed (the ULD itself
  // gave up: a timeout or a bad answer).
  int take_error(int fallback) {
    const int e = last_err != 0 ? last_err : fallback;
    last_err = 0;
    return e;
  }
};

namespace robosense {
using TofIo = ::RsTofIo;
}  // namespace robosense
