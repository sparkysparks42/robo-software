// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// VL53L4CD single-zone ToF (the downward floor pair), on ST's ULD (third_party/st_vl53l4cd).
//
// Bring-up is the ULD's, as drivers/vl53l4cd.py does it through adafruit_vl53l4cd: check the model
// ID at the 0x29 boot address, load ST's default configuration, set a 20 ms timing budget in
// continuous mode, move to the assigned address and start ranging.
//
// Reading is not the ULD's GetResult(), which costs six register reads (and divides by the SPAD
// count, which can be 0). read() is three transactions: the data-ready bit, the range status
// through the distance in one block, and the interrupt clear that arms the next measurement.
#pragma once

#include <cstdint>
#include <memory>

#include "drivers/tof_io.hpp"

namespace robosense {

struct ProximityReading {
  uint16_t distance_mm = 0;
  uint8_t range_status = 255;  // ST's range status: 0 = valid
};

inline constexpr uint8_t kTofBootAddress = 0x29;

class Vl53l4cd {
 public:
  explicit Vl53l4cd(TofIo& io);
  ~Vl53l4cd();
  Vl53l4cd(const Vl53l4cd&) = delete;
  Vl53l4cd& operator=(const Vl53l4cd&) = delete;

  // The sensor must be the only one out of shutdown at 0x29. ENODEV if nothing VL53L4CD-shaped
  // answers there; otherwise 0 or an errno.
  int start(uint8_t address, uint32_t timing_budget_ms);
  int stop();

  // Non-blocking: `ready` is false when no new measurement has finished since the last read.
  int read(bool& ready, ProximityReading& out);

  [[nodiscard]] uint8_t address() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace robosense
