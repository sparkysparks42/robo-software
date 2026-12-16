// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// SPI bus access. Drivers take a SpiBus& so tests can hand them a fake. All calls return 0 on
// success or a positive errno.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>

#include "core/unique_fd.hpp"

namespace robosense {

// One piece of a chip-select-framed transaction. Full duplex: `len` bytes are clocked; `tx` may be
// null (zeros are sent) and `rx` may be null (the bytes read are dropped).
struct SpiSegment {
  const uint8_t* tx = nullptr;
  uint8_t* rx = nullptr;
  size_t len = 0;
  uint16_t delay_us = 0;  // pause after this segment, chip select still asserted
};

class SpiBus {
 public:
  virtual ~SpiBus() = default;
  // All segments run under ONE chip-select assertion: it drops before the first and rises after
  // the last. The inter-segment delays are what lets a sensor turn an address around.
  virtual int transfer(std::span<const SpiSegment> segments) = 0;
};

// The kernel's spidev interface: one SPI_IOC_MESSAGE ioctl per transfer(). Chip select is the
// kernel's, so it can be a native CE pin or any GPIO the spi0-1cs overlay was pointed at.
class LinuxSpiBus final : public SpiBus {
 public:
  // Throws std::runtime_error saying what failed (no such node, mode refused, ...).
  LinuxSpiBus(const std::string& device, uint32_t speed_hz, uint8_t mode);
  int transfer(std::span<const SpiSegment> segments) override;

 private:
  UniqueFd fd_;
  uint32_t speed_hz_;
};

}  // namespace robosense
