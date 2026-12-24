// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// I2C bus access. Drivers take an I2cBus& so tests can hand them a fake.
// All calls return 0 on success or a positive errno.
#pragma once

#include <cstdint>
#include <span>
#include <string>

#include "core/unique_fd.hpp"

namespace robosense {

class I2cBus {
 public:
  virtual ~I2cBus() = default;
  // A register read: write `wr`, then read into `rd`.
  virtual int write_read(uint8_t addr, std::span<const uint8_t> wr, std::span<uint8_t> rd) = 0;
  virtual int write(uint8_t addr, std::span<const uint8_t> wr) = 0;
  virtual int read(uint8_t addr, std::span<uint8_t> rd) = 0;
};

// The kernel's i2c-dev interface: every bus transfer is one I2C_RDWR ioctl. write_read is two transfers,
// the write ending in a stop, then the read. The BCM2835 controller has no repeated start, and the
// driver's emulation of one sometimes skips the read and leaves the next transfer to time out. Every
// device keeps its register pointer across the stop, but another process addressing the device
// between the two would move it, so robosense must be the only user of the bus.
class LinuxI2cBus final : public I2cBus {
 public:
  explicit LinuxI2cBus(const std::string& device);
  int write_read(uint8_t addr, std::span<const uint8_t> wr, std::span<uint8_t> rd) override;
  int write(uint8_t addr, std::span<const uint8_t> wr) override;
  int read(uint8_t addr, std::span<uint8_t> rd) override;

 private:
  UniqueFd fd_;
};

}  // namespace robosense
