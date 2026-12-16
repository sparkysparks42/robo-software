// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// In-memory I2C bus: 16-bit register files per device address, little or big endian.
#pragma once

#include <cerrno>
#include <map>

#include "drivers/i2c_bus.hpp"

namespace robosense::test {

class FakeBus final : public I2cBus {
 public:
  struct Device {
    bool big_endian = true;
    std::map<uint8_t, uint16_t> regs;
    int fail_reads = 0;  // fail this many upcoming reads with EIO
  };

  std::map<uint8_t, Device> devices;
  int transactions = 0;

  int write_read(uint8_t addr, std::span<const uint8_t> wr, std::span<uint8_t> rd) override {
    ++transactions;
    auto it = devices.find(addr);
    if (it == devices.end()) {
      return ENXIO;
    }
    Device& d = it->second;
    if (d.fail_reads > 0) {
      --d.fail_reads;
      return EIO;
    }
    if (wr.size() != 1 || rd.size() != 2) {
      return EINVAL;
    }
    const uint16_t v = d.regs[wr[0]];
    rd[0] = static_cast<uint8_t>(d.big_endian ? v >> 8 : v & 0xFF);
    rd[1] = static_cast<uint8_t>(d.big_endian ? v & 0xFF : v >> 8);
    return 0;
  }

  int write(uint8_t addr, std::span<const uint8_t> wr) override {
    ++transactions;
    auto it = devices.find(addr);
    if (it == devices.end()) {
      return ENXIO;
    }
    Device& d = it->second;
    if (wr.size() == 3) {
      d.regs[wr[0]] = d.big_endian ? static_cast<uint16_t>((wr[1] << 8) | wr[2])
                                   : static_cast<uint16_t>(wr[1] | (wr[2] << 8));
    }
    return 0;
  }

  int read(uint8_t addr, std::span<uint8_t> /*rd*/) override {
    ++transactions;
    return devices.count(addr) != 0 ? 0 : ENXIO;
  }
};

}  // namespace robosense::test
