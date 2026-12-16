// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// In-memory PMW3901: a register file that reads answer from (tests seed it, whatever bank the driver has
// selected), a canned 12-byte motion burst, and a log of every write in order. Writes made while a bank
// other than 0 is selected (0x7F) land in `banked`, as on the chip, so the init sequence's writes to other
// banks' 0x5F etc. do not overwrite bank 0's ID registers.
#pragma once

#include <array>
#include <cerrno>
#include <deque>
#include <map>
#include <utility>
#include <vector>

#include "drivers/spi_bus.hpp"

namespace robosense::test {

class FakePmw3901 final : public SpiBus {
 public:
  std::map<uint8_t, uint8_t> regs{{0x00, 0x49}, {0x01, 0x00}, {0x5F, 0xB6}};
  std::map<uint16_t, uint8_t> banked;  // (bank << 8) | reg, for writes outside bank 0
  uint8_t bank = 0;
  std::array<uint8_t, 12> burst{};
  std::vector<std::pair<uint8_t, uint8_t>> writes;  // (reg, value) in order
  std::deque<uint8_t> frame_bytes;                  // what reads of 0x58 return, in order
  int fail_next = 0;                                // fail this many upcoming transfers with EIO
  int transfers = 0;

  int transfer(std::span<const SpiSegment> segs) override {
    ++transfers;
    if (fail_next > 0) {
      --fail_next;
      return EIO;
    }
    if (segs.empty() || segs[0].len == 0 || segs[0].tx == nullptr) {
      return EINVAL;
    }
    const uint8_t addr = segs[0].tx[0];
    if (addr & 0x80) {
      if (segs[0].len != 2) {
        return EINVAL;
      }
      const uint8_t reg = addr & 0x7F;
      if (reg == 0x7F) {
        bank = segs[0].tx[1];
      } else if (bank != 0) {
        banked[static_cast<uint16_t>((bank << 8) | reg)] = segs[0].tx[1];
      } else {
        regs[reg] = segs[0].tx[1];
      }
      writes.emplace_back(reg, segs[0].tx[1]);
      return 0;
    }
    if (segs.size() != 2 || segs[1].rx == nullptr) {
      return EINVAL;
    }
    if (addr == 0x16) {
      for (size_t i = 0; i < segs[1].len && i < burst.size(); ++i) {
        segs[1].rx[i] = burst[i];
      }
    } else if (addr == 0x58) {
      segs[1].rx[0] = frame_bytes.empty() ? 0 : frame_bytes.front();
      if (!frame_bytes.empty()) frame_bytes.pop_front();
    } else {
      segs[1].rx[0] = regs[addr];
    }
    return 0;
  }
};

}  // namespace robosense::test
