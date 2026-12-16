// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// A bus of ToF sensors with 16-bit register indices, plus fake XSHUT lines wired to them.
//
// Each FakeTof answers at its current address only while its XSHUT line holds it out of shutdown;
// shutdown resets it to the 0x29 boot address. Two sensors answering at one address read as a bus
// error, as the real collision does. A VL53L4CD model answers just enough of ST's ULD bring-up
// (model ID, boot status, VHV data-ready) and ranges on demand.
#pragma once

#include <cerrno>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <vector>

#include "drivers/gpio_edge.hpp"
#include "drivers/i2c_bus.hpp"

namespace robosense::test {

struct FakeTof {
  bool enabled = false;
  uint8_t address = 0x29;
  std::map<uint16_t, uint8_t> regs;
  int fail_reads = 0;  // fail this many upcoming reads with EIO
  // VL53L4CD behaviour: GPIO__TIO_HV_STATUS (0x31) bit 0 reads 0 (the configured "ready" level,
  // 0x30 = 0x11) while a measurement waits; SYSTEM__INTERRUPT_CLEAR (0x86) consumes it.
  bool l4cd = false;
  bool ready = true;
  int starts = 0;  // SYSTEM_START (0x87) = 0x21 writes: continuous ranging started

  static FakeTof vl53l4cd() {
    FakeTof t;
    t.l4cd = true;
    t.boot();
    return t;
  }

  void boot() {
    address = 0x29;
    regs.clear();
    if (l4cd) {
      regs[0x010F] = 0xEB;
      regs[0x0110] = 0xAA;
      regs[0x00E5] = 0x03;  // FIRMWARE__SYSTEM_STATUS: booted
      regs[0x0006] = 0xBE;  // oscillator frequency, any non-zero
      regs[0x0007] = 0x00;
      ready = true;  // the VHV run at SensorInit finishes at once
    }
  }

  void set_range(uint8_t raw_status, uint16_t mm) {
    regs[0x0089] = raw_status;
    regs[0x0096] = static_cast<uint8_t>(mm >> 8);
    regs[0x0097] = static_cast<uint8_t>(mm & 0xFF);
    ready = true;
  }

  uint8_t get(uint16_t reg) const {
    if (l4cd && reg == 0x0031) {
      return ready ? 0x00 : 0x01;
    }
    auto it = regs.find(reg);
    return it == regs.end() ? 0 : it->second;
  }

  void put(uint16_t reg, uint8_t v) {
    if (l4cd && reg == 0x0001) {
      address = v;
      return;
    }
    if (l4cd && reg == 0x0086 && v == 0x01) {
      ready = false;
    }
    if (l4cd && reg == 0x0087 && v == 0x21) {
      ++starts;
    }
    regs[reg] = v;
  }
};

class FakeTofBus final : public I2cBus {
 public:
  std::mutex mu;
  std::vector<std::unique_ptr<FakeTof>> tofs;
  std::vector<std::vector<uint8_t>> writes;  // every write, address byte first
  size_t longest = 0;                        // longest single transfer, data bytes
  int transactions = 0;

  FakeTof& add(FakeTof t) {
    std::lock_guard lk(mu);
    tofs.push_back(std::make_unique<FakeTof>(std::move(t)));
    return *tofs.back();
  }

  int write_read(uint8_t addr, std::span<const uint8_t> wr, std::span<uint8_t> rd) override {
    std::lock_guard lk(mu);
    ++transactions;
    longest = std::max(longest, rd.size());
    FakeTof* t = nullptr;
    if (const int err = find(addr, t); err != 0) {
      return err;
    }
    if (t->fail_reads > 0) {
      --t->fail_reads;
      return EIO;
    }
    if (wr.size() != 2) {
      return EINVAL;
    }
    const auto reg = static_cast<uint16_t>((wr[0] << 8) | wr[1]);
    for (size_t i = 0; i < rd.size(); ++i) {
      rd[i] = t->get(static_cast<uint16_t>(reg + i));
    }
    return 0;
  }

  int write(uint8_t addr, std::span<const uint8_t> wr) override {
    std::lock_guard lk(mu);
    ++transactions;
    std::vector<uint8_t> rec{addr};
    rec.insert(rec.end(), wr.begin(), wr.end());
    writes.push_back(std::move(rec));
    if (wr.size() < 2) {
      return EINVAL;
    }
    longest = std::max(longest, wr.size() - 2);
    FakeTof* t = nullptr;
    if (const int err = find(addr, t); err != 0) {
      return err;
    }
    const auto reg = static_cast<uint16_t>((wr[0] << 8) | wr[1]);
    for (size_t i = 2; i < wr.size(); ++i) {
      t->put(static_cast<uint16_t>(reg + i - 2), wr[i]);
    }
    return 0;
  }

  int read(uint8_t addr, std::span<uint8_t> /*rd*/) override {
    std::lock_guard lk(mu);
    FakeTof* t = nullptr;
    return find(addr, t);
  }

 private:
  int find(uint8_t addr, FakeTof*& out) {
    int n = 0;
    for (auto& t : tofs) {
      if (t->enabled && t->address == addr) {
        out = t.get();
        ++n;
      }
    }
    return n == 0 ? ENXIO : (n > 1 ? EIO : 0);
  }
};

// An XSHUT line: high takes its sensor out of shutdown, low (or `reset_high` and high) resets it.
class FakeXshut final : public OutputLine {
 public:
  FakeXshut(FakeTofBus& bus, FakeTof* tof, bool initial_high, bool reset_high)
      : bus_(bus), tof_(tof), reset_high_(reset_high) {
    std::lock_guard lk(bus_.mu);
    apply(initial_high);
  }

  int set(bool high) override {
    std::lock_guard lk(bus_.mu);
    apply(high);
    return 0;
  }

  std::vector<bool> levels;  // every level driven, the initial one first

 private:
  void apply(bool high) {
    levels.push_back(high);
    if (tof_ == nullptr) {
      return;
    }
    const bool on = high != reset_high_;
    if (!on) {
      tof_->boot();
    }
    tof_->enabled = on;
  }

  FakeTofBus& bus_;
  FakeTof* tof_;
  bool reset_high_;
};

}  // namespace robosense::test
