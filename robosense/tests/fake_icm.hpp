// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// A simulated ICM-20948 on a fake bus: four banks of byte registers, the reset, the SLV4 path to
// the magnetometer's WHO_AM_I, a data-ready flag and a 23-byte AGMT block. Other addresses go to a
// FakeBus.
#pragma once

#include <array>
#include <atomic>
#include <cerrno>
#include <cstring>
#include <mutex>

#include "drivers/icm20948.hpp"
#include "fake_bus.hpp"

namespace robosense::test {

class FakeIcm {
 public:
  FakeIcm() { reset(); }

  void reset() {
    for (auto& b : regs) {
      b.fill(0);
    }
    bank = 0;
    regs[0][icm::kWhoAmI] = icm::kWhoAmIValue;
    regs[0][icm::kPwrMgmt1] = 0x41;  // asleep after reset
    regs[2][icm::kGyroConfig1] = 0x38;
    regs[2][icm::kAccelConfig1] = 0x38;
    ++resets;
  }

  // Next sample the chip will return; also sets the data-ready flag.
  void set_sample(const ImuRaw& r) {
    std::lock_guard lk(mu);
    auto put_be = [this](size_t i, int16_t v) {
      agmt[i] = static_cast<uint8_t>(static_cast<uint16_t>(v) >> 8);
      agmt[i + 1] = static_cast<uint8_t>(static_cast<uint16_t>(v) & 0xFF);
    };
    auto put_le = [this](size_t i, int16_t v) {
      agmt[i] = static_cast<uint8_t>(static_cast<uint16_t>(v) & 0xFF);
      agmt[i + 1] = static_cast<uint8_t>(static_cast<uint16_t>(v) >> 8);
    };
    put_be(0, r.ax);
    put_be(2, r.ay);
    put_be(4, r.az);
    put_be(6, r.gx);
    put_be(8, r.gy);
    put_be(10, r.gz);
    put_le(15, r.mx);
    put_le(17, r.my);
    put_le(19, r.mz);
    ready = true;
  }

  int write(std::span<const uint8_t> wr) {
    std::lock_guard lk(mu);
    if (wr.size() != 2) {
      return EINVAL;
    }
    const uint8_t reg = wr[0];
    const uint8_t v = wr[1];
    if (reg == icm::kRegBankSel) {
      bank = (v >> 4) & 0x3;
      return 0;
    }
    if (bank == 0 && reg == icm::kPwrMgmt1 && (v & 0x80) != 0) {
      reset();
      return 0;
    }
    regs[bank][reg] = v;
    ++writes;
    return 0;
  }

  int write_read(std::span<const uint8_t> wr, std::span<uint8_t> rd) {
    std::lock_guard lk(mu);
    if (wr.size() != 1) {
      return EINVAL;
    }
    const uint8_t reg = wr[0];
    if (bank == 0 && reg == icm::kAccelXoutH && rd.size() == icm::kAgmtBytes) {
      std::memcpy(rd.data(), agmt.data(), agmt.size());
      return 0;
    }
    if (rd.size() != 1) {
      return EINVAL;
    }
    if (bank == 0 && reg == icm::kIntStatus1) {
      rd[0] = ready ? 1 : 0;
      ready = false;  // cleared on read
      return 0;
    }
    if (bank == 0 && reg == icm::kI2cMstStatus) {
      rd[0] = 1U << 6;  // SLV4 done, no NACK
      return 0;
    }
    if (bank == 3 && reg == icm::kSlv4Di) {
      const uint8_t mag_reg = regs[3][icm::kSlv4Reg];
      rd[0] = mag_reg == icm::kMagWia1 ? 0x48 : mag_reg == icm::kMagWia2 ? 0x09 : 0;
      return 0;
    }
    rd[0] = regs[bank][reg];
    return 0;
  }

  std::mutex mu;
  std::array<std::array<uint8_t, 128>, 4> regs{};
  std::array<uint8_t, icm::kAgmtBytes> agmt{};
  int bank = 0;
  bool ready = false;
  int resets = 0;
  int writes = 0;
};

// FakeBus with an ICM-20948 at `icm_addr`.
class IcmBus final : public I2cBus {
 public:
  explicit IcmBus(uint8_t icm_addr = 0x69) : addr(icm_addr) {}

  int write_read(uint8_t a, std::span<const uint8_t> wr, std::span<uint8_t> rd) override {
    ++transactions;
    return a == addr ? icm.write_read(wr, rd) : other.write_read(a, wr, rd);
  }
  int write(uint8_t a, std::span<const uint8_t> wr) override {
    ++transactions;
    return a == addr ? icm.write(wr) : other.write(a, wr);
  }
  int read(uint8_t a, std::span<uint8_t> rd) override { return a == addr ? 0 : other.read(a, rd); }

  uint8_t addr;
  FakeIcm icm;
  FakeBus other;
  std::atomic<int> transactions{0};
};

}  // namespace robosense::test
