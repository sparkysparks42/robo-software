// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "drivers/icm20948.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <thread>

#include "core/log.hpp"

namespace robosense {

uint8_t icm_rate_divider(double target_hz) {
  const double div = std::nearbyint(1125.0 / std::max(1.0, target_hz)) - 1.0;
  return static_cast<uint8_t>(std::clamp(div, 0.0, 255.0));
}

int Icm20948::set_bank(uint8_t bank) {
  if (bank_ == bank) {
    return 0;
  }
  const std::array<uint8_t, 2> wr{icm::kRegBankSel, static_cast<uint8_t>((bank << 4) & 0x30)};
  const int err = bus_.write(addr_, wr);
  bank_ = err == 0 ? bank : -1;
  return err;
}

int Icm20948::read_reg(uint8_t bank, uint8_t reg, uint8_t& out) {
  int err = set_bank(bank);
  if (err == 0) {
    const std::array<uint8_t, 1> wr{reg};
    std::array<uint8_t, 1> rd{};
    err = bus_.write_read(addr_, wr, rd);
    out = rd[0];
  }
  if (err != 0) {
    bank_ = -1;
  }
  return err;
}

int Icm20948::write_reg(uint8_t bank, uint8_t reg, uint8_t value) {
  int err = set_bank(bank);
  if (err == 0) {
    const std::array<uint8_t, 2> wr{reg, value};
    err = bus_.write(addr_, wr);
  }
  if (err != 0) {
    bank_ = -1;
  }
  return err;
}

int Icm20948::update_reg(uint8_t bank, uint8_t reg, uint8_t clear_mask, uint8_t set_mask) {
  uint8_t v = 0;
  int err = read_reg(bank, reg, v);
  if (err != 0) {
    return err;
  }
  v = static_cast<uint8_t>((v & ~clear_mask) | set_mask);
  return write_reg(bank, reg, v);
}

int Icm20948::probe() {
  bank_ = -1;  // the chip may have been reset or configured by someone else
  uint8_t id = 0;
  const int err = read_reg(0, icm::kWhoAmI, id);
  if (err != 0) {
    return err;
  }
  return id == icm::kWhoAmIValue ? 0 : ENODEV;
}

int Icm20948::begin() {
  int err = probe();
  if (err != 0) {
    return err;
  }
  // swReset: the bank select resets to 0 with the chip.
  err = update_reg(0, icm::kPwrMgmt1, 0, 0x80);
  bank_ = -1;
  if (err != 0) {
    return err;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  struct Step {
    uint8_t bank, reg, clear, set;
  };
  constexpr uint8_t kAccFsr2g = 0x00;
  constexpr uint8_t kGyrFsr250 = 0x00;
  constexpr uint8_t kDlpfCfg7 = 0x07;
  const std::array<Step, 9> steps{{
      {0, icm::kPwrMgmt1, 1U << 6, 0},              // sleep off
      {0, icm::kPwrMgmt1, 1U << 5, 0},              // low power off
      {0, icm::kLpConfig, (1U << 5) | (1U << 4), 0},  // accel + gyro continuous
      {2, icm::kAccelConfig1, 0x06, kAccFsr2g << 1},
      {2, icm::kGyroConfig1, 0x06, kGyrFsr250 << 1},
      {2, icm::kAccelConfig1, 0x38, kDlpfCfg7 << 3},
      {2, icm::kGyroConfig1, 0x38, kDlpfCfg7 << 3},
      {2, icm::kAccelConfig1, 0x01, 0},  // DLPF off until configure_output_data_rate()
      {2, icm::kGyroConfig1, 0x01, 0},
  }};
  for (const auto& s : steps) {
    err = update_reg(s.bank, s.reg, s.clear, static_cast<uint8_t>(s.set));
    if (err != 0) {
      return err;
    }
  }
  if (const int mag = startup_magnetometer(); mag != 0) {
    RS_WARN("imu: magnetometer did not start (%d); mx/my/mz will read 0", mag);
  }
  return 0;
}

int Icm20948::slv4_txn(uint8_t addr, uint8_t reg, uint8_t data, bool read, uint8_t& out) {
  int err = write_reg(3, icm::kSlv4Addr, static_cast<uint8_t>(read ? addr | 0x80 : addr));
  err = err != 0 ? err : write_reg(3, icm::kSlv4Reg, reg);
  if (err == 0 && !read) {
    err = write_reg(3, icm::kSlv4Do, data);
  }
  err = err != 0 ? err : write_reg(3, icm::kSlv4Ctrl, 0x80);  // EN, send the register address
  if (err != 0) {
    return err;
  }
  uint8_t status = 0;
  bool done = false;
  for (int i = 0; i <= 1000 && !done; ++i) {
    err = read_reg(0, icm::kI2cMstStatus, status);
    if (err != 0) {
      return err;
    }
    done = (status & (1U << 6)) != 0;  // I2C_SLV4_DONE
  }
  if (!done || (status & (1U << 4)) != 0) {  // timed out or I2C_SLV4_NACK
    return EIO;
  }
  return read ? read_reg(3, icm::kSlv4Di, out) : 0;
}

int Icm20948::startup_magnetometer() {
  // I2C master on (bypass off), 345.6 kHz, stop between reads.
  int err = update_reg(0, icm::kIntPinCfg, 1U << 1, 0);
  err = err != 0 ? err : update_reg(3, icm::kI2cMstCtrl, 0x0F, 0x07 | (1U << 4));
  err = err != 0 ? err : update_reg(0, icm::kUserCtrl, 0, 1U << 5);
  if (err != 0) {
    return err;
  }
  bool found = false;
  for (int tries = 0; tries < 5 && !found; ++tries) {
    uint8_t w1 = 0;
    uint8_t w2 = 0;
    found = slv4_txn(icm::kMagAddr, icm::kMagWia1, 0, true, w1) == 0 &&
            slv4_txn(icm::kMagAddr, icm::kMagWia2, 0, true, w2) == 0 && w1 == 0x48 && w2 == 0x09;
    if (!found) {
      update_reg(0, icm::kUserCtrl, 0, 1U << 1);  // I2C_MST_RST
    }
  }
  if (!found) {
    return ENODEV;
  }
  uint8_t unused = 0;
  err = slv4_txn(icm::kMagAddr, icm::kMagCntl2, icm::kMagModeCont100Hz, false, unused);
  // SLV0: read 9 bytes from ST1 every sample into EXT_SLV_SENS_DATA_00.
  err = err != 0 ? err : write_reg(3, icm::kSlv0Addr, icm::kMagAddr | 0x80);
  err = err != 0 ? err : write_reg(3, icm::kSlv0Reg, icm::kMagSt1);
  return err != 0 ? err : write_reg(3, icm::kSlv0Ctrl, 0x80 | 9);
}

int Icm20948::configure_output_data_rate(double target_hz) {
  const uint8_t div = icm_rate_divider(target_hz);
  int err = update_reg(2, icm::kGyroConfig1, 0, 0x01);  // GYRO_FCHOICE: DLPF on, SMPLRT_DIV applies
  err = err != 0 ? err : write_reg(2, icm::kGyroSmplrtDiv, div);
  err = err != 0 ? err : update_reg(2, icm::kAccelConfig1, 0, 0x01);  // ACCEL_FCHOICE
  err = err != 0 ? err : write_reg(2, icm::kAccelSmplrtDiv1, 0);
  err = err != 0 ? err : write_reg(2, icm::kAccelSmplrtDiv2, div);
  if (err != 0) {
    return err;
  }
  uint8_t g1 = 0;
  uint8_t gd = 0;
  uint8_t a1 = 0;
  uint8_t ad = 0;
  err = read_reg(2, icm::kGyroConfig1, g1);
  err = err != 0 ? err : read_reg(2, icm::kGyroSmplrtDiv, gd);
  err = err != 0 ? err : read_reg(2, icm::kAccelConfig1, a1);
  err = err != 0 ? err : read_reg(2, icm::kAccelSmplrtDiv2, ad);
  if (err != 0) {
    return err;
  }
  return ((g1 & 1U) != 0 && gd == div && (a1 & 1U) != 0 && ad == div) ? 0 : EIO;
}

int Icm20948::enable_data_ready_interrupt() {
  int err = update_reg(0, icm::kIntPinCfg, 1U << 5, 0);  // INT1_LATCH_EN = 0: 50 us pulse
  err = err != 0 ? err : update_reg(0, icm::kIntEnable1, 0, 0x01);  // RAW_DATA_0_RDY_EN
  if (err != 0) {
    return err;
  }
  uint8_t pin = 0;
  uint8_t en = 0;
  err = read_reg(0, icm::kIntPinCfg, pin);
  err = err != 0 ? err : read_reg(0, icm::kIntEnable1, en);
  if (err != 0) {
    return err;
  }
  return ((pin & (1U << 5)) == 0 && (en & 1U) != 0) ? 0 : EIO;
}

int Icm20948::data_ready(bool& ready) {
  uint8_t v = 0;
  const int err = read_reg(0, icm::kIntStatus1, v);
  ready = err == 0 && (v & 1U) != 0;
  return err;
}

int Icm20948::read_agmt(ImuRaw& out) {
  int err = set_bank(0);
  std::array<uint8_t, icm::kAgmtBytes> b{};
  if (err == 0) {
    const std::array<uint8_t, 1> wr{icm::kAccelXoutH};
    err = bus_.write_read(addr_, wr, b);
  }
  if (err != 0) {
    bank_ = -1;
    return err;
  }
  auto be = [&b](size_t i) { return static_cast<int16_t>(static_cast<uint16_t>((b[i] << 8) | b[i + 1])); };
  auto le = [&b](size_t i) { return static_cast<int16_t>(static_cast<uint16_t>((b[i + 1] << 8) | b[i])); };
  out.ax = be(0);
  out.ay = be(2);
  out.az = be(4);
  out.gx = be(6);
  out.gy = be(8);
  out.gz = be(10);
  // b[12..13] temperature, b[14] mag ST1; mag data is little-endian.
  out.mx = le(15);
  out.my = le(17);
  out.mz = le(19);
  return 0;
}

}  // namespace robosense
