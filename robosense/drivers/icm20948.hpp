// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// ICM-20948 register driver (port of the parts of drivers/qwiic_icm20948.py the robot uses).
//
// begin() is the Python begin(): reset, wake, continuous sampling, +-2 g / +-250 dps, and the AK09916
// magnetometer read through the chip's I2C master into EXT_SLV_SENS_DATA, so one 23-byte block read
// returns accel, gyro, temperature and mag. configure_output_data_rate() then enables the DLPF so
// SMPLRT_DIV takes effect; without it the chip free-runs at ~9 kHz and the data-ready interrupt
// floods the bus. Call it before enable_data_ready_interrupt().
//
// Registers are banked. The current bank is cached so the per-sample path costs no bank write;
// any failed transfer forgets the cache.
#pragma once

#include <cstdint>

#include "drivers/i2c_bus.hpp"
#include "drivers/imu_filters.hpp"

namespace robosense {

namespace icm {
inline constexpr uint8_t kRegBankSel = 0x7F;
inline constexpr uint8_t kWhoAmIValue = 0xEA;
// bank 0
inline constexpr uint8_t kWhoAmI = 0x00;
inline constexpr uint8_t kUserCtrl = 0x03;
inline constexpr uint8_t kLpConfig = 0x05;
inline constexpr uint8_t kPwrMgmt1 = 0x06;
inline constexpr uint8_t kIntPinCfg = 0x0F;
inline constexpr uint8_t kIntEnable1 = 0x11;
inline constexpr uint8_t kI2cMstStatus = 0x17;
inline constexpr uint8_t kIntStatus1 = 0x1A;
inline constexpr uint8_t kAccelXoutH = 0x2D;
// bank 2
inline constexpr uint8_t kGyroSmplrtDiv = 0x00;
inline constexpr uint8_t kGyroConfig1 = 0x01;
inline constexpr uint8_t kAccelSmplrtDiv1 = 0x10;
inline constexpr uint8_t kAccelSmplrtDiv2 = 0x11;
inline constexpr uint8_t kAccelConfig1 = 0x14;
// bank 3
inline constexpr uint8_t kI2cMstCtrl = 0x01;
inline constexpr uint8_t kSlv0Addr = 0x03;
inline constexpr uint8_t kSlv0Reg = 0x04;
inline constexpr uint8_t kSlv0Ctrl = 0x05;
inline constexpr uint8_t kSlv4Addr = 0x13;
inline constexpr uint8_t kSlv4Reg = 0x14;
inline constexpr uint8_t kSlv4Ctrl = 0x15;
inline constexpr uint8_t kSlv4Do = 0x16;
inline constexpr uint8_t kSlv4Di = 0x17;
// AK09916 magnetometer behind the I2C master
inline constexpr uint8_t kMagAddr = 0x0C;
inline constexpr uint8_t kMagWia1 = 0x00;
inline constexpr uint8_t kMagWia2 = 0x01;
inline constexpr uint8_t kMagSt1 = 0x10;
inline constexpr uint8_t kMagCntl2 = 0x31;
inline constexpr uint8_t kMagModeCont100Hz = 0x08;
inline constexpr int kAgmtBytes = 23;  // accel 6, gyro 6, temp 2, mag ST1 + 6 + 2
}  // namespace icm

// SMPLRT_DIV for a target rate: ODR = 1125 / (1 + div), rounded half to even like Python's round().
uint8_t icm_rate_divider(double target_hz);

class Icm20948 {
 public:
  Icm20948(I2cBus& bus, uint8_t address) : bus_(bus), addr_(address) {}

  int probe();  // WHO_AM_I == 0xEA, else ENODEV
  // Python begin(). A magnetometer that does not answer is logged, not fatal (as in Python).
  int begin();
  int configure_output_data_rate(double target_hz);  // EIO if the readback does not match
  int enable_data_ready_interrupt();                 // 50 us pulse on INT1 per sample

  // RAW_DATA_0_RDY_INT. Reading INT_STATUS_1 clears it.
  int data_ready(bool& ready);
  int read_agmt(ImuRaw& out);

 private:
  int set_bank(uint8_t bank);
  int read_reg(uint8_t bank, uint8_t reg, uint8_t& out);
  int write_reg(uint8_t bank, uint8_t reg, uint8_t value);
  int update_reg(uint8_t bank, uint8_t reg, uint8_t clear_mask, uint8_t set_mask);
  int slv4_txn(uint8_t addr, uint8_t reg, uint8_t data, bool read, uint8_t& out);
  int startup_magnetometer();

  I2cBus& bus_;
  uint8_t addr_;
  int bank_ = -1;  // cached REG_BANK_SEL, -1 = unknown
};

}  // namespace robosense
