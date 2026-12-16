// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "drivers/vl53l4cd.hpp"

#include <array>
#include <cerrno>

extern "C" {  // ST's headers have no C++ guards
#include "vl53l4cd_api.h"
}

// ---- ST platform layer (drivers/st_platform/vl53l4cd/platform.h) -------------------------------

namespace {

uint8_t addr7(Dev_t dev) { return static_cast<uint8_t>(dev->address >> 1); }

uint8_t rd(Dev_t dev, uint16_t reg, uint8_t* out, size_t n) {
  return dev->io->read(addr7(dev), reg, out, n) == 0 ? 0 : 1;
}

uint8_t wr(Dev_t dev, uint16_t reg, const uint8_t* in, size_t n) {
  return dev->io->write(addr7(dev), reg, in, n) == 0 ? 0 : 1;
}

}  // namespace

extern "C" {

uint8_t VL53L4CD_RdByte(Dev_t dev, uint16_t reg, uint8_t* value) { return rd(dev, reg, value, 1); }

uint8_t VL53L4CD_WrByte(Dev_t dev, uint16_t reg, uint8_t value) { return wr(dev, reg, &value, 1); }

uint8_t VL53L4CD_RdWord(Dev_t dev, uint16_t reg, uint16_t* value) {
  std::array<uint8_t, 2> b{};
  const uint8_t s = rd(dev, reg, b.data(), b.size());
  *value = static_cast<uint16_t>((b[0] << 8) | b[1]);
  return s;
}

uint8_t VL53L4CD_WrWord(Dev_t dev, uint16_t reg, uint16_t value) {
  const std::array<uint8_t, 2> b{static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value & 0xFF)};
  return wr(dev, reg, b.data(), b.size());
}

uint8_t VL53L4CD_RdDWord(Dev_t dev, uint16_t reg, uint32_t* value) {
  std::array<uint8_t, 4> b{};
  const uint8_t s = rd(dev, reg, b.data(), b.size());
  *value = (uint32_t{b[0]} << 24) | (uint32_t{b[1]} << 16) | (uint32_t{b[2]} << 8) | b[3];
  return s;
}

uint8_t VL53L4CD_WrDWord(Dev_t dev, uint16_t reg, uint32_t value) {
  const std::array<uint8_t, 4> b{static_cast<uint8_t>(value >> 24), static_cast<uint8_t>(value >> 16),
                                 static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)};
  return wr(dev, reg, b.data(), b.size());
}

uint8_t VL53L4CD_WaitMs(Dev_t dev, uint32_t ms) {
  dev->io->sleep_ns(int64_t{ms} * 1'000'000);
  return 0;
}

}  // extern "C"

// ---- driver --------------------------------------------------------------------------------------

namespace robosense {
namespace {

constexpr uint16_t kModelId = 0xEBAA;  // model 0xEB, module type 0xAA

// VL53L4CD_GetResult()'s map from the raw RESULT__RANGE_STATUS to ST's range status.
constexpr std::array<uint8_t, 24> kStatusMap{255, 255, 255, 5, 2, 4, 1, 7, 3, 0, 255, 255,
                                             9, 13, 255, 255, 255, 255, 10, 6, 255, 255, 11, 12};

}  // namespace

struct Vl53l4cd::Impl {
  explicit Impl(TofIo& io) : dev{static_cast<uint16_t>(kTofBootAddress << 1), &io} {}
  RsL4cdDev dev;
  uint8_t int_pol = 1;  // the data-ready level, from GPIO_HV_MUX__CTRL
};

Vl53l4cd::Vl53l4cd(TofIo& io) : impl_(std::make_unique<Impl>(io)) {}
Vl53l4cd::~Vl53l4cd() = default;

uint8_t Vl53l4cd::address() const { return static_cast<uint8_t>(impl_->dev.address >> 1); }

int Vl53l4cd::start(uint8_t address, uint32_t timing_budget_ms) {
  Dev_t d = &impl_->dev;
  TofIo& io = *d->io;
  d->address = static_cast<uint16_t>(kTofBootAddress << 1);
  uint16_t id = 0;
  if (VL53L4CD_GetSensorId(d, &id) != 0) {
    return io.take_error(ENODEV);
  }
  if (id != kModelId) {
    return ENODEV;
  }
  if (VL53L4CD_SensorInit(d) != 0 || VL53L4CD_SetRangeTiming(d, timing_budget_ms, 0) != 0) {
    return io.take_error(EIO);
  }
  if (VL53L4CD_SetI2CAddress(d, static_cast<uint8_t>(address << 1)) != 0) {
    return io.take_error(EIO);
  }
  d->address = static_cast<uint16_t>(address << 1);
  uint8_t mux = 0;
  if (VL53L4CD_RdByte(d, VL53L4CD_GPIO_HV_MUX__CTRL, &mux) != 0) {
    return io.take_error(EIO);
  }
  impl_->int_pol = (mux & 0x10) != 0 ? 0 : 1;  // as VL53L4CD_CheckForDataReady()
  if (VL53L4CD_StartRanging(d) != 0) {
    return io.take_error(EIO);
  }
  return 0;
}

int Vl53l4cd::stop() {
  return VL53L4CD_StopRanging(&impl_->dev) == 0 ? 0 : impl_->dev.io->take_error(EIO);
}

int Vl53l4cd::read(bool& ready, ProximityReading& out) {
  Dev_t d = &impl_->dev;
  TofIo& io = *d->io;
  uint8_t tio = 0;
  if (VL53L4CD_RdByte(d, VL53L4CD_GPIO__TIO_HV_STATUS, &tio) != 0) {
    return io.take_error(EIO);
  }
  ready = (tio & 1U) == impl_->int_pol;
  if (!ready) {
    return 0;
  }
  // RESULT__RANGE_STATUS (0x89) through RESULT__DISTANCE (0x96-0x97).
  std::array<uint8_t, VL53L4CD_RESULT__DISTANCE + 2 - VL53L4CD_RESULT__RANGE_STATUS> r{};
  if (io.read(address(), VL53L4CD_RESULT__RANGE_STATUS, r.data(), r.size()) != 0) {
    return io.take_error(EIO);
  }
  const uint8_t raw = r[0] & 0x1F;
  out.range_status = raw < kStatusMap.size() ? kStatusMap[raw] : raw;
  constexpr size_t kDist = VL53L4CD_RESULT__DISTANCE - VL53L4CD_RESULT__RANGE_STATUS;
  out.distance_mm = static_cast<uint16_t>((r[kDist] << 8) | r[kDist + 1]);
  if (VL53L4CD_ClearInterrupt(d) != 0) {  // arms the next measurement
    return io.take_error(EIO);
  }
  return 0;
}

}  // namespace robosense
