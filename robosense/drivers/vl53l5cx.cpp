// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "drivers/vl53l5cx.hpp"

#include <algorithm>
#include <cerrno>

extern "C" {  // ST's headers have no C++ guards
#include "vl53l5cx_api.h"
}

// ---- ST platform layer (drivers/st_platform/vl53l5cx/platform.h) -------------------------------

namespace {

uint8_t addr7(const VL53L5CX_Platform* p) { return static_cast<uint8_t>(p->address >> 1); }

}  // namespace

extern "C" {

uint8_t RdByte(VL53L5CX_Platform* p, uint16_t reg, uint8_t* value) {
  return p->io->read(addr7(p), reg, value, 1) == 0 ? 0 : 1;
}

uint8_t WrByte(VL53L5CX_Platform* p, uint16_t reg, uint8_t value) {
  return p->io->write(addr7(p), reg, &value, 1) == 0 ? 0 : 1;
}

uint8_t RdMulti(VL53L5CX_Platform* p, uint16_t reg, uint8_t* values, uint32_t size) {
  return p->io->read(addr7(p), reg, values, size) == 0 ? 0 : 1;
}

uint8_t WrMulti(VL53L5CX_Platform* p, uint16_t reg, uint8_t* values, uint32_t size) {
  return p->io->write(addr7(p), reg, values, size) == 0 ? 0 : 1;
}

void SwapBuffer(uint8_t* buffer, uint16_t size) {
  for (uint32_t i = 0; i + 3 < size; i += 4) {
    std::swap(buffer[i], buffer[i + 3]);
    std::swap(buffer[i + 1], buffer[i + 2]);
  }
}

uint8_t WaitMs(VL53L5CX_Platform* p, uint32_t ms) {
  p->io->sleep_ns(int64_t{ms} * 1'000'000);
  return 0;
}

}  // extern "C"

// ---- driver --------------------------------------------------------------------------------------

namespace robosense {

bool decode_vl53l5cx_frame(const uint8_t* buf, uint32_t size, int resolution, DistanceFrame& out) {
  if (size < 16 || resolution <= 0 || resolution > static_cast<int>(out.distance_mm.size())) {
    return false;
  }
  // Header and footer carry the same stamp; a frame torn across two measurements does not.
  const uint16_t header_id = static_cast<uint16_t>((buf[8] << 8) | buf[9]);
  const uint16_t footer_id = static_cast<uint16_t>((buf[size - 4] << 8) | buf[size - 3]);
  if (header_id != footer_id) {
    return false;
  }
  const auto zones = static_cast<uint32_t>(resolution);
  bool have_distance = false;
  bool have_status = false;
  // Blocks start after the 16-byte frame header (vl53l5cx_get_ranging_data()).
  for (uint32_t i = 16; i + 4 <= size; i += 4) {
    // union Block_header after SwapBuffer: type:4 | size:12 | idx:16, from the low bits up.
    const uint32_t bh = uint32_t{buf[i]} | (uint32_t{buf[i + 1]} << 8) | (uint32_t{buf[i + 2]} << 16) |
                        (uint32_t{buf[i + 3]} << 24);
    const uint32_t type = bh & 0xFU;
    const uint32_t bsize = (bh >> 4) & 0xFFFU;
    const auto idx = static_cast<uint16_t>(bh >> 16);
    const uint32_t msize = (type > 1 && type < 0xD) ? type * bsize : bsize;
    const bool fits = msize <= size - i - 4;
    const uint8_t* data = buf + i + 4;
    if (idx == VL53L5CX_DISTANCE_IDX) {
      if (!fits || msize != zones * 2) {
        return false;
      }
      for (size_t z = 0; z < zones; ++z) {
        const auto raw = static_cast<int16_t>(uint16_t{data[2 * z]} | (uint16_t{data[2 * z + 1]} << 8));
        out.distance_mm[z] = static_cast<int16_t>(std::max(raw / 4, 0));  // quarter-mm, clamped at 0
      }
      have_distance = true;
    } else if (idx == VL53L5CX_TARGET_STATUS_IDX) {
      if (!fits || msize != zones) {
        return false;
      }
      std::copy_n(data, zones, out.target_status.begin());
      have_status = true;
    } else if (!fits) {
      break;  // the footer, read as a block header, as the ULD's own walk does
    }
    i += msize;
  }
  out.resolution = resolution;
  return have_distance && have_status;
}

struct Vl53l5cx::Impl {
  explicit Impl(TofIo& io) {
    dev.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;
    dev.platform.io = &io;
  }
  VL53L5CX_Configuration dev{};
  int resolution = 0;
  uint8_t found_at = 0;
};

Vl53l5cx::Vl53l5cx(TofIo& io) : impl_(std::make_unique<Impl>(io)) {}
Vl53l5cx::~Vl53l5cx() = default;

uint8_t Vl53l5cx::address() const { return static_cast<uint8_t>(impl_->dev.platform.address >> 1); }
uint32_t Vl53l5cx::frame_bytes() const { return impl_->dev.data_read_size; }
uint8_t Vl53l5cx::found_at() const { return impl_->found_at; }

int Vl53l5cx::start(uint8_t address, int resolution, int ranging_hz) {
  VL53L5CX_Configuration* d = &impl_->dev;
  TofIo& io = *d->platform.io;
  const auto target = static_cast<uint16_t>(address << 1);
  uint8_t alive = 0;
  d->platform.address = target;
  if (vl53l5cx_is_alive(d, &alive) != 0 || alive == 0) {
    d->platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;
    io.last_err = 0;
    if (vl53l5cx_is_alive(d, &alive) != 0 || alive == 0) {
      io.last_err = 0;
      return ENODEV;
    }
  }
  impl_->found_at = static_cast<uint8_t>(d->platform.address >> 1);
  if (vl53l5cx_init(d) != 0) {
    return io.take_error(EIO);
  }
  if (d->platform.address != target) {
    if (vl53l5cx_set_i2c_address(d, target) != 0) {
      return io.take_error(EIO);
    }
    io.sleep_ns(50'000'000);
  }
  uint8_t got = 0;
  if (vl53l5cx_set_resolution(d, static_cast<uint8_t>(resolution)) != 0 ||
      vl53l5cx_get_resolution(d, &got) != 0) {
    return io.take_error(EIO);
  }
  if (got != resolution) {
    return EIO;
  }
  impl_->resolution = resolution;
  if (vl53l5cx_set_ranging_frequency_hz(d, static_cast<uint8_t>(ranging_hz)) != 0 ||
      vl53l5cx_start_ranging(d) != 0) {
    return io.take_error(EIO);
  }
  return 0;
}

int Vl53l5cx::stop() {
  return vl53l5cx_stop_ranging(&impl_->dev) == 0 ? 0 : impl_->dev.platform.io->take_error(EIO);
}

int Vl53l5cx::set_address(uint8_t address) {
  VL53L5CX_Configuration* d = &impl_->dev;
  return vl53l5cx_set_i2c_address(d, static_cast<uint16_t>(address << 1)) == 0 ? 0 : d->platform.io->take_error(EIO);
}

int Vl53l5cx::data_ready(bool& ready) {
  uint8_t r = 0;
  const uint8_t s = vl53l5cx_check_data_ready(&impl_->dev, &r);
  ready = r != 0;
  return s == 0 ? 0 : impl_->dev.platform.io->take_error(EIO);
}

int Vl53l5cx::read(DistanceFrame& out) {
  VL53L5CX_Configuration* d = &impl_->dev;
  const uint32_t n = d->data_read_size;
  if (n == 0 || n > sizeof(d->temp_buffer)) {
    return EINVAL;
  }
  if (RdMulti(&d->platform, 0x0, d->temp_buffer, n) != 0) {
    return d->platform.io->take_error(EIO);
  }
  d->streamcount = d->temp_buffer[0];
  SwapBuffer(d->temp_buffer, static_cast<uint16_t>(n));
  return decode_vl53l5cx_frame(d->temp_buffer, n, impl_->resolution, out) ? 0 : EBADMSG;
}

}  // namespace robosense
