// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT
//
// The performance-register sequence (kPrologue / kMain) is PixArt's undocumented tuning, taken from
// pimoroni/pmw3901-python, MIT, Copyright (c) 2018 Pimoroni Ltd.

#include "drivers/pmw3901.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <thread>

#include "core/clock.hpp"

namespace robosense {
namespace {

constexpr uint8_t kRegId = 0x00;
constexpr uint8_t kRegDataReady = 0x02;
constexpr uint8_t kRegMotionBurst = 0x16;
constexpr uint8_t kRegPowerUpReset = 0x3A;
constexpr uint8_t kRegOrientation = 0x5B;
constexpr uint8_t kRegInverseId = 0x5F;
constexpr uint8_t kWait = 0xFF;  // "register" meaning: sleep `value` ms (0xFF is not a PMW3901 register)

constexpr uint8_t kRegRawGrab = 0x58;
constexpr uint8_t kRegRawGrabStatus = 0x59;

constexpr uint8_t kProductId = 0x49;

// SPI timing (datasheet-conservative; the kernel adds its own ioctl overhead on top).
constexpr uint16_t kAddressToDataUs = 35;  // tSRAD / tSRAD-MOT
constexpr auto kWriteGap = std::chrono::microseconds(30);  // tSWW / tSWR between transactions
// Frame grab: the next pixel is at least 6 ms away once one is read, so a not-ready read waits this long before
// the next. Well under the pixel spacing, it costs no time and cuts the reads about sixfold (57,000 to 9,400 for
// a frame). The chip does not queue pixels: a wait longer than the spacing slows the whole grab.
constexpr auto kGrabPoll = std::chrono::microseconds(1000);

// Before the chip-specific branch on register 0x67.
constexpr uint8_t kPrologue[] = {
    0x7F, 0x00, 0x55, 0x01, 0x50, 0x07, 0x7F, 0x0E, 0x43, 0x10,
};
// After the 0x67 branch, before the 0x73 calibration branch.
constexpr uint8_t kMiddle[] = {
    0x7F, 0x00, 0x51, 0x7B, 0x50, 0x00, 0x55, 0x00, 0x7F, 0x0E,
};
// The 0x73 == 0 branch's fixed writes, ahead of its computed 0x70/0x71.
constexpr uint8_t kCalibrate[] = {
    0x7F, 0x00, 0x61, 0xAD, 0x51, 0x70, 0x7F, 0x0E,
};
constexpr uint8_t kMain[] = {
    0x7F, 0x00, 0x61, 0xAD, 0x7F, 0x03, 0x40, 0x00, 0x7F, 0x05,

    0x41, 0xB3, 0x43, 0xF1, 0x45, 0x14, 0x5B, 0x32, 0x5F, 0x34, 0x7B, 0x08, 0x7F, 0x06,
    0x44, 0x1B, 0x40, 0xBF, 0x4E, 0x3F, 0x7F, 0x08, 0x65, 0x20, 0x6A, 0x18,

    0x7F, 0x09, 0x4F, 0xAF, 0x5F, 0x40, 0x48, 0x80, 0x49, 0x80,

    0x57, 0x77, 0x60, 0x78, 0x61, 0x78, 0x62, 0x08, 0x63, 0x50, 0x7F, 0x0A, 0x45, 0x60,
    0x7F, 0x00, 0x4D, 0x11,

    0x55, 0x80, 0x74, 0x21, 0x75, 0x1F, 0x4A, 0x78, 0x4B, 0x78,

    0x44, 0x08, 0x45, 0x50, 0x64, 0xFF, 0x65, 0x1F, 0x7F, 0x14, 0x65, 0x67, 0x66, 0x08,
    0x63, 0x70, 0x7F, 0x15, 0x48, 0x48, 0x7F, 0x07, 0x41, 0x0D, 0x43, 0x14,

    0x4B, 0x0E, 0x45, 0x0F, 0x44, 0x42, 0x4C, 0x80, 0x7F, 0x10,

    0x5B, 0x02, 0x7F, 0x07, 0x40, 0x41, 0x70, 0x00, kWait, 10,

    0x32, 0x44, 0x7F, 0x07, 0x40, 0x40, 0x7F, 0x06, 0x62, 0xF0, 0x63, 0x00, 0x7F, 0x0D,
    0x48, 0xC0, 0x6F, 0xD5, 0x7F, 0x00,

    0x5B, 0xA0, 0x4E, 0xA8, 0x5A, 0x50, 0x40, 0x80, kWait, 240,

    0x7F, 0x14,  // LED_N pulsing on
    0x6F, 0x1C, 0x7F, 0x00,
};

// Switches the chip to raw-frame mode and arms the grab.
constexpr uint8_t kFrameSetup[] = {
    0x7F, 0x07, 0x4C, 0x00, 0x7F, 0x08, 0x6A, 0x38, 0x7F, 0x00, 0x55, 0x04, 0x40, 0x80, 0x4D, 0x11,
    kWait, 10, 0x7F, 0x00, 0x58, 0xFF,
};

}  // namespace

Pmw3901::Pmw3901(SpiBus& bus, Sleeper sleep) : bus_(bus), sleep_(std::move(sleep)) {}

void Pmw3901::pause(std::chrono::microseconds d) {
  if (sleep_) {
    sleep_(d);
  } else {
    std::this_thread::sleep_for(d);
  }
}

int Pmw3901::write_reg(uint8_t reg, uint8_t value) {
  const std::array<uint8_t, 2> tx{static_cast<uint8_t>(reg | 0x80), value};
  const SpiSegment seg{tx.data(), nullptr, tx.size(), 0};
  const int rc = bus_.transfer({&seg, 1});
  pause(kWriteGap);
  return rc;
}

int Pmw3901::read_reg(uint8_t reg, uint8_t& value) {
  const uint8_t addr = reg & 0x7F;
  uint8_t rx = 0;
  const SpiSegment segs[2] = {{&addr, nullptr, 1, kAddressToDataUs}, {nullptr, &rx, 1, 0}};
  const int rc = bus_.transfer(segs);
  if (rc == 0) {
    value = rx;
  }
  pause(kWriteGap);
  return rc;
}

int Pmw3901::write_all(const uint8_t* pairs, size_t count) {
  for (size_t i = 0; i + 1 < count; i += 2) {
    if (pairs[i] == kWait) {
      pause(std::chrono::milliseconds(pairs[i + 1]));
      continue;
    }
    if (const int rc = write_reg(pairs[i], pairs[i + 1])) {
      return rc;
    }
  }
  return 0;
}

int Pmw3901::load_registers() {
  int rc = write_all(kPrologue, sizeof kPrologue);
  uint8_t v = 0;
  if (rc == 0) rc = read_reg(0x67, v);
  if (rc == 0) rc = write_reg(0x48, static_cast<uint8_t>((v & 0x80) ? 0x04 : 0x02));
  if (rc == 0) rc = write_all(kMiddle, sizeof kMiddle);
  if (rc == 0) rc = read_reg(0x73, v);
  if (rc == 0 && v == 0x00) {
    uint8_t c1 = 0;
    uint8_t c2 = 0;
    rc = read_reg(0x70, c1);
    if (rc == 0) rc = read_reg(0x71, c2);
    if (rc == 0) {
      // Two sequential ifs, as the reference: 0..28 gets +14 and may then also take the +11.
      int a = c1;
      if (a <= 28) a += 14;
      if (a > 28) a += 11;
      a = std::clamp(a, 0, 0x3F);
      const int b = (c2 * 45) / 100;
      rc = write_all(kCalibrate, sizeof kCalibrate);
      if (rc == 0) rc = write_reg(0x70, static_cast<uint8_t>(a));
      if (rc == 0) rc = write_reg(0x71, static_cast<uint8_t>(b));
    }
  }
  if (rc == 0) rc = write_all(kMain, sizeof kMain);
  return rc;
}

int Pmw3901::start() {
  int rc = write_reg(kRegPowerUpReset, 0x5A);
  pause(std::chrono::milliseconds(20));
  // The reference reads the motion registers once after reset to clear them.
  for (uint8_t i = 0; rc == 0 && i < 5; ++i) {
    uint8_t discard = 0;
    rc = read_reg(static_cast<uint8_t>(kRegDataReady + i), discard);
  }
  if (rc == 0) rc = load_registers();
  if (rc != 0) {
    return rc;
  }
  Pmw3901Id id;
  if ((rc = read_reg(kRegId, id.product_id)) != 0) return rc;
  if ((rc = read_reg(kRegId + 1, id.revision)) != 0) return rc;
  if ((rc = read_reg(kRegInverseId, id.inverse_id)) != 0) return rc;
  id_ = id;
  if (id.product_id != kProductId || id.revision > 0x01) {
    return ENODEV;
  }
  return 0;
}

int Pmw3901::read_motion(Pmw3901Sample& out) {
  const uint8_t addr = kRegMotionBurst;
  std::array<uint8_t, 12> b{};
  const SpiSegment segs[2] = {{&addr, nullptr, 1, kAddressToDataUs}, {nullptr, b.data(), b.size(), 0}};
  if (const int rc = bus_.transfer(segs)) {
    return rc;
  }
  Pmw3901Sample s;
  s.t_ns = monotonic_ns();
  // Motion, Observation, DeltaX_L/H, DeltaY_L/H, SQUAL, RawSum, RawMax, RawMin, Shutter_U/L.
  s.motion = (b[0] & 0x80) != 0;
  s.squal = b[6];
  s.raw_sum = b[7];
  s.raw_max = b[8];
  s.raw_min = b[9];
  s.shutter = static_cast<uint16_t>((b[10] << 8) | b[11]);
  s.valid = s.motion && !(s.squal < 0x19 && b[10] == 0x1F);
  if (s.motion) {
    s.dx = static_cast<int16_t>(b[2] | (b[3] << 8));
    s.dy = static_cast<int16_t>(b[4] | (b[5] << 8));
  }
  out = s;
  return 0;
}

int Pmw3901::capture_frame(Pmw3901Frame& out, std::chrono::milliseconds timeout) {
  const int64_t t0 = monotonic_ns();
  const int64_t deadline = t0 + std::chrono::duration_cast<std::chrono::nanoseconds>(timeout).count();
  Pmw3901FrameStats st;
  Pmw3901Frame frame{};
  int rc = write_all(kFrameSetup, sizeof kFrameSetup);
  const int64_t t1 = monotonic_ns();
  uint8_t v = 0;
  while (rc == 0) {  // wait until the chip has a frame ready
    rc = read_reg(kRegRawGrabStatus, v);
    ++st.status_reads;
    if (rc != 0 || (v & 0xC0) != 0) {
      break;
    }
    if (monotonic_ns() > deadline) {
      rc = ETIMEDOUT;
    }
  }
  if (rc == 0) rc = write_reg(kRegRawGrab, 0x00);
  const int64_t t2 = monotonic_ns();
  // Each pixel arrives as two reads of one register, tagged in the top two bits: 01 = the upper six
  // bits (in bits 5:0), 10 = the lower two bits (in bits 3:2) and the pixel is complete.
  size_t n = 0;
  while (rc == 0 && n < frame.size()) {
    rc = read_reg(kRegRawGrab, v);
    if (rc != 0) {
      break;
    }
    ++st.pixel_reads;
    const uint8_t tag = v & 0xC0;
    if (tag == 0x40) {
      frame[n] = static_cast<uint8_t>((frame[n] & 0x03) | ((v & 0x3F) << 2));
    } else if (tag == 0x80) {
      frame[n] = static_cast<uint8_t>((frame[n] & 0xFC) | ((v & 0x0C) >> 2));
      ++n;
    } else {
      ++st.not_ready_reads;
      pause(kGrabPoll);
    }
    if (n < frame.size() && monotonic_ns() > deadline) {
      rc = ETIMEDOUT;
    }
  }
  const int64_t t3 = monotonic_ns();
  // The grab left the chip in a non-tracking mode whatever happened; reload the tracking setup.
  const int restore = start();
  const int64_t t4 = monotonic_ns();
  st.setup_ns = t1 - t0;
  st.ready_ns = t2 - t1;
  st.pixels_ns = t3 - t2;
  st.restore_ns = t4 - t3;
  frame_stats_ = st;
  if (rc == 0) {
    rc = restore;
  }
  if (rc == 0) {
    out = frame;
  }
  return rc;
}

int Pmw3901::set_orientation(bool swap_xy, bool invert_x, bool invert_y) {
  uint8_t v = 0;
  if (swap_xy) v |= 0x80;
  if (invert_y) v |= 0x40;
  if (invert_x) v |= 0x20;
  return write_reg(kRegOrientation, v);
}

}  // namespace robosense
