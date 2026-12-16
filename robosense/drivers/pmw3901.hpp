// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// PixArt PMW3901 optical flow sensor over SPI (mode 3, MSB first, register address in bit 7 = write).
//
// Bring-up follows pimoroni/pmw3901-python (MIT): power-up reset, discard the five motion
// registers, PixArt's undocumented performance-register sequence, then check the product ID.
// Reading uses the motion burst (address 0x16, 12 bytes), which returns motion flag, X/Y delta,
// surface quality and shutter in one chip-select frame and clears the delta registers.
//
// Deltas are raw sensor counts accumulated since the previous read, so a polling gap loses nothing
// until the 16-bit counters saturate. Converting counts to metres needs the height above the
// floor and the lens; that belongs to the consumer, not this driver.
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <utility>

#include "drivers/spi_bus.hpp"

namespace robosense {

struct Pmw3901Sample {
  int64_t t_ns = 0;      // CLOCK_MONOTONIC, taken after the burst completed
  int16_t dx = 0;        // counts since the previous read (0 unless `motion`)
  int16_t dy = 0;
  uint8_t squal = 0;     // surface quality, 0..255 (a feature count, not a percentage)
  uint8_t raw_sum = 0;   // average pixel value (RawData_Sum)
  uint8_t raw_max = 0;
  uint8_t raw_min = 0;
  uint16_t shutter = 0;  // exposure; saturates high over a dark or featureless floor
  bool motion = false;   // the chip had motion to report
  bool valid = false;    // motion && not the chip's "no surface" signature (squal<0x19 at shutter 0x1F__)
};

inline constexpr size_t kPmw3901FrameSide = 35;
inline constexpr size_t kPmw3901FramePixels = kPmw3901FrameSide * kPmw3901FrameSide;
// Row-major 35x35, 8-bit (the chip delivers 8 bits per pixel).
using Pmw3901Frame = std::array<uint8_t, kPmw3901FramePixels>;

// Where the last capture_frame() spent its time, for diagnosing a slow grab.
struct Pmw3901FrameStats {
  int64_t setup_ns = 0;     // frame-mode register setup
  int64_t ready_ns = 0;     // polling RawData_Grab_Status until a frame is ready
  int64_t pixels_ns = 0;    // reading the pixels
  int64_t restore_ns = 0;   // start() again, back to motion tracking
  uint32_t status_reads = 0;
  uint32_t pixel_reads = 0;     // reads of RawData_Grab, all tags
  uint32_t not_ready_reads = 0; // of those, tagged 00 (no data yet)
};

struct Pmw3901Id {
  uint8_t product_id = 0;  // 0x49
  uint8_t revision = 0;
  uint8_t inverse_id = 0;  // 0xB6 on a healthy chip; reported for diagnosis, not enforced
};

class Pmw3901 {
 public:
  using Sleeper = std::function<void(std::chrono::microseconds)>;

  // `sleep` defaults to std::this_thread::sleep_for; tests pass a no-op.
  explicit Pmw3901(SpiBus& bus, Sleeper sleep = {});

  // Reset, load the register sequence, verify the ID. Takes ~300 ms. ENODEV if the product ID is
  // wrong (nothing wired, wrong mode, MISO floating); otherwise 0 or an errno from the bus.
  int start();

  // One motion burst. 0 or an errno; `out` is only written on success.
  int read_motion(Pmw3901Sample& out);

  // Axis orientation register. Swap happens before the inversions.
  int set_orientation(bool swap_xy, bool invert_x, bool invert_y);

  // Grabs one raw 35x35 image. Slow, set by the chip: it hands out one pixel per internal frame, 6-7.5 ms
  // apart (longer at a long exposure), so a frame takes 7.5-9 s; no SPI speed or setup register changes that.
  // It changes the chip's mode, so this ends by running start() again to restore motion tracking: call it for
  // diagnosis (what does the sensor see at this height?), never in a control loop. ETIMEDOUT if the
  // chip never delivers the whole frame; `out` is only written on success.
  int capture_frame(Pmw3901Frame& out, std::chrono::milliseconds timeout = std::chrono::seconds(15));

  [[nodiscard]] const Pmw3901Id& id() const { return id_; }
  [[nodiscard]] const Pmw3901FrameStats& frame_stats() const { return frame_stats_; }

 private:
  int write_reg(uint8_t reg, uint8_t value);
  int read_reg(uint8_t reg, uint8_t& value);
  int write_all(const uint8_t* pairs, size_t count);  // (reg,value) pairs; reg 0xFF = sleep value ms
  int load_registers();
  void pause(std::chrono::microseconds d);

  SpiBus& bus_;
  Sleeper sleep_;
  Pmw3901Id id_;
  Pmw3901FrameStats frame_stats_;
};

}  // namespace robosense
