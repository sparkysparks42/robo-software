// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// VL53L5CX 8x8 ToF on ST's ULD (third_party/st_vl53l5cx), configured as drivers/vl53l5cx.py does:
// only distance and target status in each frame, one target per zone.
//
// The ULD does bring-up (firmware upload, address, resolution, frequency, start). Frames are read
// with the ULD's single data-read transfer but decoded here: the ULD's decoder copies each result
// block by the length the frame itself states, so a corrupted frame could write past its buffers.
// This one copies only the distance and status blocks, each only when it is exactly the configured
// zone count and inside the frame, and checks the header/footer stamps the ULD checks.
#pragma once

#include <array>
#include <cstdint>
#include <memory>

#include "drivers/tof_io.hpp"

namespace robosense {

struct DistanceFrame {
  int resolution = 0;  // zones in this frame (16 or 64)
  std::array<int16_t, 64> distance_mm{};
  std::array<uint8_t, 64> target_status{};  // ST's target status: 5, 6, 9 = valid
};

class Vl53l5cx {
 public:
  explicit Vl53l5cx(TofIo& io);
  ~Vl53l5cx();
  Vl53l5cx(const Vl53l5cx&) = delete;
  Vl53l5cx& operator=(const Vl53l5cx&) = delete;

  // Finds the sensor at `address`, else at the 0x29 boot address (XSHUT gates only its I2C, so a
  // sensor that was already moved keeps its address across a daemon restart), loads its firmware,
  // moves it to `address`, and starts ranging. ENODEV when it answers at neither address.
  int start(uint8_t address, int resolution, int ranging_hz);
  int stop();
  // Moves the sensor to another 7-bit address (it keeps it until power is cut).
  int set_address(uint8_t address);

  // One 4-byte read: has a frame arrived since the last one read?
  int data_ready(bool& ready);
  // Reads and decodes that frame. EBADMSG when the frame is corrupted.
  int read(DistanceFrame& out);

  [[nodiscard]] uint32_t frame_bytes() const;  // bytes per frame read
  [[nodiscard]] uint8_t address() const;
  [[nodiscard]] uint8_t found_at() const;  // where the last start() found it

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Decodes a frame already byte-swapped (SwapBuffer) into `out`: exposed for the tests. False when a
// block runs past the frame or the header and footer stamps differ.
bool decode_vl53l5cx_frame(const uint8_t* buf, uint32_t size, int resolution, DistanceFrame& out);

}  // namespace robosense
