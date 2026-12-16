// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Phase-0 spike: ST's VL53L5CX ULD on robosense's platform layer, without the daemon.
//
//   tof_spike CONFIG [frames=20] [--park ADDR]
//
// Holds the floor pair in shutdown, brings the 8x8 up as the daemon does (XSHUT pulse, then its
// configured address or the 0x29 boot address), prints `frames` frames with their timing, stops
// ranging. --park moves the sensor to ADDR afterwards: --park 0x29 puts it where a power cycle
// would, to exercise the boot-address bring-up without cutting power. The bus and the XSHUT lines
// have one owner: stop robot.service (and robosense) first.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "core/clock.hpp"
#include "core/config.hpp"
#include "drivers/gpio_edge.hpp"
#include "drivers/tof_io.hpp"
#include "drivers/vl53l5cx.hpp"

using namespace robosense;

int main(int argc, char** argv) {
  if (argc < 2) {
    (void)std::fputs("usage: tof_spike CONFIG [frames=20] [--park ADDR]\n", stderr);
    return 2;
  }
  const Config cfg = load_config_file(argv[1]);
  int frames = 20;
  int park = -1;
  for (int i = 2; i < argc; ++i) {
    if (std::strcmp(argv[i], "--park") == 0 && i + 1 < argc) {
      park = static_cast<int>(std::strtol(argv[++i], nullptr, 0));
    } else {
      frames = std::atoi(argv[i]);
    }
  }
  const ProximityConfig& p = cfg.proximity;
  const DistanceArrayConfig& a = cfg.distance_array;
  LinuxGpioOutput left(p.xshut_gpio_chip, p.left_xshut_line, false, "tof-spike");
  LinuxGpioOutput right(p.xshut_gpio_chip, p.right_xshut_line, false, "tof-spike");
  LinuxGpioOutput xshut(a.xshut_gpio_chip, a.xshut_line, a.xshut_reset_high, "tof-spike");
  const auto settle = std::chrono::duration<double>(a.settle_sec);
  std::this_thread::sleep_for(settle);
  for (const bool level : {!a.xshut_reset_high, a.xshut_reset_high, !a.xshut_reset_high}) {
    xshut.set(level);
    std::this_thread::sleep_for(settle);
  }

  LinuxI2cBus bus(cfg.daemon.i2c_bus);
  TofIo io;
  io.bus = &bus;
  io.chunk_bytes = static_cast<size_t>(a.chunk_bytes);
  Vl53l5cx dev(io);
  const int64_t t0 = monotonic_ns();
  const int err = dev.start(a.address, a.resolution, a.ranging_hz);
  std::printf("start: %s in %.2f s, %llu transactions, address 0x%02X, %u-byte frames\n",
              err == 0 ? "ok" : std::strerror(err), static_cast<double>(monotonic_ns() - t0) / 1e9,
              static_cast<unsigned long long>(io.transactions), dev.address(), dev.frame_bytes());
  if (err != 0) {
    xshut.set(a.xshut_reset_high);
    return 1;
  }
  int64_t last = 0;
  for (int n = 0; n < frames;) {
    bool ready = false;
    if (dev.data_ready(ready) != 0 || !ready) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    DistanceFrame f;
    const int64_t r0 = monotonic_ns();
    const int rerr = dev.read(f);
    const int64_t r1 = monotonic_ns();
    if (rerr != 0) {
      std::printf("frame %d: %s\n", n, std::strerror(rerr));
    } else {
      int valid = 0;
      int min_mm = -1;
      for (int z = 0; z < f.resolution; ++z) {
        const uint8_t st = f.target_status[static_cast<size_t>(z)];
        if (st == 5 || st == 6 || st == 9) {
          ++valid;
          const int mm = f.distance_mm[static_cast<size_t>(z)];
          min_mm = min_mm < 0 ? mm : std::min(min_mm, mm);
        }
      }
      std::printf("frame %2d: +%6.1f ms, read %.2f ms, valid %d/%d, min %d mm, centre %d mm\n", n,
                  last != 0 ? static_cast<double>(r1 - last) / 1e6 : 0.0, static_cast<double>(r1 - r0) / 1e6, valid,
                  f.resolution, min_mm, f.distance_mm[27]);
    }
    last = r1;
    ++n;
  }
  dev.stop();
  if (park >= 0) {
    const int perr = dev.set_address(static_cast<uint8_t>(park));
    std::printf("park at 0x%02X: %s\n", park, perr == 0 ? "ok" : std::strerror(perr));
  }
  return 0;
}
