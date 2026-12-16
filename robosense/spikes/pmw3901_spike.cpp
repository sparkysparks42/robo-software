// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Bring-up spike: the PMW3901 optical flow board on spidev, without the daemon.
//
//   pmw3901_spike [DEVICE=/dev/spidev0.0] [seconds=10] [rate_hz=100] [--speed HZ] [--mode N]
//   pmw3901_spike [DEVICE] --frame [FILE.pgm]
//
// Resets and loads the sensor, then polls the motion burst at rate_hz and prints one line per
// second: reads/s, reads with motion, accumulated counts, mean quality and shutter. Slide the board
// over a textured surface at 8-80 mm (well lit) and watch dx/dy. Nothing else uses this SPI bus.
//
// --frame grabs one raw 35x35 image instead, prints it as ASCII (dark to bright) with its min/max, and
// writes a binary PGM to FILE if one is given. It takes 7.5-9 seconds (the chip hands out one pixel per internal
// frame), prints how long each phase took, and re-initializes the sensor.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fstream>
#include <string>
#include <thread>

#include "core/clock.hpp"
#include "drivers/pmw3901.hpp"
#include "drivers/spi_bus.hpp"

using namespace robosense;

namespace {

int run_frame(Pmw3901& flow, const std::string& file) {
  Pmw3901Frame frame{};
  const int rc = flow.capture_frame(frame);
  const Pmw3901FrameStats& st = flow.frame_stats();
  std::printf("grab ms: setup=%.1f ready=%.1f pixels=%.1f restore=%.1f  status_reads=%u pixel_reads=%u not_ready=%u\n",
              static_cast<double>(st.setup_ns) / 1e6, static_cast<double>(st.ready_ns) / 1e6,
              static_cast<double>(st.pixels_ns) / 1e6, static_cast<double>(st.restore_ns) / 1e6, st.status_reads,
              st.pixel_reads, st.not_ready_reads);
  if (rc != 0) {
    std::printf("capture_frame rc=%d\n", rc);
    return 1;
  }
  const auto [lo, hi] = std::minmax_element(frame.begin(), frame.end());
  std::printf("frame min=%u max=%u\n", *lo, *hi);
  const char* ramp = " .:-=+*#%@";
  const double span = std::max(1, *hi - *lo);
  for (size_t y = 0; y < kPmw3901FrameSide; ++y) {
    for (size_t x = 0; x < kPmw3901FrameSide; ++x) {
      const double t = (frame[y * kPmw3901FrameSide + x] - *lo) / span;
      const char c = ramp[static_cast<int>(t * 9.0 + 0.5)];
      std::printf("%c%c", c, c);  // doubled: terminal cells are about twice as tall as wide
    }
    std::printf("\n");
  }
  if (!file.empty()) {
    std::ofstream out(file, std::ios::binary);
    out << "P5\n" << kPmw3901FrameSide << ' ' << kPmw3901FrameSide << "\n255\n";
    out.write(reinterpret_cast<const char*>(frame.data()), static_cast<std::streamsize>(frame.size()));
    std::printf("wrote %s\n", file.c_str());
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  std::string device = "/dev/spidev0.0";
  double seconds = 10.0;
  double rate_hz = 100.0;
  uint32_t speed = 2'000'000;
  uint8_t mode = 3;
  int positional = 0;
  bool frame_mode = false;
  std::string frame_file;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--speed") == 0 && i + 1 < argc) {
      speed = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 0));
    } else if (std::strcmp(argv[i], "--mode") == 0 && i + 1 < argc) {
      mode = static_cast<uint8_t>(std::strtoul(argv[++i], nullptr, 0));
    } else if (std::strcmp(argv[i], "--frame") == 0) {
      frame_mode = true;
      if (i + 1 < argc && argv[i + 1][0] != '-') {
        frame_file = argv[++i];
      }
    } else if (positional == 0) {
      device = argv[i];
      ++positional;
    } else if (positional == 1) {
      seconds = std::atof(argv[i]);
      ++positional;
    } else {
      rate_hz = std::atof(argv[i]);
    }
  }
  try {
    LinuxSpiBus bus(device, speed, mode);
    Pmw3901 flow(bus);
    const int rc = flow.start();
    const Pmw3901Id& id = flow.id();
    std::printf("start rc=%d product=0x%02X rev=0x%02X inverse=0x%02X\n", rc, id.product_id, id.revision,
                id.inverse_id);
    if (rc != 0) {
      return 1;
    }
    if (frame_mode) {
      return run_frame(flow, frame_file);
    }
    const int64_t period_ns = static_cast<int64_t>(1e9 / std::max(rate_hz, 1.0));
    const int64_t t0 = monotonic_ns();
    int64_t next = t0;
    int64_t report = t0 + kNsPerSec;
    long reads = 0, moving = 0, errors = 0;
    long sx = 0, sy = 0, squal_sum = 0, shutter_sum = 0;
    while (monotonic_ns() - t0 < static_cast<int64_t>(seconds * 1e9)) {
      Pmw3901Sample s;
      if (flow.read_motion(s) != 0) {
        ++errors;
      } else {
        ++reads;
        squal_sum += s.squal;
        shutter_sum += s.shutter;
        if (s.valid) {
          ++moving;
          sx += s.dx;
          sy += s.dy;
        }
      }
      next += period_ns;
      if (monotonic_ns() >= report) {
        std::printf("reads=%ld moving=%ld err=%ld  sum dx=%ld dy=%ld  squal=%.0f shutter=%.0f\n", reads, moving,
                    errors, sx, sy, reads ? double(squal_sum) / double(reads) : 0.0,
                    reads ? double(shutter_sum) / double(reads) : 0.0);
        reads = moving = errors = sx = sy = squal_sum = shutter_sum = 0;
        report += kNsPerSec;
      }
      std::this_thread::sleep_for(std::chrono::nanoseconds(std::max<int64_t>(next - monotonic_ns(), 0)));
    }
  } catch (const std::exception& e) {
    std::fprintf(stderr, "pmw3901_spike: %s\n", e.what());
    return 1;
  }
  return 0;
}
