// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "drivers/tof_io.hpp"

#include <algorithm>
#include <chrono>
#include <thread>
#include <vector>

int RsTofIo::read(uint8_t addr7, uint16_t reg, uint8_t* data, size_t n) {
  const size_t chunk = std::max<size_t>(chunk_bytes, 1);
  size_t done = 0;
  while (done < n) {
    const size_t len = std::min(chunk, n - done);
    const auto at = static_cast<uint16_t>(reg + done);  // the index auto-increments across chunks
    const uint8_t idx[2] = {static_cast<uint8_t>(at >> 8), static_cast<uint8_t>(at & 0xFF)};
    ++transactions;
    const int err = bus->write_read(addr7, idx, std::span<uint8_t>(data + done, len));
    if (err != 0) {
      last_err = err;
      std::fill(data + done, data + n, uint8_t{0});  // the ULDs read their buffers regardless
      return err;
    }
    done += len;
    if (done < n && between) {
      between();
    }
  }
  return 0;
}

int RsTofIo::write(uint8_t addr7, uint16_t reg, const uint8_t* data, size_t n) {
  const size_t chunk = std::max<size_t>(chunk_bytes, 1);
  std::vector<uint8_t> buf(2 + std::min(chunk, n));
  size_t done = 0;
  do {
    const size_t len = std::min(chunk, n - done);
    const auto at = static_cast<uint16_t>(reg + done);
    buf[0] = static_cast<uint8_t>(at >> 8);
    buf[1] = static_cast<uint8_t>(at & 0xFF);
    std::copy_n(data + done, len, buf.begin() + 2);
    ++transactions;
    const int err = bus->write(addr7, std::span<const uint8_t>(buf.data(), 2 + len));
    if (err != 0) {
      last_err = err;
      return err;
    }
    done += len;
    if (done < n && between) {
      between();
    }
  } while (done < n);
  return 0;
}

void RsTofIo::sleep_ns(int64_t ns) const {
  if (wait) {
    wait(ns);
  } else {
    std::this_thread::sleep_for(std::chrono::nanoseconds(ns));
  }
}
