// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Rising-edge events on one GPIO line with kernel timestamps, through the kernel's GPIO v2
// character-device interface (linux/gpio.h), not libgpiod: bookworm ships libgpiod 1.6 and the
// v2 API differs, while the kernel interface is the same on Pi, Jetson and Yocto.
//
// The chip is named by its label ("pinctrl-rp1" on a Pi 5, "pinctrl-bcm2711" on a Pi 4) so the
// gpiochipN numbering does not matter; a /dev path also works. Event timestamps are
// CLOCK_MONOTONIC, the clock everything else here uses.
#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "core/unique_fd.hpp"

namespace robosense {

class EdgeLine {
 public:
  virtual ~EdgeLine() = default;
  // Readable while edges are queued; the bus thread polls it.
  [[nodiscard]] virtual int fd() const = 0;
  // Reads every queued edge. Returns how many (0 if none), and the newest edge's timestamp.
  // Negative errno on failure.
  virtual int drain(int64_t& newest_ns) = 0;
};

class LinuxGpioEdge final : public EdgeLine {
 public:
  // Throws std::runtime_error saying what failed (no such chip, line busy, ...).
  LinuxGpioEdge(const std::string& chip, int line, const std::string& consumer);
  [[nodiscard]] int fd() const override { return line_fd_.get(); }
  int drain(int64_t& newest_ns) override;
  [[nodiscard]] const std::string& chip_path() const { return chip_path_; }

 private:
  std::string chip_path_;
  UniqueFd line_fd_;
};

// One GPIO line driven as an output (the ToF sensors' XSHUT lines). The line is requested with
// its first level already set, so taking it over never glitches it, and it stays driven for as long
// as this object lives: nothing here ever turns it back into an input.
class OutputLine {
 public:
  virtual ~OutputLine() = default;
  // 0 or an errno.
  virtual int set(bool high) = 0;
};

class LinuxGpioOutput final : public OutputLine {
 public:
  // Throws std::runtime_error saying what failed.
  LinuxGpioOutput(const std::string& chip, int line, bool initial_high, const std::string& consumer);
  int set(bool high) override;

 private:
  UniqueFd line_fd_;
};

// Finds /dev/gpiochipN by label, or returns `chip` itself when it is a path. Empty if not found.
std::string find_gpio_chip(const std::string& chip);

}  // namespace robosense
