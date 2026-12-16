// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "drivers/gpio_edge.hpp"

#include <fcntl.h>
#include <linux/gpio.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <vector>

namespace robosense {

std::string find_gpio_chip(const std::string& chip) {
  if (!chip.empty() && chip.front() == '/') {
    return chip;
  }
  std::vector<std::string> paths;
  std::error_code ec;
  for (const auto& e : std::filesystem::directory_iterator("/dev", ec)) {
    const std::string name = e.path().filename().string();
    if (name.rfind("gpiochip", 0) == 0) {
      paths.push_back(e.path().string());
    }
  }
  std::sort(paths.begin(), paths.end());
  for (const auto& p : paths) {
    UniqueFd fd(::open(p.c_str(), O_RDONLY | O_CLOEXEC));
    gpiochip_info info{};
    if (fd && ::ioctl(fd.get(), GPIO_GET_CHIPINFO_IOCTL, &info) == 0 &&
        std::strncmp(info.label, chip.c_str(), sizeof(info.label)) == 0) {
      return p;
    }
  }
  return {};
}

LinuxGpioEdge::LinuxGpioEdge(const std::string& chip, int line, const std::string& consumer)
    : chip_path_(find_gpio_chip(chip)) {
  if (chip_path_.empty()) {
    throw std::runtime_error("no gpiochip labelled " + chip);
  }
  UniqueFd chip_fd(::open(chip_path_.c_str(), O_RDONLY | O_CLOEXEC));
  if (!chip_fd) {
    throw std::runtime_error(chip_path_ + ": " + std::strerror(errno));
  }
  gpio_v2_line_request req{};
  req.offsets[0] = static_cast<uint32_t>(line);
  req.num_lines = 1;
  std::strncpy(req.consumer, consumer.c_str(), sizeof(req.consumer) - 1);
  // Event clock defaults to CLOCK_MONOTONIC.
  req.config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING;
  if (::ioctl(chip_fd.get(), GPIO_V2_GET_LINE_IOCTL, &req) != 0) {
    throw std::runtime_error(chip_path_ + " line " + std::to_string(line) + ": " + std::strerror(errno));
  }
  line_fd_.reset(req.fd);
  const int flags = ::fcntl(line_fd_.get(), F_GETFL);
  if (flags < 0 || ::fcntl(line_fd_.get(), F_SETFL, flags | O_NONBLOCK) != 0) {
    throw std::runtime_error(std::string("gpio line O_NONBLOCK: ") + std::strerror(errno));
  }
}

LinuxGpioOutput::LinuxGpioOutput(const std::string& chip, int line, bool initial_high,
                                 const std::string& consumer) {
  const std::string path = find_gpio_chip(chip);
  if (path.empty()) {
    throw std::runtime_error("no gpiochip labelled " + chip);
  }
  UniqueFd chip_fd(::open(path.c_str(), O_RDONLY | O_CLOEXEC));
  if (!chip_fd) {
    throw std::runtime_error(path + ": " + std::strerror(errno));
  }
  gpio_v2_line_request req{};
  req.offsets[0] = static_cast<uint32_t>(line);
  req.num_lines = 1;
  std::strncpy(req.consumer, consumer.c_str(), sizeof(req.consumer) - 1);
  req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
  req.config.num_attrs = 1;
  req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
  req.config.attrs[0].attr.values = initial_high ? 1U : 0U;
  req.config.attrs[0].mask = 1;
  if (::ioctl(chip_fd.get(), GPIO_V2_GET_LINE_IOCTL, &req) != 0) {
    throw std::runtime_error(path + " line " + std::to_string(line) + ": " + std::strerror(errno));
  }
  line_fd_.reset(req.fd);
}

int LinuxGpioOutput::set(bool high) {
  gpio_v2_line_values v{};
  v.bits = high ? 1U : 0U;
  v.mask = 1;
  return ::ioctl(line_fd_.get(), GPIO_V2_LINE_SET_VALUES_IOCTL, &v) == 0 ? 0 : errno;
}

int LinuxGpioEdge::drain(int64_t& newest_ns) {
  std::array<gpio_v2_line_event, 16> ev{};
  int total = 0;
  for (;;) {
    const ssize_t n = ::read(line_fd_.get(), ev.data(), sizeof(ev));
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      return errno == EAGAIN ? total : -errno;
    }
    const auto count = static_cast<size_t>(n) / sizeof(gpio_v2_line_event);
    if (count == 0) {
      return total;
    }
    newest_ns = static_cast<int64_t>(ev[count - 1].timestamp_ns);
    total += static_cast<int>(count);
    if (count < ev.size()) {
      return total;
    }
  }
}

}  // namespace robosense
