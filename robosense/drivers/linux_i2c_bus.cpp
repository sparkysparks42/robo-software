// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

#include "drivers/i2c_bus.hpp"

namespace robosense {
namespace {

int transfer(int fd, i2c_msg* msgs, uint32_t n) {
  i2c_rdwr_ioctl_data data{msgs, n};
  return ::ioctl(fd, I2C_RDWR, &data) < 0 ? errno : 0;
}

}  // namespace

LinuxI2cBus::LinuxI2cBus(const std::string& device) : fd_(::open(device.c_str(), O_RDWR | O_CLOEXEC)) {
  if (!fd_) {
    throw std::runtime_error("open " + device + ": " + std::strerror(errno));
  }
}

int LinuxI2cBus::write_read(uint8_t addr, std::span<const uint8_t> wr, std::span<uint8_t> rd) {
  i2c_msg msgs[2] = {
      {addr, 0, static_cast<uint16_t>(wr.size()), const_cast<uint8_t*>(wr.data())},
      {addr, I2C_M_RD, static_cast<uint16_t>(rd.size()), rd.data()},
  };
  return transfer(fd_.get(), msgs, 2);
}

int LinuxI2cBus::write(uint8_t addr, std::span<const uint8_t> wr) {
  i2c_msg msg{addr, 0, static_cast<uint16_t>(wr.size()), const_cast<uint8_t*>(wr.data())};
  return transfer(fd_.get(), &msg, 1);
}

int LinuxI2cBus::read(uint8_t addr, std::span<uint8_t> rd) {
  i2c_msg msg{addr, I2C_M_RD, static_cast<uint16_t>(rd.size()), rd.data()};
  return transfer(fd_.get(), &msg, 1);
}

}  // namespace robosense
