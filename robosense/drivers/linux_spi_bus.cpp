// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>

#include <array>
#include <cerrno>
#include <cstring>
#include <stdexcept>

#include "drivers/spi_bus.hpp"

namespace robosense {
namespace {

constexpr size_t kMaxSegments = 8;

void check(int rc, const std::string& what, const std::string& device) {
  if (rc < 0) {
    throw std::runtime_error(what + " " + device + ": " + std::strerror(errno));
  }
}

}  // namespace

LinuxSpiBus::LinuxSpiBus(const std::string& device, uint32_t speed_hz, uint8_t mode)
    : fd_(::open(device.c_str(), O_RDWR | O_CLOEXEC)), speed_hz_(speed_hz) {
  if (!fd_) {
    throw std::runtime_error("open " + device + ": " + std::strerror(errno));
  }
  const uint8_t bits = 8;
  check(::ioctl(fd_.get(), SPI_IOC_WR_MODE, &mode), "SPI_IOC_WR_MODE", device);
  check(::ioctl(fd_.get(), SPI_IOC_WR_BITS_PER_WORD, &bits), "SPI_IOC_WR_BITS_PER_WORD", device);
  check(::ioctl(fd_.get(), SPI_IOC_WR_MAX_SPEED_HZ, &speed_hz_), "SPI_IOC_WR_MAX_SPEED_HZ", device);
}

int LinuxSpiBus::transfer(std::span<const SpiSegment> segments) {
  if (segments.empty() || segments.size() > kMaxSegments) {
    return EINVAL;
  }
  std::array<spi_ioc_transfer, kMaxSegments> xfers{};
  for (size_t i = 0; i < segments.size(); ++i) {
    const SpiSegment& s = segments[i];
    xfers[i].tx_buf = reinterpret_cast<uintptr_t>(s.tx);
    xfers[i].rx_buf = reinterpret_cast<uintptr_t>(s.rx);
    xfers[i].len = static_cast<uint32_t>(s.len);
    xfers[i].speed_hz = speed_hz_;
    xfers[i].delay_usecs = s.delay_us;
    xfers[i].bits_per_word = 8;
    xfers[i].cs_change = 0;  // one chip-select assertion for the whole message
  }
  // SPI_IOC_MESSAGE(n) with a runtime n declares a variable-length array inside _IOW; this is the same request
  // number built from the byte count (segments.size() <= kMaxSegments, far below the 14-bit size field).
  const auto bytes = static_cast<unsigned>(segments.size() * sizeof(spi_ioc_transfer));
  const int rc = ::ioctl(fd_.get(), _IOC(_IOC_WRITE, SPI_IOC_MAGIC, 0, bytes), xfers.data());
  return rc < 0 ? errno : 0;
}

}  // namespace robosense
