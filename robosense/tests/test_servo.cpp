// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// PCA9685 pulse math (against pi_servo_hat's formula), configure(), and servo_set through the daemon.
#include <gtest/gtest.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <memory>
#include <string>
#include <vector>

#include "core/shm_region.hpp"
#include "daemon/daemon.hpp"
#include "drivers/pca9685.hpp"

namespace robosense {
namespace {

// Byte registers with auto-increment writes, at 0x40.
class FakePcaBus final : public I2cBus {
 public:
  FakePcaBus() {
    regs[pca::kMode1] = 0x11;  // power-on: asleep, ALLCALL
    regs[pca::kPreScale] = 0x1E;
  }
  int write_read(uint8_t addr, std::span<const uint8_t> wr, std::span<uint8_t> rd) override {
    if (addr != 0x40) {
      return ENXIO;
    }
    for (size_t i = 0; i < rd.size(); ++i) {
      rd[i] = regs[static_cast<uint8_t>(wr[0] + i)];
    }
    return 0;
  }
  int write(uint8_t addr, std::span<const uint8_t> wr) override {
    if (addr != 0x40) {
      return ENXIO;
    }
    ++writes;
    for (size_t i = 1; i < wr.size(); ++i) {
      regs[static_cast<uint8_t>(wr[0] + i - 1)] = wr[i];
    }
    return 0;
  }
  int read(uint8_t addr, std::span<uint8_t>) override { return addr == 0x40 ? 0 : ENXIO; }

  [[nodiscard]] uint16_t word(uint8_t reg) const { return static_cast<uint16_t>(regs[reg] | (regs[reg + 1] << 8)); }

  std::array<uint8_t, 256> regs{};
  int writes = 0;
};

TEST(Pca9685, MatchesPiServoHatMath) {
  // Expected values from pi_servo_hat.move_servo_position(ch, pos) at 50 Hz, 1.0-2.0 ms.
  const std::vector<std::pair<double, uint16_t>> cases{{0, 205}, {54.7, 329}, {90, 410}, {-40, 114},
                                                       {185, 626}, {48, 314},  {82, 391}};
  for (const auto& [pos, off] : cases) {
    EXPECT_EQ(pca_off_count(pos, 50.0, 1.0, 2.0), off) << pos;
  }
  EXPECT_EQ(pca_prescale(50.0), 121);
  EXPECT_EQ(pca_prescale(100.0), 60);
  EXPECT_EQ(pca_prescale(200.0), 30);
  EXPECT_EQ(pca_off_count(1e6, 50.0, 1.0, 2.0), 4095);  // never sets the full-off bit
}

TEST(Pca9685, ConfiguresOnceAndKeepsAConfiguredChip) {
  FakePcaBus bus;
  Pca9685 dev(bus, 0x40);
  bool changed = false;
  ASSERT_EQ(dev.configure(50.0, changed), 0);
  EXPECT_TRUE(changed);
  EXPECT_EQ(bus.regs[pca::kPreScale], 121);
  EXPECT_EQ(bus.regs[pca::kMode1] & (pca::kMode1Sleep | pca::kMode1AutoIncrement), pca::kMode1AutoIncrement);
  const int writes = bus.writes;
  ASSERT_EQ(dev.configure(50.0, changed), 0);
  EXPECT_FALSE(changed);
  EXPECT_EQ(bus.writes, writes);

  ASSERT_EQ(dev.set_off_count(1, 329), 0);
  EXPECT_EQ(bus.word(pca::kLed0OnL + 4), 0);
  EXPECT_EQ(bus.word(pca::kLed0OnL + 6), 329);
}

class NoPlacement final : public CpuPlacement {
 public:
  bool place_current_thread(const std::string&, const std::vector<int>&, int) override { return true; }
};

TEST(ServoDaemon, ServoSetClampsAndWrites) {
  Config cfg;
  cfg.daemon.shm_prefix = "robosense-servotest-" + std::to_string(::getpid());
  cfg.daemon.bus.cpus.clear();
  cfg.daemon.bus.fifo_priority = 0;
  cfg.battery.enable = false;
  cfg.encoder.enable = false;
  cfg.imu.enable = false;
  cfg.camera.enable = false;
  cfg.proximity.enable = false;
  cfg.distance_array.enable = false;
  auto bus = std::make_unique<FakePcaBus>();
  FakePcaBus* raw = bus.get();
  NoPlacement placement;
  auto daemon = std::make_unique<Daemon>(cfg, std::move(bus), placement);
  daemon->start();

  auto r = daemon->handle(msgpack::Map{{"cmd", "servo_set"}, {"channel", 1}, {"position", 54.7}});
  ASSERT_EQ(r.get("ok")->as_bool(), true);
  EXPECT_EQ(r.get("off_count")->as_int(), 329);
  EXPECT_EQ(r.get("clamped")->as_bool(), false);
  EXPECT_NEAR(r.get("pulse_us")->as_number().value_or(0), 1606.4, 0.1);

  r = daemon->handle(msgpack::Map{{"cmd", "servo_set"}, {"channel", 0}, {"position", 250.0}});
  EXPECT_EQ(r.get("position")->as_number(), 185.0);
  EXPECT_EQ(r.get("clamped")->as_bool(), true);
  EXPECT_EQ(daemon->handle(msgpack::Map{{"cmd", "servo_set"}, {"channel", 2}, {"position", 10}}).get("ok")->as_bool(),
            false);
  EXPECT_EQ(daemon->handle(msgpack::Map{{"cmd", "servo_set"}, {"channel", 0}}).get("ok")->as_bool(), false);
  EXPECT_EQ(daemon->handle(msgpack::Map{{"cmd", "servo_off"}, {"channel", 1}}).get("ok")->as_bool(), true);
  EXPECT_EQ(raw->word(pca::kLed0OnL + 6), 4096);
  EXPECT_EQ(daemon->handle(msgpack::Map{{"cmd", "servo_off"}, {"channel", 2}}).get("ok")->as_bool(), false);
  EXPECT_EQ(daemon->handle(msgpack::Map{{"cmd", "servo_off"}}).get("ok")->as_bool(), false);
  r = daemon->handle(msgpack::Map{{"cmd", "servo_set"}, {"channel", 1}, {"position", 54.7}});
  EXPECT_EQ(r.get("ok")->as_bool(), true);
  EXPECT_EQ(raw->word(pca::kLed0OnL + 6), 329);  // full-off cleared, even at the same position
  daemon->stop();
  EXPECT_EQ(raw->word(pca::kLed0OnL + 6), 329);
  EXPECT_EQ(raw->word(pca::kLed0OnL + 2), 626);
  for (const char* s : {"battery", "encoder", "imu", "tip"}) {
    ::shm_unlink(shm_name(cfg.daemon.shm_prefix, s).c_str());
  }
}

}  // namespace
}  // namespace robosense
