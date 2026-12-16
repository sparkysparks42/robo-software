// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// End to end: daemon on a fake bus -> shared memory and command socket.
#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>

#include "core/clock.hpp"
#include "core/shm_region.hpp"
#include "daemon/command_server.hpp"
#include "daemon/daemon.hpp"
#include "fake_bus.hpp"

namespace robosense {
namespace {

class NoPlacement final : public CpuPlacement {
 public:
  bool place_current_thread(const std::string&, const std::vector<int>&, int) override { return true; }
};

template <class Pred>
bool wait_for(Pred pred, std::chrono::milliseconds limit = std::chrono::milliseconds(3000)) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return false;
}

class DaemonTest : public ::testing::Test {
 protected:
  void SetUp() override {
    prefix_ = "robosense-test-" + std::to_string(::getpid());
    cfg_.daemon.shm_prefix = prefix_;
    cfg_.daemon.bus.cpus.clear();
    cfg_.daemon.bus.fifo_priority = 0;
    cfg_.battery.rate_hz = 1.0;
    cfg_.battery.soc_curve_per_cell = {{1.00, 0.0}, {1.15, 10.0}, {1.23, 90.0}, {1.40, 100.0}};
    cfg_.encoder.rate_hz = 200.0;
    cfg_.imu.enable = false;    // tests/test_imu.cpp covers it
    cfg_.servo.enable = false;  // tests/test_servo.cpp covers it
    cfg_.camera.enable = false;
    cfg_.proximity.enable = false;
    cfg_.distance_array.enable = false;
    auto bus = std::make_unique<test::FakeBus>();
    auto& ina = bus->devices[0x41];
    ina.regs[0xFF] = 0x2260;
    ina.regs[0x02] = 9600;  // 12.0 V
    auto& enc = bus->devices[0x73];
    enc.big_endian = false;
    enc.regs[0x05] = 100;
    enc.regs[0x09] = 200;
    enc.regs[0x12] = 6272;  // a corrupted rotation limit, cleared at bring-up
    bus_ = bus.get();
    daemon_ = std::make_unique<Daemon>(cfg_, std::move(bus), placement_);
    socket_ = "/tmp/" + prefix_ + ".sock";
    server_ = std::make_unique<CommandServer>(socket_, [this](const msgpack::Value& r) { return daemon_->handle(r); });
    daemon_->start();
    server_->start();
  }

  void TearDown() override {
    server_.reset();
    daemon_.reset();
    ::shm_unlink(shm_name(prefix_, "battery").c_str());
    ::shm_unlink(shm_name(prefix_, "encoder").c_str());
  }

  msgpack::Value call(msgpack::Map req) { return command_call(socket_, msgpack::Value(std::move(req))); }

  Config cfg_;
  NoPlacement placement_;
  test::FakeBus* bus_ = nullptr;
  std::string prefix_;
  std::string socket_;
  std::unique_ptr<Daemon> daemon_;
  std::unique_ptr<CommandServer> server_;
};

TEST_F(DaemonTest, PublishesBatteryAndEncoder) {
  ASSERT_TRUE(wait_for([&] {
    try {
      ShmReader<shm::EncoderSample> e(prefix_);
      return e.region().header.published.load() >= 5;
    } catch (const std::exception&) {
      return false;
    }
  }));
  ShmReader<shm::BatterySample> b(prefix_);
  ShmReader<shm::EncoderSample> e(prefix_);
  ASSERT_TRUE(wait_for([&] { return shm::read_latest(b.region()).has_value(); }));
  const auto bs = shm::read_latest(b.region());
  EXPECT_DOUBLE_EQ(bs->value.voltage_v, 12.0);
  EXPECT_NEAR(bs->value.percent, 60.0, 1e-9);
  EXPECT_NEAR(static_cast<double>(monotonic_ns() - bs->value.t_ns) / 1e9, 0.0, 3.0);
  const auto es = shm::read_latest(e.region());
  EXPECT_EQ(es->value.left_ticks, 0);
  EXPECT_EQ(es->value.left_raw_word, 100);
  EXPECT_EQ(e.region().header.rate_mhz.load(), 200000U);
  EXPECT_GT(e.region().header.writer_pid.load(), 0);
}

TEST_F(DaemonTest, Commands) {
  auto pong = call({{"cmd", "ping"}, {"id", 42}});
  EXPECT_EQ(pong.get("ok")->as_bool(), true);
  EXPECT_EQ(pong.get("id")->as_int(), 42);
  EXPECT_EQ(pong.get("schema_version")->as_int(), shm::kSchemaVersion);

  auto rate = call({{"cmd", "set_rate"}, {"stream", "battery"}, {"rate_hz", 5.0}});
  EXPECT_EQ(rate.get("rate_hz")->as_number(), 1.0);  // INA226 cap
  rate = call({{"cmd", "set_rate"}, {"stream", "encoder"}, {"rate_hz", 25}});
  EXPECT_EQ(rate.get("rate_hz")->as_number(), 25.0);
  auto bad = call({{"cmd", "set_rate"}, {"stream", "imu"}, {"rate_hz", 25}});
  EXPECT_EQ(bad.get("ok")->as_bool(), false);

  auto zero = call({{"cmd", "reset_encoder_zero"}});
  EXPECT_EQ(zero.get("sample")->get("left_ticks")->as_int(), 0);

  auto stats = call({{"cmd", "stats"}, {"reset", true}});
  const auto& tasks = std::get<msgpack::Array>(stats.get("tasks")->v);
  ASSERT_EQ(tasks.size(), 6U);  // battery, encoder, imu, distance_array, proximity, optical_flow (last four disabled)
  EXPECT_EQ(tasks[1].get("name")->as_string(), "encoder");
  EXPECT_EQ(tasks[1].get("configured_hz")->as_number(), 25.0);

  EXPECT_EQ(call({{"cmd", "nope"}}).get("ok")->as_bool(), false);
  EXPECT_EQ(call({{"x", 1}}).get("error")->as_string(), "missing cmd");
}

TEST_F(DaemonTest, ClearsEncoderRotationLimit) {
  ASSERT_TRUE(wait_for([&] {
    return call({{"cmd", "stats"}}).get("tasks") != nullptr;  // bring-up done once stats answer
  }));
  daemon_->stop();
  EXPECT_EQ(bus_->devices[0x73].regs[0x12], 0);
}

}  // namespace
}  // namespace robosense
