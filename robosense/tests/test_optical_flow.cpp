// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// The daemon's PMW3901 stream: config, the sample helpers, and the daemon running with the sensor
// present, missing, and lost mid-run.
#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "core/config.hpp"
#include "core/shm_region.hpp"
#include "daemon/daemon.hpp"
#include "drivers/optical_flow.hpp"
#include "fake_bus.hpp"
#include "fake_pmw3901.hpp"

namespace robosense {
namespace {

class NoPlacement final : public CpuPlacement {
 public:
  bool place_current_thread(const std::string&, const std::vector<int>&, int) override { return true; }
};

template <class Pred>
bool wait_for(Pred pred, std::chrono::milliseconds limit = std::chrono::milliseconds(4000)) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return false;
}

// Hands the daemon a bus that forwards to a chip the test owns (set up before start(), so the daemon
// thread is the only one touching it afterwards).
class ForwardingSpi final : public SpiBus {
 public:
  explicit ForwardingSpi(test::FakePmw3901& chip) : chip_(chip) {}
  int transfer(std::span<const SpiSegment> segs) override { return chip_.transfer(segs); }

 private:
  test::FakePmw3901& chip_;
};

TEST(OpticalFlowConfig, OffByDefaultAndParsed) {
  EXPECT_FALSE(parse_config("").optical_flow.enable);
  const Config c = parse_config(R"(
[optical_flow]
enable = true
device = "/dev/spidev0.0"
speed_hz = 1000000
mode = 3
rate_hz = 50.0
retry_sec = 10.0
)");
  EXPECT_TRUE(c.optical_flow.enable);
  EXPECT_EQ(c.optical_flow.speed_hz, 1000000U);
  EXPECT_DOUBLE_EQ(c.optical_flow.rate_hz, 50.0);
  EXPECT_DOUBLE_EQ(c.optical_flow.retry_sec, 10.0);
}

TEST(OpticalFlowConfig, RejectsBadValues) {
  EXPECT_THROW(parse_config("[optical_flow]\nenable = true\nrate_hz = 0.0\n"), std::runtime_error);
  EXPECT_THROW(parse_config("[optical_flow]\nspeed_hz = 8000000\n"), std::runtime_error);
  EXPECT_THROW(parse_config("[optical_flow]\nmode = 4\n"), std::runtime_error);
  EXPECT_THROW(parse_config("[optical_flow]\nretry_sec = 0.1\n"), std::runtime_error);
  EXPECT_THROW(parse_config("[optical_flow]\ncs_pin = 27\n"), std::runtime_error);  // unknown key
}

TEST(OpticalFlowSample, DeadBurstsAreZerosOrOnes) {
  Pmw3901Sample s;
  EXPECT_TRUE(pmw3901_burst_is_dead(s));  // all zeros: MISO pulled low
  s.shutter = 0xFFFF;
  s.squal = s.raw_max = s.raw_min = s.raw_sum = 0xFF;
  EXPECT_TRUE(pmw3901_burst_is_dead(s));  // all ones: MISO pulled high
  Pmw3901Sample live;
  live.squal = 104;
  live.shutter = 7224;
  live.raw_sum = 40;
  live.raw_max = 90;
  EXPECT_FALSE(pmw3901_burst_is_dead(live));
  live.squal = 0;  // lifted off the floor: no features, but the exposure is still running
  EXPECT_FALSE(pmw3901_burst_is_dead(live));
}

TEST(OpticalFlowSample, GyroIntegratesYawAboutTheUpAxis) {
  ImuConfig imu;
  imu.gyro_lsb_per_dps = 100.0;
  imu.tilt.axis_up = {2, 1.0};
  FlowGyro g(imu);
  shm::ImuSample s{};
  s.dt = 0.01;
  s.gx = 1000;  // pitch and roll are not integrated
  s.gy = 500;
  s.gz = 300;
  s.gz_bias_raw = 100.0;  // 2 dps of yaw after the bias
  g.add(s);
  EXPECT_NEAR(g.yaw(), 2.0 * M_PI / 180.0 * 0.01, 1e-12);
  EXPECT_EQ(g.samples(), 1U);
  s.dt = 0.0;  // first IMU sample after a reset: nothing to integrate
  g.add(s);
  EXPECT_EQ(g.samples(), 1U);
  g.clear();
  EXPECT_EQ(g.samples(), 0U);
  EXPECT_DOUBLE_EQ(g.yaw(), 0.0);
}

TEST(OpticalFlowSample, GyroYawFollowsTheUpAxisSign) {
  ImuConfig imu;
  imu.gyro_lsb_per_dps = 100.0;
  imu.tilt.axis_up = {2, -1.0};  // chip +z points down
  FlowGyro g(imu);
  shm::ImuSample s{};
  s.dt = 0.01;
  s.gz = 300;
  g.add(s);
  EXPECT_NEAR(g.yaw(), -3.0 * M_PI / 180.0 * 0.01, 1e-12);
}

TEST(OpticalFlowSample, SurfaceAndInterval) {
  ImuConfig imu;
  FlowGyro g(imu);
  Pmw3901Sample b;
  b.t_ns = 2'010'000'000;
  b.dx = -3;
  b.dy = 7;
  b.motion = true;
  b.squal = 0x18;
  b.shutter = 0x1F40;  // the chip's "no surface" signature
  shm::OpticalFlowSample s = make_flow_sample(b, g, 2'000'000'000, 4, 1);
  EXPECT_NEAR(s.dt, 0.01, 1e-12);
  EXPECT_EQ(s.dx, -3);
  EXPECT_EQ(s.dy, 7);
  EXPECT_EQ(s.surface_ok, 0);
  EXPECT_EQ(s.error_count, 4U);
  EXPECT_EQ(s.recoveries, 1U);
  b.squal = 100;
  s = make_flow_sample(b, g, 0, 0, 0);
  EXPECT_EQ(s.surface_ok, 1);
  EXPECT_DOUBLE_EQ(s.dt, 0.0);  // first after bring-up
}

class OpticalFlowDaemon : public ::testing::Test {
 protected:
  void SetUp() override {
    cfg_.daemon.shm_prefix = "robosense-flowtest-" + std::to_string(::getpid());
    cfg_.daemon.bus.cpus.clear();
    cfg_.daemon.bus.fifo_priority = 0;
    cfg_.battery.enable = false;
    cfg_.encoder.enable = false;
    cfg_.imu.enable = false;
    cfg_.servo.enable = false;
    cfg_.camera.enable = false;
    cfg_.proximity.enable = false;
    cfg_.distance_array.enable = false;
    cfg_.optical_flow.enable = true;
    cfg_.optical_flow.rate_hz = 200.0;
    cfg_.optical_flow.retry_sec = 1.0;
    // A live chip at rest: no motion, steady exposure, good surface.
    chip_.burst = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 104, 40, 90, 10, 0x1C, 0x38};
  }

  void TearDown() override {
    if (daemon_) {
      daemon_->stop();
    }
    ::shm_unlink(("/" + cfg_.daemon.shm_prefix + ".optical_flow").c_str());
  }

  void start(SpiOpener opener) {
    NoPlacement* placement = &placement_;
    daemon_ = std::make_unique<Daemon>(cfg_, std::make_unique<test::FakeBus>(), *placement, open_gpio_edge,
                                       CameraFactory{}, open_gpio_output, std::move(opener));
    daemon_->start();
  }

  SpiOpener chip_opener() {
    return [this](const std::string&, uint32_t, uint8_t) { return std::make_unique<ForwardingSpi>(chip_); };
  }

  msgpack::Value flow_stats() {
    const msgpack::Value r = daemon_->handle(msgpack::Map{{"cmd", "stats"}});
    const msgpack::Value* f = r.get("optical_flow");
    return f != nullptr ? *f : msgpack::Value{};
  }

  Config cfg_;
  NoPlacement placement_;
  test::FakePmw3901 chip_;
  std::unique_ptr<Daemon> daemon_;
};

TEST_F(OpticalFlowDaemon, PublishesBursts) {
  start(chip_opener());
  const msgpack::Value f = flow_stats();  // a command runs after bring-up, so the stream exists from here on
  EXPECT_EQ(f.get("up")->as_bool(), true);
  EXPECT_EQ(f.get("product_id")->as_int(), 0x49);
  ShmReader<shm::OpticalFlowSample> reader(cfg_.daemon.shm_prefix);
  ASSERT_TRUE(wait_for([&] { return reader.region().header.published.load() >= 3; }));
  auto p = shm::read_latest(reader.region());
  ASSERT_TRUE(p.has_value());
  EXPECT_EQ(p->value.squal, 104);
  EXPECT_EQ(p->value.shutter, 0x1C38);
  EXPECT_EQ(p->value.surface_ok, 1);
  EXPECT_GT(p->value.dt, 0.0);
  EXPECT_GT(reader.region().header.rate_mhz.load(), 0U);
}

TEST_F(OpticalFlowDaemon, MissingDeviceLeavesTheRestRunning) {
  start([](const std::string& dev, uint32_t, uint8_t) -> std::unique_ptr<SpiBus> {
    throw std::runtime_error("open " + dev + ": No such file or directory");
  });
  const msgpack::Value f = flow_stats();
  EXPECT_EQ(f.get("enabled")->as_bool(), true);
  EXPECT_EQ(f.get("up")->as_bool(), false);
  EXPECT_NE(f.get("down_reason")->as_string().value_or("").find("No such file"), std::string::npos);
  ShmReader<shm::OpticalFlowSample> reader(cfg_.daemon.shm_prefix);
  EXPECT_EQ(reader.region().header.rate_mhz.load(), 0U);
  EXPECT_EQ(daemon_->handle(msgpack::Map{{"cmd", "ping"}}).get("pid")->as_int(), ::getpid());
}

TEST_F(OpticalFlowDaemon, WrongIdIsNotUp) {
  chip_.regs[0x00] = 0x00;  // floating MISO
  start(chip_opener());
  const msgpack::Value f = flow_stats();
  EXPECT_EQ(f.get("up")->as_bool(), false);
  EXPECT_NE(f.get("down_reason")->as_string().value_or("").find("0x00"), std::string::npos);
}

TEST_F(OpticalFlowDaemon, LostSensorIsDisabledAndRetried) {
  chip_.burst = {};  // the ID reads fine, then every burst reads all zeros
  start(chip_opener());
  ASSERT_TRUE(wait_for([&] {
    const msgpack::Value f = flow_stats();
    return f.get("up") != nullptr && f.get("up")->as_bool() == false && f.get("errors")->as_int().value_or(0) >= 5;
  }));
  ShmReader<shm::OpticalFlowSample> reader(cfg_.daemon.shm_prefix);
  EXPECT_EQ(reader.region().header.published.load(), 0U);  // a dead burst is never published
  // retry_sec later the ID check passes again, so it comes back (and is lost again).
  ASSERT_TRUE(wait_for([&] { return flow_stats().get("recoveries")->as_int().value_or(0) >= 1; }));
}

TEST(OpticalFlowDisabled, NoStreamNoStats) {
  Config cfg;
  cfg.daemon.shm_prefix = "robosense-flowoff-" + std::to_string(::getpid());
  cfg.daemon.bus.cpus.clear();
  cfg.daemon.bus.fifo_priority = 0;
  cfg.battery.enable = false;
  cfg.encoder.enable = false;
  cfg.imu.enable = false;
  cfg.servo.enable = false;
  cfg.camera.enable = false;
  cfg.proximity.enable = false;
  cfg.distance_array.enable = false;
  bool opened = false;
  {
    ShmWriter<shm::OpticalFlowSample> stale(cfg.daemon.shm_prefix);  // left by an earlier run with it on
  }
  NoPlacement placement;
  Daemon d(cfg, std::make_unique<test::FakeBus>(), placement, open_gpio_edge, CameraFactory{}, open_gpio_output,
           [&opened](const std::string&, uint32_t, uint8_t) -> std::unique_ptr<SpiBus> {
             opened = true;
             return nullptr;
           });
  d.start();
  const msgpack::Value r = d.handle(msgpack::Map{{"cmd", "stats"}});
  ASSERT_NE(r.get("optical_flow"), nullptr);
  EXPECT_TRUE(r.get("optical_flow")->is_nil());
  EXPECT_THROW(ShmReader<shm::OpticalFlowSample>{cfg.daemon.shm_prefix}, std::runtime_error);  // removed
  d.stop();
  EXPECT_FALSE(opened);
}

}  // namespace
}  // namespace robosense
