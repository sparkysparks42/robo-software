// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// ICM20948 driver against a simulated chip, the tilt classifier, and the daemon's
// interrupt-driven IMU path with a fake GPIO line.
#include <gtest/gtest.h>
#include <sys/eventfd.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "core/shm_region.hpp"
#include "daemon/daemon.hpp"
#include "drivers/icm20948.hpp"
#include "drivers/imu_filters.hpp"
#include "fake_icm.hpp"

namespace robosense {
namespace {

TEST(Icm20948, RateDivider) {
  EXPECT_EQ(icm_rate_divider(225.0), 4);    // 1125 / 5 = 225 Hz exactly
  EXPECT_EQ(icm_rate_divider(100.0), 10);   // 11.25 -> 11
  EXPECT_EQ(icm_rate_divider(250.0), 3);    // 4.5 rounds to even (Python round), not up
  EXPECT_EQ(icm_rate_divider(2000.0), 0);
  EXPECT_EQ(icm_rate_divider(1.0), 255);    // clamped
  EXPECT_EQ(icm_rate_divider(0.0), 255);
}

TEST(Icm20948, BeginConfiguresChipAndMagnetometer) {
  test::IcmBus bus;
  Icm20948 dev(bus, 0x69);
  ASSERT_EQ(dev.begin(), 0);
  auto& r = bus.icm.regs;
  EXPECT_EQ(bus.icm.resets, 2);                         // constructor + swReset
  EXPECT_EQ(r[0][icm::kPwrMgmt1] & 0x60, 0);             // awake, not low power
  EXPECT_EQ(r[0][icm::kLpConfig] & 0x30, 0);             // continuous
  EXPECT_EQ(r[2][icm::kAccelConfig1], 0x38);             // DLPFCFG 7, +-2 g, DLPF off
  EXPECT_EQ(r[2][icm::kGyroConfig1], 0x38);              // DLPFCFG 7, +-250 dps, DLPF off
  EXPECT_EQ(r[0][icm::kUserCtrl] & 0x20, 0x20);          // I2C master on
  EXPECT_EQ(r[3][icm::kSlv0Addr], 0x8C);                 // read from the AK09916
  EXPECT_EQ(r[3][icm::kSlv0Reg], icm::kMagSt1);
  EXPECT_EQ(r[3][icm::kSlv0Ctrl], 0x89);                 // enabled, 9 bytes
  EXPECT_EQ(r[3][icm::kSlv4Do], icm::kMagModeCont100Hz);  // last SLV4 write: CNTL2

  ASSERT_EQ(dev.configure_output_data_rate(225.0), 0);
  EXPECT_EQ(r[2][icm::kGyroConfig1], 0x39);
  EXPECT_EQ(r[2][icm::kAccelConfig1], 0x39);
  EXPECT_EQ(r[2][icm::kGyroSmplrtDiv], 4);
  EXPECT_EQ(r[2][icm::kAccelSmplrtDiv2], 4);
  ASSERT_EQ(dev.enable_data_ready_interrupt(), 0);
  EXPECT_EQ(r[0][icm::kIntEnable1] & 1, 1);
  EXPECT_EQ(r[0][icm::kIntPinCfg] & 0x20, 0);
}

TEST(Icm20948, ProbeRejectsWrongChip) {
  test::IcmBus bus;
  bus.icm.regs[0][icm::kWhoAmI] = 0x71;
  Icm20948 dev(bus, 0x69);
  EXPECT_EQ(dev.probe(), ENODEV);
  Icm20948 missing(bus, 0x68);
  EXPECT_NE(missing.probe(), 0);
}

TEST(Icm20948, SampleReadIsTwoTransactions) {
  test::IcmBus bus;
  Icm20948 dev(bus, 0x69);
  ASSERT_EQ(dev.begin(), 0);
  ASSERT_EQ(dev.configure_output_data_rate(225.0), 0);
  bus.icm.set_sample({-16384, 2, 16270, -1, 300, -32768, 120, -80, 32767});
  bus.transactions = 0;
  bool ready = false;
  ASSERT_EQ(dev.data_ready(ready), 0);
  ASSERT_TRUE(ready);
  ImuRaw raw{};
  ASSERT_EQ(dev.read_agmt(raw), 0);
  // The bank is cached: back in bank 0 costs one write once, then nothing per sample.
  EXPECT_LE(bus.transactions.load(), 3);
  bus.transactions = 0;
  ASSERT_EQ(dev.data_ready(ready), 0);
  EXPECT_FALSE(ready);  // INT_STATUS_1 clears on read
  ASSERT_EQ(dev.read_agmt(raw), 0);
  EXPECT_EQ(bus.transactions.load(), 2);
  EXPECT_EQ(raw.ax, -16384);
  EXPECT_EQ(raw.ay, 2);
  EXPECT_EQ(raw.az, 16270);
  EXPECT_EQ(raw.gx, -1);
  EXPECT_EQ(raw.gy, 300);
  EXPECT_EQ(raw.gz, -32768);
  EXPECT_EQ(raw.mx, 120);
  EXPECT_EQ(raw.my, -80);
  EXPECT_EQ(raw.mz, 32767);
}

// The three poses pinned by test/test_tilt.py, measured 2026-07-30, against the upright reference.
TEST(Tilt, ClassifiesMeasuredPoses) {
  TiltConfig cfg;
  cfg.upright_ref_raw = {800.0, -600.0, 16270.0};
  cfg.dwell_sec = 0.0;
  auto settle = [&cfg](double ax, double ay, double az) {
    TiltTracker t(cfg, 16384.0);
    for (int i = 0; i < 400; ++i) {
      t.update(ax, ay, az, 0.01);
    }
    return t;
  };
  EXPECT_EQ(settle(800, -600, 16270).state(), TipState::kUpright);
  EXPECT_NEAR(settle(800, -600, 16270).tilt_deg(), 0.0, 0.05);
  const auto weird = settle(3050, 320, 15980);
  EXPECT_EQ(weird.state(), TipState::kTilted);
  const auto back = settle(9156, 400, 13435);
  EXPECT_EQ(back.state(), TipState::kTilted);  // 31.7 deg: reported, not named (< 46)
  EXPECT_NEAR(back.tilt_deg(), 31.7, 0.3);
  EXPECT_EQ(settle(16384, 0, 0).state(), TipState::kOnBack);
  EXPECT_EQ(settle(-16384, 0, 0).state(), TipState::kOnFront);
  EXPECT_EQ(settle(0, 16384, 0).state(), TipState::kRightSide);
  EXPECT_EQ(settle(0, -16384, 0).state(), TipState::kLeftSide);
  EXPECT_EQ(settle(0, 0, -16384).state(), TipState::kInverted);
}

// Fast tilt (TILT_STOP_*): a step from level to the 2026-07-30 31.7 deg pose crosses 12 deg within
// ~0.05 s on the 0.1 s EMA, while the 0.5 s classifier angle is still under 12.
TEST(Tilt, FastTiltLeadsTheClassifierAngle) {
  TiltConfig cfg;
  cfg.upright_ref_raw = {800.0, -600.0, 16270.0};
  TiltTracker t(cfg, 16384.0);
  for (int i = 0; i < 300; ++i) {
    t.update(800, -600, 16270, 1.0 / 225.0);
  }
  EXPECT_NEAR(t.fast_tilt_deg(), 0.0, 0.05);
  EXPECT_TRUE(t.fast_gravity_ok());
  double crossed_sec = -1.0;
  for (int i = 1; i <= 225; ++i) {
    t.update(9156, 400, 13435, 1.0 / 225.0);
    if (crossed_sec < 0.0 && t.fast_tilt_deg() >= 12.0) {
      crossed_sec = i / 225.0;
      EXPECT_LT(t.tilt_deg(), 12.0);
    }
  }
  ASSERT_GT(crossed_sec, 0.0);
  EXPECT_LT(crossed_sec, 0.08);
  EXPECT_NEAR(t.fast_tilt_deg(), 31.7, 0.3);  // settles on the same angle
  EXPECT_GT(t.fast_filtered()[0], 0.0);         // nose up: +fx
}

TEST(Tilt, FastTiltIsPublishedInTheSample) {
  ImuConfig cfg;
  ImuIntegrator imu(cfg);
  int64_t t_ns = 0;
  for (int i = 0; i < 100; ++i) {
    t_ns += 4'444'444;
    imu.update(t_ns, ImuRaw{9156, 400, 13435, 0, 0, 0, 0, 0, 0});
  }
  const auto s = imu.sample(t_ns, 0);
  ASSERT_NE(s.features & shm::kImuHasTilt, 0U);
  EXPECT_GT(s.fast_tilt_deg, 25.0);
  EXPECT_EQ(s.fast_tilt_ok, 1);
  EXPECT_GT(s.fast_fx, 0.0);
}

TEST(ImuIntegrator, NoHeadingUntilBiasConverged) {
  ImuConfig cfg;
  cfg.bias_samples = 10;
  cfg.stationary.enable = false;
  cfg.tilt.enable = false;
  ImuIntegrator integ(cfg);
  int64_t t = 1'000'000'000;
  const ImuRaw still{0, 0, 16384, 0, 0, 40, 0, 0, 0};
  for (int i = 0; i < 10; ++i) {
    integ.update(t += 10'000'000, still);
  }
  EXPECT_TRUE(integ.bias_converged());
  EXPECT_DOUBLE_EQ(integ.sample(t, 0).heading_deg_total, 0.0);
  EXPECT_DOUBLE_EQ(integ.sample(t, 0).gz_bias_raw, 40.0);
  // 1 s at +10 dps (CCW) above bias.
  const ImuRaw turning{0, 0, 16384, 0, 0, static_cast<int16_t>(40 + 1310), 0, 0, 0};
  for (int i = 0; i < 100; ++i) {
    integ.update(t += 10'000'000, turning);
  }
  EXPECT_NEAR(integ.sample(t, 0).heading_deg_total, 10.0 * cfg.yaw_scale_ccw, 1e-9);
  integ.reset_heading();
  EXPECT_EQ(integ.sample(t, 0).heading_deg_total, 0.0);
  EXPECT_EQ(integ.sample(t, 0).heading_epoch, 1U);
  EXPECT_EQ(integ.sample(t, 0).features, 0U);
}

// A GPIO line whose edges the test fires by hand.
class FakeEdge final : public EdgeLine {
 public:
  FakeEdge() : efd_(::eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK)) {}
  [[nodiscard]] int fd() const override { return efd_.get(); }
  int drain(int64_t& newest_ns) override {
    uint64_t n = 0;
    if (::read(efd_.get(), &n, sizeof(n)) != sizeof(n)) {
      return 0;
    }
    std::lock_guard lk(mu_);
    const int count = static_cast<int>(pending_.size());
    if (count > 0) {
      newest_ns = pending_.back();
      pending_.clear();
    }
    return count;
  }
  void fire(int64_t t_ns) {
    {
      std::lock_guard lk(mu_);
      pending_.push_back(t_ns);
    }
    const uint64_t one = 1;
    [[maybe_unused]] auto r = ::write(efd_.get(), &one, sizeof(one));
  }

 private:
  UniqueFd efd_;
  std::mutex mu_;
  std::deque<int64_t> pending_;
};

class NoPlacement final : public CpuPlacement {
 public:
  bool place_current_thread(const std::string&, const std::vector<int>&, int) override { return true; }
};

template <class Pred>
bool wait_for(Pred pred) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (std::chrono::steady_clock::now() < end) {
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return false;
}

class ImuDaemonTest : public ::testing::Test {
 protected:
  void SetUp() override {
    prefix_ = "robosense-imutest-" + std::to_string(::getpid());
    cfg_.daemon.shm_prefix = prefix_;
    cfg_.daemon.bus.cpus.clear();
    cfg_.daemon.bus.fifo_priority = 0;
    cfg_.battery.enable = false;
    cfg_.encoder.enable = false;
    cfg_.servo.enable = false;
    cfg_.camera.enable = false;
    cfg_.proximity.enable = false;
    cfg_.distance_array.enable = false;
    cfg_.imu.bias_samples = 10;
    cfg_.imu.tilt.dwell_sec = 0.0;
    cfg_.imu.stationary.enter_dwell_sec = 0.0;  // identical samples are still from the second on
  }

  void TearDown() override {
    daemon_.reset();
    for (const char* s : {"battery", "encoder", "imu", "tip"}) {
      ::shm_unlink(shm_name(prefix_, s).c_str());
    }
  }

  void start(bool with_edge) {
    auto bus = std::make_unique<test::IcmBus>();
    bus_ = bus.get();
    bus_->icm.set_sample({0, 0, 16384, 0, 0, 25, 0, 0, 0});
    EdgeOpener opener = [this, with_edge](const std::string&, int) -> std::unique_ptr<EdgeLine> {
      if (!with_edge) {
        throw std::runtime_error("no gpio here");
      }
      auto e = std::make_unique<FakeEdge>();
      edge_ = e.get();
      return e;
    };
    daemon_ = std::make_unique<Daemon>(cfg_, std::move(bus), placement_, opener);
    daemon_->start();
  }

  uint64_t published() {
    try {
      ShmReader<shm::ImuSample> r(prefix_);
      return r.region().header.published.load();
    } catch (const std::exception&) {
      return 0;
    }
  }

  Config cfg_;
  NoPlacement placement_;
  test::IcmBus* bus_ = nullptr;
  std::atomic<FakeEdge*> edge_{nullptr};
  std::string prefix_;
  std::unique_ptr<Daemon> daemon_;
};

TEST_F(ImuDaemonTest, InterruptDrivenSamplesCarryTheEdgeTimestamp) {
  start(true);
  ASSERT_TRUE(wait_for([&] { return edge_.load() != nullptr; }));
  ASSERT_TRUE(wait_for([&] {
    try {
      ShmReader<shm::ImuSample> r(prefix_);
      return r.region().header.rate_mhz.load() == 225000U;
    } catch (const std::exception&) {
      return false;
    }
  }));
  constexpr int64_t t0 = 5'000'000'000;
  constexpr int64_t kPeriod = 4'444'444;
  for (int i = 0; i < 20; ++i) {
    bus_->icm.set_sample({0, 0, 16384, 0, 0, 25, 0, 0, 0});
    edge_.load()->fire(t0 + i * kPeriod);
    ASSERT_TRUE(wait_for([&] { return published() == static_cast<uint64_t>(i + 1); })) << i;
  }
  ShmReader<shm::ImuSample> r(prefix_);
  const auto s = shm::read_latest(r.region());
  ASSERT_TRUE(s);
  EXPECT_EQ(s->value.t_ns, t0 + 19 * kPeriod);
  EXPECT_NEAR(s->value.dt, 0.004444444, 1e-12);
  EXPECT_EQ(s->value.gz, 25);
  EXPECT_EQ(s->value.bias_converged, 1);
  EXPECT_EQ(s->value.features, shm::kImuHasTilt | shm::kImuHasStationary);

  // An edge with no new data in the registers publishes nothing.
  edge_.load()->fire(t0 + 20 * kPeriod);
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  EXPECT_EQ(published(), 20U);

  auto stats = daemon_->handle(msgpack::Map{{"cmd", "stats"}});
  const auto* imu = stats.get("imu");
  ASSERT_NE(imu, nullptr);
  EXPECT_EQ(imu->get("mode")->as_string(), "interrupt");
  EXPECT_EQ(imu->get("samples")->as_int(), 20);
  EXPECT_EQ(imu->get("edges")->as_int(), 21);
  EXPECT_EQ(imu->get("not_ready")->as_int(), 1);

  auto reset = daemon_->handle(msgpack::Map{{"cmd", "reset_imu_heading"}});
  EXPECT_EQ(reset.get("heading_epoch")->as_int(), 1);
  auto rate = daemon_->handle(msgpack::Map{{"cmd", "set_rate"}, {"stream", "imu"}, {"rate_hz", 100.0}});
  EXPECT_EQ(rate.get("rate_hz")->as_number(), 100.0);
  daemon_->stop();
  EXPECT_EQ(bus_->icm.regs[2][icm::kGyroSmplrtDiv], 10);
}

TEST_F(ImuDaemonTest, FallsBackToPollingWithoutTheLine) {
  cfg_.imu.rate_hz = 100.0;
  start(false);
  ASSERT_TRUE(wait_for([&] { return published() >= 1; }));
  auto stats = daemon_->handle(msgpack::Map{{"cmd", "stats"}});
  EXPECT_EQ(stats.get("imu")->get("mode")->as_string(), "poll");
  const auto& tasks = std::get<msgpack::Array>(stats.get("tasks")->v);
  ASSERT_EQ(tasks.size(), 6U);  // battery, encoder, imu, distance_array, proximity, optical_flow
  EXPECT_EQ(tasks[2].get("name")->as_string(), "imu");
  EXPECT_EQ(tasks[2].get("configured_hz")->as_number(), 200.0);
}

}  // namespace
}  // namespace robosense
