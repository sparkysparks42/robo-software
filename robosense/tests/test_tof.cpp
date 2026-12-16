// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// ToF sensors: the chunked transfer layer under ST's ULDs, the 8x8 frame decoder, the VL53L4CD
// driver against ST's bring-up sequence, and the floor pair's XSHUT bring-up and recovery in the
// daemon.
#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "core/shm_region.hpp"
#include "daemon/daemon.hpp"
#include "drivers/tof_io.hpp"
#include "drivers/vl53l4cd.hpp"
#include "drivers/vl53l5cx.hpp"
#include "fake_tof.hpp"

namespace robosense {
namespace {

using test::FakeTof;
using test::FakeTofBus;
using test::FakeXshut;

template <class Pred>
bool wait_for(Pred pred, std::chrono::milliseconds limit = std::chrono::milliseconds(5000)) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return false;
}

TEST(TofIo, SplitsLongTransfersAndRunsBetweenChunks) {
  FakeTofBus bus;
  FakeTof& t = bus.add(FakeTof{});
  t.enabled = true;
  for (uint16_t r = 0; r < 300; ++r) {
    t.regs[static_cast<uint16_t>(0x1000 + r)] = static_cast<uint8_t>(r * 7);
  }
  int between = 0;
  TofIo io;
  io.bus = &bus;
  io.chunk_bytes = 128;
  io.between = [&] { ++between; };

  std::vector<uint8_t> got(300);
  ASSERT_EQ(io.read(0x29, 0x1000, got.data(), got.size()), 0);
  for (size_t i = 0; i < got.size(); ++i) {
    ASSERT_EQ(got[i], static_cast<uint8_t>(i * 7)) << i;  // contiguous across the chunk seams
  }
  EXPECT_EQ(bus.transactions, 3);
  EXPECT_EQ(between, 2);
  EXPECT_EQ(bus.longest, 128U);

  std::vector<uint8_t> out(300);
  for (size_t i = 0; i < out.size(); ++i) {
    out[i] = static_cast<uint8_t>(255 - i);
  }
  ASSERT_EQ(io.write(0x29, 0x2000, out.data(), out.size()), 0);
  EXPECT_EQ(between, 4);
  ASSERT_EQ(bus.writes.size(), 3U);
  EXPECT_EQ(bus.writes[1][1], 0x20);  // second chunk starts at index 0x2080
  EXPECT_EQ(bus.writes[1][2], 0x80);
  for (size_t i = 0; i < out.size(); ++i) {
    ASSERT_EQ(t.regs[static_cast<uint16_t>(0x2000 + i)], out[i]) << i;
  }
}

TEST(TofIo, FailedReadZeroesTheBufferAndKeepsTheErrno) {
  FakeTofBus bus;
  TofIo io;
  io.bus = &bus;
  std::vector<uint8_t> buf(4, 0xAA);
  EXPECT_EQ(io.read(0x30, 0, buf.data(), buf.size()), ENXIO);
  EXPECT_EQ(buf, std::vector<uint8_t>(4, 0));
  EXPECT_EQ(io.take_error(EIO), ENXIO);
  EXPECT_EQ(io.take_error(EIO), EIO);  // taken: a later ULD-only failure is not blamed on it
}

// A frame as vl53l5cx_get_ranging_data() sees it after SwapBuffer: a 16-byte header with the stamp
// at bytes 8-9, then blocks (header word type:4 | size:12 | idx:16, little-endian here), then a
// footer whose bytes -4..-3 repeat the stamp.
struct FrameBuilder {
  std::vector<uint8_t> b = std::vector<uint8_t>(16, 0);

  FrameBuilder() {
    b[8] = 0x12;
    b[9] = 0x34;
  }
  void block(uint16_t idx, uint32_t type, uint32_t size, const std::vector<uint8_t>& data) {
    const uint32_t bh = (type & 0xF) | ((size & 0xFFF) << 4) | (uint32_t{idx} << 16);
    for (int i = 0; i < 4; ++i) {
      b.push_back(static_cast<uint8_t>(bh >> (8 * i)));
    }
    b.insert(b.end(), data.begin(), data.end());
  }
  std::vector<uint8_t> done(uint16_t stamp = 0x1234) {
    std::vector<uint8_t> out = b;
    out.insert(out.end(), {static_cast<uint8_t>(stamp >> 8), static_cast<uint8_t>(stamp & 0xFF), 0, 0});
    return out;
  }
};

FrameBuilder good_frame() {
  FrameBuilder f;
  f.block(0x54B4, 1, 12, std::vector<uint8_t>(12, 0));  // metadata
  std::vector<uint8_t> dist;
  for (int z = 0; z < 64; ++z) {
    const auto quarter_mm = static_cast<int16_t>(z == 5 ? -8 : (100 + z) * 4);  // zone 5 negative
    dist.push_back(static_cast<uint8_t>(quarter_mm & 0xFF));
    dist.push_back(static_cast<uint8_t>((quarter_mm >> 8) & 0xFF));
  }
  f.block(0xDF44, 2, 64, dist);
  std::vector<uint8_t> st(64, 5);
  st[7] = 255;
  f.block(0xE084, 1, 64, st);
  return f;
}

TEST(Vl53l5cxFrame, DecodesDistanceAndStatus) {
  const auto buf = good_frame().done();
  DistanceFrame f;
  ASSERT_TRUE(decode_vl53l5cx_frame(buf.data(), static_cast<uint32_t>(buf.size()), 64, f));
  EXPECT_EQ(f.resolution, 64);
  EXPECT_EQ(f.distance_mm[0], 100);
  EXPECT_EQ(f.distance_mm[63], 163);
  EXPECT_EQ(f.distance_mm[5], 0);  // negative clamps to 0, as the ULD does
  EXPECT_EQ(f.target_status[0], 5);
  EXPECT_EQ(f.target_status[7], 255);
}

TEST(Vl53l5cxFrame, RejectsCorruptedFrames) {
  DistanceFrame f;
  auto torn = good_frame().done(0x9999);  // footer stamp from another measurement
  EXPECT_FALSE(decode_vl53l5cx_frame(torn.data(), static_cast<uint32_t>(torn.size()), 64, f));

  FrameBuilder overrun;
  overrun.block(0xDF44, 2, 4000, std::vector<uint8_t>(64, 0));  // claims 8000 bytes
  auto o = overrun.done();
  EXPECT_FALSE(decode_vl53l5cx_frame(o.data(), static_cast<uint32_t>(o.size()), 64, f));

  auto good = good_frame().done();
  EXPECT_FALSE(decode_vl53l5cx_frame(good.data(), static_cast<uint32_t>(good.size()), 16, f));  // 64 zones sent

  FrameBuilder no_status;
  no_status.block(0xDF44, 2, 64, std::vector<uint8_t>(128, 0));
  auto n = no_status.done();
  EXPECT_FALSE(decode_vl53l5cx_frame(n.data(), static_cast<uint32_t>(n.size()), 64, f));
}

TEST(Vl53l4cd, BringsUpAtTheBootAddressThenMoves) {
  FakeTofBus bus;
  FakeTof& t = bus.add(FakeTof::vl53l4cd());
  t.enabled = true;
  TofIo io;
  io.bus = &bus;
  io.wait = [](int64_t) {};
  Vl53l4cd dev(io);
  ASSERT_EQ(dev.start(0x30, 20), 0);
  EXPECT_EQ(t.address, 0x30);
  EXPECT_EQ(dev.address(), 0x30);
  EXPECT_EQ(t.starts, 1);
  EXPECT_EQ(t.regs[0x0030], 0x11);  // ST's default configuration landed

  bool ready = true;
  ProximityReading r;
  ASSERT_EQ(dev.read(ready, r), 0);
  EXPECT_FALSE(ready);  // nothing measured since bring-up cleared it

  t.set_range(9, 215);  // raw status 9 = ST range status 0 (valid)
  ASSERT_EQ(dev.read(ready, r), 0);
  ASSERT_TRUE(ready);
  EXPECT_EQ(r.range_status, 0);
  EXPECT_EQ(r.distance_mm, 215);
  EXPECT_FALSE(t.ready);  // the read re-armed it

  t.set_range(4, 1000);  // raw 4 = ST 2 (sigma)
  ASSERT_EQ(dev.read(ready, r), 0);
  EXPECT_EQ(r.range_status, 2);
}

TEST(Vl53l4cd, AnythingElseAt0x29IsRefused) {
  FakeTofBus bus;
  FakeTof& t = bus.add(FakeTof{});  // a VL53L5CX, say: wrong model ID
  t.enabled = true;
  TofIo io;
  io.bus = &bus;
  Vl53l4cd dev(io);
  EXPECT_EQ(dev.start(0x30, 20), ENODEV);
  FakeTofBus empty;
  TofIo io2;
  io2.bus = &empty;
  Vl53l4cd none(io2);
  EXPECT_EQ(none.start(0x30, 20), ENXIO);
}

class NoPlacement final : public CpuPlacement {
 public:
  bool place_current_thread(const std::string&, const std::vector<int>&, int) override { return true; }
};

class ProximityDaemonTest : public ::testing::Test {
 protected:
  void SetUp() override {
    prefix_ = "robosense-toftest-" + std::to_string(::getpid());
    cfg_.daemon.shm_prefix = prefix_;
    cfg_.daemon.bus.cpus.clear();
    cfg_.daemon.bus.fifo_priority = 0;
    cfg_.battery.enable = false;
    cfg_.encoder.enable = false;
    cfg_.imu.enable = false;
    cfg_.servo.enable = false;
    cfg_.camera.enable = false;
    cfg_.distance_array.enable = false;  // still held in reset
    cfg_.proximity.rate_hz = 100.0;
    cfg_.proximity.settle_sec = 0.02;
    cfg_.proximity.stall_sec = 30.0;  // the fakes range only on set_range(); the stall test lowers it
    cfg_.distance_array.settle_sec = 0.02;
  }

  void TearDown() override {
    daemon_.reset();
    ::shm_unlink(shm_name(prefix_, "proximity").c_str());
  }

  // left / right: whether that sensor is fitted.
  void start(bool left, bool right) {
    auto bus = std::make_unique<FakeTofBus>();
    bus_ = bus.get();
    left_ = left ? &bus_->add(FakeTof::vl53l4cd()) : nullptr;
    right_ = right ? &bus_->add(FakeTof::vl53l4cd()) : nullptr;
    // A VL53L5CX that would sit on 0x29 if its line were not held in reset.
    array_ = &bus_->add(FakeTof{});
    array_->enabled = true;
    OutputOpener opener = [this](const std::string&, int line, bool initial_high) -> std::unique_ptr<OutputLine> {
      FakeTof* tof = line == cfg_.proximity.left_xshut_line    ? left_
                     : line == cfg_.proximity.right_xshut_line ? right_
                     : line == cfg_.distance_array.xshut_line  ? array_
                                                               : nullptr;
      const bool reset_high = line == cfg_.distance_array.xshut_line;
      auto x = std::make_unique<FakeXshut>(*bus_, tof, initial_high, reset_high);
      lines_[line] = x.get();
      return x;
    };
    daemon_ = std::make_unique<Daemon>(cfg_, std::move(bus), placement_, open_gpio_edge, CameraFactory{}, opener);
    daemon_->start();
  }

  std::optional<shm::ProximitySample> latest() {
    try {
      ShmReader<shm::ProximitySample> r(prefix_);
      const auto p = shm::read_latest(r.region());
      return p ? std::optional(p->value) : std::nullopt;
    } catch (const std::exception&) {
      return std::nullopt;
    }
  }

  std::vector<bool> levels(int line) {
    std::lock_guard lk(bus_->mu);
    return lines_.count(line) != 0 ? lines_[line]->levels : std::vector<bool>{};
  }

  Config cfg_;
  NoPlacement placement_;
  FakeTofBus* bus_ = nullptr;
  FakeTof* left_ = nullptr;
  FakeTof* right_ = nullptr;
  FakeTof* array_ = nullptr;
  std::map<int, FakeXshut*> lines_;
  std::string prefix_;
  std::unique_ptr<Daemon> daemon_;
};

TEST_F(ProximityDaemonTest, BringsUpBothSidesAndPublishes) {
  start(true, true);
  ASSERT_TRUE(wait_for([&] {
    std::lock_guard lk(bus_->mu);
    return left_->starts == 1 && right_->starts == 1;
  }));
  {
    std::lock_guard lk(bus_->mu);
    EXPECT_EQ(left_->address, cfg_.proximity.left_address);
    EXPECT_EQ(right_->address, cfg_.proximity.right_address);
    EXPECT_FALSE(array_->enabled);  // the 8x8 was held in reset the whole time
    left_->set_range(9, 180);
    right_->set_range(9, 250);
  }
  ASSERT_TRUE(wait_for([&] {
    auto s = latest();
    return s && s->sensors[shm::kProximityLeft].t_ns != 0 && s->sensors[shm::kProximityRight].t_ns != 0;
  }));
  const auto s = *latest();
  EXPECT_EQ(s.present, 3U);
  EXPECT_DOUBLE_EQ(s.sensors[shm::kProximityLeft].distance_cm, 18.0);
  EXPECT_EQ(s.sensors[shm::kProximityLeft].valid, 1U);
  EXPECT_DOUBLE_EQ(s.sensors[shm::kProximityRight].distance_cm, 25.0);
  EXPECT_EQ(levels(cfg_.distance_array.xshut_line), std::vector<bool>{true});  // claimed in reset, never moved
  // Left was released before right, so the two were never on 0x29 together.
  EXPECT_EQ(levels(cfg_.proximity.left_xshut_line), (std::vector<bool>{false, true}));
  EXPECT_EQ(levels(cfg_.proximity.right_xshut_line), (std::vector<bool>{false, true}));
}

TEST_F(ProximityDaemonTest, OneMissingSensorLeavesTheOther) {
  start(false, true);
  ASSERT_TRUE(wait_for([&] {
    std::lock_guard lk(bus_->mu);
    return right_->starts == 1;
  }));
  {
    std::lock_guard lk(bus_->mu);
    right_->set_range(9, 300);
  }
  ASSERT_TRUE(wait_for([&] {
    auto s = latest();
    return s && s->sensors[shm::kProximityRight].t_ns != 0;
  }));
  const auto s = *latest();
  EXPECT_EQ(s.present, 2U);
  EXPECT_EQ(s.sensors[shm::kProximityLeft].t_ns, 0);
  // Three attempts on the missing side, each ending back in shutdown.
  EXPECT_EQ(levels(cfg_.proximity.left_xshut_line),
            (std::vector<bool>{false, true, false, true, false, true, false}));
}

TEST_F(ProximityDaemonTest, SustainedErrorsResetTheSensor) {
  start(true, true);
  ASSERT_TRUE(wait_for([&] {
    std::lock_guard lk(bus_->mu);
    return left_->starts == 1 && right_->starts == 1;
  }));
  {
    std::lock_guard lk(bus_->mu);
    left_->fail_reads = 3;
  }
  ASSERT_TRUE(wait_for([&] {
    std::lock_guard lk(bus_->mu);
    return left_->starts == 2;  // reset through XSHUT and brought up again
  }));
  EXPECT_EQ(levels(cfg_.proximity.left_xshut_line), (std::vector<bool>{false, true, false, true}));
  {
    std::lock_guard lk(bus_->mu);
    EXPECT_EQ(left_->address, cfg_.proximity.left_address);
    left_->set_range(9, 120);
  }
  ASSERT_TRUE(wait_for([&] {
    auto s = latest();
    return s && s->sensors[shm::kProximityLeft].distance_cm == 12.0;
  }));
  EXPECT_GE(latest()->error_count, 3U);
}

TEST_F(ProximityDaemonTest, ASensorThatStopsRangingIsReset) {
  // 2026-11-19: a static discharge at the dock left both floor sensors answering on the bus but
  // never ready again; nothing reset them until the daemon restarted.
  cfg_.proximity.stall_sec = 0.2;
  start(true, true);
  ASSERT_TRUE(wait_for([&] {
    std::lock_guard lk(bus_->mu);
    return left_->starts == 1 && right_->starts == 1;
  }));
  {
    std::lock_guard lk(bus_->mu);
    left_->set_range(9, 80);
    right_->set_range(9, 90);
  }
  ASSERT_TRUE(wait_for([&] {
    auto s = latest();
    return s && s->sensors[shm::kProximityLeft].distance_cm == 8.0;
  }));
  // No new measurement from here on, and no bus error: reset through XSHUT and brought up again.
  ASSERT_TRUE(wait_for([&] {
    std::lock_guard lk(bus_->mu);
    return left_->starts >= 2;
  }));
  EXPECT_GE(levels(cfg_.proximity.left_xshut_line).size(), 4U);
  {
    std::lock_guard lk(bus_->mu);
    left_->set_range(9, 70);
  }
  ASSERT_TRUE(wait_for([&] {
    auto s = latest();
    return s && s->sensors[shm::kProximityLeft].distance_cm == 7.0 && s->sensors[shm::kProximityLeft].valid == 1;
  }));
}

TEST_F(ProximityDaemonTest, AFailedResetKeepsPublishingFreshInvalidReadings) {
  start(true, true);
  ASSERT_TRUE(wait_for([&] {
    std::lock_guard lk(bus_->mu);
    return left_->starts == 1 && right_->starts == 1;
  }));
  {
    std::lock_guard lk(bus_->mu);
    left_->set_range(9, 50);  // the nearer one: it would be the top-level reading
    right_->set_range(9, 300);
  }
  ASSERT_TRUE(wait_for([&] {
    auto s = latest();
    return s && s->sensors[shm::kProximityLeft].distance_cm == 5.0;
  }));
  {
    std::lock_guard lk(bus_->mu);
    left_->fail_reads = 1'000'000;  // dead, through its reset too
  }
  // Its reset fails; it stays in the sample as a fresh, invalid reading, never the old 5 cm.
  ASSERT_TRUE(wait_for([&] {
    auto s = latest();
    return s && s->sensors[shm::kProximityLeft].valid == 0 && (s->present & 1U) == 0;
  }));
  const int64_t t1 = latest()->sensors[shm::kProximityLeft].t_ns;
  ASSERT_TRUE(wait_for([&] { return latest()->sensors[shm::kProximityLeft].t_ns > t1; }));
  EXPECT_EQ(latest()->sensors[shm::kProximityLeft].status, -1);
  {
    std::lock_guard lk(bus_->mu);
    EXPECT_EQ(left_->starts, 1);
    left_->fail_reads = 0;
  }
  // Retried after the cooldown; back up and valid.
  ASSERT_TRUE(wait_for([&] {
    std::lock_guard lk(bus_->mu);
    return left_->starts == 2;
  }));
  {
    std::lock_guard lk(bus_->mu);
    left_->set_range(9, 60);
  }
  ASSERT_TRUE(wait_for([&] {
    auto s = latest();
    return s && s->sensors[shm::kProximityLeft].valid == 1 && (s->present & 1U) != 0;
  }));
}

TEST_F(ProximityDaemonTest, AResetDoesNotStallTheOtherSide) {
  cfg_.proximity.settle_sec = 0.3;  // each reset waits 2 x 0.3 s with the sensor off the bus
  start(true, true);
  ASSERT_TRUE(wait_for([&] {
    std::lock_guard lk(bus_->mu);
    return left_->starts == 1 && right_->starts == 1;
  }));
  {
    std::lock_guard lk(bus_->mu);
    right_->set_range(9, 250);
    left_->fail_reads = 1'000'000;  // keeps failing: reset after reset
  }
  // A reset is under way (levels() takes the bus lock itself).
  ASSERT_TRUE(wait_for([&] { return levels(cfg_.proximity.left_xshut_line).size() >= 3; }));
  // Through the resets the right side keeps publishing at its rate (100 Hz here); before the reset
  // moved to its own task it went silent for the whole 0.6 s.
  int64_t last = latest()->sensors[shm::kProximityRight].t_ns;
  int64_t worst = 0;
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
  while (std::chrono::steady_clock::now() < end) {
    const int64_t t = latest()->sensors[shm::kProximityRight].t_ns;
    if (t != last) {
      worst = std::max(worst, t - last);
      last = t;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  EXPECT_LT(worst, 100'000'000);
  // The failing side is published as a fresh failed read throughout, never its last good one.
  EXPECT_EQ(latest()->sensors[shm::kProximityLeft].status, -1);
  EXPECT_EQ(latest()->sensors[shm::kProximityLeft].valid, 0U);
}

TEST(DistanceArrayRetry, HeldOffTheBusAfterThreeFailedResets) {
  EXPECT_EQ(distance_array_retry_ns(0), kTofRecoveryCooldownNs);
  EXPECT_EQ(distance_array_retry_ns(1), kTofRecoveryCooldownNs);
  EXPECT_EQ(distance_array_retry_ns(2), kTofRecoveryCooldownNs);
  EXPECT_EQ(distance_array_retry_ns(3), kDistanceArrayHeldRetryNs);
  EXPECT_EQ(distance_array_retry_ns(10), kDistanceArrayHeldRetryNs);
  EXPECT_EQ(kDistanceArrayHeldRetryNs, 60'000'000'000);
}

}  // namespace
}  // namespace robosense
