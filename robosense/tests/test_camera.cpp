// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Frame ring and CameraCapture with a fake backend: whole frames or nothing, stride handling,
// sequence gaps counted as dropped, the stall watchdog restarting a silent backend, and the daemon
// running without a camera.
#include <gtest/gtest.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "camera/camera.hpp"
#include "core/clock.hpp"
#include "core/shm_region.hpp"

namespace robosense {
namespace {

constexpr uint32_t kW = 64;
constexpr uint32_t kH = 40;
constexpr size_t kStride = 80;  // padded rows, as libcamera may hand them over

// Every pixel of frame n is (n * 7 + row) & 0xFF, so a torn copy shows up as mixed values.
std::vector<uint8_t> pattern(uint64_t n) {
  std::vector<uint8_t> px(kStride * kH, 0xEE);  // padding bytes must not reach the ring
  for (uint32_t r = 0; r < kH; ++r) {
    for (uint32_t c = 0; c < kW; ++c) {
      px[r * kStride + c] = static_cast<uint8_t>((n * 7 + r) & 0xFF);
    }
  }
  return px;
}

bool is_pattern(const std::vector<uint8_t>& got, uint64_t n) {
  for (uint32_t r = 0; r < kH; ++r) {
    for (uint32_t c = 0; c < kW; ++c) {
      if (got[r * kW + c] != static_cast<uint8_t>((n * 7 + r) & 0xFF)) {
        return false;
      }
    }
  }
  return true;
}

class FakeCamera final : public CameraBackend {
 public:
  explicit FakeCamera(int frames, uint64_t skip_at = 0) : frames_(frames), skip_at_(skip_at) {}
  ~FakeCamera() override { stop(); }
  void start(const CameraConfig&, OnFrame on_frame) override {
    stop_ = false;
    done_ = false;
    ++starts_;
    thread_ = std::thread([this, on_frame] {
      uint64_t seq = 0;
      for (int i = 0; i < frames_ && !stop_; ++i) {
        seq += (skip_at_ != 0 && seq == skip_at_) ? 3 : 1;  // the sensor dropped two frames here
        const auto px = pattern(seq);
        CameraFrame f{};
        f.meta.t_ns = 1'000'000'000 + static_cast<int64_t>(seq) * 8'000'000;
        f.meta.done_ns = monotonic_ns();
        f.meta.exposure_us = 7000;
        f.meta.analogue_gain = 1.5;
        f.meta.sensor_sequence = seq;
        f.meta.width = kW;
        f.meta.height = kH;
        f.y = px.data();
        f.stride = kStride;
        on_frame(f);
      }
      done_ = true;
    });
  }
  void stop() override {
    stop_ = true;
    if (thread_.joinable()) {
      thread_.join();
    }
  }
  [[nodiscard]] std::string describe() const override { return "fake"; }
  std::atomic<bool> done_{false};
  std::atomic<int> starts_{0};

 private:
  int frames_;
  uint64_t skip_at_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

class NoPlacement final : public CpuPlacement {
 public:
  bool place_current_thread(const std::string&, const std::vector<int>&, int) override { return true; }
};

Config camera_config(const std::string& prefix) {
  Config cfg;
  cfg.daemon.shm_prefix = prefix;
  cfg.camera.width = kW;
  cfg.camera.height = kH;
  cfg.camera.ring_slots = 4;
  return cfg;
}

TEST(FrameRing, CopiesWholeFramesAndDetectsOverwrite) {
  const std::string prefix = "robosense-camtest-" + std::to_string(::getpid());
  NoPlacement placement;
  auto backend = std::make_unique<FakeCamera>(10, 5);
  FakeCamera* fake = backend.get();
  CameraCapture cap(camera_config(prefix), std::move(backend), placement);
  cap.start();
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (!fake->done_ && std::chrono::steady_clock::now() < end) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(fake->done_);

  FrameRingReader reader(prefix);
  const shm::FrameRing& ring = reader.ring();
  EXPECT_EQ(ring.header().published.load(), 10U);
  EXPECT_EQ(ring.info().width, kW);
  EXPECT_EQ(ring.info().height, kH);
  std::vector<uint8_t> px(size_t{kW} * kH);
  shm::FrameMeta meta{};
  ASSERT_TRUE(ring.read(10, meta, px.data()));
  EXPECT_EQ(meta.sensor_sequence, 12U);  // 2 skipped after sequence 5
  EXPECT_EQ(meta.exposure_us, 7000);
  EXPECT_TRUE(is_pattern(px, 12));
  ASSERT_TRUE(ring.read(7, meta, px.data()));  // still in the 4-slot ring
  EXPECT_TRUE(is_pattern(px, meta.sensor_sequence));
  EXPECT_FALSE(ring.read(6, meta, px.data()));  // overwritten by frame 10
  EXPECT_FALSE(ring.read(11, meta, px.data()));
  EXPECT_FALSE(ring.read(0, meta, px.data()));

  const auto s = cap.stats(false);
  EXPECT_EQ(s.frames, 10U);
  EXPECT_EQ(s.dropped, 2U);
  EXPECT_NEAR(s.interval_p50_us, 8000.0, 1.0);
  cap.stop();
  ::shm_unlink(shm_name(prefix, "frames").c_str());
}

TEST(FrameRing, ConcurrentReaderNeverSeesATornFrame) {
  const std::string prefix = "robosense-camtorn-" + std::to_string(::getpid());
  NoPlacement placement;
  auto backend = std::make_unique<FakeCamera>(3000);
  FakeCamera* fake = backend.get();
  CameraCapture cap(camera_config(prefix), std::move(backend), placement);
  cap.start();
  FrameRingReader reader(prefix);
  std::vector<uint8_t> px(size_t{kW} * kH);
  shm::FrameMeta meta{};
  int whole = 0;
  while (!fake->done_) {
    const uint64_t n = reader.ring().header().published.load();
    if (n > 0 && reader.ring().read(n, meta, px.data())) {
      ASSERT_TRUE(is_pattern(px, meta.sensor_sequence)) << "frame " << n;
      ++whole;
    }
  }
  cap.stop();
  EXPECT_GT(whole, 0);
  ::shm_unlink(shm_name(prefix, "frames").c_str());
}

TEST(CameraCapture, WatchdogRestartsAStalledBackend) {
  const std::string prefix = "robosense-camstall-" + std::to_string(::getpid());
  NoPlacement placement;
  auto backend = std::make_unique<FakeCamera>(5);  // five frames per start, then silence
  FakeCamera* fake = backend.get();
  Config cfg = camera_config(prefix);
  cfg.camera.stall_sec = 0.2;
  CameraCapture cap(cfg, std::move(backend), placement);
  cap.start();
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (fake->starts_ < 3 && std::chrono::steady_clock::now() < end) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  cap.stop();
  EXPECT_GE(fake->starts_.load(), 3);
  const CameraCapture::Stats s = cap.stats(false);
  EXPECT_GE(s.stalls, 2U);
  EXPECT_EQ(s.restart_failures, 0U);
  EXPECT_GE(s.frames, 10U);
  ::shm_unlink(shm_name(prefix, "frames").c_str());
}

// A backend that sends no frames and whose stop() blocks until released: a restart stuck in the driver.
class StuckStopCamera final : public CameraBackend {
 public:
  void start(const CameraConfig&, OnFrame) override {}
  void stop() override {
    stopping_ = true;
    while (!release_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  [[nodiscard]] std::string describe() const override { return "stuck"; }
  std::atomic<bool> stopping_{false};
  std::atomic<bool> release_{false};
};

TEST(CameraCapture, ReportsHowLongARestartHasBeenRunning) {
  const std::string prefix = "robosense-camstuck-" + std::to_string(::getpid());
  NoPlacement placement;
  auto backend = std::make_unique<StuckStopCamera>();
  StuckStopCamera* fake = backend.get();
  Config cfg = camera_config(prefix);
  cfg.camera.stall_sec = 0.2;
  CameraCapture cap(cfg, std::move(backend), placement);
  EXPECT_EQ(cap.restart_running_sec(monotonic_ns()), 0.0);
  cap.start();
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!fake->stopping_ && std::chrono::steady_clock::now() < end) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(fake->stopping_.load());
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_GE(cap.restart_running_sec(monotonic_ns()), 0.04);
  fake->release_ = true;
  const auto done = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (cap.restart_running_sec(monotonic_ns()) > 0.0 && std::chrono::steady_clock::now() < done) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_EQ(cap.restart_running_sec(monotonic_ns()), 0.0);
  cap.stop();
  ::shm_unlink(shm_name(prefix, "frames").c_str());
}

TEST(FrameRing, NewSizeRecreatesTheRegion) {
  const std::string prefix = "robosense-camsize-" + std::to_string(::getpid());
  {
    FrameRingWriter w(prefix, 64, 40, 4);
    EXPECT_EQ(w.ring().info().width, 64U);
  }
  {
    FrameRingWriter w(prefix, 128, 40, 4);
    FrameRingReader r(prefix);
    EXPECT_EQ(r.ring().info().width, 128U);
    EXPECT_EQ(r.ring().header().published.load(), 0U);
  }
  ::shm_unlink(shm_name(prefix, "frames").c_str());
}

}  // namespace
}  // namespace robosense
