// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Camera capture behind an interface, so a V4L2 or Argus backend can sit next to libcamera later.
//
// A backend calls on_frame from its own completion thread with the frame's luma plane and
// metadata; the plane is only valid during the call. CameraCapture copies each frame into the
// shared-memory frame ring and keeps timing statistics. A watchdog thread restarts the backend when
// no frame arrives for camera.stall_sec (libcamera can stop completing requests with no error).
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "core/config.hpp"
#include "core/cpu_placement.hpp"
#include "core/stats.hpp"
#include "core/unique_fd.hpp"
#include "robosense/frame_ring.hpp"

namespace robosense {

struct CameraFrame {
  shm::FrameMeta meta;
  const uint8_t* y;  // height rows of `stride` bytes
  size_t stride;
};

class CameraBackend {
 public:
  using OnFrame = std::function<void(const CameraFrame&)>;
  virtual ~CameraBackend() = default;
  // Throws std::runtime_error saying what failed (no camera, busy, configuration refused).
  virtual void start(const CameraConfig& cfg, OnFrame on_frame) = 0;
  virtual void stop() = 0;
  [[nodiscard]] virtual std::string describe() const = 0;
};

// The libcamera backend, or nullptr when this build has no libcamera.
std::unique_ptr<CameraBackend> make_default_camera();

// "/dev/shm/<prefix>.frames", created or adopted at the configured size.
class FrameRingWriter {
 public:
  FrameRingWriter(const std::string& prefix, uint32_t width, uint32_t height, uint32_t slots);
  shm::FrameRing& ring() { return ring_; }

 private:
  std::string name_;
  Mapping mapping_;
  shm::FrameRing ring_{nullptr};
};

// Read-only mapping of a frame ring of whatever size its header says.
class FrameRingReader {
 public:
  explicit FrameRingReader(const std::string& prefix);
  [[nodiscard]] const shm::FrameRing& ring() const { return ring_; }

 private:
  Mapping mapping_;
  shm::FrameRing ring_{nullptr};
};

class CameraCapture {
 public:
  CameraCapture(const Config& cfg, std::unique_ptr<CameraBackend> backend, CpuPlacement& cpu);
  ~CameraCapture();
  CameraCapture(const CameraCapture&) = delete;
  CameraCapture& operator=(const CameraCapture&) = delete;

  void start();  // throws if the backend cannot start; then starts the stall watchdog
  void stop();
  void heartbeat(int64_t now_ns);
  // How long the watchdog's current restart has been running at now_ns; 0 when none is.
  [[nodiscard]] double restart_running_sec(int64_t now_ns) const;

  struct Stats {
    std::string backend;
    double configured_fps = 0.0;
    double achieved_fps = 0.0;
    uint64_t frames = 0;
    uint64_t dropped = 0;  // gaps in the sensor's frame sequence
    double interval_p50_us = 0.0, interval_p99_us = 0.0, interval_max_us = 0.0;
    double latency_p50_us = 0.0, latency_p99_us = 0.0, latency_max_us = 0.0;  // exposure start -> in ring
    double copy_p50_us = 0.0, copy_p99_us = 0.0;
    double window_sec = 0.0;
    uint64_t stalls = 0;            // watchdog restarts since start; never reset
    uint64_t restart_failures = 0;  // restarts that threw; never reset
  };
  Stats stats(bool reset);

 private:
  void on_frame(const CameraFrame& f);
  void watchdog_loop();
  void restart_backend(double silent_sec);

  const CameraConfig cfg_;
  std::unique_ptr<CameraBackend> backend_;
  CpuPlacement& cpu_;
  FrameRingWriter writer_;
  std::atomic<bool> placed_{false};  // the backend's completion thread has been placed

  std::atomic<int64_t> last_frame_ns_{0};  // monotonic; also set at each (re)start
  std::atomic<uint64_t> stalls_{0};
  std::atomic<uint64_t> restart_failures_{0};
  std::atomic<int64_t> restart_started_ns_{0};  // monotonic; 0 = no restart running
  std::mutex wd_mu_;
  std::condition_variable wd_cv_;
  bool wd_stop_ = false;  // guarded by wd_mu_
  std::thread watchdog_;

  std::mutex mu_;  // stats: written on the completion thread, read on the bus thread
  int64_t window_start_ns_ = 0;
  uint64_t frames_ = 0;
  uint64_t dropped_ = 0;
  uint64_t last_seq_ = 0;
  int64_t last_t_ns_ = 0;
  History interval_;
  History latency_;
  History copy_;
};

}  // namespace robosense
