// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "camera/camera.hpp"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>

#include "core/clock.hpp"
#include "core/log.hpp"
#include "core/shm_region.hpp"

namespace robosense {

#if !defined(ROBOSENSE_HAVE_LIBCAMERA)
std::unique_ptr<CameraBackend> make_default_camera() { return nullptr; }
#endif

FrameRingWriter::FrameRingWriter(const std::string& prefix, uint32_t width, uint32_t height, uint32_t slots)
    : name_(shm_name(prefix, "frames")) {
  const uint64_t bytes = shm::frame_region_bytes(width, height, slots);
  UniqueFd fd(::shm_open(name_.c_str(), O_RDWR | O_CREAT, 0644));
  if (!fd) {
    throw std::runtime_error("shm_open " + name_ + ": " + std::strerror(errno));
  }
  struct stat st{};
  ::fstat(fd.get(), &st);
  const bool same_size = static_cast<uint64_t>(st.st_size) == bytes;
  if (!same_size) {
    // A different frame size or layout: start over so stale readers see a stale heartbeat.
    fd.reset();
    ::shm_unlink(name_.c_str());
    fd = UniqueFd(::shm_open(name_.c_str(), O_RDWR | O_CREAT | O_EXCL, 0644));
    if (!fd || ::ftruncate(fd.get(), static_cast<off_t>(bytes)) != 0) {
      throw std::runtime_error("create " + name_ + ": " + std::strerror(errno));
    }
  }
  void* p = ::mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd.get(), 0);
  if (p == MAP_FAILED) {
    throw std::runtime_error("mmap " + name_ + ": " + std::strerror(errno));
  }
  mapping_ = Mapping(p, bytes);
  ring_ = shm::FrameRing(p);
  if (!same_size || !ring_.matches(width, height, slots)) {
    ring_.init(width, height, slots);
  }
}

FrameRingReader::FrameRingReader(const std::string& prefix) {
  const std::string name = shm_name(prefix, "frames");
  UniqueFd fd(::shm_open(name.c_str(), O_RDONLY, 0));
  if (!fd) {
    throw std::runtime_error("shm_open " + name + ": " + std::strerror(errno));
  }
  struct stat st{};
  ::fstat(fd.get(), &st);
  const auto bytes = static_cast<uint64_t>(st.st_size);
  if (bytes < sizeof(shm::Header) + sizeof(shm::FrameInfo)) {
    throw std::runtime_error(name + ": too small");
  }
  void* p = ::mmap(nullptr, bytes, PROT_READ, MAP_SHARED, fd.get(), 0);
  if (p == MAP_FAILED) {
    throw std::runtime_error("mmap " + name + ": " + std::strerror(errno));
  }
  mapping_ = Mapping(p, bytes);
  ring_ = shm::FrameRing(p);
  if (!ring_.valid(bytes)) {
    throw std::runtime_error(name + ": header does not match this build's schema");
  }
}

CameraCapture::CameraCapture(const Config& cfg, std::unique_ptr<CameraBackend> backend, CpuPlacement& cpu)
    : cfg_(cfg.camera),
      backend_(std::move(backend)),
      cpu_(cpu),
      writer_(cfg.daemon.shm_prefix, cfg.camera.width, cfg.camera.height, static_cast<uint32_t>(cfg.camera.ring_slots)) {
  if (!backend_) {
    throw std::runtime_error("this build has no camera backend");
  }
}

CameraCapture::~CameraCapture() { stop(); }

void CameraCapture::start() {
  window_start_ns_ = monotonic_ns();
  writer_.ring().header().writer_pid.store(::getpid());
  writer_.ring().header().rate_mhz.store(
      static_cast<uint64_t>(1e9 / static_cast<double>(cfg_.frame_duration_us)));  // fps * 1000
  last_frame_ns_.store(monotonic_ns());
  backend_->start(cfg_, [this](const CameraFrame& f) { on_frame(f); });
  {
    std::lock_guard lk(wd_mu_);
    wd_stop_ = false;
  }
  watchdog_ = std::thread([this] { watchdog_loop(); });
}

void CameraCapture::stop() {
  {
    std::lock_guard lk(wd_mu_);
    wd_stop_ = true;
  }
  wd_cv_.notify_all();
  if (watchdog_.joinable()) {
    watchdog_.join();
  }
  if (backend_) {
    backend_->stop();
  }
}

void CameraCapture::watchdog_loop() {
  const auto stall_ns = static_cast<int64_t>(cfg_.stall_sec * 1e9);
  const auto tick = std::chrono::nanoseconds(std::max<int64_t>(stall_ns / 4, 50'000'000));
  std::unique_lock lk(wd_mu_);
  while (!wd_cv_.wait_for(lk, tick, [this] { return wd_stop_; })) {
    const int64_t silent_ns = monotonic_ns() - last_frame_ns_.load();
    if (silent_ns < stall_ns) {
      continue;
    }
    lk.unlock();  // stop() may wait on the lock while the backend restarts
    restart_backend(static_cast<double>(silent_ns) / 1e9);
    lk.lock();
  }
}

void CameraCapture::restart_backend(double silent_sec) {
  const uint64_t n = ++stalls_;
  restart_started_ns_.store(monotonic_ns());
  RS_WARN("camera stalled: no frame for %.1f s; restarting %s (stalls=%llu)", silent_sec, backend_->describe().c_str(),
          static_cast<unsigned long long>(n));
  backend_->stop();
  {
    std::lock_guard lk(mu_);
    last_t_ns_ = 0;  // the gap is not a frame interval, and the sensor sequence restarts
    last_seq_ = 0;
  }
  placed_ = false;  // a new libcamera manager completes requests on a new thread
  // Counted from now, so a failed restart is retried after another stall_sec.
  last_frame_ns_.store(monotonic_ns());
  try {
    backend_->start(cfg_, [this](const CameraFrame& f) { on_frame(f); });
    RS_INFO("camera restarted after stall (stalls=%llu)", static_cast<unsigned long long>(n));
  } catch (const std::exception& err) {
    const uint64_t failures = ++restart_failures_;
    RS_ERROR("camera restart failed: %s (failures=%llu); retrying in %.1f s", err.what(),
             static_cast<unsigned long long>(failures), cfg_.stall_sec);
    backend_->stop();
  }
  restart_started_ns_.store(0);
}

double CameraCapture::restart_running_sec(int64_t now_ns) const {
  const int64_t started = restart_started_ns_.load();
  return started == 0 ? 0.0 : static_cast<double>(now_ns - started) / 1e9;
}

void CameraCapture::heartbeat(int64_t now_ns) {
  writer_.ring().header().heartbeat_ns.store(now_ns, std::memory_order_relaxed);
}

void CameraCapture::on_frame(const CameraFrame& f) {
  last_frame_ns_.store(monotonic_ns(), std::memory_order_relaxed);
  if (!placed_.exchange(true)) {
    cpu_.place_current_thread("rs-camera", cfg_.cpus, cfg_.fifo_priority);
  }
  const int64_t t0 = monotonic_ns();
  writer_.ring().publish(f.meta, f.y, f.stride);
  const int64_t done = monotonic_ns();

  std::lock_guard lk(mu_);
  if (last_t_ns_ != 0) {
    if (f.meta.sensor_sequence > last_seq_ + 1) {
      dropped_ += f.meta.sensor_sequence - last_seq_ - 1;
    }
    interval_.add(f.meta.t_ns - last_t_ns_);
  }
  last_seq_ = f.meta.sensor_sequence;
  last_t_ns_ = f.meta.t_ns;
  ++frames_;
  latency_.add(done - f.meta.t_ns);
  copy_.add(done - t0);
}

CameraCapture::Stats CameraCapture::stats(bool reset) {
  std::lock_guard lk(mu_);
  const int64_t now = monotonic_ns();
  Stats s;
  s.backend = backend_->describe();
  s.configured_fps = 1e6 / static_cast<double>(cfg_.frame_duration_us);
  s.window_sec = static_cast<double>(now - window_start_ns_) / 1e9;
  s.frames = frames_;
  s.achieved_fps = s.window_sec > 0.0 ? static_cast<double>(frames_) / s.window_sec : 0.0;
  s.dropped = dropped_;
  s.interval_p50_us = interval_.p_us(0.50);
  s.interval_p99_us = interval_.p_us(0.99);
  s.interval_max_us = interval_.max_us();
  s.latency_p50_us = latency_.p_us(0.50);
  s.latency_p99_us = latency_.p_us(0.99);
  s.latency_max_us = latency_.max_us();
  s.copy_p50_us = copy_.p_us(0.50);
  s.copy_p99_us = copy_.p_us(0.99);
  s.stalls = stalls_.load();
  s.restart_failures = restart_failures_.load();
  if (reset) {
    window_start_ns_ = now;
    frames_ = 0;
    dropped_ = 0;
    interval_.clear();
    latency_.clear();
    copy_.clear();
  }
  return s;
}

}  // namespace robosense
