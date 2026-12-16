// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// libcamera backend: the vision child's picamera2 configuration (VideoRecording, YUV420,
// FrameDurationLimits min = max) without Python. Buffers are mapped once at start; each completed
// request hands its Y plane to on_frame and is requeued at once.
#include <libcamera/libcamera.h>
#include <sys/mman.h>
#include <time.h>

#include <atomic>
#include <map>
#include <stdexcept>
#include <vector>

#include "camera/camera.hpp"
#include "core/clock.hpp"
#include "core/log.hpp"
#include "core/unique_fd.hpp"

namespace robosense {
namespace {

namespace lc = libcamera;

int64_t boottime_minus_monotonic_ns() {
  timespec b{};
  timespec m{};
  clock_gettime(CLOCK_BOOTTIME, &b);
  clock_gettime(CLOCK_MONOTONIC, &m);
  return (static_cast<int64_t>(b.tv_sec) - m.tv_sec) * 1'000'000'000 + (b.tv_nsec - m.tv_nsec);
}

class LibcameraBackend final : public CameraBackend {
 public:
  ~LibcameraBackend() override { stop(); }

  void start(const CameraConfig& cfg, OnFrame on_frame) override {
    on_frame_ = std::move(on_frame);
    boot_minus_mono_ns_ = boottime_minus_monotonic_ns();
    cm_ = std::make_unique<lc::CameraManager>();
    if (cm_->start() != 0) {
      throw std::runtime_error("libcamera camera manager did not start");
    }
    for (const auto& c : cm_->cameras()) {
      const std::string model = c->properties().get(lc::properties::Model).value_or("");
      if (cfg.model.empty() || model == cfg.model) {
        camera_ = c;
        model_ = model;
        break;
      }
    }
    if (!camera_) {
      throw std::runtime_error(cfg.model.empty() ? "no camera" : "no camera with model " + cfg.model);
    }
    if (camera_->acquire() != 0) {
      camera_.reset();
      throw std::runtime_error("camera " + model_ + " is busy (another process owns it)");
    }
    acquired_ = true;

    config_ = camera_->generateConfiguration({lc::StreamRole::VideoRecording});
    lc::StreamConfiguration& sc = config_->at(0);
    sc.pixelFormat = lc::formats::YUV420;
    sc.size = {cfg.width, cfg.height};
    sc.bufferCount = static_cast<unsigned>(cfg.buffer_count);
    if (config_->validate() == lc::CameraConfiguration::Invalid) {
      throw std::runtime_error("camera configuration invalid");
    }
    if (sc.size.width != cfg.width || sc.size.height != cfg.height) {
      throw std::runtime_error("camera cannot produce " + std::to_string(cfg.width) + "x" +
                               std::to_string(cfg.height) + " (offers " + sc.size.toString() + ")");
    }
    if (camera_->configure(config_.get()) != 0) {
      throw std::runtime_error("camera configure failed");
    }
    stream_ = sc.stream();
    stride_ = sc.stride;

    alloc_ = std::make_unique<lc::FrameBufferAllocator>(camera_);
    if (alloc_->allocate(stream_) < 0) {
      throw std::runtime_error("camera buffer allocation failed");
    }
    for (const auto& buf : alloc_->buffers(stream_)) {
      const lc::FrameBuffer::Plane& p = buf->planes()[0];
      const size_t len = p.offset + p.length;
      void* m = ::mmap(nullptr, len, PROT_READ, MAP_SHARED, p.fd.get(), 0);
      if (m == MAP_FAILED) {
        throw std::runtime_error("mmap camera buffer failed");
      }
      maps_.emplace_back(m, len);
      planes_[buf.get()] = static_cast<const uint8_t*>(m) + p.offset;
      auto req = camera_->createRequest();
      if (!req || req->addBuffer(stream_, buf.get()) != 0) {
        throw std::runtime_error("camera request setup failed");
      }
      requests_.push_back(std::move(req));
    }
    camera_->requestCompleted.connect(this, &LibcameraBackend::on_request);

    lc::ControlList ctrls(lc::controls::controls);
    const int64_t fd = cfg.frame_duration_us;
    ctrls.set(lc::controls::FrameDurationLimits, lc::Span<const int64_t, 2>({fd, fd}));
    if (cfg.exposure_value != 0.0) {
      ctrls.set(lc::controls::ExposureValue, static_cast<float>(cfg.exposure_value));
    }
    if (camera_->start(&ctrls) != 0) {
      throw std::runtime_error("camera start failed");
    }
    running_ = true;
    for (auto& r : requests_) {
      camera_->queueRequest(r.get());
    }
    RS_INFO("camera: %s %ux%u YUV420 stride %u, %d buffers, frame %lld us", model_.c_str(), cfg.width, cfg.height,
            stride_, cfg.buffer_count, static_cast<long long>(fd));
  }

  void stop() override {
    if (running_.exchange(false)) {
      camera_->stop();
    }
    if (camera_) {
      camera_->requestCompleted.disconnect(this);
    }
    requests_.clear();
    alloc_.reset();
    maps_.clear();
    planes_.clear();
    if (acquired_) {
      camera_->release();
      acquired_ = false;
    }
    camera_.reset();
    if (cm_) {
      cm_->stop();
      cm_.reset();
    }
  }

  [[nodiscard]] std::string describe() const override { return "libcamera " + model_; }

 private:
  void on_request(lc::Request* req) {
    if (req->status() == lc::Request::RequestCancelled || !running_) {
      return;
    }
    const int64_t done = monotonic_ns();
    const auto& md = req->metadata();
    lc::FrameBuffer* fb = req->buffers().begin()->second;
    CameraFrame f{};
    const auto ts = md.get(lc::controls::SensorTimestamp);
    // SensorTimestamp is CLOCK_BOOTTIME; everything else here is CLOCK_MONOTONIC.
    f.meta.t_ns = ts ? *ts - boot_minus_mono_ns_ : done;
    f.meta.done_ns = done;
    f.meta.exposure_us = md.get(lc::controls::ExposureTime).value_or(-1);
    f.meta.analogue_gain = md.get(lc::controls::AnalogueGain).value_or(0.0F);
    f.meta.sensor_sequence = fb->metadata().sequence;
    f.meta.width = stream_->configuration().size.width;
    f.meta.height = stream_->configuration().size.height;
    f.y = planes_.at(fb);
    f.stride = stride_;
    if (fb->metadata().status == lc::FrameMetadata::FrameSuccess) {
      on_frame_(f);
    }
    req->reuse(lc::Request::ReuseBuffers);
    camera_->queueRequest(req);
  }

  OnFrame on_frame_;
  int64_t boot_minus_mono_ns_ = 0;
  std::unique_ptr<lc::CameraManager> cm_;
  std::shared_ptr<lc::Camera> camera_;
  std::string model_;
  bool acquired_ = false;
  std::atomic<bool> running_{false};
  std::unique_ptr<lc::CameraConfiguration> config_;
  lc::Stream* stream_ = nullptr;
  unsigned stride_ = 0;
  std::unique_ptr<lc::FrameBufferAllocator> alloc_;
  std::vector<Mapping> maps_;
  std::map<const lc::FrameBuffer*, const uint8_t*> planes_;
  std::vector<std::unique_ptr<lc::Request>> requests_;
};

}  // namespace

std::unique_ptr<CameraBackend> make_default_camera() { return std::make_unique<LibcameraBackend>(); }

}  // namespace robosense
