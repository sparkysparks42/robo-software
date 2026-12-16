// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Phase-0 spike: capture the OV9281 through libcamera with sensor timestamps.
//
//   camera_spike [seconds=5] [width=640] [height=400] [frame_us=8000] [out.pgm]
//
// Same configuration as vision/pipeline.py (VideoRecording, YUV420, FrameDurationLimits fixed).
// Reports frame rate, frame-interval jitter, and latency from SensorTimestamp (exposure start,
// CLOCK_BOOTTIME) to request completion, both on CLOCK_MONOTONIC. Writes one Y plane as PGM.
// The camera can only have one owner: stop robot.service first.
#include <libcamera/libcamera.h>
#include <sys/mman.h>
#include <time.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace libcamera;

namespace {

int64_t clock_ns(clockid_t id) {
  timespec ts{};
  clock_gettime(id, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1'000'000'000 + ts.tv_nsec;
}

struct Frame {
  int64_t sensor_mono_ns;
  int64_t done_mono_ns;
  int64_t exposure_us;
  double gain;
};

std::mutex mu;
std::vector<Frame> frames;
std::shared_ptr<Camera> camera;
std::atomic<bool> stopping{false};
int64_t boot_minus_mono_ns = 0;
std::vector<uint8_t> last_y;
unsigned width = 640;
unsigned height = 400;
unsigned stride = 0;

void on_request(Request* req) {
  if (req->status() == Request::RequestCancelled) {
    return;
  }
  const int64_t done = clock_ns(CLOCK_MONOTONIC);
  const auto& md = req->metadata();
  const auto ts = md.get(controls::SensorTimestamp);
  const auto exp = md.get(controls::ExposureTime);
  const auto gain = md.get(controls::AnalogueGain);
  {
    std::lock_guard lk(mu);
    frames.push_back({ts ? *ts - boot_minus_mono_ns : 0, done, exp ? *exp : -1, gain ? *gain : 0.0});
    const FrameBuffer* fb = req->buffers().begin()->second;
    const FrameBuffer::Plane& p = fb->planes()[0];
    void* map = mmap(nullptr, p.offset + p.length, PROT_READ, MAP_SHARED, p.fd.get(), 0);
    if (map != MAP_FAILED) {
      const auto* y = static_cast<const uint8_t*>(map) + p.offset;
      last_y.resize(static_cast<size_t>(width) * height);
      for (unsigned r = 0; r < height; ++r) {
        std::copy_n(y + static_cast<size_t>(r) * stride, width, last_y.data() + static_cast<size_t>(r) * width);
      }
      munmap(map, p.offset + p.length);
    }
  }
  if (!stopping) {
    req->reuse(Request::ReuseBuffers);
    camera->queueRequest(req);
  }
}

double pct(std::vector<double> v, double q) {
  if (v.empty()) {
    return 0;
  }
  std::sort(v.begin(), v.end());
  return v[static_cast<size_t>(q * static_cast<double>(v.size() - 1))];
}

}  // namespace

int main(int argc, char** argv) {
  const double seconds = argc > 1 ? std::atof(argv[1]) : 5.0;
  width = argc > 2 ? static_cast<unsigned>(std::atoi(argv[2])) : 640;
  height = argc > 3 ? static_cast<unsigned>(std::atoi(argv[3])) : 400;
  const int64_t frame_us = argc > 4 ? std::atoll(argv[4]) : 8000;
  const std::string out = argc > 5 ? argv[5] : "/tmp/camera_spike.pgm";
  boot_minus_mono_ns = clock_ns(CLOCK_BOOTTIME) - clock_ns(CLOCK_MONOTONIC);

  auto cm = std::make_unique<CameraManager>();
  if (cm->start() != 0 || cm->cameras().empty()) {
    std::fprintf(stderr, "no camera\n");
    return 1;
  }
  camera = cm->cameras()[0];
  std::printf("camera %s model=%s\n", camera->id().c_str(),
              camera->properties().get(properties::Model).value_or("?").c_str());
  if (camera->acquire() != 0) {
    std::fprintf(stderr, "camera busy (robot.service running?)\n");
    return 1;
  }
  auto config = camera->generateConfiguration({StreamRole::VideoRecording});
  StreamConfiguration& sc = config->at(0);
  sc.pixelFormat = formats::YUV420;
  sc.size = {width, height};
  sc.bufferCount = 6;
  if (config->validate() == CameraConfiguration::Invalid || camera->configure(config.get()) != 0) {
    std::fprintf(stderr, "configure failed\n");
    return 1;
  }
  width = sc.size.width;
  height = sc.size.height;
  stride = sc.stride;
  std::printf("stream %s stride=%u buffers=%u\n", sc.toString().c_str(), sc.stride, sc.bufferCount);

  FrameBufferAllocator alloc(camera);
  if (alloc.allocate(sc.stream()) < 0) {
    std::fprintf(stderr, "allocate failed\n");
    return 1;
  }
  std::vector<std::unique_ptr<Request>> requests;
  for (const auto& buf : alloc.buffers(sc.stream())) {
    auto req = camera->createRequest();
    req->addBuffer(sc.stream(), buf.get());
    requests.push_back(std::move(req));
  }
  camera->requestCompleted.connect(on_request);

  ControlList ctrls(controls::controls);
  ctrls.set(controls::FrameDurationLimits, Span<const int64_t, 2>({frame_us, frame_us}));
  if (camera->start(&ctrls) != 0) {
    std::fprintf(stderr, "start failed\n");
    return 1;
  }
  for (auto& r : requests) {
    camera->queueRequest(r.get());
  }
  std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
  stopping = true;
  camera->stop();
  camera->release();
  camera.reset();
  cm->stop();

  std::lock_guard lk(mu);
  if (frames.size() < 3) {
    std::fprintf(stderr, "only %zu frames\n", frames.size());
    return 1;
  }
  std::vector<double> interval_ms;
  std::vector<double> latency_ms;
  for (size_t i = 1; i < frames.size(); ++i) {
    interval_ms.push_back(static_cast<double>(frames[i].sensor_mono_ns - frames[i - 1].sensor_mono_ns) / 1e6);
  }
  for (const auto& f : frames) {
    latency_ms.push_back(static_cast<double>(f.done_mono_ns - f.sensor_mono_ns) / 1e6);
  }
  const double span = static_cast<double>(frames.back().sensor_mono_ns - frames.front().sensor_mono_ns) / 1e9;
  std::printf("frames %zu in %.2f s = %.1f fps\n", frames.size(), span, static_cast<double>(frames.size() - 1) / span);
  std::printf("interval ms p1 %.3f p50 %.3f p99 %.3f max %.3f\n", pct(interval_ms, 0.01), pct(interval_ms, 0.5),
              pct(interval_ms, 0.99), pct(interval_ms, 1.0));
  std::printf("sensor->done latency ms p50 %.2f p99 %.2f max %.2f\n", pct(latency_ms, 0.5), pct(latency_ms, 0.99),
              pct(latency_ms, 1.0));
  std::printf("last exposure %lld us gain %.2f\n", static_cast<long long>(frames.back().exposure_us),
              frames.back().gain);
  if (FILE* f = std::fopen(out.c_str(), "wb")) {
    std::fprintf(f, "P5\n%u %u\n255\n", width, height);
    std::fwrite(last_y.data(), 1, last_y.size(), f);
    std::fclose(f);
    std::printf("wrote %s\n", out.c_str());
  }
  return 0;
}
