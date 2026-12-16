// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "daemon/daemon.hpp"

#include <poll.h>
#include <sys/eventfd.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

#include "core/clock.hpp"
#include "core/log.hpp"

namespace robosense {
namespace {

constexpr int kInitAttempts = 3;  // config.I2C_SENSOR_INIT_ATTEMPTS
constexpr auto kInitRetryDelay = std::chrono::milliseconds(200);
constexpr int64_t kMaxSleepNs = 100'000'000;  // heartbeat at least every 100 ms
constexpr auto kCommandTimeout = std::chrono::seconds(2);
constexpr int kTofErrorStreak = 3;  // consecutive failed reads before a ToF sensor is reset
constexpr int kOpticalFlowDeadStreak = 5;  // consecutive unanswered bursts before the flow sensor counts as lost
// SENSOR_BRINGUP_SETTLE_AFTER_VL53L5CX_FAILURE_SEC: a failed 8x8 bring-up leaves the bus unsettled
// for whatever starts next on 0x29.
constexpr auto kSettleAfterDistanceArrayFailure = std::chrono::milliseconds(500);

}  // namespace

int64_t distance_array_retry_ns(int failed_in_a_row) {
  return failed_in_a_row >= kDistanceArrayMaxRecoveries ? kDistanceArrayHeldRetryNs : kTofRecoveryCooldownNs;
}

namespace {

msgpack::Value error_reply(const std::string& why) {
  return msgpack::Map{{"ok", false}, {"error", why}};
}

uint64_t to_mhz(double hz) { return static_cast<uint64_t>(std::llround(hz * 1000.0)); }

msgpack::Value encoder_dict(const shm::EncoderSample& s) {
  return msgpack::Map{
      {"ts", static_cast<double>(s.t_ns) / 1e9},
      {"left_ticks", s.left_ticks},
      {"right_ticks", s.right_ticks},
      {"left_inches", s.left_in},
      {"right_inches", s.right_in},
      {"avg_inches", (s.left_in + s.right_in) / 2.0},
      {"avg_abs_inches", (std::abs(s.left_in) + std::abs(s.right_in)) / 2.0},
  };
}

const char* tip_name(TipState s) {
  switch (s) {
    case TipState::kUpright: return "upright";
    case TipState::kTilted: return "tilted";
    case TipState::kOnBack: return "on_back";
    case TipState::kOnFront: return "on_front";
    case TipState::kLeftSide: return "left_side";
    case TipState::kRightSide: return "right_side";
    case TipState::kInverted: return "inverted";
    case TipState::kUnknown: break;
  }
  return "unknown";
}

// Runs `attempt` up to kInitAttempts times; returns its last result (0 = success).
template <class F>
int with_retries(const char* name, F attempt) {
  int err = 0;
  for (int i = 1; i <= kInitAttempts; ++i) {
    err = attempt();
    if (err == 0) {
      return 0;
    }
    RS_WARN("%s init attempt %d/%d failed: %s", name, i, kInitAttempts, std::strerror(err));
    if (i < kInitAttempts) {
      std::this_thread::sleep_for(kInitRetryDelay);
    }
  }
  return err;
}

}  // namespace

std::unique_ptr<EdgeLine> open_gpio_edge(const std::string& chip, int line) {
  return std::make_unique<LinuxGpioEdge>(chip, line, "robosense-imu-int");
}

std::unique_ptr<OutputLine> open_gpio_output(const std::string& chip, int line, bool initial_high) {
  return std::make_unique<LinuxGpioOutput>(chip, line, initial_high, "robosense-xshut");
}

std::unique_ptr<SpiBus> open_linux_spi(const std::string& device, uint32_t speed_hz, uint8_t mode) {
  return std::make_unique<LinuxSpiBus>(device, speed_hz, mode);
}

Daemon::Daemon(Config cfg, std::unique_ptr<I2cBus> bus, CpuPlacement& cpu, EdgeOpener open_edge,
               CameraFactory make_camera, OutputOpener open_output, SpiOpener open_spi)
    : cfg_(std::move(cfg)),
      bus_(std::move(bus)),
      cpu_(cpu),
      open_edge_(std::move(open_edge)),
      make_camera_(std::move(make_camera)),
      open_output_(std::move(open_output)),
      open_spi_(std::move(open_spi)),
      sched_(monotonic_ns),
      wake_(::eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK)) {
  if (!wake_) {
    throw std::runtime_error(std::string("eventfd: ") + std::strerror(errno));
  }
  started_ns_ = monotonic_ns();
}

Daemon::~Daemon() { stop(); }

void Daemon::start() {
  start_camera();
  running_ = true;
  thread_ = std::thread([this] { bus_loop(); });
}

void Daemon::start_camera() {
  if (!cfg_.camera.enable) {
    return;
  }
  auto backend = make_camera_ ? make_camera_() : nullptr;
  if (!backend) {
    RS_WARN("camera: this build has no camera backend; frames disabled");
    return;
  }
  try {
    auto cam = std::make_unique<CameraCapture>(cfg_, std::move(backend), cpu_);
    cam->start();
    camera_ = std::move(cam);
  } catch (const std::exception& err) {
    // The camera is independent of the bus: its failure leaves the sensors running.
    RS_ERROR("camera: %s; frames disabled", err.what());
  }
}

void Daemon::stop() {
  if (!running_.exchange(false)) {
    return;
  }
  const uint64_t one = 1;
  [[maybe_unused]] auto r = ::write(wake_.get(), &one, sizeof(one));
  if (thread_.joinable()) {
    thread_.join();
  }
  if (camera_) {
    camera_->stop();
  }
}

void Daemon::bring_up() {
  // Sensors whose bring-up fails stay disabled (rate 0), the same graceful degradation as
  // SensorHub.create_default(): a missing sensor is logged, not fatal.
  claim_tof_lines();
  if (cfg_.battery.enable) {
    auto b = std::make_unique<Battery>(cfg_, *bus_);
    const int err = with_retries("battery", [&] {
      int e = b->ina.probe();
      return e != 0 ? e : b->ina.configure(cfg_.battery.ina_config);
    });
    if (err == 0) {
      RS_INFO("battery: INA226 at 0x%02X, %.2f Hz", cfg_.battery.address, cfg_.battery.rate_hz);
      battery_ = std::move(b);
    } else {
      RS_ERROR("battery: no INA226 at 0x%02X (%s); stream disabled", cfg_.battery.address, std::strerror(err));
      b->shm.region().header.rate_mhz.store(0);
    }
  }
  sched_.add("battery", battery_ ? cfg_.battery.rate_hz : 0.0,
             [this](int64_t now) { poll_battery(now); });

  if (cfg_.encoder.enable) {
    auto e = std::make_unique<Encoder>(cfg_, *bus_);
    const int err = with_retries("encoder", [&] { return e->dev.probe(); });
    if (err == 0) {
      // Clear the firmware's EEPROM rotation limit if it is set (see EncoderTracker.
      // _sanitize_rotation_limit in drivers/encoders.py for the incident behind this).
      uint16_t limit = 0;
      if (e->dev.read_limit(limit) == 0 && limit != 0) {
        RS_WARN("encoder rotation limit was %u (expected 0/disabled); clearing", limit);
        e->dev.write_limit(0);
        if (e->dev.read_limit(limit) == 0 && limit != 0) {
          RS_WARN("encoder rotation limit still %u after clearing", limit);
        }
      }
      RS_INFO("encoder: 0x%02X, %.1f Hz", cfg_.encoder.address, cfg_.encoder.rate_hz);
      encoder_ = std::move(e);
    } else {
      RS_ERROR("encoder: nothing at 0x%02X (%s); stream disabled", cfg_.encoder.address, std::strerror(err));
      e->shm.region().header.rate_mhz.store(0);
    }
  }
  sched_.add("encoder", encoder_ ? cfg_.encoder.rate_hz : 0.0,
             [this](int64_t now) { poll_encoder(now); });

  bring_up_imu();
  bring_up_servo();
  // After the IMU, so it is already being read through the 8x8's firmware upload.
  bring_up_distance_array();
  bring_up_proximity();
  bring_up_optical_flow();

  const int64_t pid = ::getpid();
  if (imu_) {
    imu_->shm.region().header.writer_pid.store(pid);
    imu_->shm.region().header.rate_mhz.store(to_mhz(imu_->rate_hz));
    imu_->tips.region().header.writer_pid.store(pid);
  }
  if (battery_) {
    battery_->shm.region().header.writer_pid.store(pid);
    battery_->shm.region().header.rate_mhz.store(to_mhz(cfg_.battery.rate_hz));
  }
  if (encoder_) {
    encoder_->shm.region().header.writer_pid.store(pid);
    encoder_->shm.region().header.rate_mhz.store(to_mhz(cfg_.encoder.rate_hz));
  }
  if (proximity_) {
    proximity_->shm.region().header.writer_pid.store(pid);
    proximity_->shm.region().header.rate_mhz.store(to_mhz(cfg_.proximity.rate_hz));
  }
  if (distance_array_) {
    distance_array_->shm.region().header.writer_pid.store(pid);
    distance_array_->shm.region().header.rate_mhz.store(to_mhz(cfg_.distance_array.ranging_hz));
  }
  if (optical_flow_) {
    optical_flow_->shm.region().header.writer_pid.store(pid);
    optical_flow_->shm.region().header.rate_mhz.store(optical_flow_->up ? to_mhz(optical_flow_->rate_hz) : 0);
  }
}

void Daemon::claim_tof_lines() {
  // All three ToF sensors boot at 0x29, so every XSHUT line is taken over before anything talks to
  // the bus, at the level that keeps its sensor off it: the floor pair in shutdown (low), the 8x8
  // in reset. These are the levels boot_config.txt holds them at, so claiming them changes
  // nothing. While any ToF sensor is enabled a disabled one's line is held too, or it would sit on
  // 0x29 during the other's bring-up (sensor_hub.py's "A DISABLED 8x8 MUST BE HELD IN RESET").
  // With none enabled the lines are not touched.
  if (!cfg_.proximity.enable && !cfg_.distance_array.enable) {
    return;
  }
  const ProximityConfig& p = cfg_.proximity;
  const std::array<int, 2> lines{p.left_xshut_line, p.right_xshut_line};
  for (size_t i = 0; i < lines.size(); ++i) {
    try {
      proximity_xshut_[i] = open_output_(p.xshut_gpio_chip, lines[i], false);
    } catch (const std::exception& err) {
      RS_ERROR("proximity: cannot hold XSHUT %s/%d in shutdown (%s)", p.xshut_gpio_chip.c_str(), lines[i],
               err.what());
    }
  }
  const DistanceArrayConfig& a = cfg_.distance_array;
  try {
    distance_array_xshut_ = open_output_(a.xshut_gpio_chip, a.xshut_line, a.xshut_reset_high);
  } catch (const std::exception& err) {
    RS_ERROR("distance_array: cannot hold XSHUT %s/%d in reset (%s)", a.xshut_gpio_chip.c_str(), a.xshut_line,
             err.what());
  }
  if (proximity_xshut_[0] || proximity_xshut_[1] || distance_array_xshut_) {
    std::this_thread::sleep_for(std::chrono::duration<double>(std::max(p.settle_sec, a.settle_sec)));
  }
}

int Daemon::start_distance_array() {
  // drivers/vl53l5cx.py InitWithShutdown(): out of reset, back in, out again. The simpler
  // single release lost the sensor with I/O errors at service start on robot1.
  DistanceArray& d = *distance_array_;
  const DistanceArrayConfig& a = cfg_.distance_array;
  const auto settle = static_cast<int64_t>(a.settle_sec * 1e9);
  const bool reset = a.xshut_reset_high;
  for (const bool level : {!reset, reset, !reset}) {
    if (const int e = d.xshut->set(level); e != 0) {
      return e;
    }
    idle_for(settle);
  }
  const int err = d.dev.start(a.address, a.resolution, a.ranging_hz);
  if (err != 0) {
    d.xshut->set(reset);  // leave it driven into reset, never floating
  }
  return err;
}

void Daemon::bring_up_distance_array() {
  const DistanceArrayConfig& a = cfg_.distance_array;
  if (!a.enable) {
    if (distance_array_xshut_) {
      RS_INFO("distance_array: disabled; VL53L5CX held in reset");
    }
    sched_.add("distance_array", 0.0, [this](int64_t now) { poll_distance_array(now); });
    return;
  }
  bool up = false;
  if (distance_array_xshut_) {
    auto d = std::make_unique<DistanceArray>(cfg_);
    d->io.bus = bus_.get();
    d->io.chunk_bytes = static_cast<size_t>(a.chunk_bytes);
    d->io.between = [this] { serve_others(); };
    d->io.wait = [this](int64_t ns) { idle_for(ns); };
    d->xshut = std::move(distance_array_xshut_);
    distance_array_ = std::move(d);
    const int64_t t0 = monotonic_ns();
    const int err = with_retries("distance_array", [&] { return start_distance_array(); });
    if (err == 0) {
      up = true;
      distance_array_->window_start_ns = monotonic_ns();
      RS_INFO("distance_array: VL53L5CX at 0x%02X (found at 0x%02X), %dx%d at %d Hz, %u-byte frames (up in %.1f s)",
              a.address, distance_array_->dev.found_at(), a.resolution == 64 ? 8 : 4, a.resolution == 64 ? 8 : 4,
              a.ranging_hz, distance_array_->dev.frame_bytes(), static_cast<double>(monotonic_ns() - t0) / 1e9);
    } else {
      RS_ERROR("distance_array: VL53L5CX did not come up (%s); stream disabled", std::strerror(err));
      distance_array_->shm.region().header.rate_mhz.store(0);
      distance_array_xshut_ = std::move(distance_array_->xshut);  // keep holding it in reset
      distance_array_.reset();
      std::this_thread::sleep_for(kSettleAfterDistanceArrayFailure);
    }
  } else {
    RS_ERROR("distance_array: no XSHUT line; stream disabled");
  }
  sched_.add("distance_array", up ? a.check_hz : 0.0, [this](int64_t now) { poll_distance_array(now); });
}

int Daemon::start_proximity_side(Proximity::Side& side) {
  // drivers/vl53l4cd.py _init_side_with_retries(): out of shutdown, settle, bring up at 0x29 and
  // move it; back into shutdown on failure so a half-initialised sensor cannot squat on 0x29.
  const auto settle = static_cast<int64_t>(cfg_.proximity.settle_sec * 1e9);
  if (const int e = side.xshut->set(true); e != 0) {
    return e;
  }
  idle_for(settle);
  auto dev = std::make_unique<Vl53l4cd>(proximity_->io);
  const int err = dev->start(side.address, static_cast<uint32_t>(cfg_.proximity.timing_budget_ms));
  if (err != 0) {
    side.xshut->set(false);
    side.dev.reset();
    return err;
  }
  side.dev = std::move(dev);
  side.last_ready_ns = monotonic_ns();
  return 0;
}

void Daemon::bring_up_proximity() {
  const ProximityConfig& p = cfg_.proximity;
  if (!p.enable) {
    sched_.add("proximity", 0.0, [this](int64_t now) { poll_proximity(now); });
    return;
  }
  auto px = std::make_unique<Proximity>(cfg_);
  px->io.bus = bus_.get();
  px->io.between = [this] { serve_others(); };
  px->io.wait = [this](int64_t ns) { idle_for(ns); };
  px->sides[shm::kProximityLeft].name = "left";
  px->sides[shm::kProximityLeft].address = p.left_address;
  px->sides[shm::kProximityRight].name = "right";
  px->sides[shm::kProximityRight].address = p.right_address;
  proximity_ = std::move(px);
  // Each side on its own: one missing sensor must not take the other down with it.
  int up = 0;
  for (size_t i = 0; i < proximity_->sides.size(); ++i) {
    Proximity::Side& side = proximity_->sides[i];
    side.xshut = std::move(proximity_xshut_[i]);
    if (!side.xshut) {
      RS_ERROR("proximity %s: no XSHUT line; sensor disabled", side.name);
      continue;
    }
    const std::string label = std::string("proximity ") + side.name;
    const int err = with_retries(label.c_str(), [&] { return start_proximity_side(side); });
    if (err == 0) {
      ++up;
      side.active = true;
      RS_INFO("proximity %s: VL53L4CD at 0x%02X, %d ms budget", side.name, side.address, p.timing_budget_ms);
    } else {
      RS_ERROR("proximity %s: VL53L4CD did not come up (%s); sensor disabled", side.name, std::strerror(err));
    }
  }
  if (up == 0) {
    RS_ERROR("proximity: no VL53L4CD came up; stream disabled (the forward gate fails closed)");
    proximity_->shm.region().header.rate_mhz.store(0);
    for (size_t i = 0; i < proximity_->sides.size(); ++i) {
      proximity_xshut_[i] = std::move(proximity_->sides[i].xshut);  // keep holding them in shutdown
    }
    proximity_.reset();
  }
  sched_.add("proximity", proximity_ ? p.rate_hz : 0.0, [this](int64_t now) { poll_proximity(now); });
  sched_.add("proximity_recovery", proximity_ ? p.rate_hz : 0.0, [this](int64_t now) { recover_proximity(now); });
}

void Daemon::idle_for(int64_t ns) {
  // A ToF delay on the bus thread: sleep, but keep reading the IMU on its interrupt and, once the
  // scheduler loop runs, the other sensors too (serve_others).
  const int64_t end = monotonic_ns() + ns;
  for (;;) {
    serve_others();
    const int64_t now = monotonic_ns();
    if (now >= end) {
      return;
    }
    int64_t wake = end;
    if (nesting_ok_ && !nested_) {
      wake = std::min(wake, std::max(sched_.next_due_ns(), now));
    }
    pollfd pfd{imu_ && imu_->edge ? imu_->edge->fd() : -1, POLLIN, 0};
    const timespec ts = to_timespec(wake - now);
    ::ppoll(&pfd, pfd.fd >= 0 ? 1 : 0, &ts, nullptr);
  }
}

void Daemon::serve_others() {
  // Between the chunks and through the delays of a ToF transfer: the IMU interrupt first, then every
  // other due task, so a reset or an 8x8 firmware upload does not starve the encoder or the floor
  // pair (2026-11-02: each floor-sensor reset paused them for 0.4-0.9 s). The scheduler skips the
  // task that is waiting, and a nested task's own waits serve only the IMU (one level deep).
  service_imu_edges();
  if (!nesting_ok_ || nested_) {
    return;
  }
  nested_ = true;
  sched_.run_due([this] { service_imu_edges(); });
  nested_ = false;
}

void Daemon::poll_proximity(int64_t now_ns) {
  Proximity& px = *proximity_;
  for (auto& side : px.sides) {
    if (!side.active) {
      continue;  // never came up: not in the sample, as SensorHub leaves it out of sensor_names()
    }
    if (side.recovering) {
      // Being reset: a fresh invalid reading, never the last good one.
      side.last = shm::ProximityReadingShm{monotonic_ns(), -1.0, -1, 0};
      continue;
    }
    bool ready = false;
    ProximityReading r{};
    int err = ENODEV;  // a sensor whose last reset failed reads as failing until one works
    const int64_t t0 = monotonic_ns();
    if (side.dev) {
      err = side.dev->read(ready, r);
      side.read.add(monotonic_ns() - t0);
    }
    const int64_t done = monotonic_ns();
    if (err == 0 && !ready) {
      ++side.not_ready;  // keep the previous reading; not an error
      // Answering but no longer ranging (2026-11-19: a static discharge at the dock left both floor
      // sensors silent, with no bus error, until the daemon restarted): reset it like a failing one.
      const int64_t stall_ns = static_cast<int64_t>(cfg_.proximity.stall_sec * 1e9);
      if (done - side.last_ready_ns >= stall_ns && done >= side.not_before_ns) {
        ++side.stalls;
        RS_WARN("proximity %s stalled: no new measurement for %.1f s; resetting (stalls=%llu)", side.name,
                static_cast<double>(done - side.last_ready_ns) / 1e9, static_cast<unsigned long long>(side.stalls));
        side.last = shm::ProximityReadingShm{done, -1.0, -1, 0};
        side.error_streak = 0;
        side.not_before_ns = done + kTofRecoveryCooldownNs;
        side.recovering = true;
      }
      continue;
    }
    if (err == 0) {
      side.last_ready_ns = done;
      ++side.readings;
      side.error_streak = 0;
      side.fail_log.ok();
      side.last = shm::ProximityReadingShm{done, r.distance_mm / 10.0, r.range_status, r.range_status == 0 ? 1U : 0U};
      continue;
    }
    // A fresh invalid reading, so a failing sensor never leaves an old valid one in the sample.
    ++side.errors;
    ++px.errors;
    side.last = shm::ProximityReadingShm{done, -1.0, -1, 0};
    if (side.fail_log.fail(cfg_.daemon.log_every_failure, side.errors)) {
      RS_WARN("proximity %s read failed: %s (errors=%llu, in a row=%llu)", side.name, std::strerror(err),
              static_cast<unsigned long long>(side.errors), static_cast<unsigned long long>(side.fail_log.run));
    }
    // Reset only on a sustained failure, at most once a second, and restart the streak whether or
    // not the reset works, so a sensor that stays dead is not pulsed on every poll (sensor_hub.py,
    // 2026-09-02). The reset itself runs in its own task (recover_proximity), so this one keeps
    // publishing the other side while it runs.
    if (++side.error_streak >= kTofErrorStreak && done >= side.not_before_ns) {
      side.error_streak = 0;
      side.not_before_ns = done + kTofRecoveryCooldownNs;
      side.recovering = true;
    }
  }
  shm::ProximitySample s{};
  s.t_ns = now_ns;
  bool any = false;
  for (size_t i = 0; i < px.sides.size(); ++i) {
    s.sensors[i] = px.sides[i].last;
    any = any || px.sides[i].last.t_ns != 0;
    if (px.sides[i].dev) {
      s.present |= 1U << i;
    }
  }
  s.error_count = px.errors;
  if (any) {
    shm::publish(px.shm.region(), s);
  }
}

void Daemon::recover_proximity(int64_t /*now_ns*/) {
  if (!proximity_ || tof_recovering_ || nested_) {
    // An 8x8 reset is under way (the two must never sit on 0x29 together), or this is a nested run,
    // whose waits would serve only the IMU: wait for the next top-level run.
    return;
  }
  for (auto& side : proximity_->sides) {
    if (!side.recovering) {
      continue;
    }
    tof_recovering_ = true;
    ++side.recoveries;
    const auto settle = static_cast<int64_t>(cfg_.proximity.settle_sec * 1e9);
    side.dev.reset();
    side.xshut->set(false);
    idle_for(settle);
    const int rerr = start_proximity_side(side);
    tof_recovering_ = false;
    side.recovering = false;
    side.not_before_ns = monotonic_ns() + kTofRecoveryCooldownNs;
    if (rerr == 0) {
      RS_INFO("proximity %s recovery ok", side.name);
    } else {
      RS_WARN("proximity %s recovery failed: %s", side.name, std::strerror(rerr));
    }
    return;  // one reset per run; the other side's (if any) goes next time
  }
}

void Daemon::publish_distance_error(int64_t now_ns) {
  // SensorHub publishes a failed 8x8 read as an empty, invalid frame.
  DistanceArray& d = *distance_array_;
  shm::DistanceArraySample s{};
  s.t_ns = now_ns;
  s.resolution = cfg_.distance_array.resolution;
  s.min_distance_mm = -1;
  s.max_distance_mm = -1;
  s.error_count = d.errors;
  shm::publish(d.shm.region(), s);
}

void Daemon::poll_distance_array(int64_t now_ns) {
  DistanceArray& d = *distance_array_;
  if (now_ns < d.not_before_ns) {
    return;
  }
  if (d.error_streak >= kTofErrorStreak && (tof_recovering_ || nested_)) {
    // Its reset is due, but a floor sensor is being reset (not two on 0x29 at once) or this is a
    // nested run (its waits would serve only the IMU): reset on the next top-level run.
    return;
  }
  bool ready = false;
  const int64_t t0 = monotonic_ns();
  int err = d.dev.data_ready(ready);
  if (err == 0 && !ready) {
    ++d.checks;
    d.check.add(monotonic_ns() - t0);
    return;
  }
  DistanceFrame f{};
  if (err == 0) {
    err = d.dev.read(f);
  }
  const int64_t done = monotonic_ns();
  if (err != 0) {
    ++d.errors;
    RS_WARN("distance_array read failed: %s (errors=%llu)", std::strerror(err),
            static_cast<unsigned long long>(d.errors));
    publish_distance_error(done);
    if (++d.error_streak >= kTofErrorStreak && !tof_recovering_ && !nested_) {
      // The cooldown and streak reset hold whether or not the recovery works (sensor_hub.py,
      // 2026-09-02: >900 back-to-back recoveries of a sensor that was gone).
      d.error_streak = 0;
      ++d.recoveries;
      tof_recovering_ = true;
      const int rerr = start_distance_array();  // left in reset when it fails
      tof_recovering_ = false;
      const int64_t after = monotonic_ns();
      d.failed_recoveries = rerr == 0 ? 0 : d.failed_recoveries + 1;
      d.not_before_ns = after + distance_array_retry_ns(d.failed_recoveries);
      if (rerr == 0) {
        RS_INFO("distance_array recovery ok");
      } else if (d.failed_recoveries >= kDistanceArrayMaxRecoveries) {
        RS_ERROR("distance_array: VL53L5CX failed %d resets in a row (%s); held in reset, retried every %lld s. "
                 "If it keeps failing it needs a power cycle",
                 d.failed_recoveries, std::strerror(rerr),
                 static_cast<long long>(kDistanceArrayHeldRetryNs / 1'000'000'000));
      } else {
        RS_WARN("distance_array recovery failed: %s", std::strerror(rerr));
      }
    }
    return;
  }
  d.error_streak = 0;
  d.read.add(done - t0);
  shm::DistanceArraySample s{};
  s.t_ns = done;
  s.resolution = f.resolution;
  s.zones = f.resolution;
  s.min_distance_mm = -1;
  s.max_distance_mm = -1;
  for (int z = 0; z < f.resolution; ++z) {
    const auto zi = static_cast<size_t>(z);
    s.distance_mm[zi] = f.distance_mm[zi];
    s.target_status[zi] = f.target_status[zi];
    const uint8_t st = f.target_status[zi];
    const int mm = f.distance_mm[zi];
    if ((st == 5 || st == 6 || st == 9) && mm >= 0) {  // vl53l5cx.py VALID_TARGET_STATUSES
      ++s.valid_zones;
      s.min_distance_mm = s.min_distance_mm < 0 ? mm : std::min(s.min_distance_mm, mm);
      s.max_distance_mm = std::max(s.max_distance_mm, mm);
    }
  }
  s.valid = s.valid_zones > 0 ? 1U : 0U;
  s.error_count = d.errors;
  shm::publish(d.shm.region(), s);
  if (d.last_frame_ns != 0) {
    const int64_t gap = done - d.last_frame_ns;
    d.interval.add(gap);
    if (static_cast<double>(gap) >= 2e9 / cfg_.distance_array.ranging_hz) {
      ++d.gaps_2x;
    }
  }
  d.last_frame_ns = done;
  ++d.frames;
}

void Daemon::bring_up_imu() {
  const ImuConfig& c = cfg_.imu;
  double poll_hz = 0.0;
  if (c.enable) {
    auto m = std::make_unique<Imu>(cfg_, *bus_);
    // ODR first: until the DLPF is on the chip free-runs at ~9 kHz, and an interrupt enabled
    // against that floods the bus (the 2026-08-25 edge storm in sensor_imu.py).
    const int err = with_retries("imu", [&] {
      const int e = m->dev.begin();
      return e != 0 ? e : m->dev.configure_output_data_rate(c.rate_hz);
    });
    if (err == 0) {
      m->rate_hz = c.rate_hz;
      if (c.int_enable) {
        const int ie = m->dev.enable_data_ready_interrupt();
        if (ie != 0) {
          RS_WARN("imu: data-ready interrupt registers failed (%s); polling instead", std::strerror(ie));
        } else {
          try {
            m->edge = open_edge_(c.int_gpio_chip, c.int_gpio_line);
          } catch (const std::exception& ex) {
            RS_WARN("imu: cannot open interrupt line %s/%d (%s); polling instead", c.int_gpio_chip.c_str(),
                    c.int_gpio_line, ex.what());
          }
        }
      }
      if (!m->edge) {
        // Twice the output rate, so a poll that lands just before a new sample is ready does not
        // lose that sample.
        poll_hz = 2.0 * c.rate_hz;
      }
      m->window_start_ns = monotonic_ns();
      m->last_edge_ns = m->window_start_ns;
      RS_INFO("imu: ICM20948 at 0x%02X, %.1f Hz, %s", c.address, c.rate_hz,
              m->edge ? "interrupt driven" : "polled");
      imu_ = std::move(m);
    } else {
      RS_ERROR("imu: no ICM20948 at 0x%02X (%s); stream disabled", c.address, std::strerror(err));
      m->shm.region().header.rate_mhz.store(0);
    }
  }
  sched_.add("imu", poll_hz, [this](int64_t /*now*/) { poll_imu(std::nullopt); });
}

void Daemon::bring_up_servo() {
  if (!cfg_.servo.enable) {
    return;
  }
  auto sv = std::make_unique<Servo>(cfg_, *bus_);
  bool changed = false;
  const int err = with_retries("servo", [&] {
    const int e = sv->dev.probe();
    return e != 0 ? e : sv->dev.configure(cfg_.servo.pwm_hz, changed);
  });
  if (err != 0) {
    RS_ERROR("servo: no PCA9685 at 0x%02X (%s); servo commands disabled", cfg_.servo.address, std::strerror(err));
    return;
  }
  RS_INFO("servo: PCA9685 at 0x%02X, %.0f Hz%s", cfg_.servo.address, cfg_.servo.pwm_hz,
          changed ? " (configured)" : " (already configured, outputs kept)");
  servo_ = std::move(sv);
}

void Daemon::service_imu_edges() {
  if (!imu_ || !imu_->edge) {
    return;
  }
  int64_t newest = 0;
  const int n = imu_->edge->drain(newest);
  if (n < 0) {
    if (imu_->errors++ % 20 == 0) {
      RS_WARN("imu: reading interrupt events failed: %s", std::strerror(-n));
    }
    return;
  }
  if (n == 0) {
    return;
  }
  imu_->edges += static_cast<uint64_t>(n);
  imu_->coalesced += static_cast<uint64_t>(n - 1);  // only the newest sample is in the registers
  imu_->last_edge_ns = newest;
  if (imu_->rate_hz > 0.0) {
    poll_imu(newest);
  }
}

void Daemon::poll_imu(std::optional<int64_t> edge_ns) {
  Imu& m = *imu_;
  const int64_t t0 = monotonic_ns();
  bool ready = false;
  ImuRaw raw{};
  int err = m.dev.data_ready(ready);
  if (err == 0 && !ready) {
    ++m.not_ready;
    return;
  }
  if (err == 0) {
    err = m.dev.read_agmt(raw);
  }
  const int64_t done = monotonic_ns();
  if (err != 0) {
    ++m.errors;
    if (m.fail_log.fail(cfg_.daemon.log_every_failure, m.errors)) {
      RS_WARN("imu read failed: %s (errors=%llu, in a row=%llu)", std::strerror(err),
              static_cast<unsigned long long>(m.errors), static_cast<unsigned long long>(m.fail_log.run));
    }
    return;
  }
  m.fail_log.ok();
  // The kernel's edge timestamp is when the sample became ready, not when this thread got to it.
  const int64_t t = edge_ns.value_or(done);
  const auto transition = m.integ.update(t, raw);
  const shm::ImuSample published = m.integ.sample(done, m.errors);
  shm::publish(m.shm.region(), published);
  if (optical_flow_ && optical_flow_->up) {
    optical_flow_->gyro.add(published);
  }

  if (m.last_t_ns != 0) {
    const int64_t gap = t - m.last_t_ns;
    m.interval.add(gap);
    if (m.rate_hz > 0.0 && static_cast<double>(gap) >= 2e9 / m.rate_hz) {
      ++m.gaps_2x;
    }
  }
  m.last_t_ns = t;
  ++m.samples;
  m.read.add(done - t0);
  if (edge_ns) {
    m.latency.add(done - *edge_ns);
  }

  if (transition) {
    // Report only: nothing in the daemon acts on a tip.
    shm::TipEvent ev{t, static_cast<int32_t>(transition->from), static_cast<int32_t>(transition->to),
                     transition->tilt_deg, transition->held_sec, transition->fx, transition->fy, transition->fz};
    shm::publish(m.tips.region(), ev);
    if (transition->to != TipState::kUpright && transition->to != TipState::kUnknown) {
      RS_WARN("imu tip: %s -> %s (tilt %.1f deg, held %.1f s)", tip_name(transition->from),
              tip_name(transition->to), transition->tilt_deg, transition->held_sec);
    } else {
      RS_INFO("imu tip: %s -> %s (tilt %.1f deg, held %.1f s)", tip_name(transition->from),
              tip_name(transition->to), transition->tilt_deg, transition->held_sec);
    }
  }
}

void Daemon::check_imu_silence(int64_t now_ns) {
  if (!imu_ || !imu_->edge || imu_->rate_hz <= 0.0) {
    return;
  }
  const auto warn_ns = static_cast<int64_t>(cfg_.imu.int_warn_after_sec * 1e9);
  if (now_ns - imu_->last_edge_ns >= warn_ns && now_ns - imu_->last_warn_ns >= warn_ns) {
    imu_->last_warn_ns = now_ns;
    RS_WARN("imu: no interrupt edges for %.1f s (check the INT wiring / %s line %d)",
            static_cast<double>(now_ns - imu_->last_edge_ns) / 1e9, cfg_.imu.int_gpio_chip.c_str(),
            cfg_.imu.int_gpio_line);
  }
}

void Daemon::poll_battery(int64_t /*now_ns*/) {
  Ina226Reading reading{};
  const int err = battery_->ina.read(reading);
  if (err != 0) {
    ++battery_->errors;
    if (battery_->fail_log.fail(cfg_.daemon.log_every_failure, battery_->errors)) {
      RS_WARN("battery read failed: %s (errors=%llu, in a row=%llu)", std::strerror(err),
              static_cast<unsigned long long>(battery_->errors),
              static_cast<unsigned long long>(battery_->fail_log.run));
    }
    return;
  }
  battery_->fail_log.ok();
  shm::publish(battery_->shm.region(), battery_->filter.update(monotonic_ns(), reading));
}

void Daemon::poll_encoder(int64_t /*now_ns*/) {
  uint16_t left = 0;
  uint16_t right = 0;
  const int err = encoder_->dev.read_counts(left, right);
  if (err != 0) {
    ++encoder_->errors;
    if (encoder_->fail_log.fail(cfg_.daemon.log_every_failure, encoder_->errors)) {
      RS_WARN("encoder read failed: %s (errors=%llu, in a row=%llu)", std::strerror(err),
              static_cast<unsigned long long>(encoder_->errors),
              static_cast<unsigned long long>(encoder_->fail_log.run));
    }
    return;
  }
  encoder_->fail_log.ok();
  encoder_->counter.update(left, right);
  shm::publish(encoder_->shm.region(), encoder_->counter.sample(monotonic_ns()));
}

void Daemon::heartbeat(int64_t now_ns) {
  if (camera_) {
    camera_->heartbeat(now_ns);
    // A restart that never returns is blocked in libcamera or the kernel driver (seen: the ISP waiting
    // on a VideoCore reply that was dropped). Only a new process recovers; a clean shutdown would wait
    // on the same stuck thread, so exit at once and let systemd (Restart=on-failure) start a fresh one.
    const double stuck_sec = camera_->restart_running_sec(now_ns);
    if (stuck_sec > cfg_.camera.restart_timeout_sec) {
      RS_ERROR("camera restart failed: stuck for %.1f s; exiting so systemd restarts robosense", stuck_sec);
      (void)std::fflush(nullptr);  // best effort: exiting either way
      std::_Exit(3);
    }
  }
  if (imu_) {
    imu_->shm.region().header.heartbeat_ns.store(now_ns, std::memory_order_relaxed);
    imu_->tips.region().header.heartbeat_ns.store(now_ns, std::memory_order_relaxed);
  }
  if (battery_) {
    battery_->shm.region().header.heartbeat_ns.store(now_ns, std::memory_order_relaxed);
  }
  if (encoder_) {
    encoder_->shm.region().header.heartbeat_ns.store(now_ns, std::memory_order_relaxed);
  }
  if (proximity_) {
    proximity_->shm.region().header.heartbeat_ns.store(now_ns, std::memory_order_relaxed);
  }
  if (distance_array_) {
    distance_array_->shm.region().header.heartbeat_ns.store(now_ns, std::memory_order_relaxed);
  }
  if (optical_flow_) {
    optical_flow_->shm.region().header.heartbeat_ns.store(now_ns, std::memory_order_relaxed);
  }
}

void Daemon::bus_loop() {
  cpu_.place_current_thread("rs-bus", cfg_.daemon.bus.cpus, cfg_.daemon.bus.fifo_priority);
  bring_up();
  nesting_ok_ = true;
  const auto between = [this] { service_imu_edges(); };
  while (running_) {
    service_imu_edges();
    {
      std::deque<Job> jobs;
      {
        std::lock_guard lk(jobs_mu_);
        jobs.swap(jobs_);
      }
      for (auto& job : jobs) {
        job();
      }
    }
    const int64_t now = monotonic_ns();
    heartbeat(now);
    check_imu_silence(now);
    sched_.run_due(between);

    const int64_t wait_ns = std::clamp<int64_t>(sched_.next_due_ns() - monotonic_ns(), 0, kMaxSleepNs);
    std::array<pollfd, 2> pfds{{{wake_.get(), POLLIN, 0}, {-1, POLLIN, 0}}};
    nfds_t nfds = 1;
    if (imu_ && imu_->edge) {
      pfds[1].fd = imu_->edge->fd();
      nfds = 2;
    }
    const timespec ts = to_timespec(wait_ns);
    if (::ppoll(pfds.data(), nfds, &ts, nullptr) > 0 && (pfds[0].revents & POLLIN) != 0) {
      uint64_t n = 0;
      [[maybe_unused]] auto r = ::read(wake_.get(), &n, sizeof(n));
    }
  }
  // Drain anything queued after the last pass so no caller waits for its timeout.
  std::lock_guard lk(jobs_mu_);
  for (auto& job : jobs_) {
    job();
  }
  jobs_.clear();
}

msgpack::Value Daemon::run_on_bus(std::function<msgpack::Value()> fn) {
  Job job(std::move(fn));
  auto fut = job.get_future();
  {
    std::lock_guard lk(jobs_mu_);
    if (!running_) {
      return error_reply("daemon stopping");
    }
    jobs_.push_back(std::move(job));
  }
  const uint64_t one = 1;
  [[maybe_unused]] auto r = ::write(wake_.get(), &one, sizeof(one));
  if (fut.wait_for(kCommandTimeout) != std::future_status::ready) {
    return error_reply("bus thread did not answer");
  }
  return fut.get();
}

msgpack::Value Daemon::handle(const msgpack::Value& request) {
  const auto cmd = request.get("cmd") != nullptr ? request.get("cmd")->as_string() : std::nullopt;
  if (!cmd) {
    return error_reply("missing cmd");
  }
  try {
    return dispatch(*cmd, request);
  } catch (const std::exception& err) {
    return error_reply(err.what());
  }
}

msgpack::Value Daemon::dispatch(const std::string& cmd, const msgpack::Value& req) {
  if (cmd == "ping") {
    return msgpack::Map{{"ok", true},
                        {"pid", static_cast<int64_t>(::getpid())},
                        {"schema_version", static_cast<int64_t>(shm::kSchemaVersion)},
                        {"uptime_sec", static_cast<double>(monotonic_ns() - started_ns_) / 1e9}};
  }
  if (cmd == "stats") {
    const auto* r = req.get("reset");
    const bool reset = r != nullptr && r->as_bool().value_or(false);
    return run_on_bus([this, reset] { return stats(reset); });
  }
  if (cmd == "set_rate") {
    return run_on_bus([this, req] { return set_rate(req); });
  }
  if (cmd == "reset_encoder_zero") {
    return run_on_bus([this] { return reset_encoder_zero(); });
  }
  if (cmd == "servo_off") {
    return run_on_bus([this, req] { return servo_off(req); });
  }
  if (cmd == "servo_set") {
    return run_on_bus([this, req] { return servo_set(req); });
  }
  if (cmd == "reset_imu_heading" || cmd == "recalibrate_imu") {
    const bool reset = cmd == "reset_imu_heading";
    return run_on_bus([this, reset]() -> msgpack::Value {
      if (!imu_) {
        return error_reply("imu not running");
      }
      if (reset) {
        imu_->integ.reset_heading();
        RS_INFO("imu heading reset to 0 (epoch %llu)", static_cast<unsigned long long>(imu_->integ.heading_epoch()));
      } else {
        imu_->integ.recalibrate_bias();
        RS_INFO("imu bias recalibration started (hold still ~%.0f s)",
                cfg_.imu.bias_samples / std::max(imu_->rate_hz, 1.0));
      }
      return msgpack::Map{{"ok", true}, {"heading_epoch", imu_->integ.heading_epoch()}};
    });
  }
  if (cmd == "flow_frame_start") {
    return run_on_bus([this] { return flow_frame_start(); });
  }
  if (cmd == "flow_frame_get") {
    return run_on_bus([this] { return flow_frame_get(); });
  }
  return error_reply("unknown cmd: " + cmd);
}

msgpack::Value Daemon::stats(bool reset) {
  msgpack::Array tasks;
  for (const auto& s : sched_.stats(reset)) {
    tasks.emplace_back(msgpack::Map{
        {"name", s.name},
        {"configured_hz", s.configured_hz},
        {"achieved_hz", s.achieved_hz},
        {"runs", static_cast<int64_t>(s.runs)},
        {"overruns", static_cast<int64_t>(s.overruns)},
        {"late_p50_us", s.late_p50_us},
        {"late_p99_us", s.late_p99_us},
        {"late_max_us", s.late_max_us},
        {"dur_p50_us", s.dur_p50_us},
        {"dur_p99_us", s.dur_p99_us},
        {"dur_max_us", s.dur_max_us},
        {"dur_mean_us", s.dur_mean_us},
        {"interval_mean_us", s.interval_mean_us},
        {"interval_p50_us", s.interval_p50_us},
        {"interval_p95_us", s.interval_p95_us},
        {"interval_p99_us", s.interval_p99_us},
        {"interval_max_us", s.interval_max_us},
        {"gaps_ge_2x", s.gaps_2x},
        {"window_sec", s.window_sec},
    });
  }
  return msgpack::Map{
      {"ok", true},
      {"tasks", std::move(tasks)},
      {"imu", imu_stats(reset)},
      {"camera", camera_stats(reset)},
      {"proximity", proximity_stats(reset)},
      {"distance_array", distance_array_stats(reset)},
      {"optical_flow", optical_flow_stats(reset)},
      {"errors", msgpack::Map{{"battery", static_cast<int64_t>(battery_ ? battery_->errors : 0)},
                              {"encoder", static_cast<int64_t>(encoder_ ? encoder_->errors : 0)},
                              {"imu", static_cast<int64_t>(imu_ ? imu_->errors : 0)},
                              {"servo", static_cast<int64_t>(servo_ ? servo_->errors : 0)},
                              {"proximity", static_cast<int64_t>(proximity_ ? proximity_->errors : 0)},
                              {"distance_array",
                               static_cast<int64_t>(distance_array_ ? distance_array_->errors : 0)},
                              {"optical_flow", static_cast<int64_t>(optical_flow_ ? optical_flow_->errors : 0)}}},
      {"servo_writes", static_cast<int64_t>(servo_ ? servo_->writes : 0)},
      {"servo_up", servo_ != nullptr},
  };
}

msgpack::Value Daemon::servo_off(const msgpack::Value& req) {
  if (!servo_) {
    return error_reply("servo board not running");
  }
  const auto channel = req.get("channel") != nullptr ? req.get("channel")->as_int() : std::nullopt;
  if (!channel.has_value() || channel.value_or(-1) < 0 ||
      static_cast<size_t>(channel.value_or(-1)) >= cfg_.servo.position_min.size()) {
    return error_reply("servo_off needs a configured channel");
  }
  // PCA9685 LEDn_OFF_H bit 4: full-off. The next servo_set clears it.
  const int err = servo_->dev.set_off_count(static_cast<int>(channel.value_or(-1)), 4096);
  if (err != 0) {
    ++servo_->errors;
    RS_WARN("servo off failed: %s", std::strerror(err));
    return error_reply(std::string("servo off: ") + std::strerror(err));
  }
  ++servo_->writes;
  RS_INFO("servo channel %lld off", static_cast<long long>(channel.value_or(-1)));
  return msgpack::Map{{"ok", true}};
}

msgpack::Value Daemon::servo_set(const msgpack::Value& req) {
  if (!servo_) {
    return error_reply("servo board not running");
  }
  const auto channel_arg = req.get("channel") != nullptr ? req.get("channel")->as_int() : std::nullopt;
  const auto position_arg = req.get("position") != nullptr ? req.get("position")->as_number() : std::nullopt;
  const ServoConfig& c = cfg_.servo;
  if (!channel_arg.has_value() || !position_arg.has_value() || !std::isfinite(position_arg.value())) {
    return error_reply("servo_set needs channel and position");
  }
  // Copied out of the optionals once: GCC's -Wmaybe-uninitialized (x86 CI) loses track of the
  // has_value() checks above when *optional is read again further down.
  const int64_t channel = channel_arg.value_or(-1);
  const double position = position_arg.value_or(0.0);
  if (channel < 0 || static_cast<size_t>(channel) >= c.position_min.size()) {
    return error_reply("servo channel " + std::to_string(channel) + " has no configured limits");
  }
  const auto ch = static_cast<size_t>(channel);
  const double applied = std::clamp(position, c.position_min[ch], c.position_max[ch]);
  const uint16_t off = pca_off_count(applied, c.pwm_hz, c.min_pulse_ms, c.max_pulse_ms);
  const int err = servo_->dev.set_off_count(static_cast<int>(ch), off);
  if (err != 0) {
    ++servo_->errors;
    if (servo_->fail_log.fail(cfg_.daemon.log_every_failure, servo_->errors)) {
      RS_WARN("servo write failed: %s (errors=%llu, in a row=%llu)", std::strerror(err),
              static_cast<unsigned long long>(servo_->errors),
              static_cast<unsigned long long>(servo_->fail_log.run));
    }
    return error_reply(std::string("servo write: ") + std::strerror(err));
  }
  servo_->fail_log.ok();
  ++servo_->writes;
  return msgpack::Map{{"ok", true},
                      {"position", applied},
                      {"clamped", applied != position},
                      {"off_count", static_cast<int64_t>(off)},
                      {"pulse_us", static_cast<double>(off) * 1e6 / c.pwm_hz / 4096.0}};
}

msgpack::Value Daemon::imu_stats(bool reset) {
  if (!imu_) {
    return nullptr;
  }
  Imu& m = *imu_;
  const int64_t now = monotonic_ns();
  const double window = static_cast<double>(now - m.window_start_ns) / 1e9;
  msgpack::Value out = msgpack::Map{
      {"mode", m.edge ? "interrupt" : "poll"},
      {"configured_hz", m.rate_hz},
      {"achieved_hz", window > 0.0 ? static_cast<double>(m.samples) / window : 0.0},
      {"samples", m.samples},
      {"edges", m.edges},
      {"coalesced", m.coalesced},
      {"not_ready", m.not_ready},
      {"gaps_ge_2x", m.gaps_2x},
      {"interval_mean_us", m.interval.mean_us()},
      {"interval_p50_us", m.interval.p_us(0.50)},
      {"interval_p95_us", m.interval.p_us(0.95)},
      {"interval_p99_us", m.interval.p_us(0.99)},
      {"interval_max_us", m.interval.max_us()},
      {"latency_p50_us", m.latency.p_us(0.50)},
      {"latency_p99_us", m.latency.p_us(0.99)},
      {"latency_max_us", m.latency.max_us()},
      {"read_mean_us", m.read.mean_us()},
      {"read_p50_us", m.read.p_us(0.50)},
      {"read_p99_us", m.read.p_us(0.99)},
      {"read_max_us", m.read.max_us()},
      {"bias_converged", m.integ.bias_converged()},
      {"window_sec", window},
  };
  if (reset) {
    m.window_start_ns = now;
    m.samples = m.edges = m.coalesced = m.not_ready = m.gaps_2x = 0;
    m.interval.clear();
    m.latency.clear();
    m.read.clear();
  }
  return out;
}

msgpack::Value Daemon::proximity_stats(bool reset) {
  if (!proximity_) {
    return nullptr;
  }
  msgpack::Map out;
  for (auto& side : proximity_->sides) {
    msgpack::Map m{
        {"running", side.dev != nullptr},
        {"readings", side.readings},
        {"not_ready", side.not_ready},
        {"errors", side.errors},
        {"recoveries", side.recoveries},
        {"stalls", side.stalls},
        {"read_mean_us", side.read.mean_us()},
        {"read_p50_us", side.read.p_us(0.50)},
        {"read_p99_us", side.read.p_us(0.99)},
        {"read_max_us", side.read.max_us()},
    };
    out.push_back(msgpack::Entry{side.name, std::move(m)});
    if (reset) {
      side.readings = side.not_ready = 0;
      side.read.clear();
    }
  }
  return out;
}

msgpack::Value Daemon::distance_array_stats(bool reset) {
  if (!distance_array_) {
    return nullptr;
  }
  DistanceArray& d = *distance_array_;
  const int64_t now = monotonic_ns();
  const double window = static_cast<double>(now - d.window_start_ns) / 1e9;
  msgpack::Value out = msgpack::Map{
      {"configured_hz", static_cast<double>(cfg_.distance_array.ranging_hz)},
      {"achieved_hz", window > 0.0 ? static_cast<double>(d.frames) / window : 0.0},
      {"frames", d.frames},
      {"checks", d.checks},
      {"errors", d.errors},
      {"recoveries", d.recoveries},
      {"gaps_ge_2x", d.gaps_2x},
      {"frame_bytes", static_cast<int64_t>(d.dev.frame_bytes())},
      {"interval_mean_us", d.interval.mean_us()},
      {"interval_p50_us", d.interval.p_us(0.50)},
      {"interval_p95_us", d.interval.p_us(0.95)},
      {"interval_p99_us", d.interval.p_us(0.99)},
      {"interval_max_us", d.interval.max_us()},
      {"read_mean_us", d.read.mean_us()},
      {"read_p50_us", d.read.p_us(0.50)},
      {"read_max_us", d.read.max_us()},
      {"check_mean_us", d.check.mean_us()},
      {"check_max_us", d.check.max_us()},
      {"window_sec", window},
  };
  if (reset) {
    d.window_start_ns = now;
    d.frames = d.checks = d.gaps_2x = 0;
    d.interval.clear();
    d.read.clear();
    d.check.clear();
  }
  return out;
}

msgpack::Value Daemon::camera_stats(bool reset) {
  if (!camera_) {
    return nullptr;
  }
  const CameraCapture::Stats s = camera_->stats(reset);
  return msgpack::Map{
      {"backend", s.backend},
      {"configured_fps", s.configured_fps},
      {"achieved_fps", s.achieved_fps},
      {"frames", s.frames},
      {"dropped", s.dropped},
      {"interval_p50_us", s.interval_p50_us},
      {"interval_p99_us", s.interval_p99_us},
      {"interval_max_us", s.interval_max_us},
      {"latency_p50_us", s.latency_p50_us},
      {"latency_p99_us", s.latency_p99_us},
      {"latency_max_us", s.latency_max_us},
      {"copy_p50_us", s.copy_p50_us},
      {"copy_p99_us", s.copy_p99_us},
      {"window_sec", s.window_sec},
      {"stalls", s.stalls},
      {"restart_failures", s.restart_failures},
  };
}

msgpack::Value Daemon::set_imu_rate(double hz) {
  // The chip's ODR is 1125 / (1 + div) for div 0-255, so 4.4 Hz to 1125 Hz; 0 stops reading.
  const double rate = hz > 0.0 ? std::clamp(hz, 4.4, 1125.0) : 0.0;
  if (rate > 0.0) {
    const int err = imu_->dev.configure_output_data_rate(rate);
    if (err != 0) {
      return error_reply(std::string("imu output data rate: ") + std::strerror(err));
    }
  }
  imu_->rate_hz = rate;
  if (!imu_->edge) {
    sched_.set_rate("imu", 2.0 * rate);
  }
  imu_->shm.region().header.rate_mhz.store(to_mhz(rate));
  return msgpack::Map{{"ok", true}, {"rate_hz", rate}};
}

msgpack::Value Daemon::set_rate(const msgpack::Value& req) {
  const auto stream = req.get("stream") != nullptr ? req.get("stream")->as_string() : std::nullopt;
  const auto hz = req.get("rate_hz") != nullptr ? req.get("rate_hz")->as_number() : std::nullopt;
  if (!stream || !hz || *hz < 0.0 || *hz > 2000.0) {
    return error_reply("set_rate needs stream and rate_hz in [0, 2000]");
  }
  if (*stream == "battery" && battery_) {
    // Same hard cap as SensorHub: the INA226 is never polled faster than 1 Hz.
    const double capped = *hz > 0.0 ? std::clamp(*hz, 0.05, 1.0) : 0.0;
    sched_.set_rate("battery", capped);
    battery_->filter.resize(capped);
    battery_->shm.region().header.rate_mhz.store(to_mhz(capped));
    return msgpack::Map{{"ok", true}, {"rate_hz", capped}};
  }
  if (*stream == "imu" && imu_) {
    return set_imu_rate(*hz);
  }
  if (*stream == "proximity" && proximity_) {
    sched_.set_rate("proximity", *hz);
    proximity_->shm.region().header.rate_mhz.store(to_mhz(*hz));
    return msgpack::Map{{"ok", true}, {"rate_hz", *hz}};
  }
  if (*stream == "optical_flow" && optical_flow_) {
    sched_.set_rate("optical_flow", *hz);
    optical_flow_->rate_hz = *hz;
    optical_flow_->shm.region().header.rate_mhz.store(optical_flow_->up ? to_mhz(*hz) : 0);
    return msgpack::Map{{"ok", true}, {"rate_hz", *hz}};
  }
  if (*stream == "encoder" && encoder_) {
    sched_.set_rate("encoder", *hz);
    encoder_->shm.region().header.rate_mhz.store(to_mhz(*hz));
    return msgpack::Map{{"ok", true}, {"rate_hz", *hz}};
  }
  return error_reply("no such stream running: " + *stream);
}

msgpack::Value Daemon::reset_encoder_zero() {
  if (!encoder_) {
    return msgpack::Map{{"ok", true}, {"sample", nullptr}};
  }
  // Software baseline only, as EncoderTracker.zero(): no bus traffic, so it cannot glitch.
  encoder_->counter.zero();
  const shm::EncoderSample s = encoder_->counter.sample(monotonic_ns());
  shm::publish(encoder_->shm.region(), s);
  return msgpack::Map{{"ok", true}, {"sample", encoder_dict(s)}};
}

void Daemon::bring_up_optical_flow() {
  const OpticalFlowConfig& c = cfg_.optical_flow;
  if (c.enable) {
    // Its waits (reset, register load: ~300 ms) keep the IMU and, once the loop runs, every other
    // sensor served, as the ToF waits do.
    optical_flow_ = std::make_unique<OpticalFlow>(
        cfg_, [this](std::chrono::microseconds d) { idle_for(std::chrono::duration_cast<std::chrono::nanoseconds>(d).count()); });
    optical_flow_->window_start_ns = monotonic_ns();
    optical_flow_->rate_hz = c.rate_hz;
    const int err = start_optical_flow();
    if (err == 0) {
      const Pmw3901Id& id = optical_flow_->dev->id();
      RS_INFO("optical_flow: PMW3901 on %s (id 0x%02X rev 0x%02X), %.1f Hz", c.device.c_str(), id.product_id,
              id.revision, c.rate_hz);
    } else {
      RS_ERROR("optical_flow: no PMW3901 on %s (%s); stream disabled, retrying every %.0f s", c.device.c_str(),
               optical_flow_->down_reason.c_str(), c.retry_sec);
      optical_flow_->retry_at_ns = monotonic_ns() + static_cast<int64_t>(c.retry_sec * 1e9);
    }
  }
  if (!c.enable) {
    // Off: no stream at all, not a stale one left by an earlier run with it on.
    ::shm_unlink(shm_name(cfg_.daemon.shm_prefix, shm::StreamTraits<shm::OpticalFlowSample>::kName).c_str());
  }
  // Scheduled even while the sensor is down: the task is what retries it.
  sched_.add("optical_flow", optical_flow_ ? c.rate_hz : 0.0, [this](int64_t now) { poll_optical_flow(now); });
}

int Daemon::start_optical_flow() {
  OpticalFlow& f = *optical_flow_;
  const OpticalFlowConfig& c = cfg_.optical_flow;
  f.up = false;
  if (!f.bus) {
    try {
      f.bus = open_spi_(c.device, c.speed_hz, static_cast<uint8_t>(c.mode));
    } catch (const std::exception& err) {
      f.down_reason = err.what();
      return ENODEV;
    }
    f.dev = std::make_unique<Pmw3901>(*f.bus, f.sleep_fn);
  }
  const int err = f.dev->start();
  if (err != 0) {
    char why[96];
    if (err == ENODEV) {
      (void)std::snprintf(why, sizeof why, "product id 0x%02X, expected 0x49: not wired, unpowered or wrong CS",
                          f.dev->id().product_id);
    } else {
      (void)std::snprintf(why, sizeof why, "%s", std::strerror(err));
    }
    f.down_reason = why;
    return err;
  }
  f.up = true;
  f.dead_streak = 0;
  f.last_t_ns = 0;
  f.gyro.clear();
  f.down_reason.clear();
  f.shm.region().header.rate_mhz.store(to_mhz(f.rate_hz));
  return 0;
}

void Daemon::poll_optical_flow(int64_t now_ns) {
  OpticalFlow& f = *optical_flow_;
  const OpticalFlowConfig& c = cfg_.optical_flow;
  const auto retry_ns = static_cast<int64_t>(c.retry_sec * 1e9);
  if (f.grabbing.load(std::memory_order_acquire)) {
    return;  // the snapshot worker owns the bus
  }
  if (f.grab_resync.exchange(false, std::memory_order_acq_rel)) {
    std::string state;
    std::string error;
    double secs = 0.0;
    {
      std::lock_guard lk(f.grab_mu);
      state = f.grab_state;
      error = f.grab_error;
      secs = static_cast<double>(f.grab_done_ns - f.grab_started_ns) / 1e9;
    }
    if (state == "done") {
      RS_INFO("optical_flow: frame snapshot done in %.1f s; tracking resumed", secs);
      f.dead_streak = 0;
      f.last_t_ns = 0;  // the gap is not one burst interval
      f.gyro.clear();
    } else {
      // The grab or the tracking reload after it failed: re-run the full start now.
      RS_WARN("optical_flow: frame snapshot failed after %.1f s (%s); restarting the sensor", secs, error.c_str());
      f.up = false;
      f.down_reason = "frame snapshot failed: " + error;
      f.retry_at_ns = now_ns;
    }
  }
  if (!f.up) {
    // A re-init waits ~300 ms; inside another task's wait it would nest a second level, so not there.
    if (now_ns < f.retry_at_ns || nested_) {
      return;
    }
    f.retry_at_ns = now_ns + retry_ns;
    if (start_optical_flow() == 0) {
      ++f.recoveries;
      RS_INFO("optical_flow back: PMW3901 on %s answering again (recoveries=%llu)", c.device.c_str(),
              static_cast<unsigned long long>(f.recoveries));
    } else {
      ++f.failed_starts;
    }
    return;
  }
  Pmw3901Sample b{};
  const int64_t t0 = monotonic_ns();
  int err = f.dev->read_motion(b);
  f.read.add(monotonic_ns() - t0);
  const bool dead = err == 0 && pmw3901_burst_is_dead(b);
  if (err != 0 || dead) {
    ++f.errors;
    if (f.fail_log.fail(cfg_.daemon.log_every_failure, f.errors)) {
      RS_WARN("optical_flow read failed: %s (errors=%llu, in a row=%llu)",
              dead ? "no answer (burst all zeros or all ones)" : std::strerror(err),
              static_cast<unsigned long long>(f.errors), static_cast<unsigned long long>(f.fail_log.run));
    }
    if (++f.dead_streak >= kOpticalFlowDeadStreak) {
      f.up = false;
      f.down_reason = dead ? "stopped answering" : std::strerror(err);
      f.retry_at_ns = now_ns + retry_ns;
      f.shm.region().header.rate_mhz.store(0);
      RS_WARN("optical_flow lost: %s for %d reads; no flow data until it answers, retrying every %.0f s",
              f.down_reason.c_str(),
              f.dead_streak, c.retry_sec);
    }
    return;
  }
  f.dead_streak = 0;
  f.fail_log.ok();
  ++f.reads;
  f.last = b;
  shm::publish(f.shm.region(), make_flow_sample(b, f.gyro, f.last_t_ns, f.errors, f.recoveries));
  f.last_t_ns = b.t_ns;
  f.gyro.clear();
}

msgpack::Value Daemon::flow_frame_start() {
  if (!optical_flow_) {
    return error_reply("optical flow not enabled");
  }
  OpticalFlow& f = *optical_flow_;
  if (!f.up || !f.bus) {
    return error_reply("optical flow sensor is down: " + f.down_reason);
  }
  if (f.grabbing.load(std::memory_order_acquire)) {
    return error_reply("a frame snapshot is already running");
  }
  if (f.grab_thread.joinable()) {
    f.grab_thread.join();  // the previous grab has finished (grabbing is false)
  }
  {
    std::lock_guard lk(f.grab_mu);
    f.grab_state = "running";
    f.grab_error.clear();
    f.grab_started_ns = monotonic_ns();
  }
  // Set on the bus thread, between polls, so no motion burst is in flight on the SPI bus.
  f.grabbing.store(true, std::memory_order_release);
  RS_INFO("optical_flow: frame snapshot started; flow paused for ~8 s");
  f.grab_thread = std::thread([&f] {
    Pmw3901 dev(*f.bus);  // plain sleeps: idle_for() belongs to the bus thread
    Pmw3901Frame frame{};
    const int rc = dev.capture_frame(frame);
    {
      std::lock_guard lk(f.grab_mu);
      f.grab_stats = dev.frame_stats();
      f.grab_done_ns = monotonic_ns();
      if (rc == 0) {
        f.grab_frame = frame;
        f.grab_state = "done";
      } else {
        f.grab_state = "failed";
        f.grab_error = std::strerror(rc);
      }
    }
    f.grab_resync.store(true, std::memory_order_release);
    f.grabbing.store(false, std::memory_order_release);
  });
  return msgpack::Map{{"ok", true}, {"state", "running"}};
}

msgpack::Value Daemon::flow_frame_get() {
  if (!optical_flow_) {
    return error_reply("optical flow not enabled");
  }
  OpticalFlow& f = *optical_flow_;
  std::lock_guard lk(f.grab_mu);
  const auto ms = [](int64_t ns) { return static_cast<double>(ns) / 1e6; };
  msgpack::Map m{{"ok", true}, {"state", f.grab_state}, {"error", f.grab_error}};
  if (f.grab_state == "done" || f.grab_state == "failed") {
    m.push_back({"sec", static_cast<double>(f.grab_done_ns - f.grab_started_ns) / 1e9});
    m.push_back({"age_sec", static_cast<double>(monotonic_ns() - f.grab_done_ns) / 1e9});
    m.push_back({"timing_ms", msgpack::Map{{"setup", ms(f.grab_stats.setup_ns)},
                                         {"ready", ms(f.grab_stats.ready_ns)},
                                         {"pixels", ms(f.grab_stats.pixels_ns)},
                                         {"restore", ms(f.grab_stats.restore_ns)}}});
  }
  if (f.grab_state == "done") {
    msgpack::Array px;
    px.reserve(f.grab_frame.size());
    for (const uint8_t v : f.grab_frame) {
      px.emplace_back(static_cast<int64_t>(v));
    }
    m.push_back({"width", static_cast<int64_t>(kPmw3901FrameSide)});
    m.push_back({"height", static_cast<int64_t>(kPmw3901FrameSide)});
    m.push_back({"pixels", std::move(px)});
  }
  return m;
}

msgpack::Value Daemon::optical_flow_stats(bool reset) {
  if (!optical_flow_) {
    return nullptr;  // not enabled in this robot's config
  }
  OpticalFlow& f = *optical_flow_;
  const int64_t now = monotonic_ns();
  msgpack::Map m{
      {"enabled", true},
      {"up", f.up},
      {"device", cfg_.optical_flow.device},
      {"reads", static_cast<int64_t>(f.reads)},
      {"errors", static_cast<int64_t>(f.errors)},
      {"recoveries", static_cast<int64_t>(f.recoveries)},
      {"failed_starts", static_cast<int64_t>(f.failed_starts)},
      {"product_id", static_cast<int64_t>(f.dev ? f.dev->id().product_id : 0)},
      {"squal", static_cast<int64_t>(f.last.squal)},
      {"shutter", static_cast<int64_t>(f.last.shutter)},
      {"down_reason", f.down_reason},
      {"frame_snapshot", f.grabbing.load(std::memory_order_acquire)},
      {"read_mean_us", f.read.mean_us()},
      {"read_max_us", f.read.max_us()},
      {"window_sec", static_cast<double>(now - f.window_start_ns) / 1e9},
  };
  if (reset) {
    f.read.clear();
    f.window_start_ns = now;
  }
  return m;
}

}  // namespace robosense
