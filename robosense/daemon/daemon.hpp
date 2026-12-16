// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// The bus-owner thread and everything it owns: the I2C bus, the sensors on it, their scheduler and
// their shared-memory streams. Commands from the socket thread are queued to it and run between
// sensor reads, so nothing else ever touches the bus or the sensor state.
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include "camera/camera.hpp"
#include "core/config.hpp"
#include "core/cpu_placement.hpp"
#include "core/msgpack.hpp"
#include "core/scheduler.hpp"
#include "core/shm_region.hpp"
#include "core/unique_fd.hpp"
#include "drivers/battery.hpp"
#include "core/stats.hpp"
#include "drivers/encoder.hpp"
#include "drivers/gpio_edge.hpp"
#include "drivers/i2c_bus.hpp"
#include "drivers/icm20948.hpp"
#include "drivers/imu_filters.hpp"
#include "drivers/optical_flow.hpp"
#include "drivers/pca9685.hpp"
#include "drivers/pmw3901.hpp"
#include "drivers/spi_bus.hpp"
#include "drivers/tof_io.hpp"
#include "drivers/vl53l4cd.hpp"
#include "drivers/vl53l5cx.hpp"

namespace robosense {

// ToF reset cooldowns. After kDistanceArrayMaxRecoveries failed resets in a row it stays in
// reset (off the bus) and is retried only every kDistanceArrayHeldRetryNs: a VL53L5CX that has locked
// up holds SDA low whenever it is released, and only a power cut clears it (2026-11-01: a reset
// every second dropped the IMU to ~153 Hz).
inline constexpr int64_t kTofRecoveryCooldownNs = 1'000'000'000;  // between resets of one ToF sensor
inline constexpr int kDistanceArrayMaxRecoveries = 3;
inline constexpr int64_t kDistanceArrayHeldRetryNs = 60'000'000'000;
int64_t distance_array_retry_ns(int failed_in_a_row);

// Opens the IMU data-ready line. Throws std::runtime_error saying why it could not.
using EdgeOpener = std::function<std::unique_ptr<EdgeLine>(const std::string& chip, int line)>;

std::unique_ptr<EdgeLine> open_gpio_edge(const std::string& chip, int line);

// Makes the camera backend; nullptr = none in this build.
using CameraFactory = std::function<std::unique_ptr<CameraBackend>()>;

// Claims a ToF XSHUT line as an output at `initial_high`. Throws std::runtime_error saying why not.
using OutputOpener =
    std::function<std::unique_ptr<OutputLine>(const std::string& chip, int line, bool initial_high)>;

std::unique_ptr<OutputLine> open_gpio_output(const std::string& chip, int line, bool initial_high);

// Opens the optical flow sensor's spidev node. Throws std::runtime_error saying why it could not.
using SpiOpener = std::function<std::unique_ptr<SpiBus>(const std::string& device, uint32_t speed_hz, uint8_t mode)>;

std::unique_ptr<SpiBus> open_linux_spi(const std::string& device, uint32_t speed_hz, uint8_t mode);

class Daemon {
 public:
  Daemon(Config cfg, std::unique_ptr<I2cBus> bus, CpuPlacement& cpu, EdgeOpener open_edge = open_gpio_edge,
         CameraFactory make_camera = make_default_camera, OutputOpener open_output = open_gpio_output,
         SpiOpener open_spi = open_linux_spi);
  ~Daemon();
  Daemon(const Daemon&) = delete;
  Daemon& operator=(const Daemon&) = delete;

  void start();
  void stop();

  // Command entry point (socket thread). Runs on the bus thread and returns its reply map.
  msgpack::Value handle(const msgpack::Value& request);

 private:
  using Job = std::packaged_task<msgpack::Value()>;

  // Which failed reads get a WARN line. By default the first failure and then one in kEvery of the
  // sensor's total (`errors`, already counted). With daemon.log_every_failure: every failure that
  // follows a good read and the next ones in the same run up to kBurst, then one in kEvery of the run,
  // so each isolated bus glitch is logged and a sensor that stays dead does not flood the journal.
  // ok() on each good read ends the run.
  struct FailLog {
    static constexpr uint64_t kBurst = 5;
    static constexpr uint64_t kEvery = 20;
    uint64_t run = 0;  // failures in a row
    bool fail(bool every, uint64_t errors) {
      ++run;
      if (!every) {
        return errors % kEvery == 1;
      }
      return run <= kBurst || run % kEvery == 0;
    }
    void ok() { run = 0; }
  };

  struct Battery {
    explicit Battery(const Config& cfg, I2cBus& bus)
        : ina(bus, cfg.battery.address, cfg.battery.shunt_ohms), filter(cfg.battery), shm(cfg.daemon.shm_prefix) {}
    Ina226 ina;
    BatteryFilter filter;
    ShmWriter<shm::BatterySample> shm;
    uint64_t errors = 0;
    FailLog fail_log;
  };

  struct Encoder {
    explicit Encoder(const Config& cfg, I2cBus& bus)
        : dev(bus, cfg.encoder.address), counter(cfg.encoder), shm(cfg.daemon.shm_prefix) {}
    QwiicEncoder dev;
    EncoderCounter counter;
    ShmWriter<shm::EncoderSample> shm;
    uint64_t errors = 0;
    FailLog fail_log;
  };

  // ICM20948. With `edge` the bus thread reads it on every data-ready interrupt, ahead of any
  // scheduled task; without, the scheduler polls it at twice the output data rate.
  struct Imu {
    explicit Imu(const Config& cfg, I2cBus& bus)
        : dev(bus, cfg.imu.address), integ(cfg.imu), shm(cfg.daemon.shm_prefix), tips(cfg.daemon.shm_prefix) {}
    Icm20948 dev;
    ImuIntegrator integ;
    ShmWriter<shm::ImuSample> shm;
    ShmWriter<shm::TipEvent> tips;
    std::unique_ptr<EdgeLine> edge;
    double rate_hz = 0.0;  // output data rate; 0 = stopped
    uint64_t errors = 0;
    FailLog fail_log;
    // stats window
    int64_t window_start_ns = 0;
    uint64_t samples = 0;
    uint64_t edges = 0;
    uint64_t coalesced = 0;  // edges that arrived while an earlier one was still unread
    uint64_t not_ready = 0;
    uint64_t gaps_2x = 0;    // sample intervals >= 2x the nominal period
    int64_t last_t_ns = 0;
    int64_t last_edge_ns = 0;
    int64_t last_warn_ns = 0;
    History interval;
    History latency;  // edge -> read complete
    History read;     // bus time of data_ready + read_agmt
  };

  struct Servo {
    Servo(const Config& cfg, I2cBus& bus) : dev(bus, cfg.servo.address) {}
    Pca9685 dev;
    uint64_t writes = 0;
    uint64_t errors = 0;
    FailLog fail_log;
  };

  // The VL53L4CD floor pair. Each sensor keeps its last reading between new measurements, as
  // SensorHub.refresh_proximity_now()'s cache does.
  struct Proximity {
    struct Side {
      const char* name = "";
      uint8_t address = 0;
      std::unique_ptr<OutputLine> xshut;  // low = shutdown
      std::unique_ptr<Vl53l4cd> dev;      // null while down (its last reset failed)
      bool active = false;                // came up at bring-up: polled, and reset when failing
      bool recovering = false;            // reset pending or under way (recover_proximity)
      shm::ProximityReadingShm last{};
      int error_streak = 0;
      int64_t not_before_ns = 0;  // reset cooldown
      int64_t last_ready_ns = 0;  // last new measurement, or the last bring-up
      uint64_t errors = 0;
      FailLog fail_log;
      uint64_t recoveries = 0;
      uint64_t stalls = 0;  // resets because no new measurement came for proximity.stall_sec
      uint64_t readings = 0;
      uint64_t not_ready = 0;
      History read;  // bus time of one sensor's read
    };
    explicit Proximity(const Config& cfg) : shm(cfg.daemon.shm_prefix) {}
    TofIo io;
    std::array<Side, 2> sides;  // shm::kProximityLeft, kProximityRight
    ShmWriter<shm::ProximitySample> shm;
    uint64_t errors = 0;
  };

  // The VL53L5CX 8x8: polled for data-ready at check_hz, read when a frame is there.
  struct DistanceArray {
    explicit DistanceArray(const Config& cfg) : dev(io), shm(cfg.daemon.shm_prefix) {}
    TofIo io;  // before dev, which keeps a reference to it
    std::unique_ptr<OutputLine> xshut;
    Vl53l5cx dev;
    ShmWriter<shm::DistanceArraySample> shm;
    int error_streak = 0;
    int64_t not_before_ns = 0;  // recovery cooldown
    int failed_recoveries = 0;  // in a row; at kDistanceArrayMaxRecoveries it is held off the bus
    uint64_t errors = 0;
    uint64_t recoveries = 0;
    // stats window
    int64_t window_start_ns = 0;
    uint64_t frames = 0;
    uint64_t checks = 0;
    uint64_t gaps_2x = 0;
    int64_t last_frame_ns = 0;
    History interval;
    History read;   // frame read + decode
    History check;  // a data-ready poll that found nothing
  };

  // The PMW3901 on SPI: its own bus, so nothing on I2C waits on it beyond the ~0.2 ms burst. Polled at
  // optical_flow.rate_hz; a missing or lost sensor (no SPI error is possible, so a burst of all zeros or
  // all ones) leaves the stream disabled and is re-initialised every retry_sec.
  struct OpticalFlow {
    OpticalFlow(const Config& cfg, Pmw3901::Sleeper sleep)
        : gyro(cfg.imu), shm(cfg.daemon.shm_prefix), sleep_fn(std::move(sleep)) {}
    OpticalFlow(const OpticalFlow&) = delete;
    OpticalFlow& operator=(const OpticalFlow&) = delete;
    ~OpticalFlow() {
      if (grab_thread.joinable()) {
        grab_thread.join();  // a grab in progress ends within its timeout
      }
    }
    std::unique_ptr<SpiBus> bus;   // null until the device node opens
    std::unique_ptr<Pmw3901> dev;  // over *bus
    FlowGyro gyro;                 // IMU rotation since the last published burst
    ShmWriter<shm::OpticalFlowSample> shm;
    Pmw3901::Sleeper sleep_fn;
    double rate_hz = 0.0;  // scheduled poll rate (set_rate changes it)
    bool up = false;
    int dead_streak = 0;
    int64_t retry_at_ns = 0;
    int64_t last_t_ns = 0;  // last published burst; 0 = none since bring-up
    std::string down_reason;
    Pmw3901Sample last{};
    uint64_t reads = 0;
    uint64_t errors = 0;
    uint64_t recoveries = 0;
    uint64_t failed_starts = 0;
    FailLog fail_log;
    int64_t window_start_ns = 0;
    History read;  // one motion burst

    // Raw-frame snapshot (flow_frame_start / flow_frame_get). While `grabbing`, a worker thread owns the
    // SPI bus for the 7-9 s grab; the poll task leaves the chip alone and publishes nothing, so readers
    // see stale flow and carry travel on the encoders.
    std::atomic<bool> grabbing{false};
    std::atomic<bool> grab_resync{false};  // set by the worker when done; the poll task restarts its stream
    std::thread grab_thread;
    std::mutex grab_mu;  // guards the grab_* fields below
    std::string grab_state = "none";  // none | running | done | failed
    std::string grab_error;
    Pmw3901Frame grab_frame{};
    Pmw3901FrameStats grab_stats;
    int64_t grab_started_ns = 0;
    int64_t grab_done_ns = 0;
  };

  void start_camera();
  void bring_up();
  void claim_tof_lines();
  void bring_up_distance_array();
  void bring_up_proximity();
  int start_distance_array();
  int start_proximity_side(Proximity::Side& side);
  void poll_proximity(int64_t now_ns);
  void recover_proximity(int64_t now_ns);
  void poll_distance_array(int64_t now_ns);
  void publish_distance_error(int64_t now_ns);
  void idle_for(int64_t ns);
  void serve_others();
  void bring_up_imu();
  void bring_up_servo();
  void bring_up_optical_flow();
  int start_optical_flow();
  void poll_optical_flow(int64_t now_ns);
  msgpack::Value flow_frame_start();
  msgpack::Value flow_frame_get();
  msgpack::Value optical_flow_stats(bool reset);
  void bus_loop();
  void service_imu_edges();
  void poll_imu(std::optional<int64_t> edge_ns);
  void check_imu_silence(int64_t now_ns);
  void poll_battery(int64_t now_ns);
  void poll_encoder(int64_t now_ns);
  void heartbeat(int64_t now_ns);
  msgpack::Value run_on_bus(std::function<msgpack::Value()> fn);
  msgpack::Value dispatch(const std::string& cmd, const msgpack::Value& req);
  msgpack::Value stats(bool reset);
  msgpack::Value set_rate(const msgpack::Value& req);
  msgpack::Value reset_encoder_zero();
  msgpack::Value imu_stats(bool reset);
  msgpack::Value set_imu_rate(double hz);
  msgpack::Value servo_set(const msgpack::Value& req);
  msgpack::Value servo_off(const msgpack::Value& req);
  msgpack::Value camera_stats(bool reset);
  msgpack::Value proximity_stats(bool reset);
  msgpack::Value distance_array_stats(bool reset);

  Config cfg_;
  std::unique_ptr<I2cBus> bus_;
  CpuPlacement& cpu_;
  EdgeOpener open_edge_;
  CameraFactory make_camera_;
  OutputOpener open_output_;
  SpiOpener open_spi_;
  Scheduler sched_;
  std::unique_ptr<Battery> battery_;
  std::unique_ptr<Encoder> encoder_;
  std::unique_ptr<Imu> imu_;
  std::unique_ptr<Servo> servo_;
  std::unique_ptr<CameraCapture> camera_;  // its own completion thread; not on the bus
  std::unique_ptr<Proximity> proximity_;
  std::unique_ptr<DistanceArray> distance_array_;
  std::unique_ptr<OpticalFlow> optical_flow_;
  // XSHUT lines claimed before any bring-up so nothing sits on 0x29 by accident. Moved into
  // proximity_ / distance_array_ when those come up; held here (at shutdown / reset) otherwise.
  std::array<std::unique_ptr<OutputLine>, 2> proximity_xshut_;
  std::unique_ptr<OutputLine> distance_array_xshut_;
  int64_t started_ns_ = 0;
  bool nesting_ok_ = false;     // the scheduler loop is running: ToF waits may run the other tasks
  bool nested_ = false;         // inside such a nested run
  bool tof_recovering_ = false;  // a ToF reset is under way; another must not put a second sensor on 0x29

  std::thread thread_;
  std::atomic<bool> running_{false};
  UniqueFd wake_;  // eventfd: a job was queued or stop() was called
  std::mutex jobs_mu_;
  std::deque<Job> jobs_;
};

}  // namespace robosense
