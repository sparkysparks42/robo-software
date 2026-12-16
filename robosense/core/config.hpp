// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Per-robot daemon configuration, read from one TOML file (the repo's local/robosense.toml, started from
// config/<example>.toml). Unknown keys are an error so a typo cannot silently fall back to
// a default.
#pragma once

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace robosense {

struct BusThreadConfig {
  std::vector<int> cpus{3};
  int fifo_priority = 10;  // 0 = leave SCHED_OTHER
};

struct DaemonConfig {
  std::string i2c_bus = "/dev/i2c-1";
  std::string shm_prefix = "robosense";
  std::string socket_path;  // empty = $XDG_RUNTIME_DIR/robosense.sock, else /run/robosense/cmd.sock
  BusThreadConfig bus;
  std::vector<int> other_cpus{0, 1, 2};
  // false: a failed sensor read gets a WARN line the first time and then one in 20 of the sensor's total.
  // true: every failed read that follows a good one does (then one in 20 while it stays failed).
  bool log_every_failure = false;
};

struct BatteryConfig {
  bool enable = true;
  uint8_t address = 0x41;
  double rate_hz = 0.5;
  double shunt_ohms = 0.1;
  uint16_t ina_config = 0x4527;
  double filter_window_sec = 10.0;
  int cells_series = 10;
  // (volts per cell, percent), strictly increasing in volts: the NiMH pack's resting curve. An empty list in
  // the TOML = linear empty/full map.
  std::vector<std::pair<double, double>> soc_curve_per_cell{{1.00, 0.0}, {1.15, 10.0}, {1.23, 90.0}, {1.40, 100.0}};
  double voltage_full_v = 13.6;
  double voltage_empty_v = 10.5;
};

struct EncoderConfig {
  bool enable = true;
  uint8_t address = 0x73;
  double rate_hz = 50.0;
  double ticks_per_rev = 1860.0;
  double drive_diameter_mm = 53.10;
  int left_sign = -1;
  int right_sign = -1;
};

// (index into (ax, ay, az), sign): config.IMU_ACCEL_AXIS_*.
struct AxisSpec {
  int index = 0;
  double sign = 1.0;
};

// drivers/tilt.py TiltTracker; values are config.IMU_TILT_*.
struct TiltConfig {
  bool enable = true;
  AxisSpec axis_forward{0, 1.0};
  AxisSpec axis_left{1, 1.0};
  AxisSpec axis_up{2, 1.0};
  std::vector<double> upright_ref_raw;  // empty or 3 values
  double tau_sec = 0.5;
  double gravity_tol_g = 0.25;
  double upright_max_deg = 5.0;
  double tipped_min_deg = 46.0;
  double hysteresis_deg = 2.0;
  double inverted_min_deg = 145.0;
  double dwell_sec = 0.75;
  double unknown_after_sec = 3.0;
  // Fast tilt for the Python tilt safety stop (TILT_STOP_*): a second, lighter EMA on the same
  // de-rotated samples, published as fast_tilt_*. Classification above is untouched.
  double fast_tau_sec = 0.1;
};

// drivers/imu_stationary.py StationaryGate plus the reader's bias tracking; config.IMU_STATIONARY_*.
struct StationaryConfig {
  bool enable = true;
  double gyro_std_dps = 2.5;
  double accel_std_g = 0.02;
  double variance_tau_sec = 0.3;
  double enter_dwell_sec = 1.0;
  double exit_dwell_sec = 0.0;
  double deadband_dps = 7.0;  // IMU_STATIONARY_DEADBAND_DPS; < 0 = none
  double bias_tau_sec = 30.0;
  double bias_max_rate_dps_per_sec = 0.01;
  double recal_motion_sec = 120.0;
  double recal_max_age_sec = 600.0;
};

// ICM20948 at 0x69 and drivers/ICM20948.py ICM20948Reader; config.IMU_*.
struct ImuConfig {
  bool enable = true;
  uint8_t address = 0x69;
  double rate_hz = 225.0;  // output data rate; also the polling rate without the interrupt
  double gyro_lsb_per_dps = 131.0;
  double accel_lsb_per_g = 16384.0;
  int bias_samples = 2250;
  double gyro_deadband_dps = 0.08;
  double heading_sign = 1.0;
  double yaw_scale_cw = 1.0;
  double yaw_scale_ccw = 1.0;
  double max_abs_dt_sec = 0.2;
  bool int_enable = true;
  std::string int_gpio_chip = "pinctrl-rp1";  // gpiochip label (or /dev path)
  int int_gpio_line = 7;
  double int_warn_after_sec = 2.0;  // no edges this long -> warning
  TiltConfig tilt;
  StationaryConfig stationary;
};

// PCA9685 servo board; pi_servo_hat's pulse mapping and drivers/servo.py's raw clamps.
struct ServoConfig {
  bool enable = true;
  uint8_t address = 0x40;
  double pwm_hz = 50.0;
  double min_pulse_ms = 1.0;  // pulse at position 0
  double max_pulse_ms = 2.0;  // pulse at position 90
  // Per-channel position limits, indexed by channel. A request outside is clamped. Channels with
  // no entry are refused.
  std::vector<double> position_min{0.0, -40.0};  // tilt, pan
  std::vector<double> position_max{185.0, 130.0};
};

// Camera capture into the frame ring; vision/pipeline.py's configuration.
struct CameraConfig {
  bool enable = true;
  std::string model;  // libcamera Model property to pick (e.g. "ov9281"); empty = first camera
  uint32_t width = 640;  // multiple of 8
  uint32_t height = 400;
  int64_t frame_duration_us = 8000;  // FrameDurationLimits min = max (config.CAMERA_MAX_EXPOSURE_MS)
  double exposure_value = 0.0;       // ExposureValue control; 0 = not set
  int buffer_count = 6;
  int ring_slots = 8;
  std::vector<int> cpus{2};  // the thread libcamera completes requests on
  int fifo_priority = 5;
  double stall_sec = 2.0;  // no frame for this long: stop and restart the camera
  // A restart still running after this long is stuck (libcamera or the kernel camera driver blocked
  // forever, which an in-process restart cannot undo): the daemon exits and systemd starts a fresh one.
  double restart_timeout_sec = 10.0;
};

// The two downward VL53L4CD floor sensors; config.PROXIMITY_* and drivers/vl53l4cd.py. Both boot at
// 0x29, so each is released from shutdown (XSHUT high) and moved to its own address in turn.
struct ProximityConfig {
  bool enable = true;
  double rate_hz = 20.0;  // PROXIMITY_POLL_HZ
  int timing_budget_ms = 20;
  std::string xshut_gpio_chip = "pinctrl-rp1";
  int left_xshut_line = 21;  // PROXIMITY_LEFT_XSHUT_GPIO
  int right_xshut_line = 20;
  uint8_t left_address = 0x30;
  uint8_t right_address = 0x31;
  double settle_sec = 0.15;  // PROXIMITY_RECOVERY_SETTLE_SEC
  // A sensor that still answers on the bus but has reported no new measurement for this long is
  // reset like a failing one (a static discharge at the dock can stop its ranging without a bus error).
  double stall_sec = 1.0;
};

// The VL53L5CX 8x8 on the head; config.VL53L5CX_* and drivers/vl53l5cx.py.
struct DistanceArrayConfig {
  bool enable = true;
  uint8_t address = 0x32;
  std::string xshut_gpio_chip = "pinctrl-rp1";
  int xshut_line = 16;          // VL53L5CX_XSHUT_GPIO
  bool xshut_reset_high = true;  // this board pulls XSHUT down: high holds it in reset
  int resolution = 64;
  int ranging_hz = 5;
  double check_hz = 20.0;  // data-ready polls; one 4-byte read each
  double settle_sec = 0.15;  // VL53L5CX_RECOVERY_SETTLE_SEC
  int chunk_bytes = 32;  // longest single transfer (~0.9 ms at 400 kHz); the IMU is served between chunks
};

// The PMW3901 optical flow board on SPI0 (spidev through `dtoverlay=spi0-1cs,cs0_pin=27`). Off unless the
// robot's TOML turns it on. A sensor that is missing or stops answering leaves the stream disabled and is
// retried every retry_sec; nothing else in the daemon depends on it.
struct OpticalFlowConfig {
  bool enable = false;
  std::string device = "/dev/spidev0.0";
  uint32_t speed_hz = 2'000'000;
  int mode = 3;
  double rate_hz = 100.0;
  double retry_sec = 30.0;
};

struct Config {
  DaemonConfig daemon;
  BatteryConfig battery;
  EncoderConfig encoder;
  ImuConfig imu;
  ServoConfig servo;
  CameraConfig camera;
  ProximityConfig proximity;
  DistanceArrayConfig distance_array;
  OpticalFlowConfig optical_flow;
};

// Throws std::runtime_error with the file, key and reason on any problem.
Config load_config_file(const std::string& path);
Config parse_config(std::string_view toml_text, const std::string& source_name = "<string>");

}  // namespace robosense
