// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "core/config.hpp"

#include <optional>
#include <set>
#include <stdexcept>
#include <string>

#define TOML_EXCEPTIONS 1
#include <toml.hpp>

namespace robosense {
namespace {

class Fail : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// Reads keys out of one TOML table and remembers which were used, so leftovers can be reported.
class Table {
 public:
  Table(const toml::table* t, std::string path) : t_(t), path_(std::move(path)) {}

  [[nodiscard]] bool present() const { return t_ != nullptr; }

  Table sub(const std::string& key) {
    used_.insert(key);
    const toml::table* child = t_ != nullptr ? t_->get_as<toml::table>(key) : nullptr;
    if (t_ != nullptr && t_->contains(key) && child == nullptr) {
      throw Fail(where(key) + ": expected a table");
    }
    return Table(child, path_.empty() ? key : path_ + "." + key);
  }

  void get(const std::string& key, bool& out) { read<bool>(key, out); }
  void get(const std::string& key, std::string& out) { read<std::string>(key, out); }

  void get(const std::string& key, double& out) {
    const toml::node* n = node(key);
    if (n == nullptr) {
      return;
    }
    if (auto v = n->value<double>()) {
      out = *v;  // toml++ converts integers to double here
      return;
    }
    throw Fail(where(key) + ": expected a number");
  }

  void get(const std::string& key, int& out, int64_t lo, int64_t hi) {
    int64_t v = out;
    get_int(key, v, lo, hi);
    out = static_cast<int>(v);
  }

  void get(const std::string& key, uint8_t& out, int64_t lo, int64_t hi) {
    int64_t v = out;
    get_int(key, v, lo, hi);
    out = static_cast<uint8_t>(v);
  }

  void get(const std::string& key, uint16_t& out, int64_t lo, int64_t hi) {
    int64_t v = out;
    get_int(key, v, lo, hi);
    out = static_cast<uint16_t>(v);
  }

  void get(const std::string& key, uint32_t& out, int64_t lo, int64_t hi) {
    int64_t v = out;
    get_int(key, v, lo, hi);
    out = static_cast<uint32_t>(v);
  }

  void get(const std::string& key, std::vector<int>& out) {
    const toml::node* n = node(key);
    if (n == nullptr) {
      return;
    }
    const toml::array* arr = n->as_array();
    if (arr == nullptr) {
      throw Fail(where(key) + ": expected an array of integers");
    }
    out.clear();
    for (const auto& e : *arr) {
      auto v = e.value<int64_t>();
      if (!v || *v < 0 || *v > 1023) {
        throw Fail(where(key) + ": expected CPU numbers");
      }
      out.push_back(static_cast<int>(*v));
    }
  }

  void get(const std::string& key, std::vector<std::pair<double, double>>& out) {
    const toml::node* n = node(key);
    if (n == nullptr) {
      return;
    }
    const toml::array* arr = n->as_array();
    if (arr == nullptr) {
      throw Fail(where(key) + ": expected an array of [volts, percent] pairs");
    }
    out.clear();
    for (const auto& e : *arr) {
      const toml::array* pair = e.as_array();
      std::optional<double> a;
      std::optional<double> b;
      if (pair != nullptr && pair->size() == 2) {
        a = (*pair)[0].value<double>();
        b = (*pair)[1].value<double>();
      }
      if (!a || !b) {
        throw Fail(where(key) + ": expected [volts, percent] pairs");
      }
      out.emplace_back(*a, *b);
    }
    for (size_t i = 1; i < out.size(); ++i) {
      if (out[i].first <= out[i - 1].first) {
        throw Fail(where(key) + ": volts must be strictly increasing");
      }
    }
  }

  // [index, sign], as config.IMU_ACCEL_AXIS_*.
  void get(const std::string& key, AxisSpec& out) {
    const toml::node* n = node(key);
    if (n == nullptr) {
      return;
    }
    const toml::array* arr = n->as_array();
    std::optional<int64_t> index;
    std::optional<double> sign;
    if (arr != nullptr && arr->size() == 2) {
      index = (*arr)[0].value_exact<int64_t>();
      sign = (*arr)[1].value<double>();
    }
    if (!index || !sign || *index < 0 || *index > 2 || (*sign != 1.0 && *sign != -1.0)) {
      throw Fail(where(key) + ": expected [axis 0-2, sign 1.0 or -1.0]");
    }
    out = AxisSpec{static_cast<int>(*index), *sign};
  }

  void get(const std::string& key, std::vector<double>& out) {
    const toml::node* n = node(key);
    if (n == nullptr) {
      return;
    }
    const toml::array* arr = n->as_array();
    if (arr == nullptr) {
      throw Fail(where(key) + ": expected an array of numbers");
    }
    out.clear();
    for (const auto& e : *arr) {
      auto v = e.value<double>();
      if (!v) {
        throw Fail(where(key) + ": expected an array of numbers");
      }
      out.push_back(*v);
    }
  }

  void finish() const {
    if (t_ == nullptr) {
      return;
    }
    for (const auto& [k, _] : *t_) {
      if (used_.count(std::string(k.str())) == 0) {
        throw Fail(where(std::string(k.str())) + ": unknown key");
      }
    }
  }

 private:
  [[nodiscard]] std::string where(const std::string& key) const {
    return path_.empty() ? key : path_ + "." + key;
  }

  const toml::node* node(const std::string& key) {
    used_.insert(key);
    return t_ != nullptr ? t_->get(key) : nullptr;
  }

  template <class V>
  void read(const std::string& key, V& out) {
    const toml::node* n = node(key);
    if (n == nullptr) {
      return;
    }
    auto v = n->value_exact<V>();
    if (!v) {
      throw Fail(where(key) + ": wrong type");
    }
    out = *v;
  }

  void get_int(const std::string& key, int64_t& out, int64_t lo, int64_t hi) {
    const toml::node* n = node(key);
    if (n == nullptr) {
      return;
    }
    auto v = n->value_exact<int64_t>();
    if (!v) {
      throw Fail(where(key) + ": expected an integer");
    }
    if (*v < lo || *v > hi) {
      throw Fail(where(key) + ": " + std::to_string(*v) + " out of range [" + std::to_string(lo) +
                 ", " + std::to_string(hi) + "]");
    }
    out = *v;
  }

  const toml::table* t_;
  std::string path_;
  std::set<std::string> used_;
};

void positive(double v, const char* what) {
  if (!(v > 0.0)) {
    throw Fail(std::string(what) + " must be > 0");
  }
}

void read_rate(Table& t, double& rate_hz, const char* what) {
  t.get("rate_hz", rate_hz);
  if (rate_hz < 0.0 || rate_hz > 2000.0) {
    throw Fail(std::string(what) + ".rate_hz out of range [0, 2000]");
  }
}

Config from_table(const toml::table& root) {
  Config c;
  Table top(&root, "");

  Table d = top.sub("daemon");
  d.get("i2c_bus", c.daemon.i2c_bus);
  d.get("shm_prefix", c.daemon.shm_prefix);
  d.get("socket_path", c.daemon.socket_path);
  d.get("other_cpus", c.daemon.other_cpus);
  d.get("log_every_failure", c.daemon.log_every_failure);
  Table bus = d.sub("bus");
  bus.get("cpus", c.daemon.bus.cpus);
  bus.get("fifo_priority", c.daemon.bus.fifo_priority, 0, 99);
  bus.finish();
  d.finish();

  Table b = top.sub("battery");
  b.get("enable", c.battery.enable);
  b.get("address", c.battery.address, 0x03, 0x77);
  read_rate(b, c.battery.rate_hz, "battery");
  b.get("shunt_ohms", c.battery.shunt_ohms);
  b.get("ina_config", c.battery.ina_config, 0, 0xFFFF);
  b.get("filter_window_sec", c.battery.filter_window_sec);
  b.get("cells_series", c.battery.cells_series, 1, 64);
  b.get("soc_curve_per_cell", c.battery.soc_curve_per_cell);
  b.get("voltage_full_v", c.battery.voltage_full_v);
  b.get("voltage_empty_v", c.battery.voltage_empty_v);
  b.finish();
  positive(c.battery.shunt_ohms, "battery.shunt_ohms");
  if (c.battery.filter_window_sec < 0.0) {
    throw Fail("battery.filter_window_sec must be >= 0");
  }
  if (c.battery.soc_curve_per_cell.size() == 1) {
    throw Fail("battery.soc_curve_per_cell needs at least two points");
  }

  Table e = top.sub("encoder");
  e.get("enable", c.encoder.enable);
  e.get("address", c.encoder.address, 0x03, 0x77);
  read_rate(e, c.encoder.rate_hz, "encoder");
  e.get("ticks_per_rev", c.encoder.ticks_per_rev);
  e.get("drive_diameter_mm", c.encoder.drive_diameter_mm);
  e.get("left_sign", c.encoder.left_sign, -1, 1);
  e.get("right_sign", c.encoder.right_sign, -1, 1);
  e.finish();
  positive(c.encoder.ticks_per_rev, "encoder.ticks_per_rev");
  positive(c.encoder.drive_diameter_mm, "encoder.drive_diameter_mm");
  if (c.encoder.left_sign == 0 || c.encoder.right_sign == 0) {
    throw Fail("encoder signs must be 1 or -1");
  }

  Table i = top.sub("imu");
  ImuConfig& m = c.imu;
  i.get("enable", m.enable);
  i.get("address", m.address, 0x03, 0x77);
  read_rate(i, m.rate_hz, "imu");
  i.get("gyro_lsb_per_dps", m.gyro_lsb_per_dps);
  i.get("accel_lsb_per_g", m.accel_lsb_per_g);
  i.get("bias_samples", m.bias_samples, 10, 1'000'000);
  i.get("gyro_deadband_dps", m.gyro_deadband_dps);
  i.get("heading_sign", m.heading_sign);
  i.get("yaw_scale_cw", m.yaw_scale_cw);
  i.get("yaw_scale_ccw", m.yaw_scale_ccw);
  i.get("max_abs_dt_sec", m.max_abs_dt_sec);
  i.get("int_enable", m.int_enable);
  i.get("int_gpio_chip", m.int_gpio_chip);
  i.get("int_gpio_line", m.int_gpio_line, 0, 1023);
  i.get("int_warn_after_sec", m.int_warn_after_sec);
  Table tilt = i.sub("tilt");
  tilt.get("enable", m.tilt.enable);
  tilt.get("axis_forward", m.tilt.axis_forward);
  tilt.get("axis_left", m.tilt.axis_left);
  tilt.get("axis_up", m.tilt.axis_up);
  tilt.get("upright_ref_raw", m.tilt.upright_ref_raw);
  tilt.get("tau_sec", m.tilt.tau_sec);
  tilt.get("gravity_tol_g", m.tilt.gravity_tol_g);
  tilt.get("upright_max_deg", m.tilt.upright_max_deg);
  tilt.get("tipped_min_deg", m.tilt.tipped_min_deg);
  tilt.get("hysteresis_deg", m.tilt.hysteresis_deg);
  tilt.get("inverted_min_deg", m.tilt.inverted_min_deg);
  tilt.get("dwell_sec", m.tilt.dwell_sec);
  tilt.get("unknown_after_sec", m.tilt.unknown_after_sec);
  tilt.get("fast_tau_sec", m.tilt.fast_tau_sec);
  tilt.finish();
  Table st = i.sub("stationary");
  st.get("enable", m.stationary.enable);
  st.get("gyro_std_dps", m.stationary.gyro_std_dps);
  st.get("accel_std_g", m.stationary.accel_std_g);
  st.get("variance_tau_sec", m.stationary.variance_tau_sec);
  st.get("enter_dwell_sec", m.stationary.enter_dwell_sec);
  st.get("exit_dwell_sec", m.stationary.exit_dwell_sec);
  st.get("deadband_dps", m.stationary.deadband_dps);
  st.get("bias_tau_sec", m.stationary.bias_tau_sec);
  st.get("bias_max_rate_dps_per_sec", m.stationary.bias_max_rate_dps_per_sec);
  st.get("recal_motion_sec", m.stationary.recal_motion_sec);
  st.get("recal_max_age_sec", m.stationary.recal_max_age_sec);
  st.finish();
  i.finish();
  positive(m.gyro_lsb_per_dps, "imu.gyro_lsb_per_dps");
  positive(m.accel_lsb_per_g, "imu.accel_lsb_per_g");
  positive(m.int_warn_after_sec, "imu.int_warn_after_sec");
  if (!m.tilt.upright_ref_raw.empty() && m.tilt.upright_ref_raw.size() != 3) {
    throw Fail("imu.tilt.upright_ref_raw needs 3 values");
  }
  const std::set<int> axes{m.tilt.axis_forward.index, m.tilt.axis_left.index, m.tilt.axis_up.index};
  if (axes.size() != 3) {
    throw Fail("imu.tilt axes must use each of 0, 1, 2 once");
  }

  Table sv = top.sub("servo");
  sv.get("enable", c.servo.enable);
  sv.get("address", c.servo.address, 0x03, 0x77);
  sv.get("pwm_hz", c.servo.pwm_hz);
  sv.get("min_pulse_ms", c.servo.min_pulse_ms);
  sv.get("max_pulse_ms", c.servo.max_pulse_ms);
  sv.get("position_min", c.servo.position_min);
  sv.get("position_max", c.servo.position_max);
  sv.finish();
  if (c.servo.pwm_hz < 24.0 || c.servo.pwm_hz > 1526.0) {
    throw Fail("servo.pwm_hz out of range [24, 1526]");
  }
  if (!(c.servo.min_pulse_ms > 0.0 && c.servo.min_pulse_ms < c.servo.max_pulse_ms)) {
    throw Fail("servo pulses need 0 < min_pulse_ms < max_pulse_ms");
  }
  if (c.servo.position_min.size() != c.servo.position_max.size() || c.servo.position_min.size() > 16) {
    throw Fail("servo.position_min and position_max need one entry per channel (at most 16)");
  }
  for (size_t ch = 0; ch < c.servo.position_min.size(); ++ch) {
    if (c.servo.position_min[ch] > c.servo.position_max[ch]) {
      throw Fail("servo channel " + std::to_string(ch) + ": position_min > position_max");
    }
  }

  Table cam = top.sub("camera");
  CameraConfig& k = c.camera;
  int width = static_cast<int>(k.width);
  int height = static_cast<int>(k.height);
  int frame_us = static_cast<int>(k.frame_duration_us);
  cam.get("enable", k.enable);
  cam.get("model", k.model);
  cam.get("width", width, 64, 4096);
  cam.get("height", height, 64, 4096);
  cam.get("frame_duration_us", frame_us, 1000, 1'000'000);
  cam.get("exposure_value", k.exposure_value);
  cam.get("buffer_count", k.buffer_count, 2, 32);
  cam.get("ring_slots", k.ring_slots, 2, 64);
  cam.get("cpus", k.cpus);
  cam.get("fifo_priority", k.fifo_priority, 0, 99);
  cam.get("stall_sec", k.stall_sec);
  cam.get("restart_timeout_sec", k.restart_timeout_sec);
  cam.finish();
  if (!(k.stall_sec >= 0.2 && k.stall_sec <= 60.0)) {
    throw Fail("camera stall_sec out of range [0.2, 60]");
  }
  if (!(k.restart_timeout_sec >= 1.0 && k.restart_timeout_sec <= 300.0)) {
    throw Fail("camera restart_timeout_sec out of range [1, 300]");
  }
  if (width % 8 != 0) {
    throw Fail("camera.width must be a multiple of 8");
  }
  k.width = static_cast<uint32_t>(width);
  k.height = static_cast<uint32_t>(height);
  k.frame_duration_us = frame_us;

  Table px = top.sub("proximity");
  ProximityConfig& p = c.proximity;
  px.get("enable", p.enable);
  read_rate(px, p.rate_hz, "proximity");
  px.get("timing_budget_ms", p.timing_budget_ms, 10, 200);
  px.get("xshut_gpio_chip", p.xshut_gpio_chip);
  px.get("left_xshut_line", p.left_xshut_line, 0, 1023);
  px.get("right_xshut_line", p.right_xshut_line, 0, 1023);
  px.get("left_address", p.left_address, 0x08, 0x77);
  px.get("right_address", p.right_address, 0x08, 0x77);
  px.get("settle_sec", p.settle_sec);
  px.get("stall_sec", p.stall_sec);
  px.finish();
  if (!(p.stall_sec >= 0.2 && p.stall_sec <= 60.0)) {
    throw Fail("proximity stall_sec out of range [0.2, 60]");
  }
  if (p.left_address == p.right_address || p.left_address == 0x29 || p.right_address == 0x29) {
    throw Fail("proximity addresses must differ from each other and from the 0x29 boot address");
  }
  if (p.left_xshut_line == p.right_xshut_line) {
    throw Fail("proximity XSHUT lines must differ");
  }

  Table da = top.sub("distance_array");
  DistanceArrayConfig& a = c.distance_array;
  da.get("enable", a.enable);
  da.get("address", a.address, 0x08, 0x77);
  da.get("xshut_gpio_chip", a.xshut_gpio_chip);
  da.get("xshut_line", a.xshut_line, 0, 1023);
  da.get("xshut_reset_high", a.xshut_reset_high);
  da.get("resolution", a.resolution, 16, 64);
  da.get("ranging_hz", a.ranging_hz, 1, 60);
  da.get("check_hz", a.check_hz);
  da.get("settle_sec", a.settle_sec);
  da.get("chunk_bytes", a.chunk_bytes, 16, 4096);
  da.finish();
  if (a.resolution != 16 && a.resolution != 64) {
    throw Fail("distance_array.resolution must be 16 (4x4) or 64 (8x8)");
  }
  if (a.address == 0x29) {
    throw Fail("distance_array.address must differ from the 0x29 boot address");
  }
  if (a.check_hz < 0.0 || a.check_hz > 200.0) {
    throw Fail("distance_array.check_hz out of range [0, 200]");
  }
  if (p.enable && a.enable &&
      (a.address == p.left_address || a.address == p.right_address)) {
    throw Fail("distance_array.address collides with a proximity address");
  }
  for (const double s : {p.settle_sec, a.settle_sec}) {
    if (s < 0.02 || s > 2.0) {
      throw Fail("settle_sec out of range [0.02, 2]");
    }
  }

  Table of = top.sub("optical_flow");
  OpticalFlowConfig& f = c.optical_flow;
  of.get("enable", f.enable);
  of.get("device", f.device);
  of.get("speed_hz", f.speed_hz, 100'000, 2'000'000);
  of.get("mode", f.mode, 0, 3);
  read_rate(of, f.rate_hz, "optical_flow");
  of.get("retry_sec", f.retry_sec);
  of.finish();
  if (f.enable && !(f.rate_hz >= 1.0 && f.rate_hz <= 500.0)) {
    throw Fail("optical_flow.rate_hz out of range [1, 500]");
  }
  if (!(f.retry_sec >= 1.0 && f.retry_sec <= 3600.0)) {
    throw Fail("optical_flow.retry_sec out of range [1, 3600]");
  }

  top.finish();
  return c;
}

}  // namespace

Config parse_config(std::string_view toml_text, const std::string& source_name) {
  try {
    return from_table(toml::parse(toml_text, source_name));
  } catch (const toml::parse_error& err) {
    throw std::runtime_error(source_name + ": " + std::string(err.description()) + " at line " +
                             std::to_string(err.source().begin.line));
  } catch (const Fail& err) {
    throw std::runtime_error(source_name + ": " + err.what());
  }
}

Config load_config_file(const std::string& path) {
  try {
    return from_table(toml::parse_file(path));
  } catch (const toml::parse_error& err) {
    throw std::runtime_error(path + ": " + std::string(err.description()) + " at line " +
                             std::to_string(err.source().begin.line));
  } catch (const Fail& err) {
    throw std::runtime_error(path + ": " + err.what());
  }
}

}  // namespace robosense
