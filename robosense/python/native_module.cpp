// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// robosense_py._native: read-only access to robosensed's shared-memory streams.
//
// Samples come back as dicts with the same keys SensorHub's snapshot has today, so callers that
// read `latest_battery()` / `latest_encoder()` / `latest_imu()` dicts do not change.
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <memory>
#include <string>
#include <variant>
#include <vector>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>

#include "core/clock.hpp"
#include "core/shm_region.hpp"
#include "robosense/frame_ring.hpp"
#include "robosense/shm_layout.hpp"

namespace nb = nanobind;
using namespace nb::literals;

namespace robosense {
namespace {

double secs(int64_t ns) { return static_cast<double>(ns) / 1e9; }

nb::dict to_dict(const shm::BatterySample& s) {
  nb::dict d;
  d["ts"] = secs(s.t_ns);
  d["voltage_v"] = s.voltage_v;
  d["voltage_raw_v"] = s.voltage_raw_v;
  d["current_a"] = s.current_a;
  d["power_w"] = s.power_w;
  d["percent"] = std::isnan(s.percent) ? nb::none() : nb::cast(s.percent);
  d["valid"] = s.valid != 0;
  return d;
}

nb::dict to_dict(const shm::EncoderSample& s) {
  nb::dict d;
  d["ts"] = secs(s.t_ns);
  d["left_ticks"] = s.left_ticks;
  d["right_ticks"] = s.right_ticks;
  d["left_inches"] = s.left_in;
  d["right_inches"] = s.right_in;
  d["avg_inches"] = (s.left_in + s.right_in) / 2.0;
  d["avg_abs_inches"] = (std::abs(s.left_in) + std::abs(s.right_in)) / 2.0;
  d["left_raw_word"] = s.left_raw_word;
  d["right_raw_word"] = s.right_raw_word;
  d["left_raw_signed"] = static_cast<int16_t>(s.left_raw_word);
  d["right_raw_signed"] = static_cast<int16_t>(s.right_raw_word);
  return d;
}

nb::dict to_dict(const shm::OpticalFlowSample& s) {
  nb::dict d;
  d["ts"] = secs(s.t_ns);
  d["dt"] = s.dt;
  d["dx"] = s.dx;
  d["dy"] = s.dy;
  d["squal"] = s.squal;
  d["shutter"] = s.shutter;
  d["raw_sum"] = s.raw_sum;
  d["raw_max"] = s.raw_max;
  d["raw_min"] = s.raw_min;
  d["motion"] = s.motion != 0;
  d["surface_ok"] = s.surface_ok != 0;
  d["gyro_yaw_rad"] = s.gyro_yaw_rad;
  d["gyro_samples"] = s.gyro_samples;
  d["error_count"] = s.error_count;
  d["recoveries"] = s.recoveries;
  return d;
}

// drivers/tilt.py TIP_CODES, inverted.
const char* tip_state_name(int32_t code) {
  static constexpr std::array<const char*, 8> kNames{"unknown",  "upright",   "tilted",     "on_back",
                                                     "on_front", "left_side", "right_side", "inverted"};
  return code >= -1 && code <= 6 ? kNames[static_cast<size_t>(code) + 1] : "unknown";
}

// ICM20948Reader.latest(): raw registers, bias, heading, and the tilt / stationary state when
// those are enabled.
nb::dict to_dict(const shm::ImuSample& s) {
  nb::dict d;
  d["ts"] = secs(s.t_ns);
  d["dt"] = s.dt;
  d["ax"] = s.ax;
  d["ay"] = s.ay;
  d["az"] = s.az;
  d["gx"] = s.gx;
  d["gy"] = s.gy;
  d["gz"] = s.gz;
  d["mx"] = s.mx;
  d["my"] = s.my;
  d["mz"] = s.mz;
  d["gz_bias_raw"] = s.gz_bias_raw;
  d["heading_deg"] = s.heading_deg;
  d["heading_deg_total"] = s.heading_deg_total;
  d["heading_epoch"] = s.heading_epoch;
  d["error_count"] = s.error_count;
  d["bias_count"] = s.bias_count;
  d["bias_converged"] = s.bias_converged != 0;
  d["read_done_ts"] = secs(s.read_done_ns);
  if ((s.features & shm::kImuHasTilt) != 0) {
    d["tip_state"] = tip_state_name(s.tip_code);
    d["tip_code"] = s.tip_code;
    d["tilt_deg"] = s.tilt_deg;
    d["tip_ok"] = s.tip_ok != 0;
    d["tip_held_sec"] = s.tip_held_sec;
    d["tip_fx"] = s.tip_fx;
    d["tip_fy"] = s.tip_fy;
    d["tip_fz"] = s.tip_fz;
    d["fast_tilt_deg"] = s.fast_tilt_deg;
    d["fast_tilt_ok"] = s.fast_tilt_ok != 0;
    d["fast_fx"] = s.fast_fx;
    d["fast_fy"] = s.fast_fy;
    d["fast_fz"] = s.fast_fz;
  }
  if ((s.features & shm::kImuHasStationary) != 0) {
    d["stationary"] = s.stationary != 0;
    d["stationary_gyro_std_dps"] = s.stationary_gyro_std_dps;
    d["stationary_accel_std_g"] = s.stationary_accel_std_g;
    d["bias_stale_sec"] = s.bias_stale_sec;
    d["bias_needs_recal"] = s.bias_needs_recal != 0;
  }
  return d;
}

// TiltTracker._commit()'s transition record.
nb::dict to_dict(const shm::TipEvent& e) {
  nb::dict d;
  d["ts"] = secs(e.t_ns);
  d["from"] = tip_state_name(e.from_code);
  d["to"] = tip_state_name(e.to_code);
  d["tilt_deg"] = e.tilt_deg;
  d["held_sec"] = e.held_sec;
  d["fx"] = e.fx;
  d["fy"] = e.fy;
  d["fz"] = e.fz;
  return d;
}

// SensorHub.latest_proximity(): the nearest valid floor sensor's reading at the top level (the
// first one when none is valid), every sensor under "sensors". None before any reading.
nb::object to_dict(const shm::ProximitySample& s) {
  static constexpr std::array<const char*, 2> kNames{"left", "right"};
  nb::dict sensors;
  nb::object best = nb::none();
  double best_cm = -1.0;  // < 0: the best so far has no valid distance
  for (size_t i = 0; i < kNames.size(); ++i) {
    const shm::ProximityReadingShm& r = s.sensors[i];
    if (r.t_ns == 0) {
      continue;
    }
    nb::dict d;
    d["ts"] = secs(r.t_ns);
    d["distance_cm"] = r.distance_cm;
    d["status"] = r.status;
    d["valid"] = r.valid != 0;
    d["sensor"] = kNames[i];
    sensors[kNames[i]] = d;
    const double cm = (r.valid != 0 && r.distance_cm >= 0.0) ? r.distance_cm : -1.0;
    if (best.is_none() || (cm >= 0.0 && (best_cm < 0.0 || cm < best_cm))) {
      best = d;
      best_cm = cm;
    }
  }
  if (best.is_none()) {
    return nb::none();
  }
  nb::dict out;
  for (auto [k, v] : nb::cast<nb::dict>(best)) {
    out[k] = v;
  }
  out["sensors"] = sensors;
  out["poll_ts"] = secs(s.t_ns);
  out["error_count"] = s.error_count;
  return out;
}

// SensorHub.latest_distance_array().
nb::dict to_dict(const shm::DistanceArraySample& s) {
  nb::list dist;
  nb::list status;
  const int zones = std::clamp(s.zones, 0, 64);
  for (int z = 0; z < zones; ++z) {
    dist.append(s.distance_mm[z]);
    status.append(s.target_status[z]);
  }
  nb::dict d;
  d["ts"] = secs(s.t_ns);
  d["distance_mm"] = dist;
  d["target_status"] = status;
  d["valid"] = s.valid != 0;
  d["valid_zones"] = s.valid_zones;
  d["min_distance_mm"] = s.min_distance_mm;
  d["max_distance_mm"] = s.max_distance_mm;
  d["resolution"] = s.resolution;
  d["sensor"] = "vl53l5cx";
  d["error_count"] = s.error_count;
  return d;
}

class StreamReader {
 public:
  StreamReader(const std::string& stream, const std::string& prefix) : stream_(stream) {
    if (stream == shm::StreamTraits<shm::BatterySample>::kName) {
      reader_ = std::make_unique<Typed<shm::BatterySample>>(prefix);
    } else if (stream == shm::StreamTraits<shm::EncoderSample>::kName) {
      reader_ = std::make_unique<Typed<shm::EncoderSample>>(prefix);
    } else if (stream == shm::StreamTraits<shm::ImuSample>::kName) {
      reader_ = std::make_unique<Typed<shm::ImuSample>>(prefix);
    } else if (stream == shm::StreamTraits<shm::TipEvent>::kName) {
      reader_ = std::make_unique<Typed<shm::TipEvent>>(prefix);
    } else if (stream == shm::StreamTraits<shm::ProximitySample>::kName) {
      reader_ = std::make_unique<Typed<shm::ProximitySample>>(prefix);
    } else if (stream == shm::StreamTraits<shm::DistanceArraySample>::kName) {
      reader_ = std::make_unique<Typed<shm::DistanceArraySample>>(prefix);
    } else if (stream == shm::StreamTraits<shm::OpticalFlowSample>::kName) {
      reader_ = std::make_unique<Typed<shm::OpticalFlowSample>>(prefix);
    } else {
      throw nb::value_error(("unknown stream: " + stream).c_str());
    }
  }

  nb::object latest() const {
    return std::visit(
        [](const auto& r) -> nb::object {
          auto p = shm::read_latest(r->region());
          return p ? nb::object(to_dict(p->value)) : nb::none();
        },
        reader_);
  }

  // (samples oldest first, new cursor, samples lost to ring overwrite)
  nb::tuple since(uint64_t cursor) const {
    return std::visit(
        [cursor](const auto& r) -> nb::tuple {
          using T = typename std::remove_reference_t<decltype(*r)>::Sample;
          std::vector<shm::Payload<T>> got;
          uint64_t lost = 0;
          const uint64_t next = shm::read_since(r->region(), cursor, got, lost);
          nb::list out;
          for (const auto& p : got) {
            out.append(to_dict(p.value));
          }
          return nb::make_tuple(out, next, lost);
        },
        reader_);
  }

  [[nodiscard]] uint64_t published() const {
    return header().published.load(std::memory_order_acquire);
  }

  [[nodiscard]] double heartbeat_age_sec() const {
    const int64_t hb = header().heartbeat_ns.load(std::memory_order_relaxed);
    return hb == 0 ? INFINITY : secs(monotonic_ns() - hb);
  }

  [[nodiscard]] double rate_hz() const {
    return static_cast<double>(header().rate_mhz.load(std::memory_order_relaxed)) / 1000.0;
  }

  [[nodiscard]] int64_t writer_pid() const { return header().writer_pid.load(std::memory_order_relaxed); }
  [[nodiscard]] const std::string& stream() const { return stream_; }

 private:
  template <class T>
  struct Typed : ShmReader<T> {
    using Sample = T;
    using ShmReader<T>::ShmReader;
  };

  [[nodiscard]] const shm::Header& header() const {
    return std::visit([](const auto& r) -> const shm::Header& { return r->region().header; }, reader_);
  }

  std::string stream_;
  std::variant<std::unique_ptr<Typed<shm::BatterySample>>, std::unique_ptr<Typed<shm::EncoderSample>>,
               std::unique_ptr<Typed<shm::ImuSample>>, std::unique_ptr<Typed<shm::TipEvent>>,
               std::unique_ptr<Typed<shm::ProximitySample>>, std::unique_ptr<Typed<shm::DistanceArraySample>>,
               std::unique_ptr<Typed<shm::OpticalFlowSample>>>
      reader_;
};

// Read-only view of the camera frame ring. Frames are copied out (see frame_ring.hpp).
class FrameReader {
 public:
  explicit FrameReader(const std::string& prefix) {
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

  [[nodiscard]] uint64_t published() const { return ring_.header().published.load(std::memory_order_acquire); }
  [[nodiscard]] uint32_t width() const { return ring_.info().width; }
  [[nodiscard]] uint32_t height() const { return ring_.info().height; }
  [[nodiscard]] uint32_t slots() const { return ring_.info().slots; }
  [[nodiscard]] double heartbeat_age_sec() const {
    const int64_t hb = ring_.header().heartbeat_ns.load(std::memory_order_relaxed);
    return hb == 0 ? INFINITY : secs(monotonic_ns() - hb);
  }

  // (uint8 array height x width, metadata dict) for frame `index`, or None if it is no longer
  // (or not yet) in the ring.
  nb::object read(uint64_t index) const {
    const auto& fi = ring_.info();
    auto pixels = std::make_unique<uint8_t[]>(fi.frame_bytes);
    shm::FrameMeta meta{};
    bool ok = false;
    {
      nb::gil_scoped_release unlocked;
      ok = ring_.read(index, meta, pixels.get());
    }
    if (!ok) {
      return nb::none();
    }
    // The numpy array owns the buffer from here; the capsule frees it with the array.
    uint8_t* data = pixels.release();
    nb::capsule owner(data, [](void* q) noexcept { std::unique_ptr<uint8_t[]> drop(static_cast<uint8_t*>(q)); });
    nb::ndarray<nb::numpy, uint8_t, nb::ndim<2>> arr(data, {fi.height, fi.width}, owner);
    nb::dict d;
    d["index"] = index;
    d["ts"] = secs(meta.t_ns);
    d["done_ts"] = secs(meta.done_ns);
    d["exposure_us"] = meta.exposure_us >= 0 ? nb::cast(meta.exposure_us) : nb::none();
    d["analogue_gain"] = meta.analogue_gain > 0.0 ? nb::cast(meta.analogue_gain) : nb::none();
    d["sequence"] = meta.sensor_sequence;
    return nb::make_tuple(nb::cast(arr), d);
  }

  // The newest frame; retries once if the writer laps the slot mid-copy.
  nb::object latest() const {
    for (int i = 0; i < 3; ++i) {
      const uint64_t n = published();
      if (n == 0) {
        return nb::none();
      }
      nb::object got = read(n);
      if (!got.is_none()) {
        return got;
      }
    }
    return nb::none();
  }

 private:
  Mapping mapping_;
  shm::FrameRing ring_{nullptr};
};

}  // namespace
}  // namespace robosense

NB_MODULE(_native, m) {
  using robosense::StreamReader;
  m.attr("SCHEMA_VERSION") = robosense::shm::kSchemaVersion;
  m.def("monotonic", [] { return robosense::secs(robosense::monotonic_ns()); },
        "CLOCK_MONOTONIC seconds, the clock every sample's ts is on.");
  nb::class_<StreamReader>(m, "StreamReader")
      .def(nb::init<const std::string&, const std::string&>(), "stream"_a, "prefix"_a = "robosense",
           "Map /dev/shm/<prefix>.<stream> read-only. Raises if it is missing or its schema differs.")
      .def("latest", &StreamReader::latest, "Newest sample as a dict, or None if none was published.")
      .def("since", &StreamReader::since, "cursor"_a,
           "Samples after `cursor` still in the ring: (list of dicts, new cursor, lost count).")
      .def("published", &StreamReader::published, "Index of the newest sample (0 = none).")
      .def("heartbeat_age_sec", &StreamReader::heartbeat_age_sec,
           "Seconds since the writer's loop last ran (inf if it never did).")
      .def("rate_hz", &StreamReader::rate_hz, "Configured rate; 0 = stream disabled.")
      .def("writer_pid", &StreamReader::writer_pid)
      .def_prop_ro("stream", &StreamReader::stream);
  using robosense::FrameReader;
  nb::class_<FrameReader>(m, "FrameReader")
      .def(nb::init<const std::string&>(), "prefix"_a = "robosense",
           "Map /dev/shm/<prefix>.frames read-only. Raises if it is missing or its schema differs.")
      .def("published", &FrameReader::published, "Index of the newest frame (0 = none).")
      .def("read", &FrameReader::read, "index"_a,
           "(uint8 array height x width, metadata) for frame `index`, or None once it left the ring.")
      .def("latest", &FrameReader::latest, "The newest frame as read() returns it, or None.")
      .def("heartbeat_age_sec", &FrameReader::heartbeat_age_sec)
      .def_prop_ro("width", &FrameReader::width)
      .def_prop_ro("height", &FrameReader::height)
      .def_prop_ro("slots", &FrameReader::slots);
}
