// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Shared-memory layout between robosensed (the only writer) and its readers (robosense_py).
//
// One POSIX shm region per stream, named "/<prefix>.<stream>". Each region is
//   Header | latest Slot | ring of kCapacity Slots
// and every Slot is a seqlock: the writer makes `seq` odd, writes the payload, makes it even.
// A reader copies the payload between two reads of `seq` and retries if they differ or are odd.
// The payload is copied one 64-bit word at a time through std::atomic_ref so the race the
// seqlock tolerates is a defined one (no data race in the C++ sense; TSan-clean).
//
// The ring holds every sample, so a consumer that needs all of them (the IMU integrator) calls
// since(cursor); everything else reads `latest`. Ring slot `index` says which sample it holds, so
// a reader that falls more than kCapacity behind sees the gap instead of a wrong sample.
//
// Changing any struct here is a schema change: bump kSchemaVersion. The static_asserts pin sizes
// and offsets so an accidental change fails the build instead of corrupting readers.
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string_view>
#include <type_traits>
#include <vector>

namespace robosense::shm {

inline constexpr uint32_t kMagic = 0x534E5352;  // "RSNS" read little-endian
inline constexpr uint32_t kSchemaVersion = 5;  // 5: OpticalFlowSample drops gyro_roll/pitch_rad

static_assert(std::atomic<uint64_t>::is_always_lock_free);
static_assert(std::atomic<int64_t>::is_always_lock_free);

enum class StreamId : uint32_t {
  kBattery = 1,
  kEncoder = 2,
  kImu = 3,
  kTip = 4,
  // 5 is the camera frame ring (frame_ring.hpp).
  kProximity = 6,
  kDistanceArray = 7,
  kOpticalFlow = 8,
};

// ---- payloads (CLOCK_MONOTONIC nanoseconds, same clock as Python's time.monotonic()) ----------

struct BatterySample {
  int64_t t_ns;
  double voltage_v;      // boxcar-filtered; percent and every decision use this
  double voltage_raw_v;  // the INA226 reading this sample was made from
  double current_a;
  double power_w;
  double percent;  // NaN when the configured curve cannot produce one
  uint32_t valid;
  uint32_t reserved;
};
static_assert(std::is_trivially_copyable_v<BatterySample>);
static_assert(sizeof(BatterySample) == 56);
static_assert(offsetof(BatterySample, percent) == 40);

struct EncoderSample {
  int64_t t_ns;
  int64_t left_ticks;  // since the last zero, sign applied, unwrapped across the 16-bit counter
  int64_t right_ticks;
  double left_in;
  double right_in;
  uint16_t left_raw_word;  // hardware COUNT registers as read, for debugging
  uint16_t right_raw_word;
  uint32_t reserved;
};
static_assert(std::is_trivially_copyable_v<EncoderSample>);
static_assert(sizeof(EncoderSample) == 48);
static_assert(offsetof(EncoderSample, left_raw_word) == 40);

// Feature bits in ImuSample::features: which optional blocks of the sample are filled in.
inline constexpr uint32_t kImuHasTilt = 1U << 0;
inline constexpr uint32_t kImuHasStationary = 1U << 1;

struct ImuSample {
  int64_t t_ns;          // data-ready edge (kernel timestamp), or read completion when polling
  int64_t read_done_ns;  // when the register read finished
  double dt;             // gap to the previous sample, capped at max_abs_dt_sec; 0 for the first
  int16_t ax, ay, az;    // raw registers, as ICM20948.IMUSample
  int16_t gx, gy, gz;
  int16_t mx, my, mz;
  int16_t reserved0;
  uint32_t bias_count;
  double gz_bias_raw;
  double heading_deg;        // == heading_deg_total: pops are done by the reader against the total
  double heading_deg_total;  // integrated CCW-positive heading since the last reset
  uint64_t heading_epoch;    // bumped by reset_imu_heading
  uint64_t error_count;
  // Tilt tracker (kImuHasTilt), as TiltTracker.state().
  double tilt_deg;
  double tip_held_sec;
  double tip_fx, tip_fy, tip_fz;
  // Stationary gate (kImuHasStationary), as StationaryGate.state() plus the bias staleness.
  double stationary_gyro_std_dps;
  double stationary_accel_std_g;
  double bias_stale_sec;
  int32_t tip_code;  // drivers/tilt.py TIP_CODES
  uint8_t bias_converged;
  uint8_t tip_ok;
  uint8_t stationary;
  uint8_t bias_needs_recal;
  uint32_t features;
  uint8_t fast_tilt_ok;  // fast tilt vector passes the gravity-magnitude gate
  uint8_t reserved1[3];
  // Fast tilt (kImuHasTilt): TiltTracker's fast_tau_sec EMA, for the tilt safety stop (TILT_STOP_*).
  double fast_tilt_deg;
  double fast_fx, fast_fy, fast_fz;
};
static_assert(std::is_trivially_copyable_v<ImuSample>);
static_assert(sizeof(ImuSample) == 200);
static_assert(offsetof(ImuSample, fast_tilt_deg) == 168);
static_assert(offsetof(ImuSample, ax) == 24);
static_assert(offsetof(ImuSample, tip_code) == 152);

// A committed tip-state transition (TiltTracker._commit). Report only.
struct TipEvent {
  int64_t t_ns;
  int32_t from_code;
  int32_t to_code;
  double tilt_deg;
  double held_sec;
  double fx, fy, fz;
};
static_assert(std::is_trivially_copyable_v<TipEvent>);
static_assert(sizeof(TipEvent) == 56);

// One VL53L4CD of the floor pair, as SensorHub's ProximitySample.
struct ProximityReadingShm {
  int64_t t_ns;        // when this sensor's newest reading (or read error) landed; 0 = none yet
  double distance_cm;  // -1 on a read error
  int32_t status;      // ST range status (0 = valid); -1 = read error
  uint32_t valid;
};
static_assert(sizeof(ProximityReadingShm) == 24);

inline constexpr uint32_t kProximityLeft = 0;
inline constexpr uint32_t kProximityRight = 1;

// Both floor sensors after one poll. A sensor with no new measurement keeps its previous reading
// and t_ns (SensorHub.refresh_proximity_now()'s cache); readers pick the nearest valid one.
struct ProximitySample {
  int64_t t_ns;  // the poll
  ProximityReadingShm sensors[2];  // kProximityLeft, kProximityRight
  uint32_t present;  // bit per sensor that was brought up
  uint32_t reserved;
  uint64_t error_count;
};
static_assert(std::is_trivially_copyable_v<ProximitySample>);
static_assert(sizeof(ProximitySample) == 72);
static_assert(offsetof(ProximitySample, present) == 56);

// One VL53L5CX frame, as SensorHub's DistanceArraySample. A failed read is published too, with
// zones = 0 and valid = 0, as SensorHub does.
struct DistanceArraySample {
  int64_t t_ns;  // read completion
  int16_t distance_mm[64];
  uint8_t target_status[64];
  int32_t resolution;  // configured zone count
  int32_t zones;       // zones filled in this sample: resolution, or 0 for a failed read
  int32_t valid_zones;  // status 5, 6 or 9 and distance >= 0
  int32_t min_distance_mm;  // over valid zones; -1 when none
  int32_t max_distance_mm;
  uint32_t valid;  // valid_zones > 0
  uint64_t error_count;
};
static_assert(std::is_trivially_copyable_v<DistanceArraySample>);
static_assert(sizeof(DistanceArraySample) == 232);
static_assert(offsetof(DistanceArraySample, resolution) == 200);

// One PMW3901 motion burst. dx/dy are the chip's counts since the previous burst, in the sensor's own
// axes (mapping them onto the robot is the consumer's job, as is the counts-to-distance scale).
// gyro_yaw_rad is the robot-frame yaw the IMU measured over the same interval (imu.tilt's up axis,
// right-handed, radians), so a consumer can take out the sideways sweep of an off-centre sensor in a turn.
struct OpticalFlowSample {
  int64_t t_ns;  // burst completion
  double dt;     // since the previous published sample; 0 for the first after bring-up
  double gyro_yaw_rad;
  int16_t dx;
  int16_t dy;
  uint16_t shutter;     // exposure; high with a falling squal = too dark or too far
  uint8_t squal;        // surface quality (feature count); under ~25 the deltas are not trustworthy
  uint8_t raw_sum;
  uint8_t raw_max;
  uint8_t raw_min;
  uint8_t motion;       // the chip had motion to report (dx/dy are 0 otherwise)
  uint8_t surface_ok;   // not the chip's "no surface" signature (squal < 0x19 with shutter high byte 0x1F)
  uint32_t gyro_samples;  // IMU samples integrated into gyro_yaw_rad
  uint64_t error_count;
  uint64_t recoveries;  // re-inits after the sensor was lost
};
static_assert(std::is_trivially_copyable_v<OpticalFlowSample>);
static_assert(sizeof(OpticalFlowSample) == 56);
static_assert(offsetof(OpticalFlowSample, dx) == 24);
static_assert(offsetof(OpticalFlowSample, error_count) == 40);

template <class T>
struct StreamTraits;

template <>
struct StreamTraits<BatterySample> {
  static constexpr StreamId kId = StreamId::kBattery;
  static constexpr std::string_view kName = "battery";
  static constexpr uint32_t kCapacity = 16;
};

template <>
struct StreamTraits<EncoderSample> {
  static constexpr StreamId kId = StreamId::kEncoder;
  static constexpr std::string_view kName = "encoder";
  static constexpr uint32_t kCapacity = 256;
};

template <>
struct StreamTraits<ImuSample> {
  static constexpr StreamId kId = StreamId::kImu;
  static constexpr std::string_view kName = "imu";
  static constexpr uint32_t kCapacity = 1024;  // ~4.5 s at 225 Hz
};

template <>
struct StreamTraits<ProximitySample> {
  static constexpr StreamId kId = StreamId::kProximity;
  static constexpr std::string_view kName = "proximity";
  static constexpr uint32_t kCapacity = 64;
};

template <>
struct StreamTraits<DistanceArraySample> {
  static constexpr StreamId kId = StreamId::kDistanceArray;
  static constexpr std::string_view kName = "distance_array";
  static constexpr uint32_t kCapacity = 16;
};

template <>
struct StreamTraits<OpticalFlowSample> {
  static constexpr StreamId kId = StreamId::kOpticalFlow;
  static constexpr std::string_view kName = "optical_flow";
  static constexpr uint32_t kCapacity = 256;  // ~2.5 s at 100 Hz
};

template <>
struct StreamTraits<TipEvent> {
  static constexpr StreamId kId = StreamId::kTip;
  static constexpr std::string_view kName = "tip";
  static constexpr uint32_t kCapacity = 32;
};

// ---- region ---------------------------------------------------------------------------------

struct alignas(64) Header {
  uint32_t magic;
  uint32_t schema_version;
  uint32_t stream_id;
  uint32_t sample_size;
  uint32_t ring_capacity;
  uint32_t reserved0;
  uint64_t region_size;
  std::atomic<uint64_t> published;     // index of the newest sample (1-based); 0 = none yet
  std::atomic<int64_t> heartbeat_ns;   // writer liveness, updated every bus-loop pass
  std::atomic<int64_t> writer_pid;
  std::atomic<uint64_t> rate_mhz;      // configured rate in milli-Hz, 0 = disabled
};
static_assert(offsetof(Header, published) == 32);
static_assert(sizeof(Header) == 64);

template <class T>
struct Payload {
  uint64_t index;
  T value;
};

template <class T>
struct alignas(64) Slot {
  std::atomic<uint64_t> seq;  // odd while the writer is inside
  Payload<T> payload;
};

template <class T>
struct Region {
  static constexpr uint32_t kCapacity = StreamTraits<T>::kCapacity;
  Header header;
  Slot<T> latest;
  std::array<Slot<T>, kCapacity> ring;
};

// ---- seqlock --------------------------------------------------------------------------------

namespace detail {

// TSan does not model standalone fences, so a TSan build uses the fence-free form of the same
// seqlock: release stores / acquire loads on every payload word. Equivalent ordering, slower on
// ARM, checkable by TSan. Normal builds use relaxed words between fences.
#if defined(__SANITIZE_THREAD__)
inline constexpr bool kFenceFree = true;
#else
inline constexpr bool kFenceFree = false;
#endif
inline constexpr std::memory_order kWordStore = kFenceFree ? std::memory_order_release : std::memory_order_relaxed;
inline constexpr std::memory_order kWordLoad = kFenceFree ? std::memory_order_acquire : std::memory_order_relaxed;

inline void fence([[maybe_unused]] std::memory_order order) {
#if !defined(__SANITIZE_THREAD__)
  std::atomic_thread_fence(order);
#endif
}

template <class T>
constexpr size_t kWords = sizeof(Payload<T>) / sizeof(uint64_t);

template <class T>
inline void store_words(Payload<T>& dst, const Payload<T>& src) {
  static_assert(sizeof(Payload<T>) % sizeof(uint64_t) == 0);
  std::array<uint64_t, kWords<T>> words{};
  std::memcpy(words.data(), &src, sizeof(src));
  auto* out = reinterpret_cast<uint64_t*>(&dst);
  for (size_t i = 0; i < kWords<T>; ++i) {
    std::atomic_ref<uint64_t>(out[i]).store(words[i], kWordStore);
  }
}

template <class T>
inline void load_words(Payload<T>& dst, const Payload<T>& src) {
  std::array<uint64_t, kWords<T>> words{};
  // atomic_ref needs a non-const object; the load does not write, so this is sound on a
  // read-only mapping.
  auto* in = reinterpret_cast<uint64_t*>(const_cast<Payload<T>*>(&src));
  for (size_t i = 0; i < kWords<T>; ++i) {
    words[i] = std::atomic_ref<uint64_t>(in[i]).load(kWordLoad);
  }
  std::memcpy(&dst, words.data(), sizeof(dst));
}

}  // namespace detail

template <class T>
inline void slot_write(Slot<T>& slot, uint64_t index, const T& value) {
  const uint64_t s = slot.seq.load(std::memory_order_relaxed);
  slot.seq.store(s + 1, std::memory_order_relaxed);
  detail::fence(std::memory_order_release);
  detail::store_words(slot.payload, Payload<T>{index, value});
  slot.seq.store(s + 2, std::memory_order_release);
}

// Returns the payload, or nullopt when nothing was ever written or every retry landed mid-write.
template <class T>
inline std::optional<Payload<T>> slot_read(const Slot<T>& slot, int retries = 16) {
  Payload<T> out{};
  for (int i = 0; i < retries; ++i) {
    const uint64_t s0 = slot.seq.load(std::memory_order_acquire);
    if (s0 == 0) {
      return std::nullopt;
    }
    if (s0 & 1U) {
      continue;
    }
    detail::load_words(out, slot.payload);
    detail::fence(std::memory_order_acquire);
    if (slot.seq.load(std::memory_order_relaxed) == s0) {
      return out;
    }
  }
  return std::nullopt;
}

template <class T>
inline void init_header(Region<T>& r) {
  r.header.magic = kMagic;
  r.header.schema_version = kSchemaVersion;
  r.header.stream_id = static_cast<uint32_t>(StreamTraits<T>::kId);
  r.header.sample_size = sizeof(T);
  r.header.ring_capacity = Region<T>::kCapacity;
  r.header.region_size = sizeof(Region<T>);
}

template <class T>
inline bool header_matches(const Region<T>& r) {
  return r.header.magic == kMagic && r.header.schema_version == kSchemaVersion &&
         r.header.stream_id == static_cast<uint32_t>(StreamTraits<T>::kId) &&
         r.header.sample_size == sizeof(T) && r.header.ring_capacity == Region<T>::kCapacity &&
         r.header.region_size == sizeof(Region<T>);
}

// Writer side: ring first, then latest, then the published counter readers poll.
template <class T>
inline uint64_t publish(Region<T>& r, const T& value) {
  const uint64_t n = r.header.published.load(std::memory_order_relaxed) + 1;
  slot_write(r.ring[(n - 1) % Region<T>::kCapacity], n, value);
  slot_write(r.latest, n, value);
  r.header.published.store(n, std::memory_order_release);
  return n;
}

template <class T>
inline std::optional<Payload<T>> read_latest(const Region<T>& r) {
  return slot_read(r.latest);
}

// Every sample after `cursor` still in the ring, oldest first. `lost` counts samples that were
// overwritten before this call could read them. Returns the new cursor.
template <class T>
inline uint64_t read_since(const Region<T>& r, uint64_t cursor, std::vector<Payload<T>>& out,
                           uint64_t& lost) {
  constexpr uint64_t cap = Region<T>::kCapacity;
  lost = 0;
  const uint64_t newest = r.header.published.load(std::memory_order_acquire);
  if (newest <= cursor) {
    return newest < cursor ? newest : cursor;  // writer restarted: resync to its count
  }
  uint64_t first = cursor + 1;
  if (newest - cursor > cap) {
    lost += newest - cap - cursor;
    first = newest - cap + 1;
  }
  for (uint64_t i = first; i <= newest; ++i) {
    auto p = slot_read(r.ring[(i - 1) % cap]);
    if (p && p->index == i) {
      out.push_back(*p);
    } else {
      ++lost;  // overwritten while we were reading, or still mid-write
    }
  }
  return newest;
}

}  // namespace robosense::shm
