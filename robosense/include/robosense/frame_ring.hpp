// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Camera frame ring in shared memory: "/dev/shm/<prefix>.frames".
//
//   Header (64) | FrameInfo (64) | kSlots x [FrameSlotHeader (64) | pixels, padded to 64]
//
// Frames are 8-bit luma (the Y plane the vision child uses), width x height, packed rows; width
// is a multiple of 8 so every row starts on a word. Each
// slot is a seqlock over its header and pixels, copied 64 bits at a time like the sensor streams,
// so a reader either gets a whole frame or sees that the writer lapped it. Readers copy the
// pixels out: a zero-copy view of a slot would be overwritten without notice one ring later
// (64 ms at 125 fps).
//
// The region's size depends on the configured frame size, so FrameInfo carries it and readers map
// whatever Header::region_size says. Same kMagic / kSchemaVersion as the sensor streams.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "robosense/shm_layout.hpp"

namespace robosense::shm {

inline constexpr uint32_t kFramesStreamId = 5;
inline constexpr uint32_t kFourccGrey = 0x59455247;  // 'GREY'

struct FrameMeta {
  int64_t t_ns;             // SensorTimestamp (start of exposure) on CLOCK_MONOTONIC
  int64_t done_ns;          // request completion, CLOCK_MONOTONIC
  int64_t exposure_us;      // -1 if not reported
  double analogue_gain;     // 0 if not reported
  uint64_t sensor_sequence; // libcamera frame sequence number
  uint32_t width;
  uint32_t height;
};
static_assert(sizeof(FrameMeta) == 48);

struct alignas(64) FrameSlotHeader {
  std::atomic<uint64_t> seq;
  uint64_t index;  // which published frame this slot holds (1-based)
  FrameMeta meta;
};
static_assert(sizeof(FrameSlotHeader) == 64);

struct alignas(64) FrameInfo {
  uint32_t width;
  uint32_t height;
  uint32_t fourcc;
  uint32_t slots;
  uint64_t slot_bytes;   // FrameSlotHeader + padded pixels
  uint64_t frame_bytes;  // width * height
};
static_assert(sizeof(FrameInfo) == 64);

constexpr uint64_t pad64(uint64_t n) { return (n + 63) & ~uint64_t{63}; }

constexpr uint64_t frame_slot_bytes(uint32_t width, uint32_t height) {
  return sizeof(FrameSlotHeader) + pad64(uint64_t{width} * height);
}

constexpr uint64_t frame_region_bytes(uint32_t width, uint32_t height, uint32_t slots) {
  return sizeof(Header) + sizeof(FrameInfo) + slots * frame_slot_bytes(width, height);
}

// A mapped frame region (either side). `base` points at the Header.
class FrameRing {
 public:
  explicit FrameRing(void* base) : base_(static_cast<uint8_t*>(base)) {}

  Header& header() { return *reinterpret_cast<Header*>(base_); }
  [[nodiscard]] const Header& header() const { return *reinterpret_cast<const Header*>(base_); }
  FrameInfo& info() { return *reinterpret_cast<FrameInfo*>(base_ + sizeof(Header)); }
  [[nodiscard]] const FrameInfo& info() const { return *reinterpret_cast<const FrameInfo*>(base_ + sizeof(Header)); }

  // width must be a multiple of 8.
  void init(uint32_t width, uint32_t height, uint32_t slots) {
    std::memset(base_, 0, frame_region_bytes(width, height, slots));
    Header& h = header();
    h.magic = kMagic;
    h.schema_version = kSchemaVersion;
    h.stream_id = kFramesStreamId;
    h.sample_size = width * height;
    h.ring_capacity = slots;
    h.region_size = frame_region_bytes(width, height, slots);
    FrameInfo& fi = info();
    fi.width = width;
    fi.height = height;
    fi.fourcc = kFourccGrey;
    fi.slots = slots;
    fi.slot_bytes = frame_slot_bytes(width, height);
    fi.frame_bytes = uint64_t{width} * height;
  }

  [[nodiscard]] bool matches(uint32_t width, uint32_t height, uint32_t slots) const {
    const Header& h = header();
    const FrameInfo& fi = info();
    return h.magic == kMagic && h.schema_version == kSchemaVersion && h.stream_id == kFramesStreamId &&
           h.region_size == frame_region_bytes(width, height, slots) && fi.width == width && fi.height == height &&
           fi.slots == slots && fi.fourcc == kFourccGrey;
  }

  // Header checks for a reader that does not know the frame size up front.
  [[nodiscard]] bool valid(uint64_t mapped_bytes) const {
    const Header& h = header();
    const FrameInfo& fi = info();
    return mapped_bytes >= sizeof(Header) + sizeof(FrameInfo) && h.magic == kMagic &&
           h.schema_version == kSchemaVersion && h.stream_id == kFramesStreamId && h.region_size == mapped_bytes &&
           fi.slots > 0 && fi.slot_bytes == frame_slot_bytes(fi.width, fi.height) &&
           mapped_bytes == frame_region_bytes(fi.width, fi.height, fi.slots);
  }

  // Writer: copies `pixels` (height rows of `stride` bytes, width used) into the next slot and
  // publishes it. Returns the frame's index.
  uint64_t publish(const FrameMeta& meta, const uint8_t* pixels, size_t stride) {
    const FrameInfo& fi = info();
    const uint64_t n = header().published.load(std::memory_order_relaxed) + 1;
    FrameSlotHeader& slot = slot_header(n);
    const uint64_t s = slot.seq.load(std::memory_order_relaxed);
    slot.seq.store(s + 1, std::memory_order_relaxed);
    detail::fence(std::memory_order_release);
    store_word(&slot.index, n);
    store_words(&slot.meta, &meta, sizeof(meta));
    uint8_t* dst = slot_pixels(n);
    if (stride == fi.width) {
      store_words(dst, pixels, fi.frame_bytes);
    } else {
      for (uint32_t r = 0; r < fi.height; ++r) {
        store_words(dst + uint64_t{r} * fi.width, pixels + r * stride, fi.width);
      }
    }
    slot.seq.store(s + 2, std::memory_order_release);
    header().published.store(n, std::memory_order_release);
    return n;
  }

  // Reader: copies frame `index` into `pixels` (frame_bytes). False if it is not in the ring (never
  // published, or overwritten before or during the copy).
  bool read(uint64_t index, FrameMeta& meta, uint8_t* pixels) const {
    if (index == 0) {
      return false;
    }
    const FrameSlotHeader& slot = slot_header(index);
    const uint64_t s0 = slot.seq.load(std::memory_order_acquire);
    if (s0 == 0 || (s0 & 1U) != 0) {
      return false;
    }
    if (load_word(&slot.index) != index) {
      return false;
    }
    load_words(&meta, &slot.meta, sizeof(meta));
    load_words(pixels, slot_pixels(index), info().frame_bytes);
    detail::fence(std::memory_order_acquire);
    return slot.seq.load(std::memory_order_relaxed) == s0 && load_word(&slot.index) == index;
  }

 private:
  [[nodiscard]] uint8_t* slot_base(uint64_t n) const {
    const FrameInfo& fi = info();
    return base_ + sizeof(Header) + sizeof(FrameInfo) + ((n - 1) % fi.slots) * fi.slot_bytes;
  }
  [[nodiscard]] FrameSlotHeader& slot_header(uint64_t n) const {
    return *reinterpret_cast<FrameSlotHeader*>(slot_base(n));
  }
  [[nodiscard]] uint8_t* slot_pixels(uint64_t n) const { return slot_base(n) + sizeof(FrameSlotHeader); }

  // Word-wise copies through atomic_ref: the race the seqlock tolerates stays a defined one.
  static void store_word(uint64_t* dst, uint64_t v) {
    std::atomic_ref<uint64_t>(*dst).store(v, detail::kWordStore);
  }
  static uint64_t load_word(const uint64_t* src) {
    return std::atomic_ref<uint64_t>(*const_cast<uint64_t*>(src)).load(detail::kWordLoad);
  }
  static void store_words(void* dst, const void* src, uint64_t bytes) {
    auto* d = static_cast<uint64_t*>(dst);
    const auto* s = static_cast<const uint8_t*>(src);
    for (uint64_t i = 0; i < bytes / 8; ++i) {
      uint64_t w = 0;
      std::memcpy(&w, s + i * 8, 8);
      std::atomic_ref<uint64_t>(d[i]).store(w, detail::kWordStore);
    }
  }
  static void load_words(void* dst, const void* src, uint64_t bytes) {
    auto* d = static_cast<uint8_t*>(dst);
    auto* s = static_cast<uint64_t*>(const_cast<void*>(src));
    for (uint64_t i = 0; i < bytes / 8; ++i) {
      const uint64_t w = std::atomic_ref<uint64_t>(s[i]).load(detail::kWordLoad);
      std::memcpy(d + i * 8, &w, 8);
    }
  }
  uint8_t* base_;
};

}  // namespace robosense::shm
