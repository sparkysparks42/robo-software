// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <atomic>
#include <memory>
#include <thread>
#include <vector>

#include "robosense/shm_layout.hpp"

namespace robosense::shm {
namespace {

// Every field derived from one number, so a torn read shows up as fields that disagree.
BatterySample make(uint64_t i) {
  const auto d = static_cast<double>(i);
  BatterySample s{};
  s.t_ns = static_cast<int64_t>(i);
  s.voltage_v = d;
  s.voltage_raw_v = d + 1;
  s.current_a = d + 2;
  s.power_w = d + 3;
  s.percent = d + 4;
  s.valid = static_cast<uint32_t>(i & 0xFFFF);
  return s;
}

bool consistent(const Payload<BatterySample>& p) {
  const BatterySample& s = p.value;
  const auto d = static_cast<double>(s.t_ns);
  return static_cast<uint64_t>(s.t_ns) == p.index && s.voltage_v == d && s.voltage_raw_v == d + 1 &&
         s.current_a == d + 2 && s.power_w == d + 3 && s.percent == d + 4 &&
         s.valid == static_cast<uint32_t>(p.index & 0xFFFF);
}

std::unique_ptr<Region<BatterySample>> fresh() {
  auto r = std::make_unique<Region<BatterySample>>();
  init_header(*r);
  return r;
}

TEST(Seqlock, EmptyReadsNothing) {
  auto r = fresh();
  EXPECT_FALSE(read_latest(*r).has_value());
  std::vector<Payload<BatterySample>> out;
  uint64_t lost = 0;
  EXPECT_EQ(read_since(*r, 0, out, lost), 0U);
  EXPECT_TRUE(out.empty());
  EXPECT_TRUE(header_matches(*r));
}

TEST(Seqlock, LatestIsNewest) {
  auto r = fresh();
  for (uint64_t i = 1; i <= 5; ++i) {
    EXPECT_EQ(publish(*r, make(i)), i);
  }
  auto p = read_latest(*r);
  ASSERT_TRUE(p.has_value());
  EXPECT_EQ(p->index, 5U);
  EXPECT_TRUE(consistent(*p));
}

TEST(Seqlock, SinceReturnsEverySampleInOrder) {
  auto r = fresh();
  for (uint64_t i = 1; i <= 10; ++i) {
    publish(*r, make(i));
  }
  std::vector<Payload<BatterySample>> out;
  uint64_t lost = 0;
  uint64_t cur = read_since(*r, 3, out, lost);
  EXPECT_EQ(cur, 10U);
  EXPECT_EQ(lost, 0U);
  ASSERT_EQ(out.size(), 7U);
  for (size_t i = 0; i < out.size(); ++i) {
    EXPECT_EQ(out[i].index, 4 + i);
  }
  out.clear();
  EXPECT_EQ(read_since(*r, cur, out, lost), 10U);
  EXPECT_TRUE(out.empty());
}

TEST(Seqlock, SinceCountsOverwrittenSamplesAsLost) {
  auto r = fresh();
  constexpr uint64_t cap = Region<BatterySample>::kCapacity;
  for (uint64_t i = 1; i <= cap + 5; ++i) {
    publish(*r, make(i));
  }
  std::vector<Payload<BatterySample>> out;
  uint64_t lost = 0;
  EXPECT_EQ(read_since(*r, 0, out, lost), cap + 5);
  EXPECT_EQ(lost, 5U);
  ASSERT_EQ(out.size(), cap);
  EXPECT_EQ(out.front().index, 6U);
}

TEST(Seqlock, CursorAheadOfWriterResyncs) {
  auto r = fresh();
  publish(*r, make(1));
  std::vector<Payload<BatterySample>> out;
  uint64_t lost = 0;
  EXPECT_EQ(read_since(*r, 50, out, lost), 1U);  // writer restarted with a fresh region
  EXPECT_TRUE(out.empty());
}

// One writer hammering, several readers checking every value they get is internally consistent.
// Run under -fsanitize=thread to check the memory ordering, not just the logic.
TEST(Seqlock, ConcurrentReadersNeverSeeTornValues) {
  auto r = fresh();
  std::atomic<bool> done{false};
  constexpr uint64_t kWrites = 200000;
  std::thread writer([&] {
    for (uint64_t i = 1; i <= kWrites; ++i) {
      publish(*r, make(i));
    }
    done = true;
  });
  std::atomic<uint64_t> bad{0};
  std::atomic<uint64_t> reads{0};
  std::vector<std::thread> readers;
  readers.reserve(3);
  for (int t = 0; t < 3; ++t) {
    readers.emplace_back([&, t] {
      uint64_t cursor = 0;
      uint64_t last_latest = 0;
      std::vector<Payload<BatterySample>> out;
      while (!done) {
        if (t == 0) {
          out.clear();
          uint64_t lost = 0;
          const uint64_t prev = cursor;
          cursor = read_since(*r, cursor, out, lost);
          uint64_t expect = prev + 1;
          for (const auto& p : out) {
            if (!consistent(p) || p.index < expect) {
              ++bad;
            }
            expect = p.index + 1;
          }
          reads += out.size();
        } else if (auto p = read_latest(*r)) {
          if (!consistent(*p) || p->index < last_latest) {
            ++bad;
          }
          last_latest = p->index;
          ++reads;
        }
      }
    });
  }
  writer.join();
  for (auto& th : readers) {
    th.join();
  }
  EXPECT_EQ(bad.load(), 0U);
  EXPECT_GT(reads.load(), 0U);
  auto p = read_latest(*r);
  ASSERT_TRUE(p.has_value());
  EXPECT_EQ(p->index, kWrites);
}

}  // namespace
}  // namespace robosense::shm
