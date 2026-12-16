// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <numbers>

#include "drivers/encoder.hpp"
#include "fake_bus.hpp"

namespace robosense {
namespace {

EncoderConfig cfg(int left_sign = 1, int right_sign = 1) {
  EncoderConfig c;
  c.ticks_per_rev = 1860.0;
  c.drive_diameter_mm = 53.10;
  c.left_sign = left_sign;
  c.right_sign = right_sign;
  return c;
}

TEST(EncoderCounter, Wrap16Delta) {
  EXPECT_EQ(EncoderCounter::wrap16_delta(5, 3), 2);
  EXPECT_EQ(EncoderCounter::wrap16_delta(3, 5), -2);
  EXPECT_EQ(EncoderCounter::wrap16_delta(0x0002, 0xFFFE), 4);
  EXPECT_EQ(EncoderCounter::wrap16_delta(0xFFFE, 0x0002), -4);
  EXPECT_EQ(EncoderCounter::wrap16_delta(0x8001, 0x7FFF), 2);
}

TEST(EncoderCounter, FirstReadIsTheBaseline) {
  EncoderCounter c(cfg());
  c.update(1000, 2000);
  auto s = c.sample(7);
  EXPECT_EQ(s.left_ticks, 0);
  EXPECT_EQ(s.right_ticks, 0);
  EXPECT_EQ(s.left_raw_word, 1000);
  EXPECT_EQ(s.t_ns, 7);
}

TEST(EncoderCounter, UnwrapsAcrossTheCounterBoundary) {
  EncoderCounter c(cfg());
  c.update(32000, static_cast<uint16_t>(-32000));
  for (int i = 1; i <= 10; ++i) {  // 10 x 200 ticks, crossing +32767 / -32768
    c.update(static_cast<uint16_t>(32000 + 200 * i), static_cast<uint16_t>(-32000 - 200 * i));
  }
  auto s = c.sample(0);
  EXPECT_EQ(s.left_ticks, 2000);
  EXPECT_EQ(s.right_ticks, -2000);
}

TEST(EncoderCounter, ZeroMovesTheBaselineAndSignsApply) {
  EncoderCounter c(cfg(-1, -1));
  c.update(0, 0);
  c.update(100, 50);
  auto s = c.sample(0);
  EXPECT_EQ(s.left_ticks, -100);
  EXPECT_EQ(s.right_ticks, -50);
  c.zero();
  EXPECT_EQ(c.sample(0).left_ticks, 0);
  c.update(90, 60);
  s = c.sample(0);
  EXPECT_EQ(s.left_ticks, 10);
  EXPECT_EQ(s.right_ticks, -10);
}

TEST(EncoderCounter, InchesMatchPython) {
  EncoderCounter c(cfg());
  // drivers/encoders.py: ticks / ticks_per_rev * diameter_mm * pi / 25.4
  const double expect = 1860.0 / 1860.0 * 53.10 * std::numbers::pi / 25.4;
  EXPECT_NEAR(c.ticks_to_inches(1860), expect, 1e-12);
  c.update(0, 0);
  c.update(1860, static_cast<uint16_t>(-930));
  auto s = c.sample(0);
  EXPECT_NEAR(s.left_in, expect, 1e-12);
  EXPECT_NEAR(s.right_in, -expect / 2, 1e-12);
}

TEST(QwiicEncoder, ReadsLowByteFirstWords) {
  test::FakeBus bus;
  auto& d = bus.devices[0x73];
  d.big_endian = false;
  d.regs[qder::kRegCount1] = 0x1234;
  d.regs[qder::kRegCount2] = 0xFEDC;
  QwiicEncoder enc(bus, 0x73);
  EXPECT_EQ(enc.probe(), 0);
  uint16_t l = 0;
  uint16_t r = 0;
  ASSERT_EQ(enc.read_counts(l, r), 0);
  EXPECT_EQ(l, 0x1234);
  EXPECT_EQ(r, 0xFEDC);
  d.regs[qder::kRegLimit] = 6272;
  uint16_t lim = 0;
  ASSERT_EQ(enc.read_limit(lim), 0);
  EXPECT_EQ(lim, 6272);
  ASSERT_EQ(enc.write_limit(0), 0);
  EXPECT_EQ(d.regs[qder::kRegLimit], 0);
}

}  // namespace
}  // namespace robosense
