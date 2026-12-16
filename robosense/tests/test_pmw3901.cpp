// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <algorithm>

#include "drivers/pmw3901.hpp"
#include "tests/fake_pmw3901.hpp"

using namespace robosense;
using robosense::test::FakePmw3901;

namespace {

Pmw3901 make(FakePmw3901& f) {
  return Pmw3901(f, [](std::chrono::microseconds) {});
}

bool wrote(const FakePmw3901& f, uint8_t reg, uint8_t value) {
  return std::ranges::find(f.writes, std::pair<uint8_t, uint8_t>{reg, value}) != f.writes.end();
}

}  // namespace

TEST(Pmw3901, StartResetsFirstAndEndsInBankZero) {
  FakePmw3901 f;
  Pmw3901 d = make(f);
  ASSERT_EQ(d.start(), 0);
  ASSERT_FALSE(f.writes.empty());
  EXPECT_EQ(f.writes.front(), (std::pair<uint8_t, uint8_t>{0x3A, 0x5A}));
  EXPECT_EQ(f.writes.back(), (std::pair<uint8_t, uint8_t>{0x7F, 0x00}));
  EXPECT_EQ(d.id().product_id, 0x49);
  EXPECT_EQ(d.id().inverse_id, 0xB6);
}

TEST(Pmw3901, StartTakesTheSpecialCalibrationBranchOnlyWhenReg73IsZero) {
  FakePmw3901 f;
  f.regs[0x73] = 0x00;
  f.regs[0x70] = 16;  // 16 -> +14 = 30 -> still > 28 -> +11 = 41
  f.regs[0x71] = 64;  // 64 * 45 / 100 = 28
  Pmw3901 d = make(f);
  ASSERT_EQ(d.start(), 0);
  EXPECT_TRUE(wrote(f, 0x51, 0x70));
  // 0x70/0x71 get their computed values before the main sequence zeroes 0x70.
  EXPECT_TRUE(wrote(f, 0x70, 41));
  EXPECT_TRUE(wrote(f, 0x71, 28));

  FakePmw3901 g;
  g.regs[0x73] = 0x01;
  Pmw3901 e = make(g);
  ASSERT_EQ(e.start(), 0);
  EXPECT_FALSE(wrote(g, 0x51, 0x70));
}

TEST(Pmw3901, Reg67PicksTheTrim) {
  FakePmw3901 hi;
  hi.regs[0x67] = 0x80;
  Pmw3901 a = make(hi);
  ASSERT_EQ(a.start(), 0);
  EXPECT_TRUE(wrote(hi, 0x48, 0x04));

  FakePmw3901 lo;
  lo.regs[0x67] = 0x00;
  Pmw3901 b = make(lo);
  ASSERT_EQ(b.start(), 0);
  EXPECT_TRUE(wrote(lo, 0x48, 0x02));
}

TEST(Pmw3901, WrongProductIdIsNoDevice) {
  FakePmw3901 f;
  f.regs[0x00] = 0x00;  // MISO floating low
  Pmw3901 d = make(f);
  EXPECT_EQ(d.start(), ENODEV);
}

TEST(Pmw3901, BusErrorStopsStart) {
  FakePmw3901 f;
  f.fail_next = 1;
  Pmw3901 d = make(f);
  EXPECT_EQ(d.start(), EIO);
  EXPECT_TRUE(f.writes.empty());
}

TEST(Pmw3901, DecodesTheBurst) {
  FakePmw3901 f;
  // motion, obs, dxL, dxH, dyL, dyH, squal, sum, max, min, shutU, shutL
  f.burst = {0x80, 0x00, 0xD4, 0xFE, 0x0A, 0x00, 0x60, 0x70, 0xF0, 0x10, 0x03, 0x20};
  Pmw3901 d = make(f);
  Pmw3901Sample s;
  ASSERT_EQ(d.read_motion(s), 0);
  EXPECT_TRUE(s.motion);
  EXPECT_TRUE(s.valid);
  EXPECT_EQ(s.dx, -300);  // 0xFED4
  EXPECT_EQ(s.dy, 10);
  EXPECT_EQ(s.squal, 0x60);
  EXPECT_EQ(s.raw_sum, 0x70);
  EXPECT_EQ(s.raw_max, 0xF0);
  EXPECT_EQ(s.raw_min, 0x10);
  EXPECT_EQ(s.shutter, 0x0320);
  EXPECT_GT(s.t_ns, 0);
}

TEST(Pmw3901, NoMotionBitMeansZeroDeltas) {
  FakePmw3901 f;
  f.burst = {0x00, 0x00, 0x05, 0x00, 0x05, 0x00, 0x60, 0, 0, 0, 0x03, 0x00};
  Pmw3901 d = make(f);
  Pmw3901Sample s;
  ASSERT_EQ(d.read_motion(s), 0);
  EXPECT_FALSE(s.motion);
  EXPECT_FALSE(s.valid);
  EXPECT_EQ(s.dx, 0);
  EXPECT_EQ(s.dy, 0);
}

TEST(Pmw3901, NoSurfaceSignatureIsNotValid) {
  FakePmw3901 f;
  f.burst = {0x80, 0x00, 0x05, 0x00, 0x05, 0x00, 0x10, 0, 0, 0, 0x1F, 0xFF};  // squal 0x10, shutter 0x1FFF
  Pmw3901 d = make(f);
  Pmw3901Sample s;
  ASSERT_EQ(d.read_motion(s), 0);
  EXPECT_TRUE(s.motion);
  EXPECT_FALSE(s.valid);
  // Same squal with a normal shutter is a valid (if weak) reading.
  f.burst[10] = 0x03;
  ASSERT_EQ(d.read_motion(s), 0);
  EXPECT_TRUE(s.valid);
}

TEST(Pmw3901, ReadErrorLeavesOutputAlone) {
  FakePmw3901 f;
  f.fail_next = 1;
  Pmw3901 d = make(f);
  Pmw3901Sample s;
  s.dx = 7;
  EXPECT_EQ(d.read_motion(s), EIO);
  EXPECT_EQ(s.dx, 7);
}

TEST(Pmw3901, OrientationBits) {
  FakePmw3901 f;
  Pmw3901 d = make(f);
  ASSERT_EQ(d.set_orientation(true, true, false), 0);
  EXPECT_EQ(f.writes.back(), (std::pair<uint8_t, uint8_t>{0x5B, 0xA0}));
  ASSERT_EQ(d.set_orientation(false, false, true), 0);
  EXPECT_EQ(f.writes.back(), (std::pair<uint8_t, uint8_t>{0x5B, 0x40}));
}

namespace {

// What the chip sends for pixel value v: the upper six bits tagged 01, then the lower two tagged 10.
void queue_pixel(FakePmw3901& f, uint8_t v) {
  f.frame_bytes.push_back(static_cast<uint8_t>(0x40 | (v >> 2)));
  f.frame_bytes.push_back(static_cast<uint8_t>(0x80 | ((v & 0x03) << 2)));
}

}  // namespace

TEST(Pmw3901, CapturesAFrameAndRestoresTracking) {
  FakePmw3901 f;
  f.regs[0x59] = 0xC0;  // frame ready
  for (size_t i = 0; i < kPmw3901FramePixels; ++i) {
    queue_pixel(f, static_cast<uint8_t>(i * 7));
  }
  Pmw3901 d = make(f);
  Pmw3901Frame frame{};
  ASSERT_EQ(d.capture_frame(frame), 0);
  for (size_t i = 0; i < kPmw3901FramePixels; ++i) {
    ASSERT_EQ(frame[i], static_cast<uint8_t>(i * 7)) << "pixel " << i;
  }
  EXPECT_TRUE(wrote(f, 0x58, 0xFF));  // armed
  EXPECT_TRUE(wrote(f, 0x58, 0x00));  // started the readout
  // start() ran again afterwards: the one reset in this log is its, and the tracking setup ends in bank zero.
  EXPECT_EQ(std::ranges::count(f.writes, std::pair<uint8_t, uint8_t>{0x3A, 0x5A}), 1);
  EXPECT_EQ(f.writes.back(), (std::pair<uint8_t, uint8_t>{0x7F, 0x00}));
}

TEST(Pmw3901, IncompleteFrameTimesOutAndStillRestores) {
  FakePmw3901 f;
  f.regs[0x59] = 0xC0;
  for (int i = 0; i < 10; ++i) {
    queue_pixel(f, 0x55);
  }
  Pmw3901 d = make(f);
  Pmw3901Frame frame{};
  frame[0] = 99;
  EXPECT_EQ(d.capture_frame(frame, std::chrono::milliseconds(30)), ETIMEDOUT);
  EXPECT_EQ(frame[0], 99);  // untouched
  EXPECT_EQ(f.writes.back(), (std::pair<uint8_t, uint8_t>{0x7F, 0x00}));
}

TEST(Pmw3901, FrameNeverReadyTimesOut) {
  FakePmw3901 f;  // 0x59 stays 0
  Pmw3901 d = make(f);
  Pmw3901Frame frame{};
  EXPECT_EQ(d.capture_frame(frame, std::chrono::milliseconds(30)), ETIMEDOUT);
}
