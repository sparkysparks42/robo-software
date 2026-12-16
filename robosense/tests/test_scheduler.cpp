// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <limits>
#include <string>
#include <vector>

#include "core/scheduler.hpp"

namespace robosense {
namespace {

struct FakeClock {
  int64_t now = 1'000'000'000;
};

TEST(Scheduler, RunsEachTaskAtItsRate) {
  FakeClock c;
  Scheduler s([&] { return c.now; });
  int fast = 0;
  int slow = 0;
  s.add("fast", 100.0, [&](int64_t) { ++fast; });
  s.add("slow", 10.0, [&](int64_t) { ++slow; });
  const int64_t end = c.now + 1'000'000'000;
  while (c.now < end) {
    s.run_due();
    c.now = s.next_due_ns();
  }
  EXPECT_EQ(fast, 100);
  EXPECT_EQ(slow, 10);
}

TEST(Scheduler, EarliestDeadlineFirst) {
  FakeClock c;
  Scheduler s([&] { return c.now; });
  std::vector<std::string> order;
  s.add("a", 10.0, [&](int64_t) { order.emplace_back("a"); });
  s.add("b", 10.0, [&](int64_t) { order.emplace_back("b"); });
  s.run_due();  // both due now; ties go to the first added
  order.clear();
  s.set_rate("a", 10.0);  // re-arms a at now
  c.now += 50'000'000;    // a due 50 ms ago, b due in 50 ms
  s.run_due();
  ASSERT_EQ(order.size(), 1U);
  EXPECT_EQ(order[0], "a");
}

TEST(Scheduler, DisabledTaskNeverRuns) {
  FakeClock c;
  Scheduler s([&] { return c.now; });
  int n = 0;
  s.add("off", 0.0, [&](int64_t) { ++n; });
  EXPECT_EQ(s.next_due_ns(), INT64_MAX);
  c.now += 10'000'000'000;
  EXPECT_EQ(s.run_due(), 0);
  EXPECT_EQ(n, 0);
  s.set_rate("off", 5.0);
  EXPECT_EQ(s.run_due(), 1);
}

TEST(Scheduler, FallingBehindSkipsMissedSlots) {
  FakeClock c;
  Scheduler s([&] { return c.now; });
  int n = 0;
  s.add("t", 100.0, [&](int64_t) { ++n; });
  s.run_due();
  c.now += 55'000'000;  // 5.5 periods late
  s.run_due();
  EXPECT_LE(n, 3);  // the first run plus at most one catch-up, not five back to back
  auto st = s.stats(false);
  EXPECT_GE(st[0].overruns, 3U);
  EXPECT_LE(s.next_due_ns() - c.now, 10'000'000);
}

TEST(Scheduler, SlowTaskDelaysTheNextAndShowsAsLateness) {
  FakeClock c;
  Scheduler s([&] { return c.now; });
  s.add("slow", 10.0, [&](int64_t) { c.now += 3'000'000; });
  s.add("fast", 10.0, [&](int64_t) {});
  s.run_due();
  auto st = s.stats(false);
  EXPECT_DOUBLE_EQ(st[0].dur_max_us, 3000.0);
  EXPECT_DOUBLE_EQ(st[1].late_max_us, 3000.0);
}

TEST(Scheduler, StatsReportAchievedRateAndReset) {
  FakeClock c;
  Scheduler s([&] { return c.now; });
  s.add("t", 50.0, [](int64_t) {});
  const int64_t end = c.now + 2'000'000'000;
  while (c.now < end) {
    s.run_due();
    c.now = s.next_due_ns();
  }
  auto st = s.stats(true);
  EXPECT_NEAR(st[0].achieved_hz, 50.0, 1.0);
  EXPECT_EQ(st[0].runs, 100U);
  st = s.stats(false);
  EXPECT_EQ(st[0].achieved_hz, 0.0);
  EXPECT_EQ(st[0].runs, 100U);  // lifetime count survives a window reset
}

TEST(Scheduler, SetRateUnknownTask) {
  FakeClock c;
  Scheduler s([&] { return c.now; });
  EXPECT_FALSE(s.set_rate("nope", 1.0));
  EXPECT_EQ(s.find("nope"), -1);
}

TEST(Scheduler, NestedRunSkipsTheRunningTask) {
  FakeClock c;
  Scheduler s([&] { return c.now; });
  int slow = 0;
  int fast = 0;
  s.add("fast", 100.0, [&](int64_t) { ++fast; });
  s.add("slow", 10.0, [&](int64_t) {
    ++slow;
    // A long wait inside the task: the other task keeps its rate through a nested run, and this one
    // is neither re-entered nor counted as due.
    for (int i = 0; i < 5; ++i) {
      c.now += 10'000'000;
      EXPECT_LE(s.next_due_ns(), c.now);  // fast is due; slow (running) is not considered
      s.run_due();
    }
  });
  s.run_due();
  EXPECT_EQ(slow, 1);
  EXPECT_EQ(fast, 6);  // once before the wait, then every 10 ms through it
}

TEST(Scheduler, RunningTaskIsLeftOutOfNextDue) {
  FakeClock c;
  Scheduler s([&] { return c.now; });
  int64_t seen = 0;
  s.add("only", 10.0, [&](int64_t) { seen = s.next_due_ns(); });
  s.run_due();
  EXPECT_EQ(seen, std::numeric_limits<int64_t>::max());
}

}  // namespace
}  // namespace robosense
