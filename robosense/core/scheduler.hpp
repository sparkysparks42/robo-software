// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Earliest-deadline-first scheduler for the bus-owner thread.
//
// Every sensor on the shared I2C bus is a periodic task. The bus thread asks for the next due
// time, sleeps until then (or until a command or interrupt wakes it), and calls run_due(), which
// runs every task whose deadline has passed, earliest first. One thread, so bus transactions never
// overlap and no lock is needed.
//
// A task that falls more than a whole period behind skips the missed slots (counted as overruns)
// instead of running back to back to catch up: a burst of stale reads is worth less than the bus
// time it would take from the IMU.
//
// run_due() may be called again from inside a task (the bus thread does so while a ToF sensor
// waits through a reset): the nested call runs the other due tasks and skips the ones already
// running, so one slow task does not starve the rest.
#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "core/stats.hpp"

namespace robosense {

struct TaskStats {
  std::string name;
  double configured_hz = 0.0;
  double achieved_hz = 0.0;
  uint64_t runs = 0;
  uint64_t overruns = 0;
  double late_p50_us = 0.0;  // start time minus deadline
  double late_p99_us = 0.0;
  double late_max_us = 0.0;
  double dur_p50_us = 0.0;  // how long the task held the bus
  double dur_p99_us = 0.0;
  double dur_max_us = 0.0;
  double dur_mean_us = 0.0;
  double interval_mean_us = 0.0;  // start to start
  double interval_p50_us = 0.0;
  double interval_p95_us = 0.0;
  double interval_p99_us = 0.0;
  double interval_max_us = 0.0;
  uint64_t gaps_2x = 0;  // intervals >= 2x the period ("late" in the robot's telemetry)
  double window_sec = 0.0;
};

class Scheduler {
 public:
  using Fn = std::function<void(int64_t now_ns)>;
  using Clock = std::function<int64_t()>;

  explicit Scheduler(Clock clock);

  // rate_hz <= 0 adds the task disabled. Returns the task id.
  int add(std::string name, double rate_hz, Fn fn);
  bool set_rate(const std::string& name, double rate_hz);
  [[nodiscard]] int find(const std::string& name) const;
  [[nodiscard]] double rate(int id) const;

  // Deadline of the soonest enabled task that is not running, or INT64_MAX when there is none.
  [[nodiscard]] int64_t next_due_ns() const;

  // Runs every enabled task whose deadline is <= now, earliest deadline first, re-reading the
  // clock after each so a slow task pushes the rest later instead of hiding their lateness.
  // `between` runs after every task: the bus thread uses it to serve a pending IMU interrupt
  // before the next scheduled read. Tasks already running (an outer run_due's) are skipped.
  int run_due(const std::function<void()>& between = {});

  [[nodiscard]] std::vector<TaskStats> stats(bool reset);

 private:
  struct Task {
    std::string name;
    double rate_hz = 0.0;
    int64_t period_ns = 0;
    int64_t due_ns = std::numeric_limits<int64_t>::max();
    Fn fn;
    bool running = false;
    uint64_t runs = 0;
    uint64_t overruns = 0;
    int64_t window_start_ns = 0;
    uint64_t window_runs = 0;
    uint64_t gaps_2x = 0;
    int64_t last_start_ns = 0;
    History late;
    History dur;
    History interval;
  };

  void reset_window(Task& t, int64_t now);

  Clock clock_;
  std::vector<Task> tasks_;
};

}  // namespace robosense
