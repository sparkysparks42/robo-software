// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "core/scheduler.hpp"

#include <algorithm>
#include <cmath>
#include <utility>


namespace robosense {
namespace {

int64_t period_for(double rate_hz) {
  return rate_hz > 0.0 ? static_cast<int64_t>(std::llround(1e9 / rate_hz)) : 0;
}

}  // namespace

Scheduler::Scheduler(Clock clock) : clock_(std::move(clock)) {}

int Scheduler::add(std::string name, double rate_hz, Fn fn) {
  Task t;
  t.name = std::move(name);
  t.fn = std::move(fn);
  tasks_.push_back(std::move(t));
  const int id = static_cast<int>(tasks_.size()) - 1;
  set_rate(tasks_.back().name, rate_hz);
  return id;
}

bool Scheduler::set_rate(const std::string& name, double rate_hz) {
  const int id = find(name);
  if (id < 0) {
    return false;
  }
  Task& t = tasks_[static_cast<size_t>(id)];
  const int64_t now = clock_();
  t.rate_hz = rate_hz > 0.0 ? rate_hz : 0.0;
  t.period_ns = period_for(t.rate_hz);
  t.due_ns = t.period_ns > 0 ? now : std::numeric_limits<int64_t>::max();
  reset_window(t, now);
  return true;
}

int Scheduler::find(const std::string& name) const {
  for (size_t i = 0; i < tasks_.size(); ++i) {
    if (tasks_[i].name == name) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

double Scheduler::rate(int id) const { return tasks_.at(static_cast<size_t>(id)).rate_hz; }

int64_t Scheduler::next_due_ns() const {
  int64_t due = std::numeric_limits<int64_t>::max();
  for (const auto& t : tasks_) {
    if (!t.running) {
      due = std::min(due, t.due_ns);
    }
  }
  return due;
}

int Scheduler::run_due(const std::function<void()>& between) {
  int ran = 0;
  for (;;) {
    const int64_t now = clock_();
    Task* next = nullptr;
    for (auto& t : tasks_) {
      if (t.period_ns > 0 && !t.running && t.due_ns <= now && (next == nullptr || t.due_ns < next->due_ns)) {
        next = &t;
      }
    }
    if (next == nullptr) {
      return ran;
    }
    Task& t = *next;
    const int64_t late = now - t.due_ns;
    t.running = true;
    t.fn(now);
    t.running = false;
    const int64_t end = clock_();
    t.late.add(late);
    t.dur.add(end - now);
    if (t.last_start_ns != 0) {
      const int64_t interval = now - t.last_start_ns;
      t.interval.add(interval);
      if (interval >= 2 * t.period_ns) {
        ++t.gaps_2x;
      }
    }
    t.last_start_ns = now;
    ++t.runs;
    ++t.window_runs;
    t.due_ns += t.period_ns;
    if (t.due_ns <= end - t.period_ns) {
      // More than a whole period behind: drop the missed slots, keep the phase.
      const int64_t behind = (end - t.due_ns) / t.period_ns;
      t.overruns += static_cast<uint64_t>(behind);
      t.due_ns += behind * t.period_ns;
    }
    ++ran;
    if (between) {
      between();
    }
  }
}

void Scheduler::reset_window(Task& t, int64_t now) {
  t.window_start_ns = now;
  t.window_runs = 0;
  t.gaps_2x = 0;
  t.late.clear();
  t.dur.clear();
  t.interval.clear();
}

std::vector<TaskStats> Scheduler::stats(bool reset) {
  const int64_t now = clock_();
  std::vector<TaskStats> out;
  out.reserve(tasks_.size());
  for (auto& t : tasks_) {
    TaskStats s;
    s.name = t.name;
    s.configured_hz = t.rate_hz;
    s.runs = t.runs;
    s.overruns = t.overruns;
    s.window_sec = static_cast<double>(now - t.window_start_ns) / 1e9;
    s.achieved_hz = s.window_sec > 0.0 ? static_cast<double>(t.window_runs) / s.window_sec : 0.0;
    s.late_p50_us = t.late.p_us(0.50);
    s.late_p99_us = t.late.p_us(0.99);
    s.late_max_us = t.late.max_us();
    s.dur_p50_us = t.dur.p_us(0.50);
    s.dur_p99_us = t.dur.p_us(0.99);
    s.dur_max_us = t.dur.max_us();
    s.dur_mean_us = t.dur.mean_us();
    s.interval_mean_us = t.interval.mean_us();
    s.interval_p50_us = t.interval.p_us(0.50);
    s.interval_p95_us = t.interval.p_us(0.95);
    s.interval_p99_us = t.interval.p_us(0.99);
    s.interval_max_us = t.interval.max_us();
    s.gaps_2x = t.gaps_2x;
    out.push_back(std::move(s));
    if (reset) {
      reset_window(t, now);
    }
  }
  return out;
}

}  // namespace robosense
