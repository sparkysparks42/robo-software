// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

#include "core/cpu_placement.hpp"

#include <pthread.h>
#include <sched.h>
#include <sys/prctl.h>

#include <cstring>

#include "core/log.hpp"

namespace robosense {

bool LinuxCpuPlacement::place_current_thread(const std::string& label, const std::vector<int>& cpus,
                                             int fifo_priority) {
  bool ok = true;
  ::prctl(PR_SET_NAME, label.substr(0, 15).c_str(), 0, 0, 0);
  if (!cpus.empty()) {
    cpu_set_t set;
    CPU_ZERO(&set);
    for (int c : cpus) {
      CPU_SET(c, &set);
    }
    const int err = ::pthread_setaffinity_np(::pthread_self(), sizeof(set), &set);
    if (err != 0) {
      RS_WARN("%s: affinity not applied: %s", label.c_str(), std::strerror(err));
      ok = false;
    }
  }
  if (fifo_priority > 0) {
    sched_param sp{};
    sp.sched_priority = fifo_priority;
    const int err = ::pthread_setschedparam(::pthread_self(), SCHED_FIFO, &sp);
    if (err != 0) {
      RS_WARN("%s: SCHED_FIFO %d not applied: %s", label.c_str(), fifo_priority, std::strerror(err));
      ok = false;
    }
  }
  std::string where;
  for (int c : cpus) {
    where += (where.empty() ? "" : ",") + std::to_string(c);
  }
  RS_INFO("%s: cpus=[%s] fifo=%d%s", label.c_str(), where.c_str(), fifo_priority,
          ok ? "" : " (partially applied)");
  return ok;
}

}  // namespace robosense
