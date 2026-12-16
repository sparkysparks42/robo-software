// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// Thread placement: CPU affinity and SCHED_FIFO for the calling thread. Behind an interface so a
// platform with its own mechanism (cgroups cpusets, Jetson core clusters) can supply another.
//
// Fails soft, like procs/sched.py: a thread that cannot get its core or priority logs a warning
// and runs anyway. Degraded timing is a performance problem; refusing to start is an outage.
#pragma once

#include <string>
#include <vector>

namespace robosense {

class CpuPlacement {
 public:
  virtual ~CpuPlacement() = default;
  // Empty cpus = leave affinity alone. fifo_priority 0 = SCHED_OTHER.
  virtual bool place_current_thread(const std::string& label, const std::vector<int>& cpus,
                                    int fifo_priority) = 0;
};

class LinuxCpuPlacement final : public CpuPlacement {
 public:
  bool place_current_thread(const std::string& label, const std::vector<int>& cpus,
                            int fifo_priority) override;
};

}  // namespace robosense
