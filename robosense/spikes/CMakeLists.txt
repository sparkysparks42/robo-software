# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

# Phase-0 hardware spikes: standalone programs, not part of the daemon.
if(LIBCAMERA_FOUND)
  add_executable(camera_spike camera_spike.cpp)
  target_link_libraries(camera_spike PRIVATE PkgConfig::LIBCAMERA Threads::Threads)
endif()

if(TARGET robosense_core)
  add_executable(tof_spike tof_spike.cpp)
  target_link_libraries(tof_spike PRIVATE robosense_core robosense_warnings)
  add_executable(pmw3901_spike pmw3901_spike.cpp)
  target_link_libraries(pmw3901_spike PRIVATE robosense_core robosense_warnings)
endif()
