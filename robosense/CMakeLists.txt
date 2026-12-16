# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

cmake_minimum_required(VERSION 3.22)
project(robosense VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

# scikit-build-core (pip install) builds only the Python module.
if(SKBUILD)
  set(_rs_default_native OFF)
else()
  set(_rs_default_native ON)
endif()
option(ROBOSENSE_BUILD_DAEMON "Build the robosense daemon" ${_rs_default_native})
option(ROBOSENSE_BUILD_TESTS "Build the GoogleTest suite" ${_rs_default_native})
option(ROBOSENSE_BUILD_PYTHON "Build the robosense_py module" ON)
option(ROBOSENSE_BUILD_SPIKES "Build the phase-0 hardware spikes" OFF)
option(ROBOSENSE_WERROR "Treat warnings as errors" ON)
set(ROBOSENSE_SANITIZE "" CACHE STRING "Sanitizers for every target: '', 'address,undefined' or 'thread'")

if(ROBOSENSE_SANITIZE)
  add_compile_options(-fsanitize=${ROBOSENSE_SANITIZE} -fno-omit-frame-pointer)
  add_link_options(-fsanitize=${ROBOSENSE_SANITIZE})
endif()

find_package(Threads REQUIRED)

# Warnings apply to our code only; vendored headers are included as SYSTEM.
add_library(robosense_warnings INTERFACE)
target_compile_options(robosense_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Wconversion
                       -Wno-sign-conversion $<$<BOOL:${ROBOSENSE_WERROR}>:-Werror>)

add_library(tomlplusplus INTERFACE)
target_include_directories(tomlplusplus SYSTEM INTERFACE third_party/tomlplusplus)

# Header-only layout + reader helpers, shared by the daemon and the Python module.
add_library(robosense_shm INTERFACE)
target_include_directories(robosense_shm INTERFACE include ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(robosense_shm INTERFACE Threads::Threads)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_link_libraries(robosense_shm INTERFACE rt)
endif()

# libcamera is the one system dependency; without it the daemon builds with no camera.
find_package(PkgConfig)
if(PkgConfig_FOUND)
  pkg_check_modules(LIBCAMERA IMPORTED_TARGET libcamera)
endif()

if(ROBOSENSE_BUILD_DAEMON OR ROBOSENSE_BUILD_TESTS)
  # ST's ToF drivers (C, BSD-3) with robosense's platform layer. Each ULD includes "platform.h",
  # so each is built with only its own platform directory on the path, into object libraries.
  foreach(_tof vl53l5cx vl53l4cd)
    add_library(rs_${_tof} OBJECT third_party/st_${_tof}/${_tof}_api.c drivers/${_tof}.cpp)
    target_include_directories(rs_${_tof} SYSTEM PRIVATE third_party/st_${_tof})
    target_include_directories(rs_${_tof} PRIVATE drivers/st_platform/${_tof})
    target_link_libraries(rs_${_tof} PRIVATE robosense_shm robosense_warnings)
    set_source_files_properties(third_party/st_${_tof}/${_tof}_api.c PROPERTIES COMPILE_OPTIONS "-w")
  endforeach()

  add_library(robosense_core STATIC
    core/config.cpp
    core/cpu_placement.cpp
    core/msgpack.cpp
    core/scheduler.cpp
    camera/camera.cpp
    drivers/battery.cpp
    drivers/encoder.cpp
    drivers/gpio_edge.cpp
    drivers/icm20948.cpp
    drivers/imu_filters.cpp
    drivers/linux_i2c_bus.cpp
    drivers/linux_spi_bus.cpp
    drivers/pca9685.cpp
    drivers/pmw3901.cpp
    drivers/tof_io.cpp
    daemon/command_server.cpp
    daemon/daemon.cpp
    $<TARGET_OBJECTS:rs_vl53l5cx>
    $<TARGET_OBJECTS:rs_vl53l4cd>
  )
  target_link_libraries(robosense_core PUBLIC robosense_shm m PRIVATE tomlplusplus robosense_warnings)
  if(LIBCAMERA_FOUND)
    target_sources(robosense_core PRIVATE camera/libcamera_backend.cpp)
    target_compile_definitions(robosense_core PUBLIC ROBOSENSE_HAVE_LIBCAMERA=1)
    # libcamera's headers are not -Wconversion clean.
    get_target_property(_lc_inc PkgConfig::LIBCAMERA INTERFACE_INCLUDE_DIRECTORIES)
    target_include_directories(robosense_core SYSTEM PRIVATE ${_lc_inc})
    target_link_libraries(robosense_core PRIVATE PkgConfig::LIBCAMERA)
    message(STATUS "robosense: camera via libcamera ${LIBCAMERA_VERSION}")
  else()
    message(STATUS "robosense: libcamera not found, building without the camera")
  endif()
endif()

if(ROBOSENSE_BUILD_DAEMON)
  add_executable(robosense daemon/main.cpp)
  target_link_libraries(robosense PRIVATE robosense_core robosense_warnings)
  install(TARGETS robosense RUNTIME DESTINATION bin)
endif()

if(ROBOSENSE_BUILD_TESTS)
  find_package(GTest REQUIRED)
  enable_testing()
  add_executable(robosense_tests
    tests/test_battery.cpp
    tests/test_camera.cpp
    tests/test_command.cpp
    tests/test_config.cpp
    tests/test_encoder.cpp
    tests/test_imu.cpp
    tests/test_imu_parity.cpp
    tests/test_msgpack.cpp
    tests/test_optical_flow.cpp
    tests/test_pmw3901.cpp
    tests/test_scheduler.cpp
    tests/test_seqlock.cpp
    tests/test_servo.cpp
    tests/test_tof.cpp
  )
  target_link_libraries(robosense_tests PRIVATE robosense_core robosense_warnings GTest::gtest_main)
  target_compile_definitions(robosense_tests PRIVATE ROBOSENSE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  include(GoogleTest)
  gtest_discover_tests(robosense_tests DISCOVERY_TIMEOUT 30)
endif()

if(ROBOSENSE_BUILD_PYTHON)
  find_package(Python 3.9 COMPONENTS Interpreter Development.Module OPTIONAL_COMPONENTS Development.SABIModule)
  if(Python_FOUND)
    execute_process(COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
                    OUTPUT_STRIP_TRAILING_WHITESPACE OUTPUT_VARIABLE nanobind_ROOT
                    RESULT_VARIABLE _nb_result ERROR_QUIET)
  endif()
  if(Python_FOUND AND _nb_result EQUAL 0)
    find_package(nanobind CONFIG REQUIRED)
    nanobind_add_module(_native NB_STATIC python/native_module.cpp)
    target_link_libraries(_native PRIVATE robosense_shm)
    # nanobind's headers trip -Wshadow/-Wpedantic, so the module gets the base warning set.
    target_compile_options(_native PRIVATE -Wall -Wextra $<$<BOOL:${ROBOSENSE_WERROR}>:-Werror>)
    if(SKBUILD)
      install(TARGETS _native LIBRARY DESTINATION robosense_py)
    else()
      # In-tree dev builds: put the module next to the package sources' copy in the build dir.
      set_target_properties(_native PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/python/robosense_py)
      add_custom_target(robosense_py_sources ALL
                        COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_CURRENT_SOURCE_DIR}/python/robosense_py
                                ${CMAKE_BINARY_DIR}/python/robosense_py)
    endif()
  elseif(SKBUILD)
    message(FATAL_ERROR "nanobind not found for ${Python_EXECUTABLE}")
  else()
    message(STATUS "robosense_py skipped: Python or nanobind not found")
  endif()
endif()

if(ROBOSENSE_BUILD_SPIKES)
  add_subdirectory(spikes)
endif()
