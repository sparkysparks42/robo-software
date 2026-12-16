// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

// PCA9685 servo board (SparkFun Pi Servo Hat), port of what drivers/servo.py uses from
// pi_servo_hat / qwiic_pca9685.
//
// configure() leaves the chip as servosInit() does: 50 Hz (prescale 121, internal 25 MHz clock),
// awake, register auto-increment on. A chip already in that state is left alone, so a daemon
// restart does not glitch servos that are holding a position. (servosInit() also sends a
// general-call software reset, which turns every output off; the daemon does not.)
//
// set_position() is pi_servo_hat.move_servo_position(channel, position) with swing 90: ON at 0,
// OFF at round((position / 90 * (max - min) + min) ms / (period / 4096)), written as one
// auto-increment transaction. The caller's offsets, clamps and ramping stay in drivers/servo.py.
#pragma once

#include <cstdint>

#include "core/config.hpp"
#include "drivers/i2c_bus.hpp"

namespace robosense {

namespace pca {
inline constexpr uint8_t kMode1 = 0x00;
inline constexpr uint8_t kLed0OnL = 0x06;
inline constexpr uint8_t kPreScale = 0xFE;
inline constexpr uint8_t kMode1Sleep = 1U << 4;
inline constexpr uint8_t kMode1AutoIncrement = 1U << 5;
inline constexpr uint8_t kMode1Restart = 1U << 7;
inline constexpr double kOscHz = 25e6;
}  // namespace pca

// round() is Python's round(): half to even.
uint8_t pca_prescale(double pwm_hz);
uint16_t pca_off_count(double position, double pwm_hz, double min_pulse_ms, double max_pulse_ms);

class Pca9685 {
 public:
  Pca9685(I2cBus& bus, uint8_t address) : bus_(bus), addr_(address) {}

  int probe();  // MODE1 answers
  // Returns 0 and sets `changed` when it had to (re)configure the chip.
  int configure(double pwm_hz, bool& changed);
  int set_off_count(int channel, uint16_t off);

 private:
  int read_reg(uint8_t reg, uint8_t& out);
  int write_reg(uint8_t reg, uint8_t value);

  I2cBus& bus_;
  uint8_t addr_;
};

}  // namespace robosense
