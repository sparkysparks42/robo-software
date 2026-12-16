// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

/* robosense's platform layer for ST's VL53L5CX ULD (third_party/st_vl53l5cx), which includes
 * "platform.h" and calls the functions declared here. drivers/vl53l5cx.cpp implements them on
 * RsTofIo (drivers/tof_io.hpp). */
#ifndef ROBOSENSE_VL53L5CX_PLATFORM_H
#define ROBOSENSE_VL53L5CX_PLATFORM_H

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

struct RsTofIo;

typedef struct {
  uint16_t address; /* 8-bit form (7-bit << 1), as the ULD keeps it */
  struct RsTofIo* io;
} VL53L5CX_Platform;

#define VL53L5CX_NB_TARGET_PER_ZONE 1U

/* Only distance and target status are sent, as drivers/vl53l5cx.py configures it: the other
 * result blocks would add ~800 bytes per frame that nothing reads. */
#define VL53L5CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L5CX_DISABLE_NB_SPADS_ENABLED
#define VL53L5CX_DISABLE_NB_TARGET_DETECTED
#define VL53L5CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L5CX_DISABLE_RANGE_SIGMA_MM
#define VL53L5CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L5CX_DISABLE_MOTION_INDICATOR

uint8_t RdByte(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_value);
uint8_t WrByte(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t value);
uint8_t RdMulti(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_values, uint32_t size);
uint8_t WrMulti(VL53L5CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_values, uint32_t size);
/* Reverses the bytes of every 32-bit word (the device is big-endian, the host little). */
void SwapBuffer(uint8_t* buffer, uint16_t size);
uint8_t WaitMs(VL53L5CX_Platform* p_platform, uint32_t TimeMs);

#ifdef __cplusplus
}
#endif

#endif
