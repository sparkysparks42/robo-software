// SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
// SPDX-License-Identifier: MIT

/* robosense's platform layer for ST's VL53L4CD ULD (third_party/st_vl53l4cd), which includes
 * "platform.h" and calls the functions declared here. drivers/vl53l4cd.cpp implements them on
 * RsTofIo (drivers/tof_io.hpp). */
#ifndef ROBOSENSE_VL53L4CD_PLATFORM_H
#define ROBOSENSE_VL53L4CD_PLATFORM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct RsTofIo;

typedef struct RsL4cdDev {
  uint16_t address; /* 8-bit form (7-bit << 1), as the ULD names addresses */
  struct RsTofIo* io;
} RsL4cdDev;

typedef RsL4cdDev* Dev_t;

uint8_t VL53L4CD_RdByte(Dev_t dev, uint16_t RegisterAdress, uint8_t* p_value);
uint8_t VL53L4CD_WrByte(Dev_t dev, uint16_t RegisterAdress, uint8_t value);
uint8_t VL53L4CD_RdWord(Dev_t dev, uint16_t RegisterAdress, uint16_t* p_value);
uint8_t VL53L4CD_WrWord(Dev_t dev, uint16_t RegisterAdress, uint16_t value);
uint8_t VL53L4CD_RdDWord(Dev_t dev, uint16_t RegisterAdress, uint32_t* p_value);
uint8_t VL53L4CD_WrDWord(Dev_t dev, uint16_t RegisterAdress, uint32_t value);
uint8_t VL53L4CD_WaitMs(Dev_t dev, uint32_t TimeMs);

#ifdef __cplusplus
}
#endif

#endif
