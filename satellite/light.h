// light.h - one BH1750 (GY-302 board) digital light sensor on I2C1, shared with
// the MPU6050. Reports lux; the satellite turns to find the brightest direction.
#ifndef PATPAT_LIGHT_H
#define PATPAT_LIGHT_H
#include <stdint.h>
#include <stdbool.h>

// Call once AFTER imu_init() (which sets up the I2C1 bus).
void  light_init(void);

// Call every 10 ms. Returns true when a NEW reading arrived (about every 120 ms).
// A missing sensor is re-probed once a second; nothing here blocks for long.
bool  light_update(uint64_t now_us);

bool  light_ok(void);       // sensor answering
float light_lux(void);      // latest reading, lux (room ~100-500, phone torch close up ~5000+)
float light_level(void);    // 0..1 on a log scale (for the face / virtual energy)

#endif
