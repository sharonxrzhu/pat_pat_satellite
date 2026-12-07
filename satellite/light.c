// light.c - BH1750 ambient light sensor (GY-302). Commands from the datasheet:
//   0x01 power on    0x10 continuous high-resolution mode (1 lx, ~120 ms per reading)
// Reading: 2 bytes, big-endian, lux = raw / 1.2.
// Wiring: VCC 3V3, GND, SCL -> GP3, SDA -> GP2 (same bus as the MPU6050: the
// two chips have different addresses, 0x23 and 0x68). ADDR unconnected = 0x23.
#include "light.h"
#include "pins.h"
#include "motion_config.h"
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

static bool     present;
static float    lux, level;
static uint32_t fails;
static uint64_t next_read_us, retry_at_us;

static bool cmd(uint8_t c) {
    return i2c_write_timeout_us(IMU_I2C, BH1750_ADDR, &c, 1, false, 2000) == 1;
}

static bool start(uint64_t now) {
    bool ok = cmd(0x01) && cmd(0x10);
    next_read_us = now + 180000;          // first conversion takes up to 180 ms
    fails = 0;
    return ok;
}

void light_init(void) { present = start(time_us_64()); }

bool light_update(uint64_t now) {
    if (!present) {
        if (now < retry_at_us) return false;
        retry_at_us = now + 1000000;
        present = start(now);
        return false;
    }
    if (now < next_read_us) return false;
    next_read_us = now + 120000;

    uint8_t b[2];
    if (i2c_read_timeout_us(IMU_I2C, BH1750_ADDR, b, 2, false, 2000) != 2) {
        if (++fails >= 3) { present = false; retry_at_us = now + 1000000; }
        return false;
    }
    fails = 0;
    lux = (float)((b[0] << 8) | b[1]) / 1.2f;
    level = log10f(1.0f + lux) / log10f(1.0f + LUX_FULL);
    if (level > 1.0f) level = 1.0f;
    return true;
}

bool  light_ok(void)    { return present; }
float light_lux(void)   { return lux; }
float light_level(void) { return present ? level : 0.0f; }
