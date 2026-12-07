// imu.c - MPU6050 driver. Register numbers from the MPU-6000/6050 register map.
//   0x6B PWR_MGMT_1  : 0x80 reset, 0x01 wake + clock from X gyro PLL
//   0x1A CONFIG      : 0x03 digital low-pass ~44 Hz
//   0x1B GYRO_CONFIG : 0x08 +-500 deg/s -> 65.5 LSB per deg/s
//   0x1C ACCEL_CONFIG: 0x00 +-2 g       -> 16384 LSB per g
//   0x19 SMPLRT_DIV  : 9 -> 1 kHz / 10 = 100 Hz, matches the control loop
//   0x3B..0x48       : ACCEL_XYZ, TEMP, GYRO_XYZ, big-endian int16
//   0x75 WHO_AM_I
#include "imu.h"
#include "pins.h"
#include "motion_config.h"
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

#define ADDR          0x68     // AD0 low (GY-521 default)
#define GYRO_LSB      65.5f
#define ACCEL_LSB     16384.0f
#define CAL_SAMPLES   150      // 1.5 s of still samples
#define MAX_FAILS     5

static bool     present, calibrated;
static uint8_t  who;
static uint32_t fails, cal_n;
static float    cal_sum, bias;
static float    rate_cw, accel_g = 1.0f;
static uint64_t retry_at;

static bool wr(uint8_t reg, uint8_t v) {
    uint8_t b[2] = {reg, v};
    return i2c_write_timeout_us(IMU_I2C, ADDR, b, 2, false, 2000) == 2;
}

static bool rd(uint8_t reg, uint8_t *d, size_t n) {
    if (i2c_write_timeout_us(IMU_I2C, ADDR, &reg, 1, true, 2000) != 1) return false;
    return i2c_read_timeout_us(IMU_I2C, ADDR, d, n, false, 1000 + 100 * n) == (int)n;
}

// Wake + configure. No reset and no sleep, so it is safe to retry from the loop.
static bool configure(void) {
    if (!rd(0x75, &who, 1) || who == 0x00 || who == 0xFF) return false;
    return wr(0x6B, 0x01) && wr(0x1A, 0x03) && wr(0x1B, 0x08) && wr(0x1C, 0x00) && wr(0x19, 9);
}

bool imu_init(void) {
    i2c_init(IMU_I2C, 400 * 1000);
    gpio_set_function(PIN_IMU_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_IMU_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_IMU_SDA);      // GY-521 has its own 4.7k pull-ups too
    gpio_pull_up(PIN_IMU_SCL);
    if (wr(0x6B, 0x80)) sleep_ms(100);   // reset (ignored if absent)
    present = configure();
    calibrated = false;
    cal_n = 0; cal_sum = 0;
    return present;
}

void imu_update(bool still, uint64_t now_us) {
    if (!present) {
        if (now_us < retry_at) return;
        retry_at = now_us + 1000000;
        present = configure();
        fails = 0;
        if (!present) return;
        calibrated = false; cal_n = 0; cal_sum = 0;   // relearn bias after a re-plug
    }

    uint8_t b[14];
    if (!rd(0x3B, b, sizeof b)) {
        if (++fails >= MAX_FAILS) { present = false; retry_at = now_us + 1000000; }
        return;
    }
    fails = 0;
    int16_t ax = (int16_t)(b[0] << 8 | b[1]);
    int16_t ay = (int16_t)(b[2] << 8 | b[3]);
    int16_t az = (int16_t)(b[4] << 8 | b[5]);
    int16_t gz = (int16_t)(b[12] << 8 | b[13]);

    float fx = ax / ACCEL_LSB, fy = ay / ACCEL_LSB, fz = az / ACCEL_LSB;
    accel_g = sqrtf(fx * fx + fy * fy + fz * fz);

    float raw = gz / GYRO_LSB;              // deg/s, sensor +Z (counter-clockwise if chip faces up)
    if (!calibrated) {
        if (still) { cal_sum += raw; cal_n++; }
        if (cal_n >= CAL_SAMPLES) { bias = cal_sum / cal_n; calibrated = true; }
        rate_cw = 0;
        return;
    }
    rate_cw = IMU_CW_SIGN * (raw - bias);
    // Slowly follow bias drift while the motor is off and nothing is moving.
    if (still && fabsf(rate_cw) < 1.0f) bias += 0.002f * (raw - bias);
}

bool    imu_ok(void)       { return present && calibrated; }
float   imu_rate_cw(void)  { return rate_cw; }
float   imu_accel_g(void)  { return accel_g; }
uint8_t imu_who_am_i(void) { return who; }
