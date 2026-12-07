// imu.h - MPU6050 (GY-521 board) on I2C1: yaw rate + accelerometer magnitude.
#ifndef PATPAT_IMU_H
#define PATPAT_IMU_H
#include <stdint.h>
#include <stdbool.h>

// Call once at boot (blocks ~150 ms). Returns true if the chip answered.
bool  imu_init(void);

// Call every 10 ms from the control loop. `still`: the motor is not driving,
// so samples can be used to (re)learn the gyro bias. Never blocks for long:
// every I2C transfer has a timeout, and a missing chip is re-probed once a second.
void  imu_update(bool still, uint64_t now_us);

bool  imu_ok(void);          // answering AND gyro bias learned
float imu_rate_cw(void);     // deg/s, + = clockwise seen from above
float imu_accel_g(void);     // |acceleration| in g (1.0 at rest)
uint8_t imu_who_am_i(void);  // 0x68 on a genuine MPU6050 (clones: 0x70, 0x72, 0x98)

#endif
