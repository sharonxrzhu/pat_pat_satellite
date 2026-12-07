// pins.h - every pin on the satellite Pico 2 W, in one place.
//
//   GP2  (pin 4)  I2C1 SDA  -> MPU6050 SDA + BH1750 SDA   (imu.c, light.c)
//   GP3  (pin 5)  I2C1 SCL  -> MPU6050 SCL + BH1750 SCL
//   GP4  (pin 6)  I2C0 SDA  -> OLED SDA             (face.c, core 1)
//   GP5  (pin 7)  I2C0 SCL  -> OLED SCL
//   GP15 (pin 20) touch sensor OUT                  (face.c)
//   GP16 (pin 21) servo 1 signal                    (face.c)
//   GP17 (pin 22) servo 2 signal
//   GP18 (pin 24) TB6612 PWMA (20 kHz)              (motor.c)
//   GP19 (pin 25) TB6612 AIN1
//   GP20 (pin 26) TB6612 AIN2
//   GP21 (pin 27) TB6612 STBY
//
// The IMU and light sensor get their own I2C bus (I2C1) so core 0's reads never
// wait behind core 1's OLED frames on I2C0. Addresses: MPU6050 0x68, BH1750 0x23.
#ifndef PATPAT_PINS_H
#define PATPAT_PINS_H

#define IMU_I2C        i2c1
#define PIN_IMU_SDA    2
#define PIN_IMU_SCL    3

#define PIN_MOT_PWM    18
#define PIN_MOT_IN1    19
#define PIN_MOT_IN2    20
#define PIN_MOT_STBY   21

#endif
