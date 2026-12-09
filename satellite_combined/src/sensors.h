// The slower sensors on I2C0, plus the OLED and the bottom AS5600. All of it runs on core 0.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool gyro_ok, rear_ok, adc_ok, battery_ok, oled_ok, body_ok;
    uint32_t oled_pages, oled_errors; // [combined] screen strips sent / failed, to spot I2C trouble
    // Bottom AS5600: the body's angle against the magnet on the stand's fixed axle, 0..2 pi. Zero is wherever the
    // magnet happened to be glued; body_magnet says whether the chip sees it at all
    float body_angle;
    bool body_magnet;
    float gyro;      // rad/s, bias removed, not yet signed for the satellite
    float gyro_bias; // rad/s
    float lux_rear;
    float vbat;
    // Solar wings, from the ADS1115: volts across each 47 ohm load, the power that makes, and the input range in use
    float wing_right_mv, wing_left_mv;
    float wing_right_uw, wing_left_uw;
    float wing_right_range, wing_left_range; // full scale, volts
    bool wing_right_clipped, wing_left_clipped;
} sensors_t;

extern sensors_t sensors;

void sensors_init(void);
void sensors_calibrate_gyro(void); // keep the satellite still for this second
void sensors_read_gyro(void);      // every control step
void sensors_read_rear(void);      // about every 20 ms
void sensors_read_body(void);
// For the self-tests: is anything answering at this I2C0 address, read registers, and the bottom AS5600's health
bool sensors_probe(uint8_t addr);
bool sensors_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, int n);
bool sensors_write_reg(uint8_t addr, uint8_t reg, uint8_t value);
bool sensors_body_health(uint8_t *status, uint8_t *agc, uint16_t *magnitude);      // about every 20 ms, between the rear sensor reads
void sensors_read_adc(void);       // every control step: reads one ADS1115 channel and starts the next
void sensors_read_adc_all(void);   // all three channels now, waiting for each. At start-up

// Sends one 128-byte strip of the frame, about 3.5 ms. The bus stays free between strips, so the gyro
// never has to wait for a whole screen. Returns the next strip number to send.
int oled_send_page(const uint8_t *frame, int page);
