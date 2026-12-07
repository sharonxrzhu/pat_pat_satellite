// The slower sensors on I2C0, plus the OLED and the bottom compass. All of it runs on core 0.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool gyro_ok, rear_ok, adc_ok, battery_ok, oled_ok, body_ok; // oled_ok: both eye screens answered
    bool oled_each[2];     // [SCREEN_LEFT 0x3C, SCREEN_RIGHT 0x3D] answered at start-up
    bool oled_redraw;      // a screen was set up again or drawn on by the self-test: send it everything again
    int16_t gyro_raw;      // last Z reading, counts (131 per deg/s); +/-32767 means past 250 deg/s
    uint32_t gyro_same;    // readings in a row that came back exactly equal (a frozen or asleep MPU-6050)
    uint32_t gyro_errors;  // failed reads since power-on
    uint32_t gyro_reinits; // times it was set up again after freezing or not answering for a second
    uint16_t rear_raw;     // last rear BH1750 count; 65535 means saturated
    uint32_t rear_errors;  // failed reads since power-on
    uint32_t oled_errors;  // OLED writes that failed or were cut off
    bool i2c0_clear; // SDA and SCL both high at start-up (false: a chip or a short holds the bus)
    // Bottom compass (GY-271): the body's angle against the magnet on the stand's fixed axle, 0..2 pi, once
    // calibrated (`calbody`). Zero is where the body was when calibration started, or where `calbody zero` was.
    float body_angle;
    bool body_cal;          // calibrated: body_angle means something
    bool body_saturated;    // a reading hit the chip's limit (over about 8 gauss): the magnet is too close
    float body_gauss;       // field strength the chip sees
    int16_t body_raw[3];    // last reading, counts
    const char *body_chip;  // "QMC5883L", "HMC5883L", "QMC5883P", or NULL if nothing answered
    uint8_t body_addr;
    float gyro;      // rad/s, bias removed, not yet signed for the satellite
    float gyro_bias; // rad/s
    float lux_rear;
    float vbat;
    // Solar wings, from the Pico ADC: volts across each 47 ohm load, the power that makes, and the ADC's full scale
    bool solar_on; // wing voltages being read (SOLAR_SENSE, `solar on|off`); off: both 0
    float wing_right_mv, wing_left_mv;
    float wing_right_uw, wing_left_uw;
    float wing_right_range, wing_left_range; // full scale, volts
    bool wing_right_clipped, wing_left_clipped;
} sensors_t;

extern sensors_t sensors;

void sensors_init(void);
float sensors_calibrate_gyro(void); // keep the satellite still for this second. Returns the noise seen, deg/s (-1: no gyro)
void sensors_read_gyro(void);      // every control step
void sensors_read_rear(void);      // about every 20 ms
void sensors_read_body(void);      // about every 20 ms, between the rear sensor reads; also runs a calibration
// Bottom compass calibration: start it, then turn the body at least one full turn on the stand by hand. It ends by
// itself once the gyro has seen 400 degrees, or after 60 s, or on sensors_body_cal_end(true).
bool sensors_body_cal_start(void);     // false if the compass is not answering
void sensors_body_cal_end(bool use_it); // finish now and fit (true), or throw it away (false)
bool sensors_body_cal_running(void);
bool sensors_body_cal_load(const float v[9]); // the nine numbers of a BODYCAL line
void sensors_body_cal_print(void);     // "BODYCAL v1 ..." or "BODYCAL none"
bool sensors_body_cal_get(float v[9]);  // the nine numbers, for the flash record; false if not calibrated
void sensors_body_zero(void);          // the body's angle here becomes 0
bool sensors_body_reinit(void);        // look for the chip again and set it up (self-test, after re-plugging)
// For the self-tests: is anything answering at this I2C0 address, read and write registers
bool sensors_probe(uint8_t addr);
bool i2c_bus_clear(unsigned sda, unsigned scl); // free a bus a chip is holding low; false: still stuck (swi2c.c)
extern uint32_t i2c0_baud;                      // I2C0 speed the SDK set
bool sensors_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, int n);
bool sensors_write_reg(uint8_t addr, uint8_t reg, uint8_t value);
void sensors_read_adc(void);       // every control step: both wings, and the battery every tenth call (Pico ADC)
void sensors_read_adc_all(void);   // all three channels now, waiting for each. At start-up
void sensors_solar(bool on);       // start or stop reading the wings (GP27/GP28)

// Sends one 128-byte strip of the frame, about 3.5 ms. The bus stays free between strips, so the gyro
// never has to wait for a whole screen. Returns the next strip number to send.
// v2: two eye screens (screens.h). Sets one up (start-up and the self-test); writes n bytes of a page from a column.
// A screen that did not answer at start-up is skipped (oled_send returns true without writing).
bool oled_init(int screen);
bool oled_send(int screen, int page, int col, const uint8_t *data, int n);
