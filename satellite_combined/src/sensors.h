// The slower sensors on I2C0, plus the OLED and the bottom compass. All of it runs on core 0.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool gyro_ok, rear_ok, adc_ok, battery_ok, oled_ok, body_ok;
    int16_t gyro_raw;      // last Z reading, counts (131 per deg/s); +/-32767 means past 250 deg/s
    uint32_t gyro_same;    // readings in a row that came back exactly equal (a frozen or asleep MPU-6050)
    uint32_t gyro_errors;  // failed reads since power-on
    uint32_t gyro_reinits; // times it was set up again after freezing or not answering for a second
    uint16_t rear_raw;     // last rear BH1750 count; 65535 means saturated
    uint32_t rear_errors;  // failed reads since power-on
    uint32_t oled_errors;  // OLED writes that failed or were cut off
    uint32_t adc_errors;   // ADS1115 reads or starts that failed (always 0 on the Pico ADC)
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
    // The rest of the MPU-6050, read at 10 Hz for the ground station's charts (the control loop only uses gyro Z)
    bool imu_ok;
    float accel[3];   // g, X Y Z in the chip's axes (+/-2 g range)
    float gyro_xy[2]; // deg/s, X and Y, bias not removed
    float imu_temp;   // deg C, the chip's own sensor
    float lux_rear;
    float vbat;
    float ibat;            // amps out of the pack (INA219), + = discharging
    bool ina_ok;           // INA219 answered its last read
    uint32_t ina_errors;   // failed INA219 reads
    // Solar wings, from the ADS1115 (or the Pico ADC with WING_ADC_ADS1115 0): volts across each 47 ohm load, the
    // power that makes, and the full scale of the range each was read on
    bool solar_on; // wing voltages being read (SOLAR_SENSE, `solar on|off`); off: both 0
    float wing_right_mv, wing_left_mv;
    float wing_right_uw, wing_left_uw;
    float wing_right_range, wing_left_range; // full scale, volts
    bool wing_right_clipped, wing_left_clipped;
} sensors_t;

extern sensors_t sensors;
// Calibration that the ground station's Calibration tab sets (`set gain_left` ...) and sends back on each connect.
// light_gain: front left, front right, rear; each sensor's lux is multiplied by it so all three read alike.
void sensors_read_imu(void); // accelerometer, gyro X/Y and temperature: 10 Hz is plenty
extern float light_gain[3];
// Parts switched on and off from the ground station's Health page (`part <name> on|off`), all on at power-on.
// A part that is off is not read (its reading is 0) or not driven; the station resends the switches on connect.
enum { PART_LEFT, PART_RIGHT, PART_REAR, PART_BATTERY, PART_WHEEL, PART_WINGS, PART_OLED, PART_LED, PART_BUZZER, PART_COUNT };
extern volatile bool part_on[PART_COUNT];
extern const char *const part_names[PART_COUNT];
extern float gyro_scale; // starts at GYRO_SCALE (config.h); `turncal` measures it

void sensors_init(void);
void sensors_calibrate_gyro(void); // keep the satellite still for this second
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
void sensors_body_zero(void);          // the body's angle here becomes 0
bool sensors_body_reinit(void);        // look for the chip again and set it up (self-test, after re-plugging)
// For the self-tests: is anything answering at this I2C0 address, read and write registers
bool sensors_probe(uint8_t addr);
bool i2c_bus_clear(unsigned sda, unsigned scl); // free a bus a chip is holding low; false: still stuck
extern uint32_t i2c0_baud;                      // I2C0 speed the SDK set
bool sensors_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, int n);
bool sensors_write_reg(uint8_t addr, uint8_t reg, uint8_t value);
void sensors_read_adc(void);       // every control step: one wing (ADS1115, alternating) or both (Pico ADC); battery every tenth
void sensors_read_adc_all(void);   // every channel now, waiting for each (about 60 ms on the ADS1115). At start-up
void sensors_solar(bool on);       // start or stop reading the wings (GP27/GP28)

// Sends one 128-byte strip of the frame, about 3.5 ms. The bus stays free between strips, so the gyro
// never has to wait for a whole screen. Returns the next strip number to send.
int oled_send_page(const uint8_t *frame, int page);
