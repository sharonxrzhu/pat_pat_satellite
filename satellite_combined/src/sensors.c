#include "sensors.h"

#include <stdio.h>
#include <string.h>

#include "config.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/time.h"

#define I2C_BUS i2c0
#define I2C_HZ 400000
#define TIMEOUT_US 2000
#define OLED_TIMEOUT_US 6000 // [combined] one 129-byte screen strip needs about 2.9 ms

#define DEG_TO_RAD 0.0174532925f

// MPU-6050
#define MPU_SMPLRT_DIV 0x19
#define MPU_CONFIG 0x1A
#define MPU_GYRO_CONFIG 0x1B
#define MPU_GYRO_ZOUT_H 0x47
#define MPU_PWR_MGMT_1 0x6B
#define MPU_LSB_PER_DPS 131.0f // at +/- 250 deg/s

// ADS1115: one conversion at a time, single-shot, 860 samples/s (1.2 ms each), comparator off. Each control step
// reads the conversion started on the step before and starts the next channel, so the bus never waits on it.
#define ADS_RESULT_REG 0x00
#define ADS_CONFIG_REG 0x01
#define ADS_START 0x8000
#define ADS_SINGLE 0x0100
#define ADS_860SPS 0x00E0
#define ADS_NO_COMP 0x0003
#define ADS_MUX(ch) ((uint16_t)((4 + (ch)) << 12)) // single-ended, against GND
#define ADS_BATTERY_CH 0
#define ADS_WING_RIGHT_CH 1
#define ADS_WING_LEFT_CH 3
// Input ranges: PGA code 1 is +/- 4.096 V; 2..5 are 2.048, 1.024, 0.512 and 0.256 V
#define ADS_BATTERY_PGA 1
#define ADS_WING_MOST_SENSITIVE 5
#define ADS_WING_LEAST_SENSITIVE 1 // 4.096 V: two cells in series can pass 2.048 V in bright light
#define ADS_UP_RANGE 29000   // over this, use the next bigger range
#define ADS_DOWN_RANGE 7000  // under this, the next smaller range still fits it with room (x2 is 14000)

// AS5600 (bottom, body angle)
#define AS5600_STATUS 0x0B
#define AS5600_RAW_ANGLE 0x0C
#define AS5600_MAGNET_FOUND 0x20
#define AS5600_TO_RAD (6.2831853f / 4096.0f)

#define BH_POWER_ON 0x01
#define BH_CONTINUOUS_LOW_RES 0x13
#define BH_LUX_PER_COUNT (1.0f / 1.2f)

sensors_t sensors;

static bool write_bytes(uint8_t addr, const uint8_t *b, int n) {
    return i2c_write_timeout_us(I2C_BUS, addr, b, n, false, TIMEOUT_US) == n;
}

static bool write8(uint8_t addr, uint8_t reg, uint8_t v) {
    uint8_t b[2] = {reg, v};
    return write_bytes(addr, b, 2);
}

static bool write16(uint8_t addr, uint8_t reg, uint16_t v) {
    uint8_t b[3] = {reg, (uint8_t)(v >> 8), (uint8_t)v};
    return write_bytes(addr, b, 3);
}

static bool read16(uint8_t addr, uint8_t reg, int16_t *out) {
    uint8_t b[2];
    if (i2c_write_timeout_us(I2C_BUS, addr, &reg, 1, true, TIMEOUT_US) != 1) return false;
    if (i2c_read_timeout_us(I2C_BUS, addr, b, 2, false, TIMEOUT_US) != 2) return false;
    *out = (int16_t)((b[0] << 8) | b[1]);
    return true;
}

// --- OLED -------------------------------------------------------------------------------------------

static bool oled_commands(const uint8_t *cmds, int n) {
    uint8_t b[32];
    b[0] = 0x00; // what follows is commands
    memcpy(b + 1, cmds, (size_t)n);
    return write_bytes(ADDR_OLED, b, n + 1);
}

static bool oled_init(void) {
    static const uint8_t setup[] = {
        0xAE,       // display off
        0xD5, 0x80, // clock
        0xA8, 0x3F, // 64 rows
        0xD3, 0x00, // no vertical offset
        0x40,       // start at row 0
        0x8D, 0x14, // charge pump on, needed on 3.3 V boards
        0x20, 0x02, // page addressing
        0xA1, 0xC8, // the way up for these modules; change if the eyes are upside down
        0xDA, 0x12, // pin layout for 64 rows
        0x81, 0xCF, // contrast
        0xD9, 0xF1, // precharge
        0xDB, 0x40, // deselect level
        0xA4, 0xA6, // show the RAM, not inverted
        0xAF,       // display on
    };
    return oled_commands(setup, sizeof setup);
}

int oled_send_page(const uint8_t *frame, int page) {
    if (sensors.oled_ok) {
        uint8_t where[3] = {(uint8_t)(0xB0 | page), 0x00, 0x10}; // this page, column 0
        uint8_t b[129];
        b[0] = 0x40; // what follows is pixels
        memcpy(b + 1, frame + page * 128, 128);
        bool ok = oled_commands(where, 3);
        // [combined] a 129-byte strip takes about 2.9 ms at 400 kHz, longer than TIMEOUT_US (2 ms), so it was
        // always cut off two-thirds across: the right of the screen kept old pixels. Give it room.
        ok = i2c_write_timeout_us(I2C_BUS, ADDR_OLED, b, sizeof b, false, OLED_TIMEOUT_US) == (int)sizeof b && ok;
        sensors.oled_pages++;                // [combined] count it
        if (!ok) sensors.oled_errors++;
    }
    return (page + 1) % 8;
}

// --- Sensors ----------------------------------------------------------------------------------------

static bool read_raw_gyro(float *dps) {
    int16_t raw;
    if (!read16(ADDR_MPU, MPU_GYRO_ZOUT_H, &raw)) return false;
    *dps = (float)raw / MPU_LSB_PER_DPS;
    return true;
}

void sensors_calibrate_gyro(void) {
    float sum = 0.0f, dps;
    int n = 0;
    for (int i = 0; i < 200; i++) {
        if (read_raw_gyro(&dps)) {
            sum += dps;
            n++;
        }
        sleep_ms(5);
    }
    sensors.gyro_bias = n > 0 ? sum / (float)n * DEG_TO_RAD : 0.0f;
}

void sensors_read_gyro(void) {
    float dps;
    sensors.gyro_ok = read_raw_gyro(&dps);
    if (sensors.gyro_ok) sensors.gyro = dps * DEG_TO_RAD - sensors.gyro_bias;
}

void sensors_read_rear(void) {
    uint8_t b[2];
    sensors.rear_ok = i2c_read_timeout_us(I2C_BUS, ADDR_BH_REAR, b, 2, false, TIMEOUT_US) == 2;
    if (sensors.rear_ok) sensors.lux_rear = (float)((b[0] << 8) | b[1]) * BH_LUX_PER_COUNT;
}

static bool body_status(void) {
    uint8_t reg = AS5600_STATUS, st;
    if (i2c_write_timeout_us(I2C_BUS, ADDR_AS5600_BODY, &reg, 1, true, TIMEOUT_US) != 1) return false;
    if (i2c_read_timeout_us(I2C_BUS, ADDR_AS5600_BODY, &st, 1, false, TIMEOUT_US) != 1) return false;
    sensors.body_magnet = (st & AS5600_MAGNET_FOUND) != 0;
    return true;
}

void sensors_read_body(void) {
    int16_t raw;
    sensors.body_ok = read16(ADDR_AS5600_BODY, AS5600_RAW_ANGLE, &raw);
    if (sensors.body_ok) sensors.body_angle = (float)(raw & 0x0FFF) * AS5600_TO_RAD;
}

bool sensors_probe(uint8_t addr) {
    uint8_t b;
    return i2c_read_timeout_us(I2C_BUS, addr, &b, 1, false, TIMEOUT_US) == 1;
}

bool sensors_write_reg(uint8_t addr, uint8_t reg, uint8_t value) {
    return write8(addr, reg, value);
}

bool sensors_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, int n) {
    if (i2c_write_timeout_us(I2C_BUS, addr, &reg, 1, true, TIMEOUT_US) != 1) return false;
    return i2c_read_timeout_us(I2C_BUS, addr, buf, n, false, TIMEOUT_US) == n;
}

bool sensors_body_health(uint8_t *status, uint8_t *agc, uint16_t *magnitude) {
    uint8_t b[3];
    if (!sensors_read_regs(ADDR_AS5600_BODY, AS5600_STATUS, status, 1)) return false;
    if (!sensors_read_regs(ADDR_AS5600_BODY, 0x1A, b, 3)) return false; // AGC, then MAGNITUDE high and low
    *agc = b[0];
    *magnitude = (uint16_t)(((b[1] & 0x0F) << 8) | b[2]);
    sensors.body_magnet = (*status & AS5600_MAGNET_FOUND) != 0;
    return true;
}

static float range_volts(int pga) {
    return 4.096f / (float)(1 << (pga - 1));
}

static bool ads_start(int ch, int pga) {
    uint16_t cfg = ADS_START | ADS_MUX(ch) | (uint16_t)(pga << 9) | ADS_SINGLE | ADS_860SPS | ADS_NO_COMP;
    return write16(ADDR_ADS, ADS_CONFIG_REG, cfg);
}

// The round: right wing, left wing, right, left, ... and the battery every tenth slot.
typedef struct {
    int ch, pga;
} ads_job_t;

static int wing_pga[2] = {ADS_WING_MOST_SENSITIVE, ADS_WING_MOST_SENSITIVE}; // [0] right, [1] left
static ads_job_t pending = {-1, 0};
static unsigned slot;

static ads_job_t next_job(void) {
    unsigned k = slot++ % 10;
    if (k == 9) return (ads_job_t){ADS_BATTERY_CH, ADS_BATTERY_PGA};
    int side = (int)(k & 1u);
    return (ads_job_t){side ? ADS_WING_LEFT_CH : ADS_WING_RIGHT_CH, wing_pga[side]};
}

static void store(ads_job_t job, int16_t raw) {
    float volts = (float)raw * range_volts(job.pga) / 32768.0f;
    if (job.ch == ADS_BATTERY_CH) {
        sensors.battery_ok = true;
        sensors.vbat = volts * VBAT_DIVIDER;
        return;
    }
    // The 10k guard and the ADS1115's own input load (about 0.7 Mohm on the smallest range) read about 1 % low.
    // That is the same at every angle, so the tracking does not care.
    int side = job.ch == ADS_WING_LEFT_CH;
    if (volts < 0.0f) volts = 0.0f; // a few counts below zero in the dark
    float mv = volts * 1000.0f;
    float uw = volts * volts / WING_LOAD_OHMS * 1e6f;
    bool clipped = raw >= 32767;
    if (side) {
        sensors.wing_left_mv = mv, sensors.wing_left_uw = uw, sensors.wing_left_clipped = clipped;
        sensors.wing_left_range = range_volts(job.pga);
    } else {
        sensors.wing_right_mv = mv, sensors.wing_right_uw = uw, sensors.wing_right_clipped = clipped;
        sensors.wing_right_range = range_volts(job.pga);
    }
    // Pick the range for this wing's next reading
    int mag = raw < 0 ? -raw : raw;
    if (mag > ADS_UP_RANGE && wing_pga[side] > ADS_WING_LEAST_SENSITIVE) wing_pga[side]--;
    else if (mag < ADS_DOWN_RANGE && wing_pga[side] < ADS_WING_MOST_SENSITIVE) wing_pga[side]++;
}

void sensors_read_adc(void) {
    if (pending.ch >= 0) {
        int16_t raw;
        sensors.adc_ok = read16(ADDR_ADS, ADS_RESULT_REG, &raw);
        if (sensors.adc_ok) store(pending, raw);
        else if (pending.ch == ADS_BATTERY_CH) sensors.battery_ok = false;
    }
    pending = next_job();
    if (!ads_start(pending.ch, pending.pga)) {
        sensors.adc_ok = false;
        pending.ch = -1;
    }
}

void sensors_read_adc_all(void) {
    // Ten slots cover both wings and the battery; a few rounds let the wing ranges settle
    for (int i = 0; i < 30; i++) {
        sensors_read_adc();
        sleep_ms(2);
    }
    sensors_read_adc(); // collect the last one
}

void sensors_init(void) {
    i2c_init(I2C_BUS, I2C_HZ);
    gpio_set_function(PIN_SDA0, GPIO_FUNC_I2C);
    gpio_set_function(PIN_SCL0, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_SDA0); // weak backup for boards without their own pull-ups
    gpio_pull_up(PIN_SCL0);

    sensors.gyro_ok = write8(ADDR_MPU, MPU_PWR_MGMT_1, 0x01); // wake up, clock from the gyro
    write8(ADDR_MPU, MPU_SMPLRT_DIV, 9);                      // 100 samples/s
    write8(ADDR_MPU, MPU_CONFIG, 0x03);                       // 44 Hz filter, keeps wheel shake out
    write8(ADDR_MPU, MPU_GYRO_CONFIG, 0x00);                  // +/- 250 deg/s

    uint8_t on = BH_POWER_ON, mode = BH_CONTINUOUS_LOW_RES;
    sensors.rear_ok = write_bytes(ADDR_BH_REAR, &on, 1) && write_bytes(ADDR_BH_REAR, &mode, 1);

    sensors.body_ok = body_status();
    if (sensors.body_ok) sensors_read_body();

    sensors.adc_ok = ads_start(ADS_BATTERY_CH, ADS_BATTERY_PGA);
    pending = sensors.adc_ok ? (ads_job_t){ADS_BATTERY_CH, ADS_BATTERY_PGA} : (ads_job_t){-1, 0};
    sensors.wing_right_range = sensors.wing_left_range = range_volts(ADS_WING_MOST_SENSITIVE);
    sensors.oled_ok = oled_init();
}
