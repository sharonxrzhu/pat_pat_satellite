#include "sensors.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "compass.h"
#include "config.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/time.h"

#define I2C_BUS i2c0
#define TIMEOUT_US 2000

#define DEG_TO_RAD 0.0174532925f

// MPU-6050
#define MPU_SMPLRT_DIV 0x19
#define MPU_CONFIG 0x1A
#define MPU_GYRO_CONFIG 0x1B
#define MPU_GYRO_ZOUT_H 0x47
#define MPU_ACCEL_XOUT_H 0x3B // accel X Y Z, temp, gyro X Y Z: 14 bytes
#define MPU_LSB_PER_G 16384.0f // at +/- 2 g, the power-on range
#define MPU_PWR_MGMT_1 0x6B
#define MPU_LSB_PER_DPS 131.0f // at +/- 250 deg/s

// Battery and wings on the Pico's own ADC. 12 bits over 3.3 V, about 0.8 mV a count;
// each reading averages a burst of samples (2 us each) to beat the ADC's few counts of noise.
#define ADC_FULL_SCALE_V 3.3f
#define ADC_COUNTS 4096.0f
#define ADC_BATTERY_INPUT (PIN_ADC_BATTERY - 26)
#define ADC_WING_RIGHT_INPUT (PIN_ADC_WING_RIGHT - 26)
#define ADC_WING_LEFT_INPUT (PIN_ADC_WING_LEFT - 26)
#define ADC_WING_SAMPLES 32
#define ADC_BATTERY_SAMPLES 16
#define ADC_CLIP_COUNTS 4090.0f

// ADS1115 (WING_ADC_ADS1115 1): one conversion at a time, single-shot, 860 samples/s (1.2 ms each), comparator off.
// Each control step reads the conversion started on the step before and starts the next one, so the bus never waits.
// INA219 battery monitor (VBAT_INA219 1). Config: 16 V bus range, shunt range +/-320 mV, 8-sample averages on
// both (4.3 ms each), continuous. The bus register is in 4 mV steps from bit 3, the shunt register 10 uV a count.
#define INA_CONFIG_REG 0x00
#define INA_SHUNT_REG 0x01
#define INA_BUS_REG 0x02
#define INA_CONFIG 0x1DDF
#define INA_OVERFLOW 0x0001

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
// Ranges (PGA): 1 = +/-4.096 V, 2 = 2.048, 3 = 1.024, 4 = 0.512, 5 = 0.256. The divider puts a full 2S pack (8.4 V)
// at 1.51 V and a 3S at 2.27 V, so the battery always uses 4.096 V.
#define ADS_BATTERY_PGA 1
#define ADS_WING_MOST_SENSITIVE 5
#define ADS_WING_LEAST_SENSITIVE 1 // 4.096 V: two cells in series can pass 2.048 V in bright light
#define ADS_UP_RANGE 29000         // over this, use the next bigger range
#define ADS_DOWN_RANGE 7000        // under this, the next smaller range still fits it with room (x2 is 14000)

// Bottom compass, GY-271. From the datasheets; the QMC5883P has not been tried on a real board yet.
// QMC5883L: X Y Z little-endian from 0x00, status 0x06 (bit 1 overflow), control 0x09, set/reset period 0x0B
#define QMC_L_DATA 0x00
#define QMC_L_CONTROL 0x09
#define QMC_L_SET_RESET 0x0B
#define QMC_L_CONTINUOUS_200HZ_8G 0x1D // 512 oversampling, +/- 8 gauss, 200 Hz, continuous
#define QMC_L_PER_GAUSS 3000.0f
// HMC5883L: X Z Y (that order) big-endian from 0x03, -4096 on overflow
#define HMC_CONFIG_A 0x00
#define HMC_CONFIG_B 0x01
#define HMC_MODE 0x02
#define HMC_DATA 0x03
#define HMC_75HZ 0x18
#define HMC_8_1G 0xE0
#define HMC_PER_GAUSS 230.0f
// QMC5883P: chip id 0x80 at 0x00, X Y Z little-endian from 0x01, status 0x09 (bit 1 overflow)
#define QMC_P_ID 0x00
#define QMC_P_DATA 0x01
#define QMC_P_STATUS 0x09
#define QMC_P_CONTROL1 0x0A
#define QMC_P_CONTROL2 0x0B
#define QMC_P_SIGNS 0x29
#define QMC_P_PER_GAUSS 3750.0f // at +/- 8 gauss
#define BODY_FULL_SCALE 32000    // a QMC reading this big has hit the end of its range
#define BODY_CAL_MAX 3000        // 60 s of readings at 50 a second
#define BODY_CAL_TURN 6.98f      // 400 degrees: the gyro says the body has gone round once, with room
#define BODY_CAL_TIMEOUT_US 60000000
#define BODY_CAL_MAX_GAP 0.6f    // no more than 35 degrees of the circle with no reading in it

#define BH_POWER_ON 0x01
#define BH_CONTINUOUS_LOW_RES 0x13
#define BH_LUX_PER_COUNT (1.0f / 1.2f)

sensors_t sensors;
float light_gain[3] = {1.0f, 1.0f, 1.0f};
float gyro_scale = GYRO_SCALE;
volatile bool part_on[PART_COUNT] = {true, true, REAR_LIGHT, true, true, true, true, LED_ON_AT_START, BUZZER_ON_AT_START};
const char *const part_names[PART_COUNT] = {"left", "right", "rear", "battery", "wheel", "wings", "oled", "led", "buzzer"};

// The SDK's timeout covers the whole transfer, not each byte. A 129-byte OLED page takes 2.9 ms at 400 kHz, so a
// flat 2 ms cut every page off part-way (stray bytes on the screen: a dotted line). Allow twice the wire time.
static uint transfer_timeout_us(int n) {
    return TIMEOUT_US + (uint)((uint64_t)(n + 1) * 9u * 2000000u / I2C0_HZ);
}

static bool write_bytes(uint8_t addr, const uint8_t *b, int n) {
    return i2c_write_timeout_us(I2C_BUS, addr, b, n, false, transfer_timeout_us(n)) == n;
}

static bool write8(uint8_t addr, uint8_t reg, uint8_t v) {
    uint8_t b[2] = {reg, v};
    return write_bytes(addr, b, 2);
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
        if (!oled_commands(where, 3)) sensors.oled_errors++;
        if (!write_bytes(ADDR_OLED, b, sizeof b)) sensors.oled_errors++;
    }
    return (page + 1) % 8;
}

// --- Sensors ----------------------------------------------------------------------------------------

static bool read_raw_gyro(float *dps) {
    int16_t raw;
    if (!read16(ADDR_MPU, MPU_GYRO_ZOUT_H, &raw)) {
        sensors.gyro_errors++;
        return false;
    }
    // a live gyro's last bits always wobble; exactly the same value many times means it stopped updating
    sensors.gyro_same = raw == sensors.gyro_raw ? sensors.gyro_same + 1 : 0;
    sensors.gyro_raw = raw;
    *dps = (float)raw / MPU_LSB_PER_DPS;
    return true;
}

void sensors_read_imu(void) {
    uint8_t reg = MPU_ACCEL_XOUT_H, b[14];
    sensors.imu_ok = i2c_write_timeout_us(I2C_BUS, ADDR_MPU, &reg, 1, true, TIMEOUT_US) == 1 &&
                     i2c_read_timeout_us(I2C_BUS, ADDR_MPU, b, 14, false, TIMEOUT_US) == 14;
    if (!sensors.imu_ok) return;
    int16_t v[7];
    for (int i = 0; i < 7; i++) v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    for (int i = 0; i < 3; i++) sensors.accel[i] = (float)v[i] / MPU_LSB_PER_G;
    sensors.imu_temp = (float)v[3] / 340.0f + 36.53f; // MPU-6050 datasheet formula
    sensors.gyro_xy[0] = (float)v[4] / MPU_LSB_PER_DPS;
    sensors.gyro_xy[1] = (float)v[5] / MPU_LSB_PER_DPS;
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

static bool gyro_setup(void) {
    bool ok = write8(ADDR_MPU, MPU_PWR_MGMT_1, 0x01); // wake up (it starts asleep), clock from the gyro
    ok = write8(ADDR_MPU, MPU_SMPLRT_DIV, 9) && ok;  // 100 samples/s
    ok = write8(ADDR_MPU, MPU_CONFIG, 0x03) && ok;   // 44 Hz filter, keeps wheel shake out
    ok = write8(ADDR_MPU, MPU_GYRO_CONFIG, 0x00) && ok; // +/- 250 deg/s
    return ok;
}

void sensors_read_gyro(void) {
    float dps;
    // A gyro that dipped below its own brown-out (servo or wheel surge) restarts asleep: its reading freezes or
    // the reads fail. After a second of that, set it up again (at most once a second).
    static uint32_t bad_reads;
    if (sensors.gyro_same >= 100 || bad_reads >= 100) {
        sensors.gyro_reinits++;
        gyro_setup();
        sensors.gyro_same = 0;
        bad_reads = 0;
    }
    sensors.gyro_ok = read_raw_gyro(&dps);
    bad_reads = sensors.gyro_ok ? 0 : bad_reads + 1;
    if (sensors.gyro_ok) sensors.gyro = (dps * DEG_TO_RAD - sensors.gyro_bias) * gyro_scale; // bias is raw, so scale after
}

void sensors_read_rear(void) {
    uint8_t b[2];
    if (!part_on[PART_REAR]) { // switched off: not read
        sensors.lux_rear = 0.0f;
        return;
    }
    sensors.rear_ok = i2c_read_timeout_us(I2C_BUS, ADDR_BH_REAR, b, 2, false, TIMEOUT_US) == 2;
    if (sensors.rear_ok) {
        sensors.rear_raw = (uint16_t)((b[0] << 8) | b[1]);
        sensors.lux_rear = (float)sensors.rear_raw * BH_LUX_PER_COUNT * light_gain[2];
    } else {
        sensors.rear_errors++;
    }
}

// --- Bottom compass ------------------------------------------------------------------------------------

typedef enum { CHIP_NONE, CHIP_QMC5883L, CHIP_HMC5883L, CHIP_QMC5883P } chip_t;
static chip_t body_chip = CHIP_NONE;
static compass_cal_t body_cal;
static struct {
    bool running;
    int n;
    float gyro_turn; // radians, signed the satellite's way (anticlockwise from above is positive)
    uint64_t start_us, last_us;
    int16_t s[BODY_CAL_MAX][3];
} cal_run;

static float per_gauss(void) {
    return body_chip == CHIP_HMC5883L ? HMC_PER_GAUSS : body_chip == CHIP_QMC5883P ? QMC_P_PER_GAUSS : QMC_L_PER_GAUSS;
}

static bool body_setup(void) {
    uint8_t id[3];
    body_chip = CHIP_NONE;
    sensors.body_chip = NULL;
    sensors.body_addr = 0;
    if (sensors_read_regs(ADDR_QMC5883P, QMC_P_ID, id, 1)) {
        body_chip = CHIP_QMC5883P;
        sensors.body_addr = ADDR_QMC5883P;
        sensors.body_chip = "QMC5883P";
        write8(ADDR_QMC5883P, QMC_P_SIGNS, 0x06);    // axis signs, as the datasheet's example
        write8(ADDR_QMC5883P, QMC_P_CONTROL2, 0x08); // +/- 8 gauss, set and reset on
        return write8(ADDR_QMC5883P, QMC_P_CONTROL1, 0xCD); // 200 Hz, normal mode
    }
    if (sensors_read_regs(ADDR_QMC5883L, QMC_L_CONTROL, id, 1)) {
        body_chip = CHIP_QMC5883L;
        sensors.body_addr = ADDR_QMC5883L;
        sensors.body_chip = "QMC5883L";
        write8(ADDR_QMC5883L, QMC_L_SET_RESET, 0x01); // the datasheet says always 0x01
        return write8(ADDR_QMC5883L, QMC_L_CONTROL, QMC_L_CONTINUOUS_200HZ_8G);
    }
    if (sensors_read_regs(ADDR_HMC5883L, 0x0A, id, 3)) {
        body_chip = CHIP_HMC5883L;
        sensors.body_addr = ADDR_HMC5883L;
        sensors.body_chip = "HMC5883L";
        write8(ADDR_HMC5883L, HMC_CONFIG_A, HMC_75HZ);
        write8(ADDR_HMC5883L, HMC_CONFIG_B, HMC_8_1G);
        return write8(ADDR_HMC5883L, HMC_MODE, 0x00); // continuous
    }
    return false;
}

// One reading, counts, in the chip's own X Y Z. Sets *over if it hit the end of its range.
static bool body_reading(int16_t v[3], bool *over) {
    uint8_t b[7];
    *over = false;
    switch (body_chip) {
    case CHIP_QMC5883L:
        if (!sensors_read_regs(ADDR_QMC5883L, QMC_L_DATA, b, 7)) return false;
        for (int k = 0; k < 3; k++) v[k] = (int16_t)(b[2 * k] | (b[2 * k + 1] << 8));
        *over = (b[6] & 0x02) != 0;
        break;
    case CHIP_QMC5883P:
        if (!sensors_read_regs(ADDR_QMC5883P, QMC_P_DATA, b, 6)) return false;
        for (int k = 0; k < 3; k++) v[k] = (int16_t)(b[2 * k] | (b[2 * k + 1] << 8));
        if (sensors_read_regs(ADDR_QMC5883P, QMC_P_STATUS, b + 6, 1)) *over = (b[6] & 0x02) != 0;
        break;
    case CHIP_HMC5883L:
        if (!sensors_read_regs(ADDR_HMC5883L, HMC_DATA, b, 6)) return false;
        v[0] = (int16_t)((b[0] << 8) | b[1]);
        v[2] = (int16_t)((b[2] << 8) | b[3]);
        v[1] = (int16_t)((b[4] << 8) | b[5]);
        for (int k = 0; k < 3; k++) *over |= v[k] == -4096;
        break;
    default:
        return false;
    }
    for (int k = 0; k < 3; k++) *over |= v[k] >= BODY_FULL_SCALE || v[k] <= -BODY_FULL_SCALE;
    return true;
}

static void cal_finish(void) {
    cal_run.running = false;
    int n = cal_run.n;
    compass_cal_t c = {0};
    float err = 0;
    if (!compass_fit((const int16_t(*)[3])cal_run.s, n, &c, &err)) {
        printf("calbody: failed, %d readings did not make a clean circle%s. Old calibration kept\n", n,
               sensors.body_saturated ? " (the chip was maxed out: magnet too close)" : "");
        return;
    }
    float gap = compass_biggest_gap(&c, (const int16_t(*)[3])cal_run.s, n);
    if (gap > BODY_CAL_MAX_GAP) {
        printf("calbody: failed, %.0f deg of the turn had no readings: turn it a full turn, steadily. Old calibration kept\n",
               gap * 57.2958f);
        return;
    }
    float turned = compass_turned(&c, (const int16_t(*)[3])cal_run.s, n);
    if (fabsf(cal_run.gyro_turn) > 3.14f) {
        c.sign = (turned > 0) == (cal_run.gyro_turn > 0) ? 1.0f : -1.0f;
    } else {
        c.sign = 1.0f;
        printf("calbody: the gyro saw no turn, so the angle's direction is a guess: check it grows anticlockwise\n");
    }
    c.zero = compass_raw_angle(&c, cal_run.s[0]);
    body_cal = c;
    sensors.body_cal = true;
    printf("calbody: done, %d readings over %.0f deg, fit within %.1f deg, chip axes %c%c. 0 deg is where it "
           "started\n", n, fabsf(turned) * 57.2958f, err, "XYZ"[c.ax], "XYZ"[c.ay]);
    sensors_body_cal_print();
}

void sensors_read_body(void) {
#if !BODY_COMPASS
    sensors.body_ok = false; // switched off in config.h: never touch the bus for it
    return;
#endif
    int16_t v[3];
    bool over;
    sensors.body_ok = body_reading(v, &over);
    if (!sensors.body_ok) return;
    memcpy(sensors.body_raw, v, sizeof v);
    sensors.body_saturated = over;
    float g = per_gauss();
    sensors.body_gauss = sqrtf((float)v[0] * v[0] + (float)v[1] * v[1] + (float)v[2] * v[2]) / g;
    if (sensors.body_cal) sensors.body_angle = compass_angle(&body_cal, v);

    if (cal_run.running) {
        uint64_t now = time_us_64();
        cal_run.gyro_turn += sensors.gyro * GYRO_SIGN * (float)(now - cal_run.last_us) * 1e-6f;
        cal_run.last_us = now;
        if (cal_run.n < BODY_CAL_MAX) memcpy(cal_run.s[cal_run.n++], v, sizeof v);
        static int last_quarter;
        int quarter = (int)(fabsf(cal_run.gyro_turn) / 1.5708f);
        if (cal_run.n == 1) last_quarter = 0;
        if (quarter > last_quarter) {
            last_quarter = quarter;
            printf("calbody: %d deg\n", quarter * 90);
        }
        if (fabsf(cal_run.gyro_turn) >= BODY_CAL_TURN || cal_run.n >= BODY_CAL_MAX ||
            now - cal_run.start_us > BODY_CAL_TIMEOUT_US)
            cal_finish();
    }
}

bool sensors_body_cal_start(void) {
    if (!BODY_COMPASS) return false;
    if (body_chip == CHIP_NONE && !body_setup()) return false;
    cal_run.running = true;
    cal_run.n = 0;
    cal_run.gyro_turn = 0;
    cal_run.start_us = cal_run.last_us = time_us_64();
    return true;
}

void sensors_body_cal_end(bool use_it) {
    if (!cal_run.running) return;
    if (use_it) cal_finish();
    else cal_run.running = false;
}

bool sensors_body_cal_running(void) {
    return cal_run.running;
}

bool sensors_body_cal_load(const float v[9]) {
    if (!BODY_COMPASS) return false;
    compass_cal_t c = {.ax = (int)v[0], .ay = (int)v[1], .cx = v[2], .cy = v[3], .w00 = v[4], .w01 = v[5],
                       .w11 = v[6], .sign = v[7] < 0 ? -1.0f : 1.0f, .zero = v[8], .ok = true};
    if (c.ax < 0 || c.ax > 2 || c.ay < 0 || c.ay > 2 || c.ax == c.ay) return false;
    if (!(c.w00 * c.w11 - c.w01 * c.w01 > 0)) return false; // must squash onto a circle, not a line
    body_cal = c;
    sensors.body_cal = true;
    return true;
}

void sensors_body_cal_print(void) {
    if (!sensors.body_cal) {
        printf("BODYCAL none\n");
        return;
    }
    printf("BODYCAL v1 %d %d %.2f %.2f %.6e %.6e %.6e %d %.5f\n", body_cal.ax, body_cal.ay, body_cal.cx, body_cal.cy,
           body_cal.w00, body_cal.w01, body_cal.w11, body_cal.sign < 0 ? -1 : 1, body_cal.zero);
}

void sensors_body_zero(void) {
    if (!sensors.body_cal || !sensors.body_ok) return;
    body_cal.zero = compass_raw_angle(&body_cal, sensors.body_raw);
    sensors.body_angle = 0;
}

bool sensors_body_reinit(void) {
    sensors.body_ok = BODY_COMPASS && body_setup();
    return sensors.body_ok;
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

// --- Battery: INA219 -----------------------------------------------------------------------------------

#if VBAT_SENSE && VBAT_INA219
static bool ina_setup(void) {
    uint8_t b[3] = {INA_CONFIG_REG, INA_CONFIG >> 8, INA_CONFIG & 0xFF};
    return write_bytes(ADDR_INA219, b, 3);
}

static void ina_read(void) {
    int16_t bus, shunt;
    if (!read16(ADDR_INA219, INA_BUS_REG, &bus) || !read16(ADDR_INA219, INA_SHUNT_REG, &shunt)) {
        sensors.ina_errors++;
        // Five misses in a row (half a second) and the reading is gone: main.c then stops the motor rather than
        // run the pack down unseen. A chip that restarted (supply dip) is set up again.
        if (sensors.ina_errors % 5 == 0) {
            sensors.ina_ok = ina_setup();
            if (!sensors.ina_ok) sensors.battery_ok = false;
        }
        return;
    }
    sensors.ina_ok = true;
    sensors.battery_ok = true;
    sensors.vbat = (float)(((uint16_t)bus) >> 3) * 0.004f;
    sensors.ibat = (float)shunt * 10e-6f / INA219_SHUNT_OHMS;
}
#endif

// Battery every tenth call (10 Hz); called from sensors_read_adc whichever ADC reads the wings
static void battery_step(bool now) {
#if VBAT_SENSE && VBAT_INA219
    static unsigned n;
    if (part_on[PART_BATTERY] && (now || n++ % 10 == 0)) ina_read();
#else
    (void)now;
#endif
}

static void set_wing(int side, float volts, float range, bool clipped) {
    if (volts < 0.0f) volts = 0.0f; // a few counts below zero in the dark
    float mv = volts * 1000.0f;
    float uw = volts * volts / WING_LOAD_OHMS * 1e6f;
    if (side) {
        sensors.wing_left_mv = mv, sensors.wing_left_uw = uw, sensors.wing_left_clipped = clipped;
        sensors.wing_left_range = range;
    } else {
        sensors.wing_right_mv = mv, sensors.wing_right_uw = uw, sensors.wing_right_clipped = clipped;
        sensors.wing_right_range = range;
    }
}

static void wings_dark(void) {
    sensors.wing_right_mv = sensors.wing_left_mv = 0.0f;
    sensors.wing_right_uw = sensors.wing_left_uw = 0.0f;
    sensors.wing_right_clipped = sensors.wing_left_clipped = false;
}

static unsigned slot;

#if WING_ADC_ADS1115

static bool write16(uint8_t addr, uint8_t reg, uint16_t v) {
    uint8_t b[3] = {reg, (uint8_t)(v >> 8), (uint8_t)v};
    return write_bytes(addr, b, 3);
}

static float range_volts(int pga) {
    return 4.096f / (float)(1 << (pga - 1));
}

static bool ads_start(int ch, int pga) {
    uint16_t cfg = ADS_START | ADS_MUX(ch) | (uint16_t)(pga << 9) | ADS_SINGLE | ADS_860SPS | ADS_NO_COMP;
    return write16(ADDR_ADS, ADS_CONFIG_REG, cfg);
}

// The round: right wing, left wing, right, left, ... and the battery every tenth slot (with VBAT_SENSE).
typedef struct {
    int ch, pga;
} ads_job_t;

static int wing_pga[2] = {ADS_WING_MOST_SENSITIVE, ADS_WING_MOST_SENSITIVE}; // [0] right, [1] left
static ads_job_t pending = {-1, 0};
static unsigned fails_in_a_row;
#define ADS_DARK_AFTER 5 // failed reads in a row (about 50 ms) before the wings are told it is dark

static void ads_failed(int ch) {
    sensors.adc_ok = false;
    sensors.adc_errors++;
    if (ch == ADS_BATTERY_CH) sensors.battery_ok = false;
    // A dead ADS1115 must not leave old readings for the wings to chase; one glitch should not start a re-sweep
    else if (++fails_in_a_row >= ADS_DARK_AFTER) wings_dark();
}

static ads_job_t next_job(void) {
    unsigned k = slot++ % 10;
    if (VBAT_SENSE && !VBAT_INA219 && k == 9) return (ads_job_t){ADS_BATTERY_CH, ADS_BATTERY_PGA};
    if (!sensors.solar_on) return (ads_job_t){-1, 0}; // nothing to read this slot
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
    if (!sensors.solar_on) return; // turned off while this one was converting
    // The 10k guard and the ADS1115's own input load (about 0.7 Mohm on the smallest range) read about 1 % low.
    // That is the same at every angle, so the tracking does not care.
    int side = job.ch == ADS_WING_LEFT_CH;
    set_wing(side, volts, range_volts(job.pga), raw >= 32767);
    // Pick the range for this wing's next reading
    int mag = raw < 0 ? -raw : raw;
    if (mag > ADS_UP_RANGE && wing_pga[side] > ADS_WING_LEAST_SENSITIVE) wing_pga[side]--;
    else if (mag < ADS_DOWN_RANGE && wing_pga[side] < ADS_WING_MOST_SENSITIVE) wing_pga[side]++;
}

// Every control step: collect the conversion started last step, start the next. About 200 us of bus time.
void sensors_read_adc(void) {
    battery_step(false);
    if (pending.ch >= 0) {
        int16_t raw;
        if (read16(ADDR_ADS, ADS_RESULT_REG, &raw)) {
            sensors.adc_ok = true;
            fails_in_a_row = 0;
            store(pending, raw);
        } else {
            ads_failed(pending.ch);
        }
    }
    pending = next_job();
    if (pending.ch >= 0 && !ads_start(pending.ch, pending.pga)) {
        ads_failed(pending.ch);
        pending.ch = -1;
    }
}

void sensors_solar(bool on) {
    sensors.solar_on = on;
    if (!on) wings_dark(); // off reads as no light at all
}

void sensors_read_adc_all(void) {
    // Ten slots cover both wings and the battery; a few rounds let the wing ranges settle
    slot = 0;
    for (int i = 0; i < 30; i++) {
        sensors_read_adc();
        sleep_ms(2);
    }
    sensors_read_adc(); // collect the last one
    battery_step(true);
}

static void adc_setup(void) {
    // Ask for a reading of the battery channel (harmless with no divider: it reads 0) just to see it answer
    sensors.adc_ok = ads_start(ADS_BATTERY_CH, ADS_BATTERY_PGA);
    pending = (ads_job_t){-1, 0};
    sensors_solar(SOLAR_SENSE);
    sensors.wing_right_range = sensors.wing_left_range = range_volts(ADS_WING_MOST_SENSITIVE);
}

#else // Pico ADC

// Mean of n samples of one ADC input, in counts
static float adc_mean(unsigned input, int n) {
    adc_select_input(input);
    uint32_t sum = 0;
    for (int i = 0; i < n; i++) sum += adc_read();
    return (float)sum / (float)n;
}

static void store_wing(int side, float counts) {
    // The 10k guard into the ADC's high input impedance costs nothing measurable
    set_wing(side, counts * ADC_FULL_SCALE_V / ADC_COUNTS, ADC_FULL_SCALE_V, counts >= ADC_CLIP_COUNTS);
}

// Every control step: both wings, and the battery every tenth step. About 150 us.
void sensors_read_adc(void) {
    battery_step(false);
    if (sensors.solar_on) {
        store_wing(0, adc_mean(ADC_WING_RIGHT_INPUT, ADC_WING_SAMPLES));
        store_wing(1, adc_mean(ADC_WING_LEFT_INPUT, ADC_WING_SAMPLES));
    }
#if VBAT_SENSE && !VBAT_INA219 // no divider fitted: GP26 is left alone and battery_ok stays false, so nothing reads a floating pin
    if (slot++ % 10 == 0) {
        float volts = adc_mean(ADC_BATTERY_INPUT, ADC_BATTERY_SAMPLES) * ADC_FULL_SCALE_V / ADC_COUNTS;
        sensors.vbat = volts * VBAT_DIVIDER;
        sensors.battery_ok = true;
    }
#endif
}

void sensors_solar(bool on) {
    if (on && !sensors.solar_on) {
        adc_gpio_init(PIN_ADC_WING_RIGHT); // analog: no digital input, no pulls
        adc_gpio_init(PIN_ADC_WING_LEFT);
    }
    sensors.solar_on = on;
    if (!on) wings_dark(); // off reads as no light at all
}

void sensors_read_adc_all(void) {
    slot = 0; // so this call reads the battery too
    sensors_read_adc();
    battery_step(true);
}

static void adc_setup(void) {
    adc_init();
#if VBAT_SENSE && !VBAT_INA219
    adc_gpio_init(PIN_ADC_BATTERY); // analog: no digital input, no pulls
#endif
    sensors_solar(SOLAR_SENSE);
    sensors.adc_ok = true; // inside the Pico: nothing to answer or not
    sensors.wing_right_range = sensors.wing_left_range = ADC_FULL_SCALE_V;
}

#endif

uint32_t i2c0_baud; // what the SDK actually set, for `status`

// A chip cut off mid-read (reset, Wi-Fi update reboot) can hold SDA low for ever and block the bus.
// Clock SCL until it lets go (at most 9 bits), then send a STOP. Returns false if SDA is still stuck.
bool i2c_bus_clear(unsigned sda, unsigned scl) {
    gpio_init(sda);
    gpio_init(scl);
    gpio_pull_up(sda);
    gpio_pull_up(scl);
    gpio_set_dir(sda, GPIO_IN);
    gpio_set_dir(scl, GPIO_IN); // released: pulled high
    sleep_us(10);
    for (int i = 0; i < 9 && !gpio_get(sda); i++) {
        gpio_put(scl, 0);
        gpio_set_dir(scl, GPIO_OUT);
        sleep_us(5);
        gpio_set_dir(scl, GPIO_IN);
        sleep_us(5);
    }
    // STOP: SDA low to high while SCL is high
    gpio_put(sda, 0);
    gpio_set_dir(sda, GPIO_OUT);
    sleep_us(5);
    gpio_set_dir(sda, GPIO_IN);
    sleep_us(5);
    return gpio_get(sda) && gpio_get(scl);
}

void sensors_init(void) {
    sensors.i2c0_clear = i2c_bus_clear(PIN_SDA0, PIN_SCL0);
    i2c0_baud = i2c_init(I2C_BUS, I2C0_HZ);
    gpio_set_function(PIN_SDA0, GPIO_FUNC_I2C);
    gpio_set_function(PIN_SCL0, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_SDA0); // weak backup for boards without their own pull-ups
    gpio_pull_up(PIN_SCL0);

    sensors.gyro_ok = gyro_setup();

    uint8_t on = BH_POWER_ON, mode = BH_CONTINUOUS_LOW_RES;
    sensors.rear_ok = write_bytes(ADDR_BH_REAR, &on, 1) && write_bytes(ADDR_BH_REAR, &mode, 1);

    sensors.body_ok = BODY_COMPASS && body_setup();
#if BODY_COMPASS && defined(BODY_CAL_SAVED)
    static const float saved[9] = {BODY_CAL_SAVED};
    sensors_body_cal_load(saved);
#endif
    if (sensors.body_ok) {
        sleep_ms(15); // the first reading takes a few ms
        sensors_read_body();
    }

    adc_setup();
#if VBAT_SENSE && VBAT_INA219
    sensors.ina_ok = ina_setup();
    if (sensors.ina_ok) {
        sleep_ms(10); // first averaged reading
        ina_read();
    }
#endif
    sensors.oled_ok = oled_init();
}
