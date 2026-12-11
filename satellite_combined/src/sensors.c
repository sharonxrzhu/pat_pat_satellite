#include "sensors.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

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

sensors_t sensors;
float light_gain[2] = {1.0f, 1.0f};
float gyro_scale = GYRO_SCALE;
volatile bool part_on[PART_COUNT] = {true, true, true, true, true, true};
const char *const part_names[PART_COUNT] = {"left", "right", "battery", "wheel", "wings", "oled"};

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

static void set_wing(int side, float volts, float range, bool clipped) {
    if (volts < 0.0f) volts = 0.0f; // a few counts below zero in the dark
    float mv = volts * 1000.0f;
#if WING_DIRECT
    float uw = mv; // WING_DIRECT: the wings track the cell voltage itself, so the "power" they climb is in mV
#else
    float uw = volts * volts / WING_LOAD_OHMS * 1e6f;
#endif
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
    if (VBAT_SENSE && k == 9) return (ads_job_t){ADS_BATTERY_CH, ADS_BATTERY_PGA};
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
    if (sensors.solar_on) {
        store_wing(0, adc_mean(ADC_WING_RIGHT_INPUT, ADC_WING_SAMPLES));
        store_wing(1, adc_mean(ADC_WING_LEFT_INPUT, ADC_WING_SAMPLES));
    }
#if VBAT_SENSE // VBAT_SENSE 0, no divider fitted: GP26 is left alone and battery_ok stays false, so nothing reads a floating pin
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
}

static void adc_setup(void) {
    adc_init();
#if VBAT_SENSE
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

    adc_setup();
    sensors.oled_ok = oled_init();
}
