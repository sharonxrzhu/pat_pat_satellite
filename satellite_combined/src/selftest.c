// Checks every part of the satellite. AI-written, see README.md.
//
// Runs on core 0 from a command, so the main loop waits meanwhile. wait_ms() keeps the Wi-Fi link going and
// keeps telling core 1 that core 0 is alive. Core 1 owns I2C1, so the wheel encoder is judged from what core 1
// reports, never by touching that bus from here. The wing light sensors' software buses belong to this core.
#include "selftest.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "eyes.h"
#include "foc_math.h"
#include "hardware/gpio.h"
#include "ble.h"
#include "link.h"
#include "motor.h"
#include "pico/stdlib.h"
#include "sensors.h"
#include "servos.h"
#include "winglight.h"

#define RPM_TO_RAD (TWO_PI_F / 60.0f)
#define RAD_TO_DEG (360.0f / TWO_PI_F)

static int n_pass, n_fail, n_warn, n_look;

static void result(const char *name, const char *verdict, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void result(const char *name, const char *verdict, const char *fmt, ...) {
    char detail[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(detail, sizeof detail, fmt, ap);
    va_end(ap);
    printf("TEST %s %s %s\n", name, verdict, detail);
    if (!strcmp(verdict, "PASS")) n_pass++;
    else if (!strcmp(verdict, "FAIL")) n_fail++;
    else if (!strcmp(verdict, "WARN")) n_warn++;
    else if (strcmp(verdict, "SKIP")) n_look++; // SKIP: switched off in config.h, not counted
}

static void wait_ms(uint32_t ms) {
    absolute_time_t until = make_timeout_time_ms(ms);
    while (!time_reached(until)) {
        sleep_ms(5);
        motor.core0_alive++;
        link_poll();
    }
}

// The wing buses' pins, [wing][pair]: right inner, right outer; left inner, left outer
static const char *const wing_pins[2][2] = {{"right inner GP18 SDA / GP19 SCL", "right outer GP22 SDA / GP7 SCL"},
                                            {"left inner GP16 SDA / GP17 SCL", "left outer GP20 SDA / GP21 SCL"}};

// --- I2C0, owned by this core ------------------------------------------------------------------------

static void test_i2c(void) {
    static const struct {
        uint8_t addr;
        const char *name;
    } want[] = {{ADDR_MPU, "MPU-6050"}, {ADDR_BH_REAR, "rear BH1750 (J6)"},
                {ADDR_OLED_LEFT, "left eye OLED"}, {ADDR_OLED_RIGHT, "right eye OLED (address moved to 0x3D)"}};
    for (size_t i = 0; i < sizeof want / sizeof want[0]; i++) {
        char name[24];
        snprintf(name, sizeof name, "i2c0.%02x", want[i].addr);
        if (sensors_probe(want[i].addr)) result(name, "PASS", "%s answers at 0x%02X", want[i].name, want[i].addr);
        else result(name, "FAIL", "%s not answering at 0x%02X: check its 4 wires and 3V3", want[i].name, want[i].addr);
    }
    // The bottom compass: a GY-271 can carry any of three chips, each at its own address
    sensors_body_reinit();
    if (!BODY_COMPASS)
        result("i2c0.compass", "SKIP", "bottom compass off (BODY_COMPASS 0)");
    else if (sensors.body_chip)
        result("i2c0.compass", "PASS", "bottom compass (J18/J19) answers: %s at 0x%02X", sensors.body_chip, sensors.body_addr);
    else
        result("i2c0.compass", "FAIL", "bottom compass (GY-271, J18/J19) not answering at 0x0D, 0x1E or 0x2C: check its 4 wires and 3V3");
    // v2: the four wing buses, each with its two sensors and nothing else
    for (int w = 0; w < 2; w++)
        for (int p = 0; p < 2; p++) {
            char name[32];
            snprintf(name, sizeof name, "i2c.wing_%s_%s", w ? "left" : "right", p ? "outer" : "inner");
            const char *pins = wing_pins[w][p];
            if (!winglight.bus_clear[w][p])
                result(name, "WARN", "%s was held low at start-up: a sensor wired wrong, or slow pull-ups (add 4.7k)?", pins);
            bool up = winglight_probe(w, p, ADDR_BH_WING_UPPER), down = winglight_probe(w, p, ADDR_BH_WING_LOWER);
            if (up && down) result(name, "PASS", "%s: both BH1750s answer (0x23 upper, 0x5C lower)", pins);
            else result(name, "FAIL", "%s: %s%s%s not answering (pointing carries on without it)", pins,
                        up ? "" : "upper 0x23", !up && !down ? " and " : "", down ? "" : "lower 0x5C");
        }
    // Anything else on the bus is a surprise: a second board at the wrong address, or a short
    for (int a = 0x08; a < 0x78; a++) {
        bool known = sensors.body_addr && a == sensors.body_addr;
        for (size_t i = 0; i < sizeof want / sizeof want[0]; i++) known |= want[i].addr == a;
        if (!known && sensors_probe((uint8_t)a)) result("i2c0.extra", "WARN", "something unexpected answers at 0x%02X", a);
    }
}

// The INT wire to GP15: the firmware polls the gyro, so nothing uses it yet, but check it is connected. Turn on the
// MPU's data-ready interrupt, latched until INT_STATUS is read: the pin should drop when it is read and come back
// high on the next sample (10 ms at 100 samples/s).
#define MPU_INT_PIN_CFG 0x37
#define MPU_INT_ENABLE 0x38
#define MPU_INT_STATUS 0x3A

static void test_imu_int(void) {
    gpio_init(PIN_MPU_INT);
    gpio_set_dir(PIN_MPU_INT, GPIO_IN);
    gpio_pull_down(PIN_MPU_INT); // an open wire reads low
    uint8_t st;
    bool saw_low = false, saw_high = false;
    if (!sensors_write_reg(ADDR_MPU, MPU_INT_PIN_CFG, 0x20) || !sensors_write_reg(ADDR_MPU, MPU_INT_ENABLE, 0x01)) {
        result("imu.int", "FAIL", "could not set up the MPU-6050's interrupt");
        return;
    }
    for (int round = 0; round < 3; round++) {
        sensors_read_regs(ADDR_MPU, MPU_INT_STATUS, &st, 1); // clears the latch
        saw_low |= !gpio_get(PIN_MPU_INT);
        for (int i = 0; i < 30 && !gpio_get(PIN_MPU_INT); i++) wait_ms(1);
        saw_high |= gpio_get(PIN_MPU_INT);
    }
    sensors_write_reg(ADDR_MPU, MPU_INT_ENABLE, 0x00);
    sensors_write_reg(ADDR_MPU, MPU_INT_PIN_CFG, 0x00);
    if (saw_low && saw_high) result("imu.int", "PASS", "INT on GP15 follows the gyro's data-ready");
    else if (!saw_high) result("imu.int", "WARN", "INT never went high on GP15: wire open? (unused by the firmware so far)");
    else result("imu.int", "WARN", "INT stuck high on GP15: shorted to 3V3? (unused by the firmware so far)");
}

static void test_imu(void) {
    uint8_t who = 0;
    if (!sensors_read_regs(ADDR_MPU, 0x75, &who, 1)) {
        result("imu.id", "FAIL", "MPU-6050 not answering");
        return;
    }
    if (who == 0x68) result("imu.id", "PASS", "WHO_AM_I 0x68, a real MPU-6050");
    else result("imu.id", "WARN", "WHO_AM_I 0x%02X: a clone chip; the gyro registers are usually the same", who);

    float sum = 0, sum2 = 0;
    int ok = 0;
    for (int i = 0; i < 100; i++) {
        sensors_read_gyro();
        if (sensors.gyro_ok) {
            float d = sensors.gyro * RAD_TO_DEG;
            sum += d, sum2 += d * d, ok++;
        }
        wait_ms(10);
    }
    if (ok < 90) {
        result("imu.gyro", "FAIL", "only %d of 100 readings came back", ok);
        return;
    }
    test_imu_int();
    float mean = sum / ok, sd = sqrtf(fmaxf(sum2 / ok - mean * mean, 0.0f));
    const char *v = sd < 0.3f && fabsf(mean) < 1.0f ? "PASS" : "WARN";
    result("imu.gyro", v, "held still: drift %.2f deg/s, noise %.3f deg/s%s", mean, sd,
           fabsf(mean) >= 1.0f ? " (moving, or run calgyro)" : sd >= 0.3f ? " (noisy: is something vibrating?)" : "");
}

// Two cells in series across 47 ohm stay near 2 V in full sun and far lower under a lamp. Over about 3 V the input is
// near the Pico ADC's 3.3 V top (the 10k guard limits the current): something other than the cells is on that pin.
#define WING_SANE_MV 3000.0f

static void judge_wing(const char *name, const char *pin, float mv, float uw, float range, bool clipped) {
    if (clipped || mv > WING_SANE_MV)
        result(name, "WARN", "%s %.0f mV on the %.3f V range: too high for two cells on 47 ohm. Is the load in, or "
               "the wing touching 3V3?", pin, mv, range);
    else
        result(name, "PASS", "%s %.2f mV, %.0f uW, range %.3f V; shine a light on it and run again: should rise", pin,
               mv, uw, range);
}

static void test_adc(const selftest_ctx_t *ctx) {
    (void)ctx;
    sensors_read_adc_all();
    result("adc", "PASS", VBAT_SENSE ? "Pico ADC: battery GP26, wings GP27 and GP28" : "Pico ADC: wings GP27 and GP28 (GP26 unused, no divider)");
    float v = sensors.battery_ok ? sensors.vbat : 0.0f;
    if (!VBAT_SENSE) result("adc.battery", "SKIP", "not read: no divider fitted (VBAT_SENSE 0), watch the DROK display"); // [combined]
    else if (v < VBAT_PRESENT) result("adc.battery", "WARN", "%.2f V: no battery, running on USB (or J1 pin 3 open)", v);
    else if (v < VBAT_CUTOFF) result("adc.battery", "FAIL", "%.2f V: under the %.1f V cutoff, charge it", v, VBAT_CUTOFF);
    else result("adc.battery", "PASS", "%.2f V (%d cells, %.2f V each)", v, BATTERY_CELLS, v / BATTERY_CELLS);
    if (!sensors.solar_on) {
        result("adc.wings", "SKIP", "solar reading off (SOLAR_SENSE 0): `solar on`, then test adc");
        return;
    }
    judge_wing("adc.wing_right", "GP27", sensors.wing_right_mv, sensors.wing_right_uw, sensors.wing_right_range,
               sensors.wing_right_clipped);
    judge_wing("adc.wing_left", "GP28", sensors.wing_left_mv, sensors.wing_left_uw, sensors.wing_left_range,
               sensors.wing_left_clipped);
}

static void test_light(void) {
    sensors_read_rear();
    if (sensors.rear_ok) result("light.rear", "PASS", "%.0f lux", sensors.lux_rear);
    else result("light.rear", "FAIL", "rear BH1750 (J6) not answering");
    // v2: the eight wing sensors, two on each software bus. A few rounds of reads, then judge each
    for (int i = 0; i < 8; i++) {
        winglight_poll();
        wait_ms(20);
    }
    static const char *names[WL_N] = {"ui", "di", "uo", "do"};
    static const char *long_names[WL_N] = {"upper inner", "lower inner", "upper outer", "lower outer"};
    for (int w = 0; w < 2; w++)
        for (int k = 0; k < WL_N; k++) {
            char name[32];
            snprintf(name, sizeof name, "light.%s_%s", w ? "left" : "right", names[k]);
            uint8_t a = (k & 1) ? ADDR_BH_WING_LOWER : ADDR_BH_WING_UPPER;
            if (!winglight.ok[w][k])
                result(name, "FAIL", "%s BH1750 at 0x%02X (%s) not answering%s; pointing carries on without it", long_names[k],
                       a, wing_pins[w][k >> 1], (k & 1) ? ": ADDR pin to 3V3?" : ": ADDR pin to GND?");
            else if (winglight.raw[w][k] == 65535)
                result(name, "WARN", "saturated (65535 counts): too bright, lower WING_BH_MTREG in config.h");
            else
                result(name, "PASS", "%s %.0f lux (gain %.3f); cover it and run again: should drop", long_names[k],
                       winglight.lux[w][k], winglight.gain[w][k]);
        }
}

static void judge_magnet(const char *name, uint8_t st, uint8_t agc, uint16_t mag, float angle_deg) {
    char at[32] = "";
    if (!isnan(angle_deg)) snprintf(at, sizeof at, ", angle %.1f deg", angle_deg);
    if (!(st & 0x20)) result(name, "FAIL", "no magnet seen (status 0x%02X): check the magnet and the gap", st);
    else if (st & 0x10) result(name, "WARN", "magnet too weak or too far (agc %u of 128 at 3.3 V, magnitude %u)%s", agc, mag, at);
    else if (st & 0x08) result(name, "WARN", "magnet too strong or too close (agc %u, magnitude %u)%s", agc, mag, at);
    else result(name, "PASS", "magnet good: agc %u of 128 at 3.3 V (best near 64), magnitude %u%s", agc, mag, at);
}

static void test_encoders(void) {
    // wheel AS5600, read by core 1 at start-up and after each `clear`
    if (motor.fault == FAULT_NO_ENCODER && motor.enc_status == 0)
        result("enc.wheel", "FAIL", "wheel AS5600 (J7/J16, I2C1) not answering");
    else
        judge_magnet("enc.wheel", motor.enc_status, motor.enc_agc, motor.enc_magnitude, NAN); // read again every second
    // bottom compass (GY-271) on this core's bus: a few readings, to see the field's size and steadiness
    if (!BODY_COMPASS) {
        result("enc.body", "SKIP", "bottom compass off (BODY_COMPASS 0)");
        return;
    }
    if (!sensors.body_chip && !sensors_body_reinit()) {
        result("enc.body", "FAIL", "bottom compass (GY-271, J18/J19, I2C0) not answering");
        return;
    }
    bool over = false;
    float lo = 1e9f, hi = 0;
    int got = 0;
    for (int i = 0; i < 10; i++) {
        sensors_read_body();
        if (sensors.body_ok) {
            got++;
            over |= sensors.body_saturated;
            lo = fminf(lo, sensors.body_gauss);
            hi = fmaxf(hi, sensors.body_gauss);
        }
        wait_ms(20);
    }
    char at[40] = ", not calibrated: run calbody";
    if (sensors.body_cal) snprintf(at, sizeof at, ", angle %.1f deg", sensors.body_angle * RAD_TO_DEG);
    if (got == 0)
        result("enc.body", "FAIL", "%s found at start but gives no readings now", sensors.body_chip);
    else if (over)
        result("enc.body", "FAIL", "%s maxed out (over 8 gauss): magnet too close, it needs about 18 mm or more",
               sensors.body_chip);
    else if (hi < 1.0f)
        result("enc.body", "WARN", "%s sees only %.2f gauss, about Earth's field: is the magnet in place?%s",
               sensors.body_chip, hi, at);
    else if (!sensors.body_cal)
        result("enc.body", "WARN", "%s sees %.2f gauss%s", sensors.body_chip, hi, at);
    else
        result("enc.body", "PASS", "%s sees %.2f gauss (steady to %.2f)%s", sensors.body_chip, hi, hi - lo, at);
}

// v2: the two eye screens, left at 0x3C and right at 0x3D. Each is set up again (so a screen plugged in late shows up),
// goes all white, then a fine checkerboard; then the main loop redraws the eyes from scratch.
static void test_oled(void) {
    static const char *names[2] = {"oled.left", "oled.right"};
    static const uint8_t addr[2] = {ADDR_OLED_LEFT, ADDR_OLED_RIGHT};
    bool up[2];
    for (int k = 0; k < 2; k++) up[k] = oled_init(k);
    static uint8_t page[128];
    for (int round = 0; round < 2; round++) {
        for (int p = 0; p < 8; p++) {
            for (int i = 0; i < 128; i++) page[i] = round == 0 ? 0xFF : (i % 2 ? 0xAA : 0x55);
            for (int k = 0; k < 2; k++)
                if (up[k]) oled_send(k, p, 0, page, 128);
        }
        wait_ms(700);
    }
    sensors.oled_redraw = true;
    for (int k = 0; k < 2; k++) {
        if (up[k])
            result(names[k], "LOOK", "%s eye's screen (0x%02X) should have gone all white, then a fine checkerboard",
                   k ? "right" : "left", addr[k]);
        else
            result(names[k], "FAIL", "%s eye's screen not answering at 0x%02X%s", k ? "right" : "left", addr[k],
                   k ? ": is its address resistor moved to 0x3D?" : ": check its 4 wires and 3V3");
    }
}

static void test_led(void) {
    for (int i = 0; i < 3; i++) {
        gpio_put(PIN_LED, 1);
        wait_ms(250);
        gpio_put(PIN_LED, 0);
        wait_ms(250);
    }
    result("led", "LOOK", "status LED (D2, GP8) should have blinked 3 times");
}

static void test_buzzer(void) {
    for (int i = 0; i < 3; i++) {
        gpio_put(PIN_BUZZER, BUZZER_ON);
        wait_ms(120);
        gpio_put(PIN_BUZZER, !BUZZER_ON);
        wait_ms(200);
    }
    result("buzzer", "LOOK", "3 short beeps (GP14). Silent but beeping between? Flip BUZZER_ON in config.h");
}

static void test_driver(const selftest_ctx_t *ctx) {
    bool nft = gpio_get(PIN_NFT);
    if (!VBAT_SENSE) { // the pack isn't measured, so "no battery" and "no fault" look the same: nFT idles high either way
        if (nft) result("driver", "PASS", "nFT high: no fault reported (also reads high with the pack unplugged: check the DROK display)");
        else result("driver", "FAIL", "SimpleFOC pulls nFT low: a fault. Low pack (under the driver's "
                    "~6.3 V lockout: check the DROK display), else over-current or heat");
    } else if (ctx->vbat < VBAT_PRESENT)
        result("driver", "WARN", "no battery, so the SimpleFOC is unpowered; nFT reads %s", nft ? "high" : "low");
    else if (nft) result("driver", "PASS", "SimpleFOC powered, nFT high: no fault");
    else result("driver", "FAIL", "SimpleFOC pulls nFT low: it reports a fault (over-current, heat, low supply)");
    result("driver.motor_core", motor.overruns < 10 ? "PASS" : "WARN", "motor loop worst %lu us of %d, %lu late",
           (unsigned long)motor.worst_tick_us, FOC_PERIOD_US, (unsigned long)motor.overruns);
}

static void test_wifi(void) {
    if (link_client()) result("wifi", "PASS", "ground station connected over Wi-Fi");
    else if (link_up()) result("wifi", "PASS", "Wi-Fi up, no ground station on it");
    else result("wifi", "WARN", "Wi-Fi not up");
#if LINK_HAS_BLE
    if (ble_connected()) result("bluetooth", "PASS", "ground station connected over Bluetooth");
    else if (ble_on()) result("bluetooth", "PASS", "advertising as \"" BLE_NAME "\", no ground station on it");
    else result("bluetooth", "FAIL", "Bluetooth did not start");
#endif
}

// --- the two that move ---------------------------------------------------------------------------

static void test_servos(const selftest_ctx_t *ctx) {
    if (!ctx->idle || !ctx->wings_limp) {
        result("servos", "FAIL", "refused: `stop` and `wings off` first");
        return;
    }
    if (ctx->vbat < VBAT_PRESENT) {
        result("servos", "FAIL", "refused: no battery, and the servos' 5 V comes from the converter");
        return;
    }
    static const float steps[] = {0, 30, -30, 0};
    static const char *names[] = {"servo.right", "servo.left"};
    for (int s = 0; s < 2; s++) {
        for (size_t i = 0; i < sizeof steps / sizeof steps[0]; i++) {
            servo_set((servo_id_t)s, steps[i]);
            wait_ms(700);
        }
        servo_off((servo_id_t)s);
        result(names[s], "LOOK", "%s wing: flat, cells up 30 deg, down 30 deg, flat. Wrong way? flip WING_%s_SIGN",
               s ? "left" : "right", s ? "LEFT" : "RIGHT");
    }
}

static void test_wheel(const selftest_ctx_t *ctx) {
    if (!ctx->idle) {
        result("wheel", "FAIL", "refused: `stop` first");
        return;
    }
    if (ctx->vbat < VBAT_PRESENT) {
        result("wheel", "FAIL", "refused: no battery");
        return;
    }
    if (motor.state == MOTOR_FAULT) {
        motor.clear_fault = true;
        wait_ms(50);
    }
    motor.target = 0.0f;
    motor.want_run = true;
    absolute_time_t until = make_timeout_time_ms(8000);
    while (motor.state != MOTOR_RUN && motor.state != MOTOR_FAULT && !time_reached(until)) wait_ms(20);
    if (motor.state != MOTOR_RUN) {
        motor.want_run = false;
        result("wheel.align", "FAIL", "%s", motor.state == MOTOR_FAULT ? motor_fault_name(motor.fault) : "alignment took over 8 s");
        return;
    }
    result("wheel.align", motor.pole_pairs_seen == POLE_PAIRS ? "PASS" : "FAIL", "%d pole pairs, direction %d",
           motor.pole_pairs_seen, motor.direction);

    const float want = 300.0f * RPM_TO_RAD * WHEEL_SIGN;
    motor.target = want;
    wait_ms(1500);
    float sum = 0;
    int n = 0;
    for (int i = 0; i < 50 && motor.state == MOTOR_RUN; i++, n++) {
        sum += motor.speed;
        wait_ms(20);
    }
    float got = n ? sum / n : 0.0f;
    motor.target = 0.0f;
    wait_ms(800);
    motor.want_run = false;
    if (motor.state == MOTOR_FAULT) {
        result("wheel.spin", "FAIL", "%s", motor_fault_name(motor.fault));
        return;
    }
    float err = fabsf(got - want) / fabsf(want);
    result("wheel.spin", err < 0.25f ? "PASS" : "FAIL", "asked 300 rpm, got %.0f rpm at %.1f V; loop worst %lu us",
           got / RPM_TO_RAD * WHEEL_SIGN, motor.volts, (unsigned long)motor.worst_tick_us);
}

// Steps the field round one mechanical turn in 60-degree electrical steps (42 for 7 pole pairs) and reads where
// the rotor settles after each. With three good phases every step is 4096 / (6 * POLE_PAIRS) = 97.5 counts.
// A dead or loose phase leaves some of the six sectors short (the rotor sticks) and others double.
static void phase_sweep(const char *name, float volts, int dir) {
    const int steps = 6 * POLE_PAIRS;
    const float want = (float)COUNTS_PER_TURN / (float)steps;
    float sector_sum[6] = {0};
    int sector_n[6] = {0};
    int lo = 99999, hi = -99999;
    int32_t total = 0;
    char line[6 * 42 + 16];
    int len = 0;
    motor.hold_volts = volts;
    float angle = motor.hold_angle;
    wait_ms(400);
    uint16_t last = motor.enc_raw;
    for (int i = 0; i < steps; i++) {
        angle += dir * (TWO_PI_F / 6.0f);
        motor.hold_angle = angle;
        wait_ms(220);
        uint16_t now = motor.enc_raw;
        int d = (int)now - (int)last;
        if (d > 2048) d -= 4096;
        if (d < -2048) d += 4096;
        last = now;
        total += d;
        int k = ((i % 6) + 6) % 6;
        sector_sum[k] += (float)(d * dir);
        sector_n[k]++;
        if (d * dir < lo) lo = d * dir;
        if (d * dir > hi) hi = d * dir;
        if (len < (int)sizeof line - 8) len += snprintf(line + len, sizeof line - len, "%d ", d);
    }
    printf("PHASES %s steps: %s\n", name, line);
    printf("PHASES %s sectors:", name);
    float worst = 0.0f;
    for (int k = 0; k < 6; k++) {
        float mean = sector_n[k] ? sector_sum[k] / sector_n[k] : 0.0f;
        printf(" %.0f", mean);
        float off = fabsf(mean - want) / want;
        if (off > worst) worst = off;
    }
    printf(" (want %.1f each)\n", want);
    const char *verdict = worst < 0.25f && lo > 0 ? "PASS" : worst < 0.5f && lo > 0 ? "WARN" : "FAIL";
    result(name, verdict, "%.1f V %s: one turn moved %ld counts (want %d), steps %d to %d, worst sector %.0f%% off",
           volts, dir > 0 ? "forward" : "back", (long)(total * dir), COUNTS_PER_TURN, lo, hi, worst * 100.0f);
}

static void test_phases(const selftest_ctx_t *ctx) {
    if (!ctx->idle) {
        result("phases", "FAIL", "refused: `stop` first");
        return;
    }
    if (ctx->vbat < VBAT_PRESENT) {
        result("phases", "FAIL", "refused: no battery");
        return;
    }
    if (motor.state == MOTOR_FAULT) {
        motor.clear_fault = true;
        wait_ms(50);
    }
    motor.want_run = false;
    motor.hold_angle = 0.0f;
    motor.hold_volts = ALIGN_VOLTS;
    motor.hold = true;
    phase_sweep("phases.fwd", ALIGN_VOLTS, 1);
    phase_sweep("phases.back", ALIGN_VOLTS, -1);
    phase_sweep("phases.fwd_strong", 1.75f * ALIGN_VOLTS, 1);
    motor.hold = false;
    if (motor.state == MOTOR_FAULT) result("phases", "FAIL", "driver fault during the sweep: %s", motor_fault_name(motor.fault));
}

// --- dispatch --------------------------------------------------------------------------------------

bool selftest_run(const char *which, const selftest_ctx_t *ctx) {
    n_pass = n_fail = n_warn = n_look = 0;
    bool all = !strcmp(which, "all");
    bool known = all;
    printf("TEST BEGIN %s\n", which);
#define RUN(name, call)                                                                                           \
    if (all || !strcmp(which, name)) {                                                                             \
        known = true;                                                                                              \
        call;                                                                                                      \
    }
    RUN("i2c", test_i2c());
    RUN("imu", test_imu());
    RUN("adc", test_adc(ctx));
    RUN("light", test_light());
    RUN("enc", test_encoders());
    RUN("driver", test_driver(ctx));
    RUN("wifi", test_wifi());
    RUN("oled", test_oled());
    RUN("led", test_led());
    RUN("buzzer", test_buzzer());
#undef RUN
    if (!strcmp(which, "servos")) known = true, test_servos(ctx);
    if (!strcmp(which, "wheel")) known = true, test_wheel(ctx);
    if (!strcmp(which, "phases")) known = true, test_phases(ctx);
    if (!known) printf("TEST UNKNOWN %s\n", which);
    printf("TEST END pass=%d fail=%d warn=%d look=%d\n", n_pass, n_fail, n_warn, n_look);
    return known;
}

void selftest_begin(const char *name) {
    n_pass = n_fail = n_warn = n_look = 0;
    printf("TEST BEGIN %s\n", name);
}

void selftest_result(const char *name, const char *verdict, const char *fmt, ...) {
    char detail[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(detail, sizeof detail, fmt, ap);
    va_end(ap);
    result(name, verdict, "%s", detail);
}

void selftest_end(void) {
    printf("TEST END pass=%d fail=%d warn=%d look=%d\n", n_pass, n_fail, n_warn, n_look);
}

void selftest_wait_ms(uint32_t ms) {
    wait_ms(ms);
}

int selftest_failed(void) {
    return n_fail;
}

void selftest_list(void) {
    printf("tests: all (nothing moves), i2c, imu, adc, light, enc, driver, wifi, oled, led, buzzer; "
           "moving: servos, wheel, phases (steps the field round one turn)\n");
}
