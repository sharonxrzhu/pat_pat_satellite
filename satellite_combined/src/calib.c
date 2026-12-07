// Calibration and system identification. AI-written, see calib.h and README.md.
#include "calib.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "calstore.h"
#include "config.h"
#include "foc_math.h"
#include "ident.h"
#include "link.h"
#include "motor.h"
#include "pico/stdlib.h"
#include "sensors.h"
#include "winglight.h"

#define RPM_TO_RAD (TWO_PI_F / 60.0f)
#define RAD_TO_RPM (60.0f / TWO_PI_F)
#define RAD_TO_DEG (360.0f / TWO_PI_F)
#define DEG_TO_RAD (TWO_PI_F / 360.0f)
#define STEP_S 0.01f
#define CAL_MIN_TURN_RAD (15.0f * DEG_TO_RAD) // the gyro's scale needs at least this much turn to be worth measuring
#define CAL_SIGN_TURN_RAD (3.0f * DEG_TO_RAD) // and its sign this much
#define WHEEL_MIN_RAD_S 5.0f                  // the wheel pulse must reach this to tell the encoder's direction

float cal_gyro_sign = GYRO_SIGN_DEFAULT, cal_gyro_scale = GYRO_SCALE_DEFAULT, cal_wheel_sign = WHEEL_SIGN_DEFAULT;
cal_state_t cal_state = {.last = "none"};

static calrec_t rec; // what is saved, or about to be

// --- reporting: TEST lines as they happen, and a table at the end ----------------------------------------------------

typedef struct {
    char name[20], verdict[5], detail[120];
} row_t;
static row_t rows[14];
static int n_rows, n_warn;

static void check(const char *name, const char *verdict, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void check(const char *name, const char *verdict, const char *fmt, ...) {
    char detail[120];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(detail, sizeof detail, fmt, ap);
    va_end(ap);
    selftest_result(name, verdict, "%s", detail);
    if (!strcmp(verdict, "WARN")) n_warn++;
    if (n_rows < (int)(sizeof rows / sizeof rows[0])) {
        row_t *r = &rows[n_rows++];
        snprintf(r->name, sizeof r->name, "%s", name);
        snprintf(r->verdict, sizeof r->verdict, "%s", verdict);
        snprintf(r->detail, sizeof r->detail, "%s", detail);
    }
}

static void begin(const char *name) {
    n_rows = n_warn = 0;
    selftest_begin(name);
}

static void print_table(const char *title) {
    printf("%s\n", title);
    for (int i = 0; i < n_rows; i++) printf("  %-17s %-5s %s\n", rows[i].name, rows[i].verdict, rows[i].detail);
}

static void print_values(void) {
    printf("  in use: GYRO_SIGN %+.0f, GYRO_SCALE %.4f, WHEEL_SIGN %+.0f   (config.h defaults %+.0f, %.4f, %+.0f)\n",
           (double)cal_gyro_sign, (double)cal_gyro_scale, (double)cal_wheel_sign, (double)GYRO_SIGN_DEFAULT,
           (double)GYRO_SCALE_DEFAULT, (double)WHEEL_SIGN_DEFAULT);
}

// --- sampling: one 10 ms step, the gyro every time and the compass every other ---------------------------------------

static uint32_t step_n;

static void sample_step(void) {
    absolute_time_t until = make_timeout_time_ms(10);
    sensors_read_gyro();
    if (BODY_COMPASS && (step_n++ & 1u)) sensors_read_body();
    motor.core0_alive++; // core 1 stops the wheel if this stops going up
    link_poll();
    sleep_until(until);
}

static void sample_ms(int ms) {
    for (int i = 0; i < ms / 10; i++) sample_step();
}

static float gyro_raw(void) { // rad/s, bias off, no sign or scale
    return sensors.gyro / cal_gyro_scale;
}

static float gyro_true(void) { // rad/s, + anticlockwise from above
    return sensors.gyro * cal_gyro_sign;
}

static bool motor_up(const char *name) {
    if (motor.state == MOTOR_FAULT) {
        motor.clear_fault = true;
        sample_ms(50);
    }
    motor.target = 0.0f;
    motor.want_run = true;
    for (int i = 0; i < 800 && motor.state != MOTOR_RUN && motor.state != MOTOR_FAULT; i++) sample_step();
    if (motor.state == MOTOR_RUN) return true;
    motor.want_run = false;
    check(name, "FAIL", "motor did not start: %s",
          motor.state == MOTOR_FAULT ? motor_fault_name(motor.fault) : "alignment took over 8 s");
    return false;
}

static void motor_down(void) {
    motor.target = 0.0f;
    sample_ms(600);
    motor.want_run = false;
}

static bool battery_on(const selftest_ctx_t *ctx) {
    return !VBAT_SENSE || ctx->vbat >= VBAT_PRESENT;
}

// --- power-on --------------------------------------------------------------------------------------------------------

static bool sane_sign(float s) {
    return s == 1.0f || s == -1.0f;
}

void calib_boot(void) {
    if (!calstore_load(&rec)) {
        memset(&rec, 0, sizeof rec);
        cal_state.needed = true;
        printf("cal needed: nothing saved in flash. Put the satellite on its stand with the battery on and the body "
               "free to turn, then type `cal` (the wheel moves). Until then config.h's signs are used\n");
        return;
    }
    cal_state.saved = true;
    if ((rec.have & CAL_HAVE_GYRO_SIGN) && !sane_sign(rec.gyro_sign)) rec.have &= ~CAL_HAVE_GYRO_SIGN;
    if ((rec.have & CAL_HAVE_WHEEL_SIGN) && !sane_sign(rec.wheel_sign)) rec.have &= ~CAL_HAVE_WHEEL_SIGN;
    if ((rec.have & CAL_HAVE_GYRO_SCALE) && !(rec.gyro_scale > 0.5f && rec.gyro_scale < 2.0f))
        rec.have &= ~CAL_HAVE_GYRO_SCALE;
    if (rec.have & CAL_HAVE_GYRO_SIGN) cal_gyro_sign = rec.gyro_sign;
    if (rec.have & CAL_HAVE_GYRO_SCALE) cal_gyro_scale = rec.gyro_scale;
    if (rec.have & CAL_HAVE_WHEEL_SIGN) cal_wheel_sign = rec.wheel_sign;
    if ((rec.have & CAL_HAVE_BODY) && !sensors_body_cal_load(rec.body)) rec.have &= ~CAL_HAVE_BODY;
    if (rec.have & CAL_HAVE_WING_GAIN) {
        bool sane = true;
        for (int w = 0; w < 2; w++)
            for (int k = 0; k < WL_N; k++)
                sane &= rec.wing_gain[w][k] >= WING_GAIN_MIN && rec.wing_gain[w][k] <= WING_GAIN_MAX;
        if (sane) memcpy(winglight.gain, rec.wing_gain, sizeof winglight.gain);
        else rec.have &= ~CAL_HAVE_WING_GAIN;
    }
    cal_state.have = rec.have;
    cal_state.saved_bias = rec.gyro_bias;
    cal_state.needed = !(rec.have & CAL_HAVE_WHEEL_SIGN);
    printf("cal: loaded from flash: GYRO_SIGN %+.0f, GYRO_SCALE %.4f, WHEEL_SIGN %+.0f%s%s\n", (double)cal_gyro_sign,
           (double)cal_gyro_scale, (double)cal_wheel_sign, (rec.have & CAL_HAVE_BODY) ? ", compass fit" : "",
           cal_state.needed ? ". The wheel step was never saved: `cal` needed" : "");
}

void calib_boot_bias(float noise) {
    if (noise < 0.0f) return; // no gyro
    if (noise > CAL_STILL_NOISE_DPS && (cal_state.have & CAL_HAVE_GYRO_BIAS)) {
        sensors.gyro_bias = cal_state.saved_bias;
        printf("gyro: moving at power-on (noise %.2f deg/s), using the saved bias %.3f deg/s instead\n", (double)noise,
               (double)(cal_state.saved_bias * RAD_TO_DEG));
    }
}

// --- the steps of `cal` ------------------------------------------------------------------------------------------------

static bool step_gyro_bias(void) {
    float sum = 0.0f, sum2 = 0.0f;
    int n = 0;
    for (int i = 0; i < 200; i++) {
        sample_step();
        if (!sensors.gyro_ok) continue;
        float d = (float)sensors.gyro_raw / 131.0f; // deg/s, raw
        sum += d, sum2 += d * d, n++;
    }
    if (n < 150) {
        check("cal.gyro_bias", "FAIL", "only %d of 200 gyro readings came back", n);
        return false;
    }
    float mean = sum / (float)n, sd = sqrtf(fmaxf(sum2 / (float)n - mean * mean, 0.0f));
    if (sd > CAL_STILL_NOISE_DPS) {
        check("cal.gyro_bias", "FAIL", "moving (noise %.2f deg/s, over %.1f): keep it still and run cal again",
              (double)sd, (double)CAL_STILL_NOISE_DPS);
        return false;
    }
    sensors.gyro_bias = mean * DEG_TO_RAD;
    rec.gyro_bias = sensors.gyro_bias;
    rec.have |= CAL_HAVE_GYRO_BIAS;
    check("cal.gyro_bias", "PASS", "bias %.3f deg/s, noise %.3f deg/s, held still 2 s", (double)mean, (double)sd);
    return true;
}

// Returns true if the compass is calibrated and steady, so the wheel pulse can check the gyro against it
static bool step_compass(void) {
    if (!BODY_COMPASS) {
        check("cal.compass", "SKIP", "bottom compass off (BODY_COMPASS 0): the gyro's sign and scale stay as set");
        return false;
    }
    if (!sensors.body_chip && !sensors_body_reinit()) {
        check("cal.compass", "FAIL", "bottom compass (GY-271, I2C0) not answering");
        return false;
    }
    bool over = false;
    float hi = 0.0f, s = 0.0f, c = 0.0f;
    int got = 0;
    for (int i = 0; i < 30; i++) { // 0.3 s, about 15 readings
        sample_step();
        if (!sensors.body_ok || !(i & 1)) continue;
        got++;
        over |= sensors.body_saturated;
        hi = fmaxf(hi, sensors.body_gauss);
        s += sinf(sensors.body_angle), c += cosf(sensors.body_angle);
    }
    float spread = got ? sqrtf(fmaxf(-2.0f * logf(fmaxf(sqrtf(s * s + c * c) / (float)got, 1e-6f)), 0.0f)) * RAD_TO_DEG : 0;
    if (got == 0) {
        check("cal.compass", "FAIL", "%s gives no readings", sensors.body_chip);
    } else if (over) {
        check("cal.compass", "FAIL", "%s maxed out (over 8 gauss): the magnet is too close", sensors.body_chip);
    } else if (hi < 1.0f) {
        check("cal.compass", "WARN", "%s sees only %.2f gauss, about Earth's field: is the stand's magnet there?",
              sensors.body_chip, (double)hi);
    } else if (!sensors.body_cal) {
        check("cal.compass", "WARN", "%s sees %.2f gauss but is not calibrated: `calbody` (one full turn by hand), "
              "then `cal` again to check the gyro's sign and scale", sensors.body_chip, (double)hi);
    } else if (spread > 1.0f) {
        check("cal.compass", "WARN", "angle wanders %.1f deg at rest: steel or a motor nearby?", (double)spread);
    } else {
        check("cal.compass", "PASS", "%s, %.2f gauss, body at %.1f deg, steady to %.2f deg", sensors.body_chip,
              (double)hi, (double)(sensors.body_angle * RAD_TO_DEG), (double)spread);
        return true;
    }
    return false;
}

// The eight wing sensors' gains. A BH1750's sensitivity is only good to about 20 %, and in a 4-quadrant strip a
// sensor reading 10 % high becomes a few degrees of pointing error, so `cal` equalises them: under even light all
// eight should read the same, and each gets gain = mean / its own reading. `even` = the user says the light is even
// (`cal gains`, a sheet of paper over each strip): gains up to WING_GAIN_MIN..MAX are taken. Otherwise (plain `cal`,
// whatever light is about) only within the BH1750's own +-20 % spread, else the light is probably not even.
static void step_gains(const float mean_lux[2][WL_N], bool even) {
    float sum = 0.0f;
    int n = 0;
    for (int w = 0; w < 2; w++)
        for (int k = 0; k < WL_N; k++)
            if (winglight.ok[w][k] && winglight.raw[w][k] < 65535) sum += mean_lux[w][k], n++;
    if (n < 2 * WL_N) {
        check("cal.wing_gains", even ? "FAIL" : "SKIP", "only %d of 8 wing sensors read: gains kept", n);
        return;
    }
    float mean = sum / (float)n, lo = even ? WING_GAIN_MIN : 1.0f / (1.0f + WING_GAIN_AUTO_SPREAD),
          hi = even ? WING_GAIN_MAX : 1.0f + WING_GAIN_AUTO_SPREAD;
    if (mean < 30.0f) {
        check("cal.wing_gains", even ? "FAIL" : "SKIP", "too dark to equalise (%.0f lux): gains kept", (double)mean);
        return;
    }
    float g[2][WL_N], gmin = 9.0f, gmax = 0.0f;
    for (int w = 0; w < 2; w++)
        for (int k = 0; k < WL_N; k++) {
            g[w][k] = mean / fmaxf(mean_lux[w][k], 1.0f);
            gmin = fminf(gmin, g[w][k]), gmax = fmaxf(gmax, g[w][k]);
        }
    if (gmin < lo || gmax > hi) {
        check("cal.wing_gains", "WARN", "the light is not even (gains would be %.2f..%.2f): kept the old ones. Lay a "
              "sheet of paper over each strip and run `cal gains`", (double)gmin, (double)gmax);
        return;
    }
    memcpy(winglight.gain, g, sizeof g);
    memcpy(rec.wing_gain, g, sizeof g);
    rec.have |= CAL_HAVE_WING_GAIN;
    check("cal.wing_gains", "PASS", "R %.2f %.2f %.2f %.2f L %.2f %.2f %.2f %.2f (UI DI UO DO), at %.0f lux",
          (double)g[0][0], (double)g[0][1], (double)g[0][2], (double)g[0][3], (double)g[1][0], (double)g[1][1],
          (double)g[1][2], (double)g[1][3], (double)mean);
}

static void step_lights(bool even) {
    float sum[2][WL_N] = {{0}};
    int got[2][WL_N] = {{0}};
    for (int i = 0; i < 40; i++) { // each of the eight read 10 times
        winglight_poll();
        for (int w = 0; w < 2; w++)
            for (int k = 0; k < WL_N; k++)
                if (winglight.ok[w][k]) sum[w][k] += winglight.lux[w][k], got[w][k]++;
        sample_step();
    }
    float mean[2][WL_N];
    for (int w = 0; w < 2; w++)
        for (int k = 0; k < WL_N; k++) mean[w][k] = got[w][k] ? sum[w][k] / (float)got[w][k] : 0.0f;
    sensors_read_rear();
    sensors_read_adc_all();
    int missing = 0, saturated = 0;
    for (int w = 0; w < 2; w++)
        for (int k = 0; k < WL_N; k++) {
            missing += !winglight.ok[w][k];
            saturated += winglight.ok[w][k] && winglight.raw[w][k] == 65535;
        }
    int wing_missing = missing;
    missing += !sensors.rear_ok;
    saturated += sensors.rear_ok && sensors.rear_raw == 65535;
    const char *v = missing ? (wing_missing && wing_missing < 6 && sensors.rear_ok ? "WARN" : "FAIL")
                    : saturated ? "WARN" : "PASS";
    check("cal.lights", v, "%s%swings R %.0f %.0f %.0f %.0f L %.0f %.0f %.0f %.0f lux (UI DI UO DO), rear %.0f; "
          "cells R %.0f L %.0f mV", missing ? "not all answering (`test light`): " : "", saturated ? "saturated: " : "",
          (double)mean[0][0], (double)mean[0][1], (double)mean[0][2], (double)mean[0][3], (double)mean[1][0],
          (double)mean[1][1], (double)mean[1][2], (double)mean[1][3], (double)sensors.lux_rear,
          (double)sensors.wing_right_mv, (double)sensors.wing_left_mv);
    step_gains(mean, even);
}

// Up to CAL_PULSE_RPM and back: the body turns one way while the wheel speeds up, and is braked again as it slows
static void step_wheel(bool compass_ready) {
    if (!motor_up("cal.align")) return;
    check("cal.align", motor.pole_pairs_seen == POLE_PAIRS ? "PASS" : "WARN", "%d pole pairs, direction %d",
          motor.pole_pairs_seen, motor.direction);
    sample_ms(500); // alignment may have nudged the body: let it settle
    float a0 = sensors.body_angle, rel0 = motor.speed, turn_raw = 0.0f, top = 0.0f;
    const float peak = CAL_PULSE_RPM * RPM_TO_RAD; // raw: the encoder's own direction
    const int ramp = 15, hold = CAL_PULSE_MS / 10, end = 2 * ramp + hold;
    bool aborted = false;
    int still = 0;
    for (int i = 0; i < end + 300; i++) {
        float tgt = i < ramp ? peak * (float)(i + 1) / ramp : i < ramp + hold ? peak
                  : i < end ? peak * (float)(end - i - 1) / ramp : 0.0f;
        motor.target = tgt;
        sample_step();
        if (motor.state != MOTOR_RUN || fabsf(sensors.gyro) * RAD_TO_DEG > ID_MAX_BODY_DPS) {
            aborted = true;
            break;
        }
        turn_raw += gyro_raw() * STEP_S;
        if (fabsf(motor.speed - rel0) > fabsf(top)) top = motor.speed - rel0;
        bool quiet = fabsf(sensors.gyro) < ID_STILL_RAD_S && fabsf(motor.speed) < 20.0f * RPM_TO_RAD;
        still = i > end && quiet ? still + 1 : 0;
        if (still > 30) break;
    }
    bool faulted = motor.state == MOTOR_FAULT;
    motor_down();
    sample_ms(200); // the compass's last readings
    if (aborted) {
        check("cal.wheel_sign", "FAIL", "%s", faulted ? motor_fault_name(motor.fault) : "the body spun too fast: stopped");
        return;
    }
    float compass_turn = wrap_pi(sensors.body_angle - a0);
    float body_true;
    if (compass_ready) {
        float sg, sc;
        if (ident_gyro_from_turn(turn_raw, compass_turn, CAL_MIN_TURN_RAD, &sg, &sc)) {
            check("cal.gyro_sign", "PASS", "GYRO_SIGN %+.0f (was %+.0f): gyro %.1f deg raw, compass %.1f deg",
                  (double)sg, (double)cal_gyro_sign, (double)(turn_raw * RAD_TO_DEG), (double)(compass_turn * RAD_TO_DEG));
            check("cal.gyro_scale", sc > 0.8f && sc < 1.25f ? "PASS" : "WARN", "GYRO_SCALE %.4f (was %.4f)%s",
                  (double)sc, (double)cal_gyro_scale, sc > 0.8f && sc < 1.25f ? "" : ": over 20 % off, check the compass fit");
            cal_gyro_sign = rec.gyro_sign = sg;
            cal_gyro_scale = rec.gyro_scale = sc;
            rec.have |= CAL_HAVE_GYRO_SIGN | CAL_HAVE_GYRO_SCALE;
        } else if (fabsf(compass_turn) > CAL_SIGN_TURN_RAD && fabsf(turn_raw) > CAL_SIGN_TURN_RAD) {
            ident_gyro_from_turn(turn_raw, compass_turn, 0.0f, &sg, &sc);
            check("cal.gyro_sign", "PASS", "GYRO_SIGN %+.0f (was %+.0f): gyro %.1f deg raw, compass %.1f deg",
                  (double)sg, (double)cal_gyro_sign, (double)(turn_raw * RAD_TO_DEG), (double)(compass_turn * RAD_TO_DEG));
            check("cal.gyro_scale", "WARN", "the body turned only %.1f deg, too little for the scale: kept %.4f. "
                  "Raise CAL_PULSE_RPM, or seals out", (double)(compass_turn * RAD_TO_DEG), (double)cal_gyro_scale);
            cal_gyro_sign = rec.gyro_sign = sg;
            rec.have |= CAL_HAVE_GYRO_SIGN;
        } else {
            check("cal.gyro_sign", "FAIL", "the body barely turned (compass %.1f deg, gyro %.1f deg): stuck bearing? "
                  "Nudge it and run cal again", (double)(compass_turn * RAD_TO_DEG), (double)(turn_raw * RAD_TO_DEG));
        }
        body_true = compass_turn;
    } else {
        check("cal.gyro_sign", "SKIP", "no calibrated compass to check against: kept GYRO_SIGN %+.0f, GYRO_SCALE %.4f",
              (double)cal_gyro_sign, (double)cal_gyro_scale);
        body_true = turn_raw * cal_gyro_sign * cal_gyro_scale;
    }
    float ws = ident_wheel_sign(top, body_true, WHEEL_MIN_RAD_S, 2.0f * DEG_TO_RAD);
    if (ws == 0.0f) {
        check("cal.wheel_sign", "FAIL", "too small to tell: wheel %.0f rpm, body %.1f deg", (double)(top * RAD_TO_RPM),
              (double)(body_true * RAD_TO_DEG));
        return;
    }
    check("cal.wheel_sign", "PASS", "WHEEL_SIGN %+.0f (was %+.0f): encoder %+.0f rpm, body turned %+.1f deg%s",
          (double)ws, (double)cal_wheel_sign, (double)(top * RAD_TO_RPM), (double)(body_true * RAD_TO_DEG),
          compass_ready ? "" : " (by the gyro)");
    cal_wheel_sign = rec.wheel_sign = ws;
    rec.have |= CAL_HAVE_WHEEL_SIGN;
}

static void save(void) {
    if (motor.want_run || motor.state == MOTOR_RUN || motor.state == MOTOR_ALIGN) {
        check("cal.save", "FAIL", "refused: the motor is on");
        return;
    }
    float body[9];
    if (sensors_body_cal_get(body)) {
        memcpy(rec.body, body, sizeof body);
        rec.have |= CAL_HAVE_BODY;
    }
    rec.gyro_sign = cal_gyro_sign;
    rec.gyro_scale = cal_gyro_scale;
    rec.wheel_sign = cal_wheel_sign;
    if (!calstore_save(&rec)) {
        check("cal.save", "FAIL", "flash write or read-back failed");
        return;
    }
    cal_state.saved = true;
    cal_state.have = rec.have;
    cal_state.saved_bias = rec.gyro_bias;
    cal_state.needed = !(rec.have & CAL_HAVE_WHEEL_SIGN);
    check("cal.save", "PASS", "saved to flash at 0x%X: gyro bias%s%s%s%s%s", CALSTORE_OFFSET,
          (rec.have & CAL_HAVE_GYRO_SIGN) ? ", gyro sign" : "", (rec.have & CAL_HAVE_GYRO_SCALE) ? ", gyro scale" : "",
          (rec.have & CAL_HAVE_WHEEL_SIGN) ? ", wheel sign" : "", (rec.have & CAL_HAVE_BODY) ? ", compass fit" : "",
          (rec.have & CAL_HAVE_WING_GAIN) ? ", wing sensor gains" : "");
}

static void run_cal(bool move, const selftest_ctx_t *ctx) {
    begin(move ? "cal" : "cal_still");
    if (!ctx->idle) {
        check("cal", "FAIL", "refused: `stop` first");
    } else {
        bool still_ok = step_gyro_bias();
        bool compass_ready = step_compass();
        step_lights(false);
        if (!move)
            check("cal.wheel", "SKIP", "cal still: the wheel was not moved. `cal` runs the pulse (the body turns)");
        else if (!still_ok)
            check("cal.wheel", "SKIP", "not run: the gyro bias failed");
        else if (!battery_on(ctx))
            check("cal.wheel", "SKIP", "no battery (%.1f V): the pulse needs the pack on", (double)ctx->vbat);
        else
            step_wheel(compass_ready);
        if (move && still_ok) save();
    }
    int failed = selftest_failed();
    cal_state.last = failed ? "FAIL" : n_warn ? "WARN" : "PASS";
    print_table(move ? "CAL RESULTS" : "CAL RESULTS (still checks only)");
    print_values();
    if (cal_state.needed) printf("  CAL NEEDED: `cal` with the battery on and the body free\n");
    selftest_end();
}

void calib_command(const char *arg, const selftest_ctx_t *ctx) {
    if (arg && !strcmp(arg, "show")) {
        printf("cal: %s%s, last run this power-on: %s\n", cal_state.saved ? "record in flash" : "nothing saved",
               cal_state.needed ? ", CAL NEEDED" : "", cal_state.last);
        print_values();
        printf("  gyro bias now %.3f deg/s%s\n", (double)(sensors.gyro_bias * RAD_TO_DEG),
               (cal_state.have & CAL_HAVE_GYRO_BIAS) ? "" : " (none saved)");
        if (cal_state.j_body > 0.0f) printf("  id inertia: J_body %.3g kg m^2 (config.h %.3g)\n", (double)cal_state.j_body,
                                            (double)BODY_INERTIA);
        if (cal_state.drag_nm > 0.0f) printf("  id drag: %.2f mN m\n", (double)(cal_state.drag_nm * 1e3f));
        printf("  wing sensor gains%s: R %.3f %.3f %.3f %.3f L %.3f %.3f %.3f %.3f (UI DI UO DO)\n",
               (cal_state.have & CAL_HAVE_WING_GAIN) ? "" : " (none saved, all 1)", (double)winglight.gain[0][0],
               (double)winglight.gain[0][1], (double)winglight.gain[0][2], (double)winglight.gain[0][3],
               (double)winglight.gain[1][0], (double)winglight.gain[1][1], (double)winglight.gain[1][2],
               (double)winglight.gain[1][3]);
    } else if (arg && !strcmp(arg, "forget")) {
        if (!ctx->idle) {
            printf("refused: `stop` first\n");
            return;
        }
        bool ok = calstore_erase();
        memset(&rec, 0, sizeof rec);
        cal_gyro_sign = GYRO_SIGN_DEFAULT, cal_gyro_scale = GYRO_SCALE_DEFAULT, cal_wheel_sign = WHEEL_SIGN_DEFAULT;
        for (int w = 0; w < 2; w++)
            for (int k = 0; k < WL_N; k++) winglight.gain[w][k] = 1.0f;
        cal_state.saved = false, cal_state.have = 0, cal_state.needed = true;
        printf("cal: %s, back to config.h's values. CAL NEEDED\n", ok ? "record erased" : "erase FAILED");
    } else if (arg && !strcmp(arg, "save")) {
        begin("cal_save");
        if (!ctx->idle) check("cal.save", "FAIL", "refused: `stop` first");
        else save();
        selftest_end();
    } else if (arg && !strcmp(arg, "still")) {
        run_cal(false, ctx);
    } else if (arg && !strcmp(arg, "gains")) {
        // Equalise the eight wing sensors on their own, the user having made the light even (paper over each strip)
        begin("cal_gains");
        if (!ctx->idle) check("cal", "FAIL", "refused: `stop` first");
        else {
            step_lights(true);
            if (rec.have & CAL_HAVE_WING_GAIN) save();
        }
        cal_state.last = selftest_failed() ? "FAIL" : n_warn ? "WARN" : "PASS";
        print_table("CAL RESULTS (wing sensor gains)");
        selftest_end();
    } else if (!arg) {
        run_cal(true, ctx);
    } else {
        printf("cal: `cal` (the wheel moves: battery on, body free), `cal still`, `cal gains` (paper over each wing's "
               "strip: equalises its sensors), `cal show`, `cal save`, `cal forget`\n");
    }
}

// --- id ----------------------------------------------------------------------------------------------------------------

#define TRACE_N 800 // 8 s at 100 Hz
static float tr_t[TRACE_N], tr_rel[TRACE_N], tr_body[TRACE_N];

// Records `pre` samples, then sets the wheel's raw target and records until the body has moved and stopped again for
// 0.3 s, or the trace is full. rel and body in the satellite's convention. Returns the number of samples, -1 if aborted.
static int record(float target_raw, int pre) {
    int n = 0, still = 0;
    bool moved = false;
    for (; n < TRACE_N; n++) {
        if (n == pre) motor.target = target_raw;
        sample_step();
        if (motor.state != MOTOR_RUN || fabsf(sensors.gyro) * RAD_TO_DEG > ID_MAX_BODY_DPS) return -1;
        tr_t[n] = (float)n * STEP_S;
        tr_rel[n] = motor.speed * cal_wheel_sign;
        tr_body[n] = gyro_true();
        moved |= n > pre && fabsf(tr_body[n]) > 3.0f * ID_STILL_RAD_S;
        still = moved && fabsf(tr_body[n]) < ID_STILL_RAD_S ? still + 1 : 0;
        if (still > 30) break;
    }
    return n;
}

static bool id_start(const char *name, const selftest_ctx_t *ctx) {
    begin(name);
    if (!ctx->idle) check(name, "FAIL", "refused: `stop` first");
    else if (!sensors.gyro_ok) check(name, "FAIL", "refused: the gyro is not answering");
    else if (!battery_on(ctx)) check(name, "FAIL", "refused: no battery");
    else {
        if (cal_state.needed)
            check("id.signs", "WARN", "`cal` has not been run: using config.h's signs; a wrong sign spoils the answer");
        if (motor_up(name)) {
            sample_ms(500);
            return true;
        }
    }
    selftest_end();
    return false;
}

static void id_abort(const char *name) {
    bool faulted = motor.state == MOTOR_FAULT;
    motor.target = 0.0f;
    motor.want_run = false;
    check(name, "FAIL", "%s", faulted ? motor_fault_name(motor.fault) : "the body spun too fast: stopped");
}

static void id_inertia(const selftest_ctx_t *ctx) {
    if (!id_start("id_inertia", ctx)) return;
    const char *names[2] = {"id.inertia.up", "id.inertia.down"};
    const float targets[2] = {ID_STEP_RPM * RPM_TO_RAD, 0.0f};
    float sum = 0.0f;
    int good = 0;
    for (int k = 0; k < 2; k++) {
        int n = record(targets[k], 50);
        if (n < 0) {
            id_abort(names[k]);
            break;
        }
        inertia_fit_t f;
        if (ident_inertia_fit(tr_t, tr_rel, tr_body, n, 50, WHEEL_INERTIA, ID_STILL_RAD_S, &f)) {
            check(names[k], "PASS", "J_body %.3g kg m^2 (drag fitted with it %.2f mN m; ignoring drag %.3g), %d samples",
                  (double)f.j_body, (double)(f.coulomb * 1e3f), (double)f.simple, f.used);
            sum += f.j_body;
            good++;
        } else {
            check(names[k], "FAIL", "no fit: the body %s (%d samples)", f.used ? "stopped too soon" : "never broke free",
                  f.used);
        }
        sample_ms(300);
    }
    motor_down();
    if (good) {
        cal_state.j_body = sum / (float)good;
        printf("ID inertia: J_body %.3g kg m^2, config.h has %.3g. Suggest: #define BODY_INERTIA %.3ge-3f\n",
               (double)cal_state.j_body, (double)BODY_INERTIA, (double)(cal_state.j_body * 1e3f));
    }
    print_table("ID INERTIA RESULTS");
    selftest_end();
}

static void id_drag(const selftest_ctx_t *ctx) {
    if (!id_start("id_drag", ctx)) return;
    float jb = cal_state.j_body > 0.0f ? cal_state.j_body : BODY_INERTIA;
    const char *names[2] = {"id.drag.up", "id.drag.down"};
    const float targets[2] = {ID_DRAG_RPM * RPM_TO_RAD, 0.0f};
    float sum = 0.0f, vsum = 0.0f;
    int good = 0;
    for (int k = 0; k < 2; k++) {
        int n = record(targets[k], 50);
        if (n < 0) {
            id_abort(names[k]);
            break;
        }
        int peak = 50;
        for (int i = 50; i < n; i++)
            if (fabsf(tr_body[i]) > fabsf(tr_body[peak])) peak = i;
        int from = peak + 20; // past the wheel's spin-up, coasting only
        drag_fit_t f;
        if (from < n && ident_drag_fit(tr_t + from, tr_rel + from, tr_body + from, n - from, jb, WHEEL_INERTIA,
                                       ID_STILL_RAD_S, &f)) {
            check(names[k], f.r2 > 0.9f ? "PASS" : "WARN", "drag %.2f mN m + %.3g mN m per rad/s, from %.0f deg/s, "
                  "fit r2 %.2f, %d samples", (double)(f.coulomb * 1e3f), (double)(f.viscous * 1e3f),
                  (double)(fabsf(tr_body[from]) * RAD_TO_DEG), (double)f.r2, f.used);
            sum += f.coulomb, vsum += f.viscous;
            good++;
        } else {
            check(names[k], "FAIL", "no coast to fit: the body stopped within %d samples", n - from);
        }
        sample_ms(300);
    }
    motor_down();
    if (good) {
        cal_state.drag_nm = sum / (float)good;
        printf("ID drag: stand bearing %.2f mN m constant + %.3g mN m per rad/s, with J_body %.3g kg m^2 (%s). The host "
               "tests' plant assumes 4 mN m sealed, 0.8 seals out (test_logic.c)\n", (double)(cal_state.drag_nm * 1e3f),
               (double)(vsum / (float)good * 1e3f), (double)jb, cal_state.j_body > 0.0f ? "from id inertia" : "config.h");
    }
    print_table("ID DRAG RESULTS");
    selftest_end();
}

void ident_command(const char *arg, const selftest_ctx_t *ctx) {
    if (arg && !strcmp(arg, "inertia")) id_inertia(ctx);
    else if (arg && !strcmp(arg, "drag")) id_drag(ctx);
    else printf("id: `id inertia` (a wheel step: body inertia), `id drag` (a spin and coast-down: the stand's drag). "
                "Both move the wheel and turn the body: battery on, body free, `stop` first\n");
}
