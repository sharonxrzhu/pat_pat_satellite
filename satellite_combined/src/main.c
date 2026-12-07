// Sun-pointing satellite. AI-written, see README.md.
//
// Core 1 runs the motor (motor.c). Core 0, here, runs a 100 Hz loop: read the gyro, work out where the
// sun is, ask the motor for a wheel speed, turn the solar wings toward the light, send a strip of the eyes,
// and answer the USB serial port.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "eyes.h"
#include "foc_math.h"
#include "hardware/gpio.h"
#include "hardware/structs/powman.h"
#include "ble.h"
#include "link.h"
#include "ota.h"
#include "motor.h"
#include "pico/stdlib.h"
#include "pointing.h"
#include "selftest.h"
#include "sensors.h"
#include "servos.h"
#include "calib.h"
#include "hud.h"
#include "vbatt.h"
#include "screens.h"
#include "winglight.h"
#include "wings.h"
// [combined] Ashee's remote receiver and Xinrong's face (satellite_combined/ours/)
#include "drive.h"
#include "face.h"
#include "remote_link.h"

#define RPM_TO_RAD (TWO_PI_F / 60.0f)
#define RAD_TO_RPM (60.0f / TWO_PI_F)
#define RAD_TO_DEG (360.0f / TWO_PI_F)
// The eight wing sensors in the order right UI DI UO DO, left UI DI UO DO (telemetry, log and HEALTH)
#define W8(a) (a)[0][0], (a)[0][1], (a)[0][2], (a)[0][3], (a)[1][0], (a)[1][1], (a)[1][2], (a)[1][3]
#define W8L(a) (unsigned long)(a)[0][0], (unsigned long)(a)[0][1], (unsigned long)(a)[0][2], (unsigned long)(a)[0][3], \
    (unsigned long)(a)[1][0], (unsigned long)(a)[1][1], (unsigned long)(a)[1][2], (unsigned long)(a)[1][3]
#define DEG_TO_RAD (TWO_PI_F / 360.0f)
#define TICK_US (1000000 / POINT_HZ)
#define LOW_BATTERY_TICKS POINT_HZ // one second below the cutoff

typedef enum { MODE_IDLE, MODE_WHEEL, MODE_POINT, MODE_TURN } run_mode_t; // [combined] MODE_TURN: body turns at a set rate

static pointing_t point;
static sun_geom_t sun_geom;
static sun_t sun_now; // this tick's estimate from the wing and rear light sensors, pointing or not
static wing_t wing_right, wing_left;
static const char *reset_reason = "?"; // why the chip last started, read once at power-on
static bool servos_live[2]; // pulses going out, so the servo holds its angle
static run_mode_t mode = MODE_IDLE;
static float manual_target = 0.0f; // rad/s
static bool logging = false;
static int tele_period_ms = 0; // 0: off. Otherwise a TEL line this often, for the ground station
static uint8_t frame[EYES_FRAME_BYTES]; // the face, both eyes, as eyes.c and face.c draw it
static uint8_t screen[2][SCREEN_BYTES];  // v2: what each eye's screen should show (screens.h), then the gauge on top
static screens_tx_t screens_tx;
static mood_t current_mood = MOOD_IDLE; // what the eyes show now, for the telemetry
static int mood_override = -1;  // `mood happy` holds one mood for a look; -1 picks it from what the satellite does
static int screen_period_ms = 0; // `screen on`: send each frame to the ground station this often (0: off)
static int low_battery_ticks = 0;
static bool low_battery = false;
static float tiredness = 0.0f; // [combined] 0..100, from pats and wheel running (VBAT_SENSE 0)
static bool tired = false;     // [combined] showing the tired face
static int beep_ticks = 0; // buzzer stays on while this counts down, one per control tick
static vbatt_t vbatt;          // the virtual battery the wings charge
static bool vbatt_low = false; // under VBATT_TIRED_PCT, until charged back to VBATT_RESTED_PCT: tired face
static bool hud_on = VBATT_ON_SCREEN;
// [combined]
static drive_t drive;            // stick -> wheel speed (Nina's rate loop, ours/drive.c)
static float remote_rate = 0.0f; // rad/s anticlockwise: the body rate asked for (Controller page or X15 stick)
static void turn_command(const char *arg); // [combined] below, with the rest of the turning
static bool nina_eyes = false;   // `face nina` shows Nina's eyes instead of Xinrong's face

static void beep(int ms) {
    beep_ticks = ms * POINT_HZ / 1000;
    if (beep_ticks < 1) beep_ticks = 1;
    gpio_put(PIN_BUZZER, BUZZER_ON);
}

// Status LED: slow blink idle, fast blink on a fault or low battery, steady on while locked on the sun.
// Buzzer: a beep at start, on a motor fault and when the battery runs low.
static void lights_and_sound(uint32_t ms) {
    bool on;
    if (motor.state == MOTOR_FAULT || low_battery) on = (ms / 125) % 2;
    else if (mode == MODE_POINT && point.state == POINT_LOCKED) on = true;
    else on = (ms / 500) % 2;
    gpio_put(PIN_LED, on);

    static bool faulted = false;
    bool fault = motor.state == MOTOR_FAULT;
    if (fault && !faulted) beep(400);
    faulted = fault;

    if (beep_ticks > 0 && --beep_ticks == 0) gpio_put(PIN_BUZZER, !BUZZER_ON);
}

static float battery_volts(void) {
    return sensors.battery_ok ? sensors.vbat : 0.0f;
}

// Motor needs the battery: USB alone powers the Pico but not the driver.
static bool battery_ready(void) {
#if !VBAT_SENSE
    return true; // [combined] no divider fitted: the battery cannot be read, so don't gate on it
#endif
    if (battery_volts() >= VBAT_PRESENT && !low_battery) return true;
    printf("refused: no battery reading above %.1f V (now %.2f V)\n", VBAT_PRESENT, battery_volts());
    return false;
}

// v2: pointing works with whatever wing sensors remain, down to three (any three from different corners give the yaw)
static bool point_ready(void) {
    int n = winglight_count_ok(WL_RIGHT) + winglight_count_ok(WL_LEFT);
    if (!sensors.gyro_ok) printf("refused: gyro not answering\n");
    else if (n < 3) printf("refused: only %d of the 8 wing light sensors answer (`status`, `test light`)\n", n);
    else {
        if (n < 8) printf("pointing on %d of the 8 wing light sensors\n", n);
        return battery_ready();
    }
    return false;
}

// One wing's strip as pointing.h wants it, from the sensors on the buses of wing `bus_wing`, on the servo of wing
// `servo_wing`. WING_TILT_SIGN_* < 0: that strip's upper and lower sensors are the other way up; WING_INNER_SIGN < 0:
// the inner and outer plugs are swapped. A saturated sensor (65535) counts as not reading.
static wing_light_t wing_reading(int bus_wing, int servo_wing, float tilt_sign) {
    wing_light_t r;
    for (int i = 0; i < WL_N; i++) {
        int s = i ^ (tilt_sign < 0.0f ? 1 : 0) ^ (WING_INNER_SIGN < 0.0f ? 2 : 0);
        r.lux[i] = winglight.lux[bus_wing][s] * winglight.gain[bus_wing][s];
        r.ok[i] = winglight.ok[bus_wing][s] && winglight.raw[bus_wing][s] < 65535;
    }
    r.angle = (servo_wing == WL_RIGHT ? wing_right.angle_deg : wing_left.angle_deg) / RAD_TO_DEG;
    return r;
}

// SUN_SIGN < 0 means the strips are on the other wings' buses (the left wing's strip on the "right" buses): each wing's
// readings then come from the other buses, with its own servo angle. sun_now.tilt[k] always belongs to servo k.
static void read_sun(void) {
    bool swap = SUN_SIGN < 0.0f;
    wing_light_t r = wing_reading(swap ? WL_LEFT : WL_RIGHT, WL_RIGHT, WING_TILT_SIGN_RIGHT);
    wing_light_t l = wing_reading(swap ? WL_RIGHT : WL_LEFT, WL_LEFT, WING_TILT_SIGN_LEFT);
    sun_now = sun_estimate(&r, &l, sensors.lux_rear, &sun_geom);
}

static void stop(void) {
    mode = MODE_IDLE;
    manual_target = 0.0f;
    motor.target = 0.0f;
    motor.want_run = false;
    wing_stop(&wing_right); // the wings hold where they are
    wing_stop(&wing_left);
}

// v2: each wing aims on its own two light sensors (falling back to its power when they fail). A wing whose sensors
// never answered tracks on power alone, which needs the wing voltages: with the solar reading off (SOLAR_SENSE 0)
// that would sweep it to one end and stay there, so such a wing is left where it is.
static bool start_wings(void) {
    wing_t *w[2] = {&wing_right, &wing_left};
    bool any = false;
    for (int k = 0; k < 2; k++) {
        bool sensed = (winglight.seen[k][WL_UI] && winglight.seen[k][WL_DI]) ||
                      (winglight.seen[k][WL_UO] && winglight.seen[k][WL_DO]); // a whole pair has answered
        if (sensed) wing_start_sensed(w[k]);
        else if (sensors.solar_on) wing_start(w[k]);
        else continue;
        servos_live[k] = true;
        any = true;
    }
    return any;
}

static void start_pointing(void) {
    if (!point_ready()) return;
    pointing_reset(&point, motor.state == MOTOR_RUN ? motor.speed * WHEEL_SIGN : 0.0f);
    motor.want_run = true;
    mode = MODE_POINT;
    start_wings();
}

static const char *state_names[] = {"off", "aligning", "running", "fault"};
static const char *mode_names[] = {"idle", "wheel", "point", "turn"};
static const char *point_names[] = {"search", "turn", "locked", "unloading"};
static const char *wing_names[] = {"holding", "tracking", "dark", "sweeping", "aiming"};

static void print_status(void) {
    printf("mode %s, pointing %s, motor %s, fault: %s\n", mode_names[mode], point_names[point.state],
           state_names[motor.state], motor_fault_name(motor.fault));
    printf("sun error %.1f deg, gyro %.3f rad/s, wheel %.0f rpm (asked %.0f)\n", point.sun.error * RAD_TO_DEG,
           sensors.gyro * GYRO_SIGN, motor.speed * WHEEL_SIGN * RAD_TO_RPM, motor.target * WHEEL_SIGN * RAD_TO_RPM);
    for (int w = 0; w < 2; w++) {
        printf("wing light %s (lux, -- = not reading):", w ? "left " : "right");
        static const char *names[WL_N] = {"UI", "DI", "UO", "DO"};
        for (int i = 0; i < WL_N; i++) {
            if (winglight.ok[w][i]) printf(" %s %.0f", names[i], winglight.lux[w][i]);
            else printf(" %s --", names[i]);
        }
        printf("%s\n", winglight_wing_ok(w) ? "" : "  (NO WHOLE PAIR: this wing tracks on power)");
    }
    printf("rear light %.0f lux%s\n", sensors.lux_rear, sensors.rear_ok ? "" : " (NOT READING)");
    static const char *views[] = {"none (dark)", "behind", "ahead"};
    printf("sun %s: yaw error %.1f deg (+ = turn anticlockwise; from the %s); wing tilt error right %.1f%s, left %.1f%s deg "
           "(+ = cells up)\n", views[sun_now.view], sun_now.error * RAD_TO_DEG,
           sun_now.yaw_ok[0] && sun_now.yaw_ok[1] ? "both wings" : sun_now.yaw_ok[0] ? "right wing"
           : sun_now.yaw_ok[1] ? "left wing" : "wings' pairs together", sun_now.tilt[0] * RAD_TO_DEG, sun_now.tilt_ok[0] ? "" : " (not used)",
           sun_now.tilt[1] * RAD_TO_DEG, sun_now.tilt_ok[1] ? "" : " (not used)");
    printf("eye screens: left (0x%02X) %s, right (0x%02X) %s; %lu writes failed\n", ADDR_OLED_LEFT,
           sensors.oled_each[0] ? "answered" : "NOT ANSWERING", ADDR_OLED_RIGHT,
           sensors.oled_each[1] ? "answered" : "NOT ANSWERING", (unsigned long)sensors.oled_errors);
    printf("i2c0 %lu Hz%s, i2c1 %lu Hz%s, last reset: %s\n", (unsigned long)i2c0_baud,
           sensors.i2c0_clear ? "" : " (was stuck low at start)", (unsigned long)motor.i2c1_baud,
           motor.i2c1_clear ? "" : " (was stuck low at start)", reset_reason);
#if VBAT_SENSE
    printf("battery %.2f V\n", battery_volts());
#else
    printf("battery not read (no divider, VBAT_SENSE 0), tiredness %.0f%%%s\n", tiredness, tired ? ", tired" : ""); // [combined]
#endif
    char body[32] = "not calibrated (calbody)"; // 24 characters: [24] left no room for the end
    if (sensors.body_cal) snprintf(body, sizeof body, "%.1f deg", sensors.body_angle * RAD_TO_DEG);
    if (!BODY_COMPASS)
        printf("body angle: bottom compass off (BODY_COMPASS 0 in config.h)\n");
    else if (!sensors.body_ok)
        printf("body angle: bottom compass (GY-271, J18/J19) not answering\n");
    else
        printf("body angle %s on the stand; bottom compass %s at 0x%02X sees %.2f gauss%s%s\n", body,
               sensors.body_chip, sensors.body_addr, sensors.body_gauss,
               sensors.body_saturated ? ", MAXED OUT (magnet too close)" : "",
               sensors_body_cal_running() ? ", calibrating: keep turning" : "");
    if (!sensors.solar_on) printf("solar reading off (SOLAR_SENSE 0): `solar on` to read GP27/GP28\n");
    printf("wing right %.2f mV (%.0f uW) at %.0f deg, %s, range %.3f V%s\n", sensors.wing_right_mv,
           sensors.wing_right_uw, wing_right.angle_deg, servos_live[0] ? wing_names[wing_right.state] : "limp",
           sensors.wing_right_range, sensors.wing_right_clipped ? ", CLIPPED" : "");
    printf("wing left  %.2f mV (%.0f uW) at %.0f deg, %s, range %.3f V%s\n", sensors.wing_left_mv,
           sensors.wing_left_uw, wing_left.angle_deg, servos_live[1] ? wing_names[wing_left.state] : "limp",
           sensors.wing_left_range, sensors.wing_left_clipped ? ", CLIPPED" : "");
    printf("virtual battery %.0f%% (%.2f of %.2f J), wings %.1f mW in, %.1f mW load%s%s\n", vbatt_pct(&vbatt),
           vbatt.energy_j, vbatt.capacity_j, vbatt.in_w * 1e3f, vbatt.load_w * 1e3f,
           vbatt_charging(&vbatt) ? ", charging" : "", vbatt_low ? ", low: tired face" : "");
    printf("calibration: %s%s; GYRO_SIGN %+.0f, GYRO_SCALE %.4f, WHEEL_SIGN %+.0f (`cal show`)\n",
           cal_state.saved ? "saved in flash" : "nothing saved, config.h values", cal_state.needed ? ", CAL NEEDED" : "",
           GYRO_SIGN, GYRO_SCALE, WHEEL_SIGN);
    printf("alignment: %d pole pairs, direction %d\n", motor.pole_pairs_seen, motor.direction);
    printf("encoder: magnet %s%s%s, agc %u of 128 (best near 64), magnitude %u\n", (motor.enc_status & 0x20) ? "found" : "not found",
           (motor.enc_status & 0x10) ? ", too weak (move closer)" : "", (motor.enc_status & 0x08) ? ", too strong (move away)" : "",
           motor.enc_agc, motor.enc_magnitude);
    if (motor.fault != FAULT_NONE)
        printf("fault tripped at tick %lu (%.2f s), speed %.0f rpm\n", (unsigned long)motor.fault_tick,
               (float)motor.fault_tick * FOC_PERIOD_US * 1e-6f, motor.fault_speed / RPM_TO_RAD);
    printf("motor loop: worst %lu us of %d, %lu late\n", (unsigned long)motor.worst_tick_us, FOC_PERIOD_US,
           (unsigned long)motor.overruns);
    link_print_status();
    ota_print_status();
    remote_link_print_status(); // [combined]
    printf("seen: gyro %d rear %d wing sensors right %d/4 left %d/4 adc %d oled %d body %d\n", sensors.gyro_ok,
           sensors.rear_ok, winglight_count_ok(WL_RIGHT), winglight_count_ok(WL_LEFT), sensors.adc_ok, sensors.oled_ok,
           sensors.body_ok);
}

// Named numbers the `set` command can change without a rebuild. Lost at power-off.
static struct {
    const char *name;
    float *value;
} settings[] = {
    {"kp_angle", &point.cfg.kp_angle}, {"kp_rate", &point.cfg.kp_rate},     {"ki_rate", &point.cfg.ki_rate},
    {"max_rate", &point.cfg.max_rate}, {"search", &point.cfg.search_rate},  {"bleed", &point.cfg.bleed_rate},
    {"dark", &sun_geom.dark_lux},      {"wing_dark", &wing_right.cfg.dark_uw},
    {"wing_sensor_dark", &sun_geom.wing_dark_lux}, {"wing_aim_gain", &wing_right.cfg.aim_gain},
    {"wing_aim_deadband", &wing_right.cfg.aim_deadband_deg},
    {"wing_noise", &wing_right.cfg.noise}, {"wing_period", &wing_right.cfg.period_s},
    {"wing_settle", &wing_right.cfg.settle_s}, {"vbatt_cap_j", &vbatt.capacity_j}, {"vbatt_load_w", &vbatt.load_w},
};

static void set_value(const char *name, const char *text) {
    for (size_t i = 0; i < sizeof settings / sizeof settings[0]; i++) {
        if (name && strcmp(name, settings[i].name) == 0) {
            if (text) {
                float v = strtof(text, NULL);
                if (isfinite(v)) *settings[i].value = v;
                else printf("refused: not a number\n");
            }
            printf("%s = %g\n", settings[i].name, (double)*settings[i].value);
            return;
        }
    }
    printf("known:");
    for (size_t i = 0; i < sizeof settings / sizeof settings[0]; i++) printf(" %s", settings[i].name);
    printf("\n");
}

// A Wi-Fi firmware update may start only with the wheel stopped: writing flash parks core 1 (the motor loop)
static bool ota_allowed(void) {
    return mode == MODE_IDLE && motor.state != MOTOR_RUN && motor.state != MOTOR_ALIGN;
}

static void ota_stop(void) {
    stop();
    servos_live[0] = servos_live[1] = false; // the servos go limp: their pulses stop while flash is written anyway
    servo_off(SERVO_RIGHT);
    servo_off(SERVO_LEFT);
}

static void run_command(char *line) {
    char *word = strtok(line, " ");
    char *arg = strtok(NULL, " ");
    char *arg2 = strtok(NULL, " ");
    if (!word) return;
    if (ota_busy() && strcmp(word, "status") && strcmp(word, "ota") && strcmp(word, "ping")) {
        printf("refused: a firmware update is coming in over Wi-Fi\n");
        return;
    }

    if (!strcmp(word, "stop")) {
        stop();
        printf("motor off, wheel coasting\n");
    } else if (!strcmp(word, "status")) {
        print_status();
    } else if (!strcmp(word, "point")) {
        start_pointing();
    } else if (!strcmp(word, "wheel") && arg) {
        float rpm = strtof(arg, NULL);
        if (!isfinite(rpm)) rpm = 0.0f; // `wheel nan` would get through the clamp
        rpm = clampf(rpm, -WHEEL_LIMIT_RPM, WHEEL_LIMIT_RPM);
        if (battery_ready()) {
            mode = MODE_WHEEL;
            manual_target = rpm * RPM_TO_RAD * WHEEL_SIGN; // + = anticlockwise from above, like everything else
            motor.want_run = true;
        }
    } else if (!strcmp(word, "wings") && arg && !strcmp(arg, "on")) {
        printf(start_wings() ? "wings tracking\n" : "refused: solar reading is off (`solar on` first), `wing r|l <deg>` still works\n");
    } else if (!strcmp(word, "solar") && arg && (!strcmp(arg, "on") || !strcmp(arg, "off"))) {
        bool on = !strcmp(arg, "on");
        if (!on) { // tracking on no readings would sweep the wings to one end: hold them where they are
            wing_stop(&wing_right);
            wing_stop(&wing_left);
        }
        sensors_solar(on);
        printf("solar reading %s (GP27 right, GP28 left)%s\n", on ? "on" : "off", on ? ": `wings on` to track" : "");
    } else if (!strcmp(word, "wings") && arg && !strcmp(arg, "off")) {
        wing_stop(&wing_right);
        wing_stop(&wing_left);
        servos_live[0] = servos_live[1] = false;
        servo_off(SERVO_RIGHT);
        servo_off(SERVO_LEFT);
        printf("wing servos limp\n");
    } else if (!strcmp(word, "wing") && arg && arg2 && (arg[0] == 'r' || arg[0] == 'l')) {
        int side = arg[0] == 'l';
        float deg = strtof(arg2, NULL);
        wing_hold(side ? &wing_left : &wing_right, isfinite(deg) ? deg : 0.0f);
        servos_live[side] = true;
        printf("%s wing held at %.0f deg\n", side ? "left" : "right",
               side ? wing_left.angle_deg : wing_right.angle_deg);
    } else if (!strcmp(word, "clear")) {
        stop();
        motor.clear_fault = true;
    } else if (!strcmp(word, "log")) {
        logging = arg && !strcmp(arg, "on");
        if (logging) printf("ms,mode,sun_deg,gyro,wheel_rpm,cmd_rpm,rui,rdi,ruo,rdo,lui,ldi,luo,ldo,rear,tilt_r,tilt_l,wr_uw,wl_uw,wr_deg,wl_deg,vbat,body_deg\n");
    } else if (!strcmp(word, "calgyro")) {
        if (mode != MODE_IDLE) {
            printf("refused: stop first, this takes a second and keep it still\n"); // the motor would trip
        } else {
            sensors_calibrate_gyro();
            printf("gyro bias %.4f rad/s\n", sensors.gyro_bias);
        }
    } else if (!BODY_COMPASS && (!strcmp(word, "calbody") || !strcmp(word, "bodycal"))) {
        printf("%s: bottom compass is off (BODY_COMPASS 0 in config.h)\n", word);
    } else if (!strcmp(word, "calbody")) {
        if (arg && !strcmp(arg, "zero")) {
            sensors_body_zero();
            printf(sensors.body_cal ? "body angle is 0 here now\n" : "refused: calibrate first (calbody)\n");
            if (sensors.body_cal) sensors_body_cal_print();
        } else if (arg && !strcmp(arg, "stop")) {
            sensors_body_cal_end(false);
            printf("calbody: stopped, old calibration kept\n");
        } else if (arg && !strcmp(arg, "done")) {
            sensors_body_cal_end(true);
        } else if (mode != MODE_IDLE) {
            printf("refused: stop first, then turn the body by hand\n"); // the wheel would fight the hand
        } else if (!sensors_body_cal_start()) {
            printf("calbody: the bottom compass (GY-271, J18/J19) is not answering\n");
        } else {
            printf("calbody: turn the body slowly by hand, one full turn and a bit, on the stand. It stops by itself "
                   "(or `calbody done`, `calbody stop`)\n");
        }
    } else if (!strcmp(word, "bodycal")) {
        // bodycal <ax> <ay> <cx> <cy> <w00> <w01> <w11> <sign> <zero>: the numbers of a BODYCAL line, from the station
        if (!arg) {
            sensors_body_cal_print();
        } else {
            float v[9];
            int n = 0;
            v[n++] = strtof(arg, NULL);
            if (arg2) v[n++] = strtof(arg2, NULL);
            if (n == 2)
                for (char *tok; n < 9 && (tok = strtok(NULL, " "));) v[n++] = strtof(tok, NULL);
            if (n == 9 && sensors_body_cal_load(v)) {
                printf("bodycal: loaded\n");
            } else {
                printf("bodycal: needs the nine numbers of a BODYCAL line\n");
            }
        }
    } else if (!strcmp(word, "tele")) {
        int hz = arg2 ? atoi(arg2) : TELEMETRY_HZ;
        if (hz < 1) hz = 1;
        if (hz > 50) hz = 50;
        tele_period_ms = arg && !strcmp(arg, "on") ? 1000 / hz : 0;
    } else if (!strcmp(word, "test")) {
        if (!arg) {
            selftest_list();
        } else if (mode != MODE_IDLE) {
            // the tests hold core 0 for seconds: pointing would freeze with the wheel still asked to spin
            printf("refused: `stop` first, the self-tests pause the pointing\n");
        } else {
            selftest_ctx_t ctx = {.idle = mode == MODE_IDLE, .wings_limp = !servos_live[0] && !servos_live[1],
                                  .vbat = VBAT_SENSE ? battery_volts() : VBAT_NOMINAL}; // [combined] no divider: assume the pack is on
            selftest_run(arg, &ctx);
        }
    } else if (!strcmp(word, "cal") || !strcmp(word, "id")) { // calibration and system ID (calib.c): the wheel moves
        if (mode != MODE_IDLE) {
            printf("refused: `stop` first\n");
        } else {
            selftest_ctx_t ctx = {.idle = true, .wings_limp = !servos_live[0] && !servos_live[1],
                                  .vbat = VBAT_SENSE ? battery_volts() : VBAT_NOMINAL};
            if (word[0] == 'c') calib_command(arg, &ctx);
            else ident_command(arg, &ctx);
        }
    } else if (!strcmp(word, "wifi")) {
        link_print_status();
    } else if (!strcmp(word, "mood")) {
        mood_override = -1;
        for (int i = 0; arg && i < MOOD_COUNT; i++)
            if (!strcmp(arg, eyes_mood_names[i])) mood_override = i;
        printf("eyes: %s\n", mood_override < 0 ? "mood follows what the satellite does" : eyes_mood_names[mood_override]);
    } else if (!strcmp(word, "screen")) {
        int hz = arg2 ? atoi(arg2) : 4;
        if (hz < 1) hz = 1;
        if (hz > 12) hz = 12; // the OLED itself only gets 12 frames a second
        screen_period_ms = arg && !strcmp(arg, "on") ? 1000 / hz : 0;
    } else if (!strcmp(word, "ota")) {
        ota_print_status();
    } else if (!strcmp(word, "turn")) { // [combined] turn <deg/s> | turn off: the Controller page
        turn_command(arg);
    } else if (!strcmp(word, "vbatt")) { // vbatt [pct]: the virtual battery, or set its charge
        if (arg) {
            float pct = strtof(arg, NULL);
            if (isfinite(pct)) vbatt_set_pct(&vbatt, pct);
        }
        printf("virtual battery %.0f%%, wings %.1f mW in, %.1f mW load\n", vbatt_pct(&vbatt), vbatt.in_w * 1e3f,
               vbatt.load_w * 1e3f);
    } else if (!strcmp(word, "hud")) {
        hud_on = !(arg && !strcmp(arg, "off"));
        printf("battery gauge on the screen %s\n", hud_on ? "on" : "off");
    } else if (!strcmp(word, "face")) { // [combined] face xinrong | face nina
        nina_eyes = arg && !strcmp(arg, "nina");
        printf("face: %s\n", nina_eyes ? "Nina's eyes" : "Xinrong's face");
    } else if (!strcmp(word, "ping")) {
        printf("pong %lu\n", (unsigned long)to_ms_since_boot(get_absolute_time()));
    } else if (!strcmp(word, "beep")) {
        beep(arg ? atoi(arg) : 200);
    } else if (!strcmp(word, "set")) {
        set_value(arg, arg2);
    } else {
        printf("commands: status, point, wheel <rpm>, stop, wings on|off, solar on|off, wing r|l <deg>, clear, log on|off, "
               "calgyro, calbody [zero|done|stop], bodycal [numbers], beep [ms], set <name> <value>, test [name], tele on [hz]|off, wifi, ota, ping, "
               "mood <idle|search|turn|happy|worried|startled|tired|fault|auto>, screen on [hz]|off, face xinrong|nina, turn <deg/s>|off, "
               "vbatt [pct], hud on|off, cal [still|show|save|forget], id inertia|drag\n");
    }
}

static void read_serial(void) {
    static char line[128]; // a bodycal line is about 90 characters
    static size_t len = 0;
    int c;
    while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
        if (c == '\r' || c == '\n') {
            line[len] = 0;
            len = 0;
            run_command(line);
        } else if (len < sizeof line - 1) {
            line[len++] = (char)c;
        }
    }
}

// [combined] With no divider, tiredness stands in for the low battery: pats and the
// wheel running make the satellite tired, and resting brings it back.
#if !VBAT_SENSE
static void tiredness_step(void) {
    static uint32_t last_pats, last_busy;
    uint32_t ms = to_ms_since_boot(get_absolute_time());
    uint32_t pats = face_pat_count();
    bool busy = motor.state == MOTOR_RUN;
    if (pats != last_pats) {
        tiredness += TIRED_PER_PAT * (float)(pats - last_pats);
        last_pats = pats;
        last_busy = ms;
    }
    if (busy) {
        tiredness += TIRED_PER_RUN_S / POINT_HZ;
        last_busy = ms;
    } else if (ms - last_busy > REST_AFTER_MS) {
        tiredness -= REST_PER_S / POINT_HZ;
    }
    tiredness = clampf(tiredness, 0.0f, 100.0f);
    if (!tired && tiredness >= TIRED_ON) { tired = true; printf("tired (%.0f%%): needs a rest\n", tiredness); }
    if (tired && tiredness <= TIRED_OFF) { tired = false; printf("rested\n"); }
}
#endif

static void vbatt_tick(void) {
    vbatt_step(&vbatt, sensors.wing_right_mv * 1e-3f, sensors.wing_left_mv * 1e-3f, WING_LOAD_OHMS, 1.0f / POINT_HZ);
    float pct = vbatt_pct(&vbatt);
    if (!vbatt_low && pct < VBATT_TIRED_PCT) {
        vbatt_low = true;
        printf("virtual battery low (%.0f%%): needs light\n", pct);
    } else if (vbatt_low && pct >= VBATT_RESTED_PCT) {
        vbatt_low = false;
        printf("virtual battery charged back to %.0f%%\n", pct);
    }
}

static void check_battery(void) {
#if !VBAT_SENSE
    tiredness_step(); // [combined]
    // [combined] Unread pack: assume it is full (4.2 V a cell). The motor turns volts into current through vbus, so
    // assuming the nominal voltage on a full pack (11.1 V for 12.6 V on 3S) would push about 13 % past MOTOR_MAX_AMPS
    motor.vbus = 4.2f * BATTERY_CELLS;
    return;
#endif
    float v = battery_volts();
    // Below VBAT_PRESENT there is simply no pack connected, which is fine on the bench
    bool low = v >= VBAT_PRESENT && v < VBAT_CUTOFF;
    low_battery_ticks = low ? low_battery_ticks + 1 : 0;
    if (low_battery_ticks > LOW_BATTERY_TICKS && !low_battery) {
        low_battery = true;
        stop();
        beep(1000);
        printf("battery low, motor off\n");
    }
    if (v >= VBAT_PRESENT) motor.vbus = v;
    // The reading fell to nothing with the motor running: the divider wire or GP26 came off, and the cutoff above
    // can no longer see the pack. Stop rather than run the pack flat unseen.
    else if (mode != MODE_IDLE && motor.state == MOTOR_RUN) {
        stop();
        printf("battery reading lost while running (%.2f V), motor off\n", v);
    }
}

static void control_step(void) {
    float wheel = motor.speed * WHEEL_SIGN;
    if (mode == MODE_WHEEL) {
        motor.target = manual_target;
    } else if (mode == MODE_POINT) {
        float cmd = pointing_step(&point, &sun_now, sensors.gyro * GYRO_SIGN, 1.0f / POINT_HZ);
        // Hold still while the motor is still aligning
        if (motor.state == MOTOR_RUN) {
            motor.target = cmd * WHEEL_SIGN;
        } else {
            pointing_reset(&point, wheel);
            motor.target = 0.0f;
        }
    } else if (mode == MODE_TURN) { // [combined] X15 stick: body rate -> wheel speed
        float cmd = drive_step(&drive, &point.cfg, remote_rate, sensors.gyro * GYRO_SIGN, 1.0f / POINT_HZ);
        if (motor.state == MOTOR_RUN) {
            motor.target = cmd * WHEEL_SIGN;
        } else {
            drive_reset(&drive, wheel);
            motor.target = 0.0f;
        }
    }
    if (motor.state == MOTOR_FAULT && mode != MODE_IDLE) stop();

    // Sensors that stop answering mid-run keep their last value: a frozen gyro near 0 makes the stuck-bearing push
    // grow to the wheel's limit, and frozen light makes a constant error. Stop after 0.2 s of failed reads.
    // [combined] the remote's turns steer on the gyro too
    static int gyro_bad, light_bad;
    gyro_bad = sensors.gyro_ok ? 0 : gyro_bad + 1;
    // v2: dropped sensors just drop out of the estimate; stop only when fewer than three remain
    light_bad = winglight_count_ok(WL_RIGHT) + winglight_count_ok(WL_LEFT) >= 3 ? 0 : light_bad + 1;
    if (((mode == MODE_POINT || mode == MODE_TURN) && gyro_bad > POINT_HZ / 5) ||
        (mode == MODE_POINT && light_bad > POINT_HZ / 5)) {
        stop();
        printf("%s stopped answering, motor off\n", gyro_bad ? "gyro" : "the wing light sensors");
    }

    // Core 1 runs the motor; if it has died the PWM keeps its last duties with the driver on. Cut the driver
    // from here. (A Wi-Fi update parks core 1 on purpose, ~50 ms at a time.)
    static uint32_t last_motor_ticks;
    static int motor_quiet;
    motor_quiet = motor.ticks != last_motor_ticks || ota_busy() ? 0 : motor_quiet + 1;
    last_motor_ticks = motor.ticks;
    if (motor_quiet == POINT_HZ / 5) { // 0.2 s
        gpio_put(PIN_EN, false);
        stop();
        printf("motor loop (core 1) stopped: driver switched off. Reset the Pico\n");
    }
}

// [combined] Body turning, MODE_TURN: the body turns at a rate asked for, the gyro closing the loop (ours/drive.c).
// Two things can ask, chosen by REMOTE_ENABLE in config.h:
//   0 (now): the ground station's Controller page, with `turn <deg/s>` (+ = anticlockwise from above). The page
//     repeats it every 0.5 s; if it stops for TURN_HOLD_MS (page closed, laptop asleep, link lost) the rate
//     drops to 0 and the body holds still. `turn off` (or `stop`) turns the motor off.
//   1: Ashee's X15 remote. Stick -> MODE_TURN at the stick's rate; Y -> start_pointing(); B -> stop();
//     A -> rate follows the dance steps; stick released / link lost -> rate 0, holds still.
// Either way, once nothing asks for a turn the wheel unloads and then the motor turns off (REMOTE_IDLE_STOP_MS).
static float ground_rate;          // rad/s anticlockwise, from `turn`
static uint32_t ground_rate_ms;    // when `turn` last came

static bool start_turning(void) {
    if (mode == MODE_TURN) return true;
    // the gyro closes the loop: a dead gyro reads "stuck" and would ramp the wheel to its limit
    if (!sensors.gyro_ok) {
        printf("refused: the gyro is not answering\n");
        return false;
    }
    if (!battery_ready()) return false;
    drive_reset(&drive, motor.state == MOTOR_RUN ? motor.speed * WHEEL_SIGN : 0.0f);
    motor.want_run = true;
    mode = MODE_TURN;
    return true;
}

// `turn <deg/s>` | `turn off`. Has to be repeated within TURN_HOLD_MS (the Controller page sends it twice a
// second); when it stops coming the body holds still, the wheel unloads and the motor goes off.
static void turn_command(const char *arg) {
    if (REMOTE_ENABLE) {
        printf("refused: the X15 remote is in charge of turning (REMOTE_ENABLE 1)\n");
        return;
    }
    if (!arg) {
        printf("turn: %s, asked %.1f deg/s (+ anticlockwise), body %.1f deg/s\n", mode == MODE_TURN ? "on" : "off",
               remote_rate * RAD_TO_DEG, sensors.gyro * GYRO_SIGN * RAD_TO_DEG);
        return;
    }
    if (!strcmp(arg, "off")) {
        if (mode == MODE_TURN) {
            stop();
            printf("turn: off, motor off\n");
        }
        return;
    }
    float dps = strtof(arg, NULL);
    if (!isfinite(dps)) dps = 0.0f;
    float rate = clampf(dps / RAD_TO_DEG, -point.cfg.max_rate, point.cfg.max_rate);
    uint32_t ms = to_ms_since_boot(get_absolute_time());
    bool was = mode == MODE_TURN, changed = rate != ground_rate;
    if (!start_turning()) return; // `turn 0` too: the controller's "hold still" holds against bumps
    ground_rate = rate;
    ground_rate_ms = ms;
    if (mode == MODE_TURN && (!was || changed)) // the page repeats it twice a second: say so only when it changes
        printf("turn: %.1f deg/s %s\n", fabsf(rate) * RAD_TO_DEG,
               rate > 0.0f ? "anticlockwise" : rate < 0.0f ? "clockwise" : "(holding still)");
}

static rl_mode_t face_mode(void) { // what the face shows while the remote is off: Nina's own mode
    if (motor.state == MOTOR_FAULT) return RL_SAFE;
    if (mode == MODE_POINT) return RL_AUTO;
    if (mode == MODE_TURN || mode == MODE_WHEEL) return RL_TURN;
    return RL_IDLE;
}

static void remote_step(uint32_t ms) {
    float lux = sensors.lux_rear;
    for (int w = 0; w < 2; w++)
        for (int k = 0; k < WL_N; k++) lux = fmaxf(lux, winglight.lux[w][k]);
    uint8_t sun = 0;
    if (mode == MODE_POINT) {
        if (point.state == POINT_SEARCH) sun = point.sun.view == SUN_NONE ? 4 : 1;
        else sun = point.state == POINT_TURN ? 2 : 3;
    }
    float err = -point.sun.error / 0.8f * 100.0f; // ours: + = clockwise
    float v = battery_volts();
    rl_facts_t f = {
        .fault = motor.state == MOTOR_FAULT && (!VBAT_SENSE || v >= VBAT_PRESENT), // [combined]
        .patted = face_patted_recently(ms),
        .sun = sun,
        .sun_err_pct = (int8_t)clampf(err, -100.0f, 100.0f),
        .light_pct = (uint8_t)clampf(log10f(1.0f + lux) * 100.0f / 4.7f, 0.0f, 100.0f),
        // [combined] no divider: energy is the tiredness, so the face's tired eyes (energy < 20) follow it
        // v2: and the virtual battery, so the face's tired eyes (energy < 20) show when the wings have not charged it
        .energy = (uint8_t)fminf(vbatt_low ? 0.0f : vbatt_pct(&vbatt), !VBAT_SENSE ? (tired ? 0 : (uint8_t)clampf(100.0f - tiredness, 20.0f, 100.0f)) :
                  v < VBAT_PRESENT ? 100 : (uint8_t)clampf((v - VBAT_CUTOFF) / (VBAT_NOMINAL + 0.5f * BATTERY_CELLS - VBAT_CUTOFF) * 100.0f, 0.0f, 100.0f)),
        .measured_rate_cdps = (int16_t)clampf(-sensors.gyro * GYRO_SIGN * RAD_TO_DEG * 100.0f, -32000.0f, 32000.0f),
        // remote off: the face follows Nina's mode, and is awake while a ground station is connected
        .face_mode = face_mode(),
        .face_rate_cdps = (int16_t)clampf(-remote_rate * RAD_TO_DEG * 100.0f, -32000.0f, 32000.0f),
        .station = link_client() || ble_connected(),
    };
    remote_link_tick(&f);

    bool asking; // something wants the body turned right now
    if (!REMOTE_ENABLE) {
        bool fresh = ms - ground_rate_ms < TURN_HOLD_MS;
        remote_rate = mode == MODE_TURN && fresh ? ground_rate : 0.0f;
        asking = mode == MODE_TURN && fresh; // `turn 0` repeated: actively hold the body still, motor stays on
        if (ota_busy()) remote_rate = 0.0f;
    } else {
        if (remote_link_take_stop()) {
            stop();
            printf("remote: STOP, motor off\n");
        }
        static rl_mode_t last = RL_IDLE;
        rl_mode_t rm = remote_link_mode();
        if (ota_busy()) { // a firmware update is being written: the remote may not start the motor
            last = rm;
            remote_rate = 0.0f;
            return;
        }
        if (rm != last) {
            if (rm == RL_AUTO) start_pointing();
            else if (rm == RL_TURN || rm == RL_DANCE) start_turning();
            else if (rm == RL_SAFE) stop();
            last = rm;
        }
        remote_rate = (rm == RL_TURN || rm == RL_DANCE) ? remote_link_rate() : 0.0f;
        // a dance pause or a just-released stick still counts as busy: stopping then would leave the remote's mode
        // stuck where pressing again changes nothing
        asking = rm == RL_TURN || rm == RL_DANCE;
    }

    // Nothing asking: MODE_TURN holds still and unloads the wheel, but with no battery reading (VBAT_SENSE 0)
    // nothing else would ever turn the motor off. Once the wheel has bled down, or after REMOTE_IDLE_STOP_MS
    // whatever it is doing, stop: the driver goes off and the pack is not run flat.
    static uint32_t idle_since;
    if (mode == MODE_TURN && !asking) {
        if (!idle_since) idle_since = ms | 1u;
        bool bled = fabsf(motor.speed) * RAD_TO_RPM < REMOTE_STOP_RPM && fabsf(sensors.gyro) < 0.05f;
        if ((bled && ms - idle_since > REMOTE_SETTLE_MS) || ms - idle_since > REMOTE_IDLE_STOP_MS) {
            stop();
            printf("turn: nothing asked, wheel unloaded, motor off\n");
            idle_since = 0;
        }
    } else {
        idle_since = 0;
    }
}

static void wings_step(void) {
    // `set wing_*` changes the right wing's numbers; the left one follows
    wing_left.cfg = wing_right.cfg;

    // [combined] Xinrong's arm gestures, played on the wings on top of where they track. The tracking pauses
    // while one plays: power read with the wing mid-flap would be credited to the tracked angle and lead it astray
    float gr, gl;
    static bool gesturing = false;
    if (face_wing_offsets(&gr, &gl)) {
        servo_set(SERVO_RIGHT, wing_right.angle_deg + gr);
        servo_set(SERVO_LEFT, wing_left.angle_deg + gl);
        gesturing = true;
        return;
    }
    float r = wing_step_sensed(&wing_right, sun_now.tilt_ok[0], sun_now.tilt[0] * RAD_TO_DEG, sensors.wing_right_uw,
                               1.0f / POINT_HZ);
    float l = wing_step_sensed(&wing_left, sun_now.tilt_ok[1], sun_now.tilt[1] * RAD_TO_DEG, sensors.wing_left_uw,
                               1.0f / POINT_HZ);
    if (gesturing) { // gesture over: limp wings go limp again
        gesturing = false;
        if (!servos_live[0]) servo_off(SERVO_RIGHT);
        if (!servos_live[1]) servo_off(SERVO_LEFT);
    }
    if (servos_live[0]) servo_set(SERVO_RIGHT, r);
    if (servos_live[1]) servo_set(SERVO_LEFT, l);
}

static mood_t choose_mood(uint32_t ms) {
    static uint32_t search_since;
    bool searching = mode == MODE_POINT && point.state == POINT_SEARCH;
    if (!searching) search_since = 0;
    else if (!search_since) search_since = ms | 1u;

    if (mood_override >= 0) return (mood_t)mood_override;
    if (motor.state == MOTOR_FAULT) return MOOD_FAULT;
    if (low_battery || tired || vbatt_low) return MOOD_TIRED; // [combined] tired from use when there is no divider; v2: or
                                                              // the virtual battery ran down
    if (fabsf(motor.speed) * RAD_TO_RPM > STARTLED_RPM) return MOOD_STARTLED;
    if (mode == MODE_IDLE) return MOOD_IDLE;
    if (mode == MODE_WHEEL || mode == MODE_TURN) return MOOD_TURN;
    if (point.state == POINT_LOCKED) return MOOD_HAPPY;
    if (searching) return ms - search_since > WORRIED_AFTER_MS ? MOOD_WORRIED : MOOD_SEARCH;
    return MOOD_TURN;
}

// "EYES <base64 of 2048 bytes: the left screen's frame, then the right one's>": the ground station draws exactly what
// the two eye screens show
static void screen_line(void) {
    static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    static char out[(2 * SCREEN_BYTES + 2) / 3 * 4 + 1];
    const uint8_t *bytes = &screen[0][0]; // the two frames are one after the other
    const int total = 2 * SCREEN_BYTES;
    int n = 0;
    for (int i = 0; i < total; i += 3) {
        uint32_t v = (uint32_t)bytes[i] << 16;
        if (i + 1 < total) v |= (uint32_t)bytes[i + 1] << 8;
        if (i + 2 < total) v |= bytes[i + 2];
        out[n++] = digits[(v >> 18) & 63];
        out[n++] = digits[(v >> 12) & 63];
        out[n++] = i + 1 < total ? digits[(v >> 6) & 63] : '=';
        out[n++] = i + 2 < total ? digits[v & 63] : '=';
    }
    out[n] = 0;
    printf("EYES %s\n", out);
}

// The face split onto the two screens, the battery gauge in the right one's top corner, CAL NEEDED blinking at the
// top of the left one
static void compose_screens(uint32_t ms) {
    screens_split(frame, screen[SCREEN_LEFT], screen[SCREEN_RIGHT]);
    if (hud_on) hud_battery(screen[SCREEN_RIGHT], vbatt_pct(&vbatt), vbatt_charging(&vbatt), ms);
    if (cal_state.needed && (ms / 700) % 2) hud_text(screen[SCREEN_LEFT], 1, 1, "CAL NEEDED"); // blinks until `cal`
}

static void log_line(uint32_t ms) {
    printf("%lu,%d,%.2f,%.4f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f\n", (unsigned long)ms, mode,
           sun_now.error * RAD_TO_DEG, sensors.gyro * GYRO_SIGN, motor.speed * WHEEL_SIGN * RAD_TO_RPM,
           motor.target * WHEEL_SIGN * RAD_TO_RPM, W8(winglight.lux), sensors.lux_rear, sun_now.tilt[0] * RAD_TO_DEG, sun_now.tilt[1] * RAD_TO_DEG, sensors.wing_right_uw,
           sensors.wing_left_uw, wing_right.angle_deg, wing_left.angle_deg, battery_volts(),
           sensors.body_angle * RAD_TO_DEG);
}

// A wing's sensors that read, averaged (0 when none do)
static float wing_mean_lux(int w) {
    float sum = 0.0f;
    int n = 0;
    for (int i = 0; i < WL_N; i++)
        if (winglight.ok[w][i]) sum += winglight.lux[w][i], n++;
    return n ? sum / (float)n : 0.0f;
}

// One line of JSON for the ground station: "TEL {...}"
static void tele_line(uint32_t ms) {
    char vbat_json[12] = "null"; // no divider (VBAT_SENSE 0): not read, so not a number
    if (VBAT_SENSE) snprintf(vbat_json, sizeof vbat_json, "%.2f", battery_volts());
    printf("TEL {\"t\":%lu,\"mode\":\"%s\",\"point\":\"%s\",\"motor\":\"%s\",\"fault\":\"%s\","
           "\"sun\":%.2f,\"gyro\":%.4f,\"wheel\":%.0f,\"cmd\":%.0f,\"volts\":%.2f,"
           "\"lux\":[%.0f,%.0f,%.0f],\"wlux\":[%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f],\"tilt\":[%.1f,%.1f],\"tilt_ok\":[%d,%d],"
           "\"yaw_ok\":[%d,%d],\"view\":%d,\"wing_uw\":[%.1f,%.1f],\"wing_mv\":[%.2f,%.2f],\"wing_deg\":[%.1f,%.1f],"
           "\"wing_state\":[\"%s\",\"%s\"],\"vbat\":%s,\"body\":%.1f,\"body_cal\":%d,\"body_g\":%.2f,"
           "\"body_sat\":%d,\"calbody\":%d,\"low_battery\":%d,"
           "\"seen\":{\"gyro\":%d,\"rear\":%d,\"left\":%d,\"right\":%d,\"adc\":%d,\"oled\":%d,\"body\":%d},"
           "\"loop_us\":%lu,\"late\":%lu,\"mood\":\"%s\","
           "\"turn\":%.1f,\"solar\":%d,\"compass\":%d,\"vbat_sense\":%d,\"tired\":%.0f,\"is_tired\":%d,"
           "\"remote\":%d,\"face\":\"%s\",\"vbatt\":%.1f,\"vb_in_mw\":%.2f,\"vb_load_mw\":%.2f,\"vb_charging\":%d,"
           "\"vb_low\":%d,\"cal_needed\":%d}\n",
           (unsigned long)ms, mode_names[mode], point_names[point.state], state_names[motor.state],
           motor_fault_name(motor.fault), point.sun.error * RAD_TO_DEG, sensors.gyro * GYRO_SIGN,
           motor.speed * WHEEL_SIGN * RAD_TO_RPM, motor.target * WHEEL_SIGN * RAD_TO_RPM, motor.volts,
           wing_mean_lux(WL_LEFT), wing_mean_lux(WL_RIGHT), sensors.lux_rear, W8(winglight.lux), sun_now.tilt[0] * RAD_TO_DEG,
           sun_now.tilt[1] * RAD_TO_DEG, sun_now.tilt_ok[0], sun_now.tilt_ok[1], sun_now.yaw_ok[0], sun_now.yaw_ok[1],
           sun_now.view, sensors.wing_right_uw, sensors.wing_left_uw, sensors.wing_right_mv, sensors.wing_left_mv,
           wing_right.angle_deg, wing_left.angle_deg, servos_live[0] ? wing_names[wing_right.state] : "limp",
           servos_live[1] ? wing_names[wing_left.state] : "limp", vbat_json, sensors.body_angle * RAD_TO_DEG,
           sensors.body_cal, sensors.body_gauss, sensors.body_saturated, sensors_body_cal_running(), low_battery, sensors.gyro_ok, sensors.rear_ok, winglight_wing_ok(WL_LEFT), winglight_wing_ok(WL_RIGHT), sensors.adc_ok,
           sensors.oled_ok, sensors.body_ok, (unsigned long)motor.worst_tick_us, (unsigned long)motor.overruns,
           eyes_mood_names[current_mood], remote_rate * RAD_TO_DEG, sensors.solar_on, BODY_COMPASS, VBAT_SENSE,
           tiredness, tired, REMOTE_ENABLE, nina_eyes ? "nina" : "xinrong", vbatt_pct(&vbatt), vbatt.in_w * 1e3f,
           vbatt.load_w * 1e3f, vbatt_charging(&vbatt), vbatt_low, cal_state.needed);
}

static const char *read_reset_reason(void) {
    uint32_t r = powman_hw->chip_reset;
    if (r & POWMAN_CHIP_RESET_HAD_BOR_BITS) return "brown-out"; // supply dipped under ~2.6 V: servos or radio pulling it down?
    if (r & POWMAN_CHIP_RESET_HAD_RUN_LOW_BITS) return "run pin";
    if (r & POWMAN_CHIP_RESET_HAD_GLITCH_DETECT_BITS) return "glitch";
    if (r & POWMAN_CHIP_RESET_HAD_RESCUE_BITS) return "rescue";
    if (r & (POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_PSM_BITS | POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_SWCORE_BITS |
             POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN_BITS | POWMAN_CHIP_RESET_HAD_WATCHDOG_RESET_POWMAN_ASYNC_BITS))
        return "watchdog"; // also a Wi-Fi update or a reboot command
    if (r & (POWMAN_CHIP_RESET_HAD_DP_RESET_REQ_BITS | POWMAN_CHIP_RESET_HAD_HZD_SYS_RESET_REQ_BITS)) return "debugger";
    if (r & POWMAN_CHIP_RESET_HAD_POR_BITS) return "power-on";
    return "other";
}


// Once a second with telemetry on: "HEALTH {...}", everything the ground station's Health page judges each part by
static void health_line(uint32_t ms) {
    printf("HEALTH {\"up\":%lu,\"reset\":\"%s\",\"i2c_hz\":[%lu,%lu],\"i2c_clear\":[%d,%d],"
           "\"gyro\":{\"ok\":%d,\"raw\":%d,\"same\":%lu,\"err\":%lu,\"reinit\":%lu,\"bias\":%.3f},"
           "\"rear\":{\"ok\":%d,\"raw\":%u,\"err\":%lu},"
           "\"wing_light\":{\"ok\":[%d,%d,%d,%d,%d,%d,%d,%d],\"seen\":[%d,%d,%d,%d,%d,%d,%d,%d],"
           "\"raw\":[%u,%u,%u,%u,%u,%u,%u,%u],\"err\":[%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu],"
           "\"reinit\":[%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu],\"gain\":[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f],"
           "\"bus_clear\":[%d,%d,%d,%d]},"
           "\"enc\":{\"jit\":%d,\"raw\":%u,\"err\":%lu,\"status\":%u,\"agc\":%u,\"mag\":%u,\"pp\":%d,\"pp_want\":%d},"
           "\"drv\":{\"nft\":%d,\"en\":%d,\"fault_rpm\":%.0f},\"core1\":{\"ticks\":%lu,\"worst\":%lu,\"late\":%lu},"
           "\"servo\":[%d,%d],\"wing_clip\":[%d,%d],\"oled\":%d,\"oleds\":[%d,%d],\"oled_err\":%lu,\"touch\":%d,\"pats\":%lu,"
           "\"wifi\":{\"mode\":\"%s\",\"rssi\":%d,\"client\":%d,\"dropped\":%lu},\"ble\":%d,\"ota\":%d,"
           "\"cal\":{\"saved\":%d,\"needed\":%d,\"have\":%lu,\"last\":\"%s\",\"gyro_sign\":%.0f,\"gyro_scale\":%.4f,"
           "\"wheel_sign\":%.0f,\"defaults\":[%.0f,%.4f,%.0f],\"j_body\":%.3g,\"drag_mnm\":%.2f},"
           "\"compass\":{\"on\":%d,\"ok\":%d,\"chip\":\"%s\",\"cal\":%d,\"deg\":%.1f,\"gauss\":%.2f,\"sat\":%d}}\n",
           (unsigned long)(ms / 1000), reset_reason, (unsigned long)i2c0_baud, (unsigned long)motor.i2c1_baud,
           sensors.i2c0_clear, motor.i2c1_clear, sensors.gyro_ok, sensors.gyro_raw, (unsigned long)sensors.gyro_same,
           (unsigned long)sensors.gyro_errors, (unsigned long)sensors.gyro_reinits, sensors.gyro_bias * RAD_TO_DEG, sensors.rear_ok, sensors.rear_raw,
           (unsigned long)sensors.rear_errors,
           W8(winglight.ok), W8(winglight.seen), W8(winglight.raw), W8L(winglight.errors), W8L(winglight.reinits),
           W8(winglight.gain), winglight.bus_clear[0][0], winglight.bus_clear[0][1], winglight.bus_clear[1][0],
           winglight.bus_clear[1][1],
           motor.enc_jitter, motor.enc_raw, (unsigned long)motor.enc_errors, motor.enc_status, motor.enc_agc, motor.enc_magnitude,
           motor.pole_pairs_seen, POLE_PAIRS, gpio_get(PIN_NFT), gpio_get_out_level(PIN_EN),
           motor.fault_speed * WHEEL_SIGN * RAD_TO_RPM, (unsigned long)motor.ticks, (unsigned long)motor.worst_tick_us,
           (unsigned long)motor.overruns, servos_live[0], servos_live[1], sensors.wing_right_clipped,
           sensors.wing_left_clipped, sensors.oled_ok, sensors.oled_each[0], sensors.oled_each[1],
           (unsigned long)sensors.oled_errors, gpio_get(PIN_TOUCH), (unsigned long)face_pat_count(), link_mode(),
           link_rssi(), link_client(), link_dropped(), ble_connected(), ota_busy(), cal_state.saved, cal_state.needed,
           (unsigned long)cal_state.have, cal_state.last, GYRO_SIGN, GYRO_SCALE, WHEEL_SIGN, GYRO_SIGN_DEFAULT,
           GYRO_SCALE_DEFAULT, WHEEL_SIGN_DEFAULT, cal_state.j_body, cal_state.drag_nm * 1e3f, BODY_COMPASS,
           sensors.body_ok, sensors.body_chip ? sensors.body_chip : "none", sensors.body_cal,
           sensors.body_angle * RAD_TO_DEG, sensors.body_gauss, sensors.body_saturated);
}

int main(void) {
    stdio_init_all();
    reset_reason = read_reset_reason();
    gpio_init(PIN_LED);
    gpio_set_dir(PIN_LED, GPIO_OUT);
    gpio_init(PIN_BUZZER);
    gpio_set_dir(PIN_BUZZER, GPIO_OUT);
    gpio_put(PIN_BUZZER, !BUZZER_ON);
    sleep_ms(500); // let the sensors power up

    sensors_init();
    calib_boot();     // v2: the calibration saved in flash by `cal`, before anything reads the gyro
    winglight_init(); // v2: the eight wing light sensors, GP16-22 and GP7
    motor_start();
    servos_init(); // after the motor, so its own PWM slices are already set up
    link_init();   // Wi-Fi: joins or makes the network in the background
    ota_init(ota_allowed, ota_stop); // firmware updates over Wi-Fi, port OTA_TCP_PORT
    remote_link_init(REMOTE_ENABLE); // [combined] X15 remote on UDP 5000, only with REMOTE_ENABLE 1
    face_init();        // [combined] Xinrong's face, touch sensor on GP9

    wing_cfg_t wcfg = {
        .limit_deg = WING_LIMIT_DEG,
        .sweep_step_deg = WING_SWEEP_STEP_DEG,
        .start_step_deg = WING_START_STEP_DEG,
        .min_step_deg = WING_MIN_STEP_DEG,
        .max_step_deg = WING_MAX_STEP_DEG,
        .period_s = WING_PERIOD_S,
        .settle_s = WING_SETTLE_S,
        .dark_uw = WING_DARK_UW,
        .noise = WING_NOISE,
        .aim_gain = WING_AIM_GAIN,
        .aim_period_s = WING_AIM_PERIOD_S,
        .aim_deadband_deg = WING_AIM_DEADBAND_DEG,
        .fallback_s = WING_FALLBACK_S,
    };
    vbatt_init(&vbatt, VBATT_CAPACITY_J, VBATT_LOAD_W, VBATT_START_PCT);
    wing_init(&wing_right, &wcfg);
    wing_init(&wing_left, &wcfg);

    pointing_cfg_t cfg = {
        .kp_angle = KP_ANGLE,
        .kp_rate = KP_RATE,
        .ki_rate = KI_RATE,
        .max_rate = MAX_RATE,
        .search_rate = SEARCH_RATE,
        .lock_enter = LOCK_ENTER_DEG * DEG_TO_RAD,
        .lock_leave = LOCK_LEAVE_DEG * DEG_TO_RAD,
        .bleed_rate = BLEED_RATE,
        .body_inertia = BODY_INERTIA,
        .wheel_inertia = WHEEL_INERTIA,
        .wheel_limit = WHEEL_LIMIT_RPM * RPM_TO_RAD,
    };
    pointing_init(&point, &cfg);
    sun_geom = sun_geometry(HEAD_TILT_DEG, HEAD_CANT_DEG, DARK_LUX, WING_SENSOR_DARK_LUX);

    eyes_draw(frame, MOOD_IDLE, 0.0f, to_ms_since_boot(get_absolute_time()));
    compose_screens(0);
    screens_forget(&screens_tx, SCREEN_LEFT);
    screens_forget(&screens_tx, SCREEN_RIGHT);
    const uint8_t *const start_frames[2] = {screen[0], screen[1]};
    for (int i = 0; i < 4 && !screens_send(&screens_tx, start_frames, 2 * SCREEN_BYTES, oled_send); i++) {
    } // a screen failing its writes gets more tries from the main loop

    calib_boot_bias(sensors_calibrate_gyro());
    sensors_read_adc_all();
    print_status();
    if (!cal_state.saved) { // first power-on: the checks that move nothing, then wait for `cal` (CAL NEEDED on screen)
        selftest_ctx_t ctx = {.idle = true, .wings_limp = true, .vbat = VBAT_SENSE ? battery_volts() : VBAT_NOMINAL};
        calib_command("still", &ctx);
    }

#if AUTO_POINT
    sleep_ms(2000);
    sensors_read_gyro();
    sensors_read_adc_all();
    start_pointing();
#endif

    beep(150); // ready
    absolute_time_t next = get_absolute_time();
    uint32_t tick = 0;
    uint32_t last_frame_ms = 0;
    bool frame_out = true; // the last frame has reached both screens
    for (;;) {
        next = delayed_by_us(next, TICK_US);
        uint32_t ms = to_ms_since_boot(get_absolute_time());

        motor.core0_alive = tick;
        sensors_read_gyro();
        if (tick % 2 == 0) sensors_read_rear();
        else sensors_read_body();
        sensors_read_adc();
        winglight_poll();
        read_sun();
        check_battery();
        vbatt_tick();
        remote_step(ms); // [combined]
        control_step();
        wings_step();
        lights_and_sound(ms);

        // v2: a new frame every 80 ms (12 a second) once the last one is out; each tick sends at most one page's
        // worth of changed columns over both screens (screens.h), the same I2C0 time the one screen had
        if (tick % 3 == 0) face_step(ms); // [combined] Xinrong's face: touch + expression, ~33 Hz
        if (ms - last_frame_ms >= 80 && (frame_out || ms - last_frame_ms >= 250)) {
            last_frame_ms = ms;
            current_mood = choose_mood(ms);
            eyes_draw(frame, current_mood, point.sun.error / 0.8f, ms);
            if (!nina_eyes) face_copy_frame(frame); // [combined] show Xinrong's face
            compose_screens(ms);
            static uint32_t last_screen;
            if (screen_period_ms && ms - last_screen >= (uint32_t)screen_period_ms) {
                last_screen = ms;
                screen_line();
            }
        }
        if (sensors.oled_redraw) {
            sensors.oled_redraw = false;
            screens_forget(&screens_tx, SCREEN_LEFT);
            screens_forget(&screens_tx, SCREEN_RIGHT);
        }
        const uint8_t *const frames[2] = {screen[0], screen[1]};
        frame_out = screens_send(&screens_tx, frames, 128, oled_send);

        link_poll();
        ota_poll(link_up());
        read_serial();
        if (logging && tick % 10 == 0) log_line(ms);
        static uint32_t last_tele;
        if (tele_period_ms && ms - last_tele >= (uint32_t)tele_period_ms) {
            last_tele = ms;
            tele_line(ms);
            static uint32_t last_health;
            if (ms - last_health >= 1000) {
                last_health = ms;
                health_line(ms);
            }
        }

        tick++;
        // Late by more than a tick (a self-test, a flash write): start the clock again instead of running
        // the missed steps back to back, which would make dt-based loops run several times too fast
        if (absolute_time_diff_us(next, get_absolute_time()) > TICK_US) next = get_absolute_time();
        sleep_until(next);
    }
}
