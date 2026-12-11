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

#if WING_ADC_ADS1115
#define WING_INPUTS "ADS1115 A1 right, A3 left"
#else
#define WING_INPUTS "GP27 right, GP28 left"
#endif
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
#include "wings.h"
// [combined] Ashee's remote receiver and Xinrong's face (satellite_combined/ours/)
#include "drive.h"
#include "face.h"
#include "remote_link.h"

#define RPM_TO_RAD (TWO_PI_F / 60.0f)
#define RAD_TO_RPM (60.0f / TWO_PI_F)
#define RAD_TO_DEG (360.0f / TWO_PI_F)
#define DEG_TO_RAD (TWO_PI_F / 360.0f)
#define TICK_US (1000000 / POINT_HZ)
#define LOW_BATTERY_TICKS POINT_HZ // one second below the cutoff

typedef enum { MODE_IDLE, MODE_WHEEL, MODE_POINT, MODE_TURN, MODE_ANGLE } run_mode_t; // [combined] MODE_TURN: body turns at a set rate

static pointing_t point;
static wing_t wing_right, wing_left;
static const char *reset_reason = "?"; // why the chip last started, read once at power-on
static bool servos_live[2]; // pulses going out, so the servo holds its angle
static run_mode_t mode = MODE_IDLE;
static float manual_target = 0.0f; // rad/s
static bool logging = false;
static int tele_period_ms = 0; // 0: off. Otherwise a TEL line this often, for the ground station
static uint8_t frame[EYES_FRAME_BYTES];
static mood_t current_mood = MOOD_IDLE; // what the eyes show now, for the telemetry
static int mood_override = -1;  // `mood happy` holds one mood for a look; -1 picks it from what the satellite does
static int screen_period_ms = 0; // `screen on`: send each frame to the ground station this often (0: off)
static int low_battery_ticks = 0;
static bool low_battery = false;
static float tiredness = 0.0f; // [combined] 0..100, from pats and wheel running (VBAT_SENSE 0)
static bool tired = false;     // [combined] showing the tired face
static int beep_ticks = 0; // buzzer stays on while this counts down, one per control tick
// [combined]
static drive_t drive;            // stick -> wheel speed (Nina's rate loop, ours/drive.c)
static float remote_rate = 0.0f; // rad/s anticlockwise: the body rate asked for (Controller page or X15 stick)
static void turn_command(const char *arg); // [combined] below, with the rest of the turning
static bool nina_eyes = false;   // `face nina` shows Nina's eyes instead of Xinrong's face

static void beep(int ms) {
    if (!part_on[PART_BUZZER]) return;
    beep_ticks = ms * POINT_HZ / 1000;
    if (beep_ticks < 1) beep_ticks = 1;
    gpio_put(PIN_BUZZER, BUZZER_ON);
}

// Status LED: slow blink idle, fast blink on a fault or low battery, steady on while locked on the sun.
// Buzzer: a beep at start, on a motor fault and when the battery runs low.
static void lights_and_sound(uint32_t ms) {
    bool on;
    if (motor.state == MOTOR_FAULT || low_battery) on = (ms / 125) % 2;
    else if ((mode == MODE_POINT || mode == MODE_ANGLE) && point.state == POINT_LOCKED) on = true;
    else on = (ms / 500) % 2;
    gpio_put(PIN_LED, on && part_on[PART_LED]);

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
    if (!part_on[PART_WHEEL]) {
        printf("refused: the wheel is switched off (`part wheel on`)\n");
        return false;
    }
#if !VBAT_SENSE
    return true; // [combined] no divider fitted: the battery cannot be read, so don't gate on it
#endif
    if (!part_on[PART_BATTERY]) return true; // switched off on the Health page: not gated, like VBAT_SENSE 0
    if (battery_volts() >= VBAT_PRESENT && !low_battery) return true;
    printf("refused: no battery reading above %.1f V (now %.2f V)\n", VBAT_PRESENT, battery_volts());
    return false;
}

static bool point_ready(void) {
    if (!sensors.gyro_ok) printf("refused: gyro not answering\n");
    else if (!motor.left_ok || !motor.right_ok) printf("refused: front light sensor not answering\n");
    else return battery_ready();
    return false;
}

static void stop(void) {
    mode = MODE_IDLE;
    manual_target = 0.0f;
    motor.target = 0.0f;
    motor.want_run = false;
    wing_stop(&wing_right); // the wings hold where they are
    wing_stop(&wing_left);
}

// Wing tracking needs the wing voltages: with the solar reading off (SOLAR_SENSE 0) it would sweep to one end and
// stay there, so the wings are left where they are.
static bool start_wings(void) {
    if (!sensors.solar_on) return false;
    wing_start(&wing_right);
    wing_start(&wing_left);
    servos_live[0] = servos_live[1] = true;
    return true;
}

// AUTO_POINT: keep trying to start pointing until it starts (a sensor or the battery reading may not be ready at
// power-up), until someone types `stop`.
static bool auto_point_wanted = AUTO_POINT;

static void start_pointing(void) {
    if (!point_ready()) return;
    pointing_reset(&point, motor.state == MOTOR_RUN ? motor.speed * WHEEL_SIGN : 0.0f);
    motor.want_run = true;
    mode = MODE_POINT;
    start_wings();
}

static const char *state_names[] = {"off", "aligning", "running", "fault"};
static const char *mode_names[] = {"idle", "wheel", "point", "turn", "angle"};
static const char *point_names[] = {"search", "turn", "locked", "unloading"};
static const char *wing_names[] = {"holding", "tracking", "dark", "sweeping"};

static void print_status(void) {
    printf("mode %s, pointing %s, motor %s, fault: %s\n", mode_names[mode], point_names[point.state],
           state_names[motor.state], motor_fault_name(motor.fault));
    printf("sun error %.1f deg, gyro %.3f rad/s, wheel %.0f rpm (asked %.0f)\n", point.sun.error * RAD_TO_DEG,
           sensors.gyro * GYRO_SIGN, motor.speed * WHEEL_SIGN * RAD_TO_RPM, motor.target * WHEEL_SIGN * RAD_TO_RPM);
    printf("light left %.0f right %.0f rear %.0f lux\n", motor.lux_left, motor.lux_right, sensors.lux_rear);
    printf("oled: %s, %lu writes failed\n", sensors.oled_ok ? "answered" : "not answering", (unsigned long)sensors.oled_errors);
    printf("i2c0 %lu Hz%s, i2c1 %lu Hz%s, last reset: %s\n", (unsigned long)i2c0_baud,
           sensors.i2c0_clear ? "" : " (was stuck low at start)", (unsigned long)motor.i2c1_baud,
           motor.i2c1_clear ? "" : " (stuck low)", reset_reason);
    printf("i2c1 light sensor recoveries while running: %lu\n", (unsigned long)motor.i2c1_recoveries);
#if VBAT_SENSE
#if VBAT_INA219
    if (sensors.battery_ok)
        printf("battery %.2f V, %.2f A out (INA219 0x%02X, %lu reads failed)\n", battery_volts(), sensors.ibat, ADDR_INA219,
               (unsigned long)sensors.ina_errors);
    else
        printf("battery not read: INA219 (0x%02X) not answering, %lu reads failed\n", ADDR_INA219, (unsigned long)sensors.ina_errors);
#else
    printf("battery %.2f V\n", battery_volts());
#endif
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
#if WING_ADC_ADS1115
    printf("ADS1115 (0x%02X): %s, %lu reads failed\n", ADDR_ADS, sensors.adc_ok ? "answered" : "NOT ANSWERING",
           (unsigned long)sensors.adc_errors);
#endif
    if (!sensors.solar_on) printf("solar reading off: `solar on` to read the wings (" WING_INPUTS ")\n");
    printf("wing right %.2f mV (%.0f uW) at %.0f deg, %s, range %.3f V%s\n", sensors.wing_right_mv,
           sensors.wing_right_uw, wing_right.angle_deg, servos_live[0] ? wing_names[wing_right.state] : "limp",
           sensors.wing_right_range, sensors.wing_right_clipped ? ", CLIPPED" : "");
    printf("wing left  %.2f mV (%.0f uW) at %.0f deg, %s, range %.3f V%s\n", sensors.wing_left_mv,
           sensors.wing_left_uw, wing_left.angle_deg, servos_live[1] ? wing_names[wing_left.state] : "limp",
           sensors.wing_left_range, sensors.wing_left_clipped ? ", CLIPPED" : "");
#if WHEEL_N20
    printf("wheel: N20 gear motor on a DRV8833, open loop, no encoder (speed estimated from volts, %.0f rpm max)\n",
           WHEEL_LIMIT_RPM);
#else
    printf("alignment: %d pole pairs, direction %d\n", motor.pole_pairs_seen, motor.direction);
    printf("encoder: magnet %s%s%s, agc %u of 128 (best near 64), magnitude %u\n", (motor.enc_status & 0x20) ? "found" : "not found",
           (motor.enc_status & 0x10) ? ", too weak (move closer)" : "", (motor.enc_status & 0x08) ? ", too strong (move away)" : "",
           motor.enc_agc, motor.enc_magnitude);
#endif
    if (motor.fault != FAULT_NONE)
        printf("fault tripped at tick %lu (%.2f s), speed %.0f rpm\n", (unsigned long)motor.fault_tick,
               (float)motor.fault_tick * FOC_PERIOD_US * 1e-6f, motor.fault_speed / RPM_TO_RAD);
    printf("motor loop: worst %lu us of %d, %lu late\n", (unsigned long)motor.worst_tick_us, FOC_PERIOD_US,
           (unsigned long)motor.overruns);
    link_print_status();
    ota_print_status();
    remote_link_print_status(); // [combined]
    printf("seen: gyro %d rear %d left %d right %d adc %d oled %d body %d\n", sensors.gyro_ok, sensors.rear_ok,
           motor.left_ok, motor.right_ok, sensors.adc_ok, sensors.oled_ok, sensors.body_ok);
}

// Named numbers the `set` command can change without a rebuild. Lost at power-off.
static struct {
    const char *name;
    float *value;
} settings[] = {
    {"kp_angle", &point.cfg.kp_angle}, {"kp_rate", &point.cfg.kp_rate},     {"ki_rate", &point.cfg.ki_rate},
    {"max_rate", &point.cfg.max_rate}, {"search", &point.cfg.search_rate},  {"bleed", &point.cfg.bleed_rate},
    {"dark", &point.cfg.dark_lux},     {"track_w", &track_w}, {"kick", &kick_rpm}, {"unload_at", &unload_at}, {"light_sign", &light_sign}, {"lost_hold", &lost_hold},
    {"lock_enter", &point.cfg.lock_enter}, {"lock_leave", &point.cfg.lock_leave}, // rad
    {"wing_dark", &wing_right.cfg.dark_uw},
    {"wing_noise", &wing_right.cfg.noise}, {"wing_period", &wing_right.cfg.period_s},
    {"wing_settle", &wing_right.cfg.settle_s},
    // calibration (Calibration tab): checked against the limits in set_value
    {"gain_left", &light_gain[0]}, {"gain_right", &light_gain[1]}, {"gain_rear", &light_gain[2]},
    {"gyro_scale", &gyro_scale},
    {"servo_r_center", &servo_center_us[0]}, {"servo_l_center", &servo_center_us[1]},
    {"servo_r_scale", &servo_us_per_deg[0]}, {"servo_l_scale", &servo_us_per_deg[1]},
    {"servo_r_sign", &servo_sign[0]},     {"servo_l_sign", &servo_sign[1]},
};

// `turncal`: adds up the gyro at 100 Hz while the body is turned by hand a whole number of turns, so the station can
// work out gyro_scale (the turn it read against the turns really made)
static struct {
    bool on;
    float rad;
    uint32_t start_ms;
} turncal;
// The gyro added up at 100 Hz since boot, + anticlockwise from above: the station's spin calibration of the light
// sensors reads it from TEL ("yaw", degrees, never wrapped) instead of adding up 5 Hz samples itself.
static float yaw_rad;
// Angle mode (`angle <deg>`): the heading is yaw_rad from where `angle zero` was, and the body turns to angle_target
// and holds it there. The gyro alone: it drifts with the gyro's leftover bias (`calgyro` first), about 2 deg a minute.
static float yaw_zero, angle_target;
static float angle_worst; // rad: how far off it may get before angle mode gives up (turning the wrong way)
static float heading_rad(void) {
    float h = fmodf(yaw_rad - yaw_zero, TWO_PI_F);
    if (h > TWO_PI_F / 2) h -= TWO_PI_F;
    if (h < -TWO_PI_F / 2) h += TWO_PI_F;
    return h;
}

static void set_value(const char *name, const char *text) {
    for (size_t i = 0; i < sizeof settings / sizeof settings[0]; i++) {
        if (name && strcmp(name, settings[i].name) == 0) {
            if (text) {
                float v = strtof(text, NULL);
                bool gain = !strncmp(name, "gain_", 5), scale = !strcmp(name, "gyro_scale");
                if (!isfinite(v)) printf("refused: not a number\n");
                else if (gain && (v < 0.2f || v > 5.0f)) printf("refused: a light gain goes from 0.2 to 5\n");
                else if (scale && (v < 0.5f || v > 2.0f)) printf("refused: gyro_scale goes from 0.5 to 2\n");
                else if (strstr(name, "_center") && (v < 900.0f || v > 2100.0f)) printf("refused: a servo centre goes from 900 to 2100 us\n");
                else if (strstr(name, "servo_") && strstr(name, "_scale") && (v < 4.0f || v > 20.0f)) printf("refused: servo us per degree goes from 4 to 20\n");
                else if (strstr(name, "_sign") && v != 1.0f && v != -1.0f) printf("refused: a servo sign is 1 or -1\n");
                else {
                    *settings[i].value = v;
                    // a servo holding a wing moves to the new pulse at once, so the change can be seen
                    if (!strncmp(name, "servo_", 6)) {
                        int side = name[6] == 'l';
                        if (servos_live[side]) servo_set(side ? SERVO_LEFT : SERVO_RIGHT, side ? wing_left.angle_deg : wing_right.angle_deg);
                    }
                }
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

// `part <name> on|off`: switch a part on or off (Health page); `part` lists them. solar is `solar on|off` underneath.
static void wings_limp(void) {
    wing_stop(&wing_right);
    wing_stop(&wing_left);
    servos_live[0] = servos_live[1] = false;
    servo_off(SERVO_RIGHT);
    servo_off(SERVO_LEFT);
}
static void part_command(const char *name, const char *state) {
    bool want = state && !strcmp(state, "on");
    if (name && state && (want || !strcmp(state, "off"))) {
        if (!strcmp(name, "solar")) {
            if (!want) {
                wing_stop(&wing_right);
                wing_stop(&wing_left);
            }
            sensors_solar(want);
            printf("part solar %s\n", want ? "on" : "off");
            return;
        }
        for (int i = 0; i < PART_COUNT; i++) {
            if (strcmp(name, part_names[i])) continue;
            part_on[i] = want;
            if (!want && i == PART_WHEEL) stop();
            if (!want && i == PART_WINGS) wings_limp();
            if (!want && i == PART_BUZZER) {
                beep_ticks = 0;
                gpio_put(PIN_BUZZER, !BUZZER_ON);
            }
            if (!want && i == PART_LED) gpio_put(PIN_LED, false);
            if (!want && i == PART_BATTERY) sensors.battery_ok = false;
            printf("part %s %s\n", part_names[i], want ? "on" : "off");
            return;
        }
    }
    printf("parts:");
    for (int i = 0; i < PART_COUNT; i++) printf(" %s %s,", part_names[i], part_on[i] ? "on" : "off");
    printf(" solar %s\n", sensors.solar_on ? "on" : "off");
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
        auto_point_wanted = false;
        stop();
        printf("motor off, wheel coasting\n");
    } else if (!strcmp(word, "status")) {
        print_status();
    } else if (!strcmp(word, "point")) {
        start_pointing();
    } else if (!strcmp(word, "angle")) {
        // angle zero: where the body points now is 0. angle <deg>: turn to that heading (+ anticlockwise) and hold it
        if (arg && !strcmp(arg, "zero")) {
            yaw_zero = yaw_rad;
            angle_target = 0.0f;
            printf("angle: heading is 0 here\n");
        } else if (arg) {
            float d = strtof(arg, NULL);
            if (!isfinite(d) || d < -180.0f || d > 180.0f) printf("refused: angle goes from -180 to 180 deg\n");
            else if (!sensors.gyro_ok) printf("refused: gyro not answering\n");
            else if (battery_ready()) {
                angle_target = d * DEG_TO_RAD;
                float off = fabsf(remainderf(angle_target - heading_rad(), TWO_PI_F));
                angle_worst = off + 45.0f * DEG_TO_RAD;
                if (mode != MODE_ANGLE) pointing_reset(&point, motor.state == MOTOR_RUN ? motor.speed * WHEEL_SIGN : 0.0f);
                motor.want_run = true;
                mode = MODE_ANGLE;
                printf("angle: to %.1f deg (now %.1f)\n", d, heading_rad() * RAD_TO_DEG);
            }
        } else {
            printf("angle: heading %.1f deg, target %.1f, %s\n", heading_rad() * RAD_TO_DEG, angle_target * RAD_TO_DEG,
                   mode == MODE_ANGLE ? point_names[point.state] : "not holding");
        }
    } else if (!strcmp(word, "wheel") && arg) {
        float rpm = strtof(arg, NULL);
        if (!isfinite(rpm)) rpm = 0.0f; // `wheel nan` would get through the clamp
        rpm = clampf(rpm, -WHEEL_LIMIT_RPM, WHEEL_LIMIT_RPM);
        if (battery_ready()) {
            mode = MODE_WHEEL;
            manual_target = rpm * RPM_TO_RAD * WHEEL_SIGN; // + = anticlockwise from above, like everything else
            motor.want_run = true;
        }
    } else if (!strcmp(word, "part")) {
        part_command(arg, arg2);
    } else if (!part_on[PART_WINGS] && (!strcmp(word, "wing") || (!strcmp(word, "wings") && arg && !strcmp(arg, "on")))) {
        printf("refused: the wings are switched off (`part wings on`)\n");
    } else if (!strcmp(word, "wings") && arg && !strcmp(arg, "on")) {
        printf(start_wings() ? "wings tracking\n" : "refused: solar reading is off (`solar on` first), `wing r|l <deg>` still works\n");
    } else if (!strcmp(word, "solar") && arg && (!strcmp(arg, "on") || !strcmp(arg, "off"))) {
        bool on = !strcmp(arg, "on");
        if (!on) { // tracking on no readings would sweep the wings to one end: hold them where they are
            wing_stop(&wing_right);
            wing_stop(&wing_left);
        }
        sensors_solar(on);
        printf("solar reading %s (" WING_INPUTS ")%s\n", on ? "on" : "off", on ? ": `wings on` to track" : "");
    } else if (!strcmp(word, "wings") && arg && !strcmp(arg, "off")) {
        wings_limp();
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
        if (logging) printf("ms,mode,sun_deg,gyro,wheel_rpm,cmd_rpm,left,right,rear,wr_uw,wl_uw,wr_deg,wl_deg,vbat,body_deg\n");
    } else if (!strcmp(word, "turncal")) {
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (arg && !strcmp(arg, "start")) {
            if (mode != MODE_IDLE) {
                printf("refused: stop first, then turn the body by hand\n"); // the wheel would fight the hand
            } else {
                turncal.on = true;
                turncal.rad = 0.0f;
                turncal.start_ms = now;
                printf("turncal: turn the body by hand a whole number of turns, then `turncal done`\n");
            }
        } else if (arg && !strcmp(arg, "done") && turncal.on) {
            turncal.on = false;
            // TURNCAL <degrees read, + anticlockwise> <seconds> <gyro_scale it was read with>
            printf("TURNCAL %.2f %.1f %.5f\n", turncal.rad * RAD_TO_DEG, (now - turncal.start_ms) / 1000.0f,
                   gyro_scale);
        } else if (arg && !strcmp(arg, "stop")) {
            turncal.on = false;
            printf("turncal: stopped\n");
        } else {
            printf("turncal %s: %.1f deg so far\n", turncal.on ? "running" : "not running", turncal.rad * RAD_TO_DEG);
        }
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
    } else if (!strcmp(word, "suncal")) {
        // From the station's Calibration tab, sent on connect (see pointing.h):
        //   suncal room <left lux> <right lux> <min lux>
        //   suncal t <first index> <deg> <deg> ...   (the 41 angles, a few per line: the line is 128 characters)
        //   suncal on | off
        static uint64_t got; // which table entries have arrived
        if (arg && !strcmp(arg, "room")) {
            float v[3] = {-1, -1, -1};
            v[0] = arg2 ? strtof(arg2, NULL) : -1;
            for (int n = 1; n < 3; n++) {
                char *tok = strtok(NULL, " ");
                if (tok) v[n] = strtof(tok, NULL);
            }
            if (v[0] >= 0 && v[1] >= 0 && v[2] > 0) {
                suncal.room[0] = v[0], suncal.room[1] = v[1], suncal.min = v[2];
                printf("suncal: room %.0f / %.0f lux, light from %.0f lux\n", v[0], v[1], v[2]);
            } else printf("suncal: room <left> <right> <min>\n");
        } else if (arg && !strcmp(arg, "t") && arg2) {
            long i = strtol(arg2, NULL, 10);
            for (char *tok; i >= 0 && i < SUNCAL_N && (tok = strtok(NULL, " ")); i++) {
                suncal.ang[i] = strtof(tok, NULL) * DEG_TO_RAD;
                got |= 1ull << i;
            }
        } else if (arg && !strcmp(arg, "on")) {
            bool ok = got == (1ull << SUNCAL_N) - 1 && suncal.min > 0;
            for (int i = 1; ok && i < SUNCAL_N; i++) ok = suncal.ang[i] >= suncal.ang[i - 1];
            suncal.on = ok;
            printf(ok ? "suncal: on, %.0f to %.0f deg\n" : "suncal: not on, the table is incomplete or goes backwards\n",
                   suncal.ang[0] * RAD_TO_DEG, suncal.ang[SUNCAL_N - 1] * RAD_TO_DEG);
        } else if (arg && !strcmp(arg, "off")) {
            suncal.on = false;
            got = 0;
            printf("suncal: off, back to the uncalibrated angle\n");
        } else {
            printf("suncal %s: room %.0f / %.0f lux, min %.0f, %d of %d angles\n", suncal.on ? "on" : "off", suncal.room[0],
                   suncal.room[1], suncal.min, __builtin_popcountll(got), SUNCAL_N);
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
               "part [name on|off], calgyro, turncal start|done|stop, calbody [zero|done|stop], bodycal [numbers], suncal [room|t|on|off], angle zero|<deg>, beep [ms], set <name> <value>, test [name], tele on [hz]|off, wifi, ota, ping, "
               "mood <idle|search|turn|happy|worried|startled|tired|fault|auto>, screen on [hz]|off, face xinrong|nina, turn <deg/s>|off\n");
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

#if !VBAT_SENSE
// [combined] With no divider, tiredness stands in for the low battery: pats and the
// wheel running make the satellite tired, and resting brings it back.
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

static void check_battery(void) {
#if !VBAT_SENSE
    tiredness_step(); // [combined]
    // [combined] Unread pack: assume it is full (4.2 V a cell). The motor turns volts into current through vbus, so
    // assuming the nominal 7.4 V on a full 8.4 V pack would push about 13 % past MOTOR_MAX_AMPS
    motor.vbus = MOTOR_SUPPLY_V > 0.0f && !WHEEL_N20 ? MOTOR_SUPPLY_V : 4.2f * BATTERY_CELLS; // the step-up holds 12 V whatever the pack; the N20's DRV8833 runs off the pack
    if (WHEEL_N20 && N20_SUPPLY_V > 0.0f) motor.vbus = N20_SUPPLY_V; // bench supply on the DRV8833
    return;
#endif
    if (!part_on[PART_BATTERY]) { // switched off: unread, assume a full pack as VBAT_SENSE 0 does
        low_battery = false;
        low_battery_ticks = 0;
        motor.vbus = MOTOR_SUPPLY_V > 0.0f && !WHEEL_N20 ? MOTOR_SUPPLY_V : 4.2f * BATTERY_CELLS;
        if (WHEEL_N20 && N20_SUPPLY_V > 0.0f) motor.vbus = N20_SUPPLY_V;
        return;
    }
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
    if (v >= VBAT_PRESENT) motor.vbus = MOTOR_SUPPLY_V > 0.0f && !WHEEL_N20 ? MOTOR_SUPPLY_V : v;
    if (WHEEL_N20 && N20_SUPPLY_V > 0.0f) motor.vbus = N20_SUPPLY_V; // bench supply on the DRV8833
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
        float left = SUN_SIGN > 0.0f ? motor.lux_left : motor.lux_right;
        float right = SUN_SIGN > 0.0f ? motor.lux_right : motor.lux_left;
        float cmd = pointing_step(&point, left, right, REAR_LIGHT ? sensors.lux_rear : 0.0f, sensors.gyro * GYRO_SIGN, 1.0f / POINT_HZ);
        // Hold still while the motor is still aligning
        if (motor.state == MOTOR_RUN) {
            motor.target = cmd * WHEEL_SIGN;
        } else {
            pointing_reset(&point, wheel);
            motor.target = 0.0f;
        }
    } else if (mode == MODE_ANGLE) { // heading from the gyro -> the pointing controller
        float err = angle_target - heading_rad();
        if (err > TWO_PI_F / 2) err -= TWO_PI_F; // the short way round
        if (err < -TWO_PI_F / 2) err += TWO_PI_F;
        // Getting 45 deg further off than when it was asked: something turns it the wrong way (WHEEL_SIGN, GYRO_SIGN)
        if (fabsf(err) > angle_worst && fabsf(err) < TWO_PI_F / 2 - 0.1f) {
            stop();
            printf("angle: %.0f deg off, 45 more than at the start (overshot, or turning the wrong way): motor off\n",
                   err * RAD_TO_DEG);
            return;
        }
        float cmd = pointing_step_angle(&point, err, sensors.gyro * GYRO_SIGN, 1.0f / POINT_HZ);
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
    light_bad = motor.left_ok && motor.right_ok ? 0 : light_bad + 1;
    if (((mode == MODE_POINT || mode == MODE_TURN || mode == MODE_ANGLE) && gyro_bad > POINT_HZ / 5) ||
        (mode == MODE_POINT && light_bad > POINT_HZ / 5)) {
        stop();
        printf("%s stopped answering, motor off\n", gyro_bad ? "gyro" : "front light sensor");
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
    float lux = motor.lux_left > motor.lux_right ? motor.lux_left : motor.lux_right;
    if (sensors.lux_rear > lux) lux = sensors.lux_rear;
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
        .energy = !VBAT_SENSE ? (tired ? 0 : (uint8_t)clampf(100.0f - tiredness, 20.0f, 100.0f)) :
                  v < VBAT_PRESENT ? 100 : (uint8_t)clampf((v - VBAT_CUTOFF) / (VBAT_NOMINAL + 0.5f * BATTERY_CELLS - VBAT_CUTOFF) * 100.0f, 0.0f, 100.0f),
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
    float r = wing_step(&wing_right, sensors.wing_right_uw, 1.0f / POINT_HZ);
    float l = wing_step(&wing_left, sensors.wing_left_uw, 1.0f / POINT_HZ);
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
    if (low_battery || tired) return MOOD_TIRED; // [combined] tired from use when there is no divider
    if (fabsf(motor.speed) * RAD_TO_RPM > STARTLED_RPM) return MOOD_STARTLED;
    if (mode == MODE_IDLE) return MOOD_IDLE;
    if (mode == MODE_WHEEL || mode == MODE_TURN || mode == MODE_ANGLE) return MOOD_TURN;
    if (point.state == POINT_LOCKED) return MOOD_HAPPY;
    if (searching) return ms - search_since > WORRIED_AFTER_MS ? MOOD_WORRIED : MOOD_SEARCH;
    return MOOD_TURN;
}

// "EYES <base64 of the 1024-byte frame>": the ground station draws exactly what the OLED shows
static void screen_line(void) {
    static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    static char out[(EYES_FRAME_BYTES + 2) / 3 * 4 + 1];
    int n = 0;
    for (int i = 0; i < EYES_FRAME_BYTES; i += 3) {
        uint32_t v = (uint32_t)frame[i] << 16;
        if (i + 1 < EYES_FRAME_BYTES) v |= (uint32_t)frame[i + 1] << 8;
        if (i + 2 < EYES_FRAME_BYTES) v |= frame[i + 2];
        out[n++] = digits[(v >> 18) & 63];
        out[n++] = digits[(v >> 12) & 63];
        out[n++] = i + 1 < EYES_FRAME_BYTES ? digits[(v >> 6) & 63] : '=';
        out[n++] = i + 2 < EYES_FRAME_BYTES ? digits[v & 63] : '=';
    }
    out[n] = 0;
    printf("EYES %s\n", out);
}

static void log_line(uint32_t ms) {
    printf("%lu,%d,%.2f,%.4f,%.0f,%.0f,%.0f,%.0f,%.0f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f\n", (unsigned long)ms, mode,
           point.sun.error * RAD_TO_DEG, sensors.gyro * GYRO_SIGN, motor.speed * WHEEL_SIGN * RAD_TO_RPM,
           motor.target * WHEEL_SIGN * RAD_TO_RPM, motor.lux_left, motor.lux_right, sensors.lux_rear, sensors.wing_right_uw,
           sensors.wing_left_uw, wing_right.angle_deg, wing_left.angle_deg, battery_volts(),
           sensors.body_angle * RAD_TO_DEG);
}

// One line of JSON for the ground station: "TEL {...}"
static void tele_line(uint32_t ms) {
    char vbat_json[12] = "null"; // no divider (VBAT_SENSE 0): not read, so not a number
    if (VBAT_SENSE) snprintf(vbat_json, sizeof vbat_json, "%.2f", battery_volts());
    char ibat_json[12] = "null"; // only the INA219 measures current
    if (VBAT_SENSE && VBAT_INA219 && sensors.battery_ok) snprintf(ibat_json, sizeof ibat_json, "%.3f", sensors.ibat);
    printf("TEL {\"t\":%lu,\"mode\":\"%s\",\"point\":\"%s\",\"motor\":\"%s\",\"fault\":\"%s\","
           "\"sun\":%.2f,\"gyro\":%.4f,\"wheel\":%.0f,\"cmd\":%.0f,\"volts\":%.2f,"
           "\"lux\":[%.0f,%.0f,%.0f],\"wing_uw\":[%.1f,%.1f],\"wing_mv\":[%.2f,%.2f],\"wing_deg\":[%.1f,%.1f],"
           "\"wing_state\":[\"%s\",\"%s\"],\"vbat\":%s,\"ibat\":%s,\"body\":%.1f,\"body_cal\":%d,\"body_g\":%.2f,"
           "\"body_sat\":%d,\"calbody\":%d,\"low_battery\":%d,"
           "\"seen\":{\"gyro\":%d,\"rear\":%d,\"left\":%d,\"right\":%d,\"adc\":%d,\"oled\":%d,\"body\":%d},"
           "\"loop_us\":%lu,\"late\":%lu,\"mood\":\"%s\","
           "\"turn\":%.1f,\"solar\":%d,\"compass\":%d,\"vbat_sense\":%d,\"tired\":%.0f,\"is_tired\":%d,"
           "\"remote\":%d,\"face\":\"%s\",\"touch\":%d,\"servo_us\":[%.0f,%.0f],"
           "\"acc\":[%.3f,%.3f,%.3f],\"gxy\":[%.2f,%.2f],\"imu_c\":%.1f,\"yaw\":%.2f,\"suncal\":%d,\"aim\":%.2f,\"sun_rate\":%.2f,\"heading\":%.1f,\"target\":%.1f}\n",
           (unsigned long)ms, mode_names[mode], point_names[point.state], state_names[motor.state],
           motor_fault_name(motor.fault), point.sun.error * RAD_TO_DEG, sensors.gyro * GYRO_SIGN,
           motor.speed * WHEEL_SIGN * RAD_TO_RPM, motor.target * WHEEL_SIGN * RAD_TO_RPM, motor.volts, motor.lux_left, motor.lux_right,
           sensors.lux_rear, sensors.wing_right_uw, sensors.wing_left_uw, sensors.wing_right_mv, sensors.wing_left_mv,
           wing_right.angle_deg, wing_left.angle_deg, servos_live[0] ? wing_names[wing_right.state] : "limp",
           servos_live[1] ? wing_names[wing_left.state] : "limp", vbat_json, ibat_json, sensors.body_angle * RAD_TO_DEG,
           sensors.body_cal, sensors.body_gauss, sensors.body_saturated, sensors_body_cal_running(), low_battery, sensors.gyro_ok, sensors.rear_ok, motor.left_ok, motor.right_ok, sensors.adc_ok,
           sensors.oled_ok, sensors.body_ok, (unsigned long)motor.worst_tick_us, (unsigned long)motor.overruns,
           eyes_mood_names[current_mood], remote_rate * RAD_TO_DEG, sensors.solar_on, BODY_COMPASS, VBAT_SENSE,
           tiredness, tired, REMOTE_ENABLE, nina_eyes ? "nina" : "xinrong", gpio_get(PIN_TOUCH), servo_pulse_us[0],
           servo_pulse_us[1], sensors.accel[0], sensors.accel[1], sensors.accel[2], sensors.gyro_xy[0], sensors.gyro_xy[1],
           sensors.imu_temp, yaw_rad * RAD_TO_DEG, suncal.on, point.aim * RAD_TO_DEG,
           point.sun_rate * RAD_TO_DEG, heading_rad() * RAD_TO_DEG, angle_target * RAD_TO_DEG);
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
    char off[96] = ""; // the parts switched off, as a JSON list body: "rear","buzzer"
    size_t n = 0;
    for (int i = 0; i < PART_COUNT; i++)
        if (!part_on[i]) n += (size_t)snprintf(off + n, sizeof off - n, "%s\"%s\"", n ? "," : "", part_names[i]);
    if (!sensors.solar_on) snprintf(off + n, sizeof off - n, "%s\"solar\"", n ? "," : "");
    printf("HEALTH {\"up\":%lu,\"reset\":\"%s\",\"i2c_hz\":[%lu,%lu],\"i2c_clear\":[%d,%d],"
           "\"gyro\":{\"ok\":%d,\"raw\":%d,\"same\":%lu,\"err\":%lu,\"reinit\":%lu,\"bias\":%.3f},"
           "\"rear\":{\"ok\":%d,\"raw\":%u,\"err\":%lu},\"front_err\":[%lu,%lu],"
           "\"enc\":{\"jit\":%d,\"raw\":%u,\"err\":%lu,\"status\":%u,\"agc\":%u,\"mag\":%u,\"pp\":%d,\"pp_want\":%d},"
           "\"drv\":{\"nft\":%d,\"en\":%d,\"fault_rpm\":%.0f},\"core1\":{\"ticks\":%lu,\"worst\":%lu,\"late\":%lu},"
           "\"servo\":[%d,%d],\"wing_clip\":[%d,%d],\"oled\":%d,\"oled_err\":%lu,\"adc\":%d,\"adc_err\":%lu,\"adc_kind\":\"%s\",\"ina\":{\"ok\":%d,\"err\":%lu},\"touch\":%d,\"pats\":%lu,"
           "\"wifi\":{\"mode\":\"%s\",\"rssi\":%d,\"client\":%d,\"dropped\":%lu},\"ble\":%d,\"ota\":%d,\"wheel\":\"%s\",\"wheel_max\":%.0f,"
           "\"cal\":{\"gain\":[%.3f,%.3f,%.3f],\"gyro_scale\":%.5f,\"turncal\":%d,\"turn_deg\":%.1f,"
           "\"servo\":[[%.1f,%.3f,%.0f],[%.1f,%.3f,%.0f]]},\"off\":[%s]}\n",
           (unsigned long)(ms / 1000), reset_reason, (unsigned long)i2c0_baud, (unsigned long)motor.i2c1_baud,
           sensors.i2c0_clear, motor.i2c1_clear, sensors.gyro_ok, sensors.gyro_raw, (unsigned long)sensors.gyro_same,
           (unsigned long)sensors.gyro_errors, (unsigned long)sensors.gyro_reinits, sensors.gyro_bias * RAD_TO_DEG, sensors.rear_ok, sensors.rear_raw,
           (unsigned long)sensors.rear_errors, (unsigned long)motor.light_errors[0], (unsigned long)motor.light_errors[1],
           motor.enc_jitter, motor.enc_raw, (unsigned long)motor.enc_errors, motor.enc_status, motor.enc_agc, motor.enc_magnitude,
           motor.pole_pairs_seen, POLE_PAIRS, gpio_get(PIN_NFT), gpio_get_out_level(PIN_EN),
           motor.fault_speed * WHEEL_SIGN * RAD_TO_RPM, (unsigned long)motor.ticks, (unsigned long)motor.worst_tick_us,
           (unsigned long)motor.overruns, servos_live[0], servos_live[1], sensors.wing_right_clipped,
           sensors.wing_left_clipped, sensors.oled_ok, (unsigned long)sensors.oled_errors, sensors.adc_ok,
           (unsigned long)sensors.adc_errors, WING_ADC_ADS1115 ? "ads1115" : "pico",
           VBAT_SENSE && VBAT_INA219 ? sensors.ina_ok : -1, (unsigned long)sensors.ina_errors, gpio_get(PIN_TOUCH), (unsigned long)face_pat_count(), link_mode(),
           link_rssi(), link_client(), link_dropped(), ble_connected(), ota_busy(),
           WHEEL_N20 ? "n20" : "bldc", WHEEL_LIMIT_RPM, light_gain[0], light_gain[1], light_gain[2], gyro_scale,
           turncal.on, turncal.rad * RAD_TO_DEG, servo_center_us[0], servo_us_per_deg[0], servo_sign[0],
           servo_center_us[1], servo_us_per_deg[1], servo_sign[1], off);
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
    };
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
        .dark_lux = DARK_LUX,
        .ratchet = POINT_RATCHET,
    };
    pointing_init(&point, &cfg);
    kick_rpm = KICK_RPM;
    light_sign = LIGHT_SIGN;

    eyes_draw(frame, MOOD_IDLE, 0.0f, to_ms_since_boot(get_absolute_time()));
    for (int page = 0; page < 8; page++) oled_send_page(frame, page);

    sensors_calibrate_gyro();
    sensors_read_adc_all();
    print_status();

#if AUTO_POINT
    sleep_ms(2000);
    sensors_read_gyro();
    sensors_read_adc_all();
    start_pointing();
#endif

    beep(150); // ready
    absolute_time_t next = get_absolute_time();
    uint32_t tick = 0;
    int page = 0;
    for (;;) {
        next = delayed_by_us(next, TICK_US);
        uint32_t ms = to_ms_since_boot(get_absolute_time());

        motor.core0_alive = tick;
        sensors_read_gyro();
        if (turncal.on) turncal.rad += sensors.gyro * GYRO_SIGN / POINT_HZ;
        yaw_rad += sensors.gyro * GYRO_SIGN / POINT_HZ;
        if (tick % 10 == 5) sensors_read_imu();
        if (tick % 2 == 0) sensors_read_rear();
        else sensors_read_body();
        sensors_read_adc();
        check_battery();
        remote_step(ms); // [combined]
        control_step();
        wings_step();
        lights_and_sound(ms);
        static uint32_t last_auto_try;
        if (auto_point_wanted && mode == MODE_IDLE && ms - last_auto_try >= 3000) {
            last_auto_try = ms;
            start_pointing();
            if (mode == MODE_POINT) printf("auto: pointing\n");
        }

        // A strip every tick: a whole frame every 80 ms, 12 frames a second
        if (tick % 3 == 0) face_step(ms); // [combined] Xinrong's face: touch + expression, ~33 Hz
        if (page == 0) {
            current_mood = choose_mood(ms);
            eyes_draw(frame, current_mood, point.sun.error / 0.8f, ms);
            if (!nina_eyes) face_copy_frame(frame); // [combined] show Xinrong's face
            static uint32_t last_screen;
            if (screen_period_ms && ms - last_screen >= (uint32_t)screen_period_ms) {
                last_screen = ms;
                screen_line();
            }
        }
        if (part_on[PART_OLED]) page = oled_send_page(frame, page);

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
