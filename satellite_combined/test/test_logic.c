// Laptop tests for the firmware's pure logic. AI-written, see README.md.
//
// The plant is a straight port of web/src/lib/sim/reactionWheel.ts from Workbench Studio, so these runs
// are the same physics as the Studio slider, with the real firmware controllers closed around it.
// A pass here means the logic holds together on an assumed model. It says nothing about the real build.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "../src/config.h"
#include "../src/foc_math.h"
#include "../src/pointing.h"
#include "../src/wings.h"

#define RPM_TO_RAD (TWO_PI_F / 60.0f)
#define DEG (PI_F / 180.0f)

static int checks, failed;
static bool trace;
static bool fly_angle; // fly(): steer on a heading from the gyro (angle mode) instead of the lights
static float swing_amp, swing_period; // fly(): the light also swings back and forth (rad, s), a hand-held flashlight
#define CHECK(ok, ...) do { checks++; if (!(ok)) { failed++; printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static float noise(float size) {
    return size * ((float)rand() / (float)RAND_MAX * 2.0f - 1.0f);
}

// --- Plant ---------------------------------------------------------------------------------------------
typedef struct {
    float scale_i, drag, ohms, sun_scale;
    float wheel, body, heading, integral_unused;
    bool stuck;
} plant_t;

static double frict(double speed, double coulomb, double viscous) {
    return (speed > 0 ? 1 : speed < 0 ? -1 : 0) * coulomb + viscous * speed;
}

// Same step as ReactionWheel.step, but the volts come from the firmware's wheel loop.
static void plant_step(plant_t *p, float volts, float dt) {
    double lambda = motor_lambda(MOTOR_KV), kt = 1.5 * lambda;
    double rel = p->wheel - p->body;
    double amps = (volts - lambda * rel) / p->ohms;
    if (amps > MOTOR_MAX_AMPS) amps = MOTOR_MAX_AMPS;
    if (amps < -MOTOR_MAX_AMPS) amps = -MOTOR_MAX_AMPS;
    double applied = kt * amps;
    double inside = frict(rel, 0.001, 2e-6);
    double iw = 1.71e-4, ib = 1.24e-3 * p->scale_i;
    p->wheel += (float)((applied - inside) / iw * dt);
    double on_body = -applied + inside;
    double coulomb = 0.004 * p->drag, stiction = 0.005 * p->drag;
    double before = p->body;
    if (p->stuck) {
        if (fabs(on_body) > stiction) p->stuck = false;
        else p->body = 0;
    }
    if (!p->stuck) {
        p->body += (float)((on_body - frict(p->body, coulomb, 1e-6)) / ib * dt);
        if (before != 0 && (p->body > 0) != (before > 0) && fabs(on_body) <= coulomb) {
            p->body = 0;
            p->stuck = true;
        }
    }
    p->heading += p->body * dt;
}

typedef struct {
    float left, right;
} lights_t;

// Each sensor sees the bulb by a cosine, plus even room light, then rounds to whole counts.
static float one_light(float angle, float sun, float room) {
    float c = cosf(angle);
    float lux = (c > 0 ? c * sun : 0) + room;
    lux *= 1.0f + noise(0.01f);
    return roundf(lux * 1.2f) / 1.2f;
}

static lights_t lights(float sun_angle_from_nose, float sun, float room) {
    lights_t l = {
        one_light(sun_angle_from_nose - 45 * DEG, sun, room),
        one_light(sun_angle_from_nose + 45 * DEG, sun, room),
    };
    return l;
}

static pointing_cfg_t default_cfg(void) {
    pointing_cfg_t c = {KP_ANGLE, KP_RATE, KI_RATE, MAX_RATE, SEARCH_RATE, LOCK_ENTER_DEG * DEG, LOCK_LEAVE_DEG * DEG,
                        BLEED_RATE, BODY_INERTIA, WHEEL_INERTIA,
                        WHEEL_LIMIT_RPM * RPM_TO_RAD, DARK_LUX};
    return c;
}

typedef struct {
    float settle_s;     // last moment the error was over 5 degrees
    float final_err;    // degrees
    float worst_after;  // degrees, after settling
    float peak_wheel;   // rpm
    float final_wheel;  // rpm
    float rms_late;     // degrees, rms error over the second half
    float worst_late;   // degrees, worst error over the second half
} run_t;

// sun_drift is rad/s, for a satellite going round the dome.
static run_t fly(float start_deg, float seconds, plant_t p, float sun, float room, float sun_drift, bool quiet) {
    pointing_t ctl;
    pointing_cfg_t cfg = default_cfg();
    pointing_init(&ctl, &cfg);
    wheel_pi_t pi = {WHEEL_KP, WHEEL_KI, 0, false};
    // The same limits the firmware runs with: on the 12 V step-up, its power budget and no braking into it
    motor_limits_t lim = {MOTOR_VBUS_START / 1.732f * 0.95f, MOTOR_OHMS, MOTOR_MAX_AMPS, motor_lambda(MOTOR_KV),
                          MOTOR_SUPPLY_V > 0.0f ? MOTOR_SUPPLY_MAX_W : 0.0f, MOTOR_SUPPLY_V > 0.0f && MOTOR_SUPPLY_NO_REGEN};
    float sun_angle = start_deg * DEG, wheel_cmd = 0, volts = 0, speed_est = 0;
    lights_t seen = lights(sun_angle, sun, room);
    float gyro_bias = 0.002f;
    run_t r = {0, 0, 0, 0, 0, 0, 0};
    double sq_late = 0;
    long n_late = 0;
    const float dt = 0.0005f;
    long steps = (long)(seconds / dt);
    float out_since = 0, heading_est = 0;
    for (long i = 0; i < steps; i++) {
        float t = (float)i * dt;
        float swing = swing_period > 0 ? swing_amp * sinf(2 * PI_F * t / swing_period) : 0.0f;
        float err = wrap_pi(sun_angle + sun_drift * t + swing - p.heading);
        if (t > seconds / 2) {
            sq_late += (double)(err / DEG) * (err / DEG);
            n_late++;
            if (fabsf(err / DEG) > r.worst_late) r.worst_late = fabsf(err / DEG);
        }
        if (i % 40 == 0) seen = lights(err, sun, room); // sensors refresh every 20 ms
        if (i % 2 == 0) { // 1 kHz wheel loop
            float rel = p.wheel - p.body;
            float count = roundf(rel * 0.001f / RAD_PER_COUNT) * RAD_PER_COUNT / 0.001f; // encoder steps
            speed_est += 0.2f * (count - speed_est);
            volts = wheel_pi_step(&pi, wheel_cmd, speed_est, 0.001f, &lim);
        }
        if (i % 20 == 0) { // 100 Hz pointing
            float g = roundf((p.body + gyro_bias + noise(0.004f)) * 57.3f * 131.0f) / (57.3f * 131.0f);
            if (fly_angle) { // angle mode: the firmware adds the gyro up, bias and all, and steers to the target
                heading_est += g * 0.01f;
                wheel_cmd = pointing_step_angle(&ctl, wrap_pi(sun_angle - heading_est), g, 0.01f);
            } else {
                wheel_cmd = pointing_step(&ctl, seen.left, seen.right, g, 0.01f);
            }
        }
        plant_step(&p, volts, dt);
        if (trace && i % 200 == 0)
            printf("T %.1f err %.2f body %.3f wheel %.0f cmd %.0f state %d rate %.3f int %.2f\n", t, err / DEG, p.body,
                   (p.wheel - p.body) / RPM_TO_RAD, wheel_cmd / RPM_TO_RAD, ctl.state, ctl.rate_cmd, ctl.rate_integral);
        float rpm = fabsf(p.wheel - p.body) / RPM_TO_RAD;
        if (rpm > r.peak_wheel) r.peak_wheel = rpm;
        if (fabsf(err) > 5 * DEG) {
            r.settle_s = t;
            out_since = t;
        }
    }
    r.final_err = wrap_pi(sun_angle + sun_drift * seconds - p.heading) / DEG;
    r.final_wheel = (p.wheel - p.body) / RPM_TO_RAD;
    r.rms_late = n_late ? (float)sqrt(sq_late / n_late) : 0.0f;
    (void)out_since; (void)quiet;
    return r;
}

static plant_t plant(float scale_i, float drag, float ohms) {
    plant_t p = {0};
    p.scale_i = scale_i; p.drag = drag; p.ohms = ohms; p.stuck = true;
    return p;
}

// --- Tests ---------------------------------------------------------------------------------------------
static void test_svpwm(void) {
    printf("svpwm\n");
    float v = 12.0f, umax = v / 1.732051f;
    for (float uq = -umax; uq <= umax; uq += umax / 4) {
        for (float th = 0; th < TWO_PI_F; th += 0.05f) {
            duties_t d = svpwm(uq, th, v);
            CHECK(d.a >= 0 && d.a <= 1 && d.b >= 0 && d.b <= 1 && d.c >= 0 && d.c <= 1, "duty out of range");
            // What the motor really gets is the line voltages: turn them back into two axes
            float a = (d.a - (d.a + d.b + d.c) / 3) * v;
            float b = (d.b - (d.a + d.b + d.c) / 3) * v;
            float alpha = a, beta = (a + 2 * b) / 1.732051f;
            float q = -alpha * sinf(th) + beta * cosf(th);
            float dd = alpha * cosf(th) + beta * sinf(th);
            CHECK(fabsf(q - uq) < 0.02f, "q %f want %f at %f", q, uq, th);
            CHECK(fabsf(dd) < 0.02f, "d %f at %f", dd, th);
        }
    }
}

static void test_counts(void) {
    printf("encoder wrap\n");
    CHECK(counts_delta(5, 4090) == 11, "up through zero");
    CHECK(counts_delta(4090, 5) == -11, "down through zero");
    CHECK(counts_delta(1000, 900) == 100, "plain");
}

// A rotor that snaps to the field, with any wiring order and any mounting angle. The firmware's alignment
// has to work out the direction and offset, and full forward volts must then give forward torque.
static void test_alignment(void) {
    printf("alignment and torque direction\n");
    for (int wiring = -1; wiring <= 1; wiring += 2) {
        for (float zero = 0.13f; zero < 6.2f; zero += 0.9f) {
            for (int want = -1; want <= 1; want += 2) {
                // field angle = cmd + pi/2; rotor electrical angle = wiring * pp * (mech - zero)
                #define MECH_AT(cmd) (zero + wrap_pi((cmd) + PI_F / 2) / (float)(wiring * POLE_PAIRS))
                #define RAW(m) ((uint16_t)((int)roundf(wrap_2pi(m) / RAD_PER_COUNT) % COUNTS_PER_TURN))
                int32_t moved = 0;
                float mech = MECH_AT(0.0f);
                uint16_t last = RAW(mech);
                float elec = PI_F / 2;
                for (int k = 1; k <= 400; k++) {
                    float cmd = TWO_PI_F * (float)k / 400;
                    float was = elec;
                    elec = cmd + PI_F / 2;
                    mech += (elec - was) / (float)(wiring * POLE_PAIRS);
                    uint16_t raw = RAW(mech);
                    moved += counts_delta(raw, last);
                    last = raw;
                }
                align_result_t a = align_check(moved);
                CHECK(a.dir == wiring, "dir %d wiring %d", a.dir, wiring);
                CHECK(a.pole_pairs == POLE_PAIRS, "pp %d", a.pole_pairs);

                // Pull to zero and take the offset, exactly as motor.c does
                float at_zero = MECH_AT(1.5f * PI_F);
                float offset = wrap_2pi((float)(POLE_PAIRS * a.dir) * (float)RAW(at_zero) * RAD_PER_COUNT);

                // Now at some other rotor angle, ask for torque and see which way it really pushes
                for (float test = 0.2f; test < 6.2f; test += 0.7f) {
                    uint16_t raw = RAW(test);
                    float theta = wrap_2pi((float)(POLE_PAIRS * a.dir) * (float)raw * RAD_PER_COUNT - offset);
                    float uq = (float)a.dir * (float)want;
                    float field = theta + PI_F / 2 + (uq < 0 ? PI_F : 0);
                    float rotor = (float)(wiring * POLE_PAIRS) * (test - zero);
                    float torque_elec = sinf(field - rotor);
                    float torque_mech = (float)wiring * torque_elec; // in encoder-up terms
                    CHECK(torque_mech * (float)want > 0.98f, "torque %.3f want %d", torque_mech, want);
                }
            }
        }
    }
    align_result_t none = align_check(3);
    CHECK(none.dir == 0, "no movement seen");
    align_result_t six = align_check(COUNTS_PER_TURN / 6);
    CHECK(six.pole_pairs == 6, "six pole pairs seen, not seven");
}

static void test_wheel_limit(void) {
    printf("wheel loop limits\n");
    wheel_pi_t pi = {WHEEL_KP, WHEEL_KI, 0, false};
    motor_limits_t lim = {6.0f, 5.0f, 0.5f, motor_lambda(MOTOR_KV), 0.0f, false};
    float v = wheel_pi_step(&pi, 200, 0, 0.001f, &lim);
    CHECK(fabsf(v - 2.5f) < 1e-4f, "stationary wheel gets R x Imax, got %f", v);
    v = wheel_pi_step(&pi, 200, 100, 0.001f, &lim);
    CHECK(fabsf(v - (2.5f + 100 * lim.lambda)) < 1e-3f, "room stays above back emf, got %f", v);
    CHECK(pi.limited && pi.integral == 0, "no windup while clamped");
    // 12 V step-up: power under max_watts, and no braking current into the supply
    motor_limits_t up = {12.0f / 1.732f * 0.95f, 5.0f, 2.0f, motor_lambda(MOTOR_KV), 4.0f, true};
    for (float speed = -300; speed <= 300; speed += 25) {
        for (float target = -300; target <= 300; target += 50) {
            wheel_pi_t q = {WHEEL_KP, WHEEL_KI, 0, false};
            float u = wheel_pi_step(&q, target, speed, 0.001f, &up);
            float amps = (u - up.lambda * speed) / up.ohms, watts = 1.5f * u * amps;
            CHECK(watts < 4.0f + 1e-3f, "speed %.0f target %.0f: %.2f W over the 4 W budget", speed, target, watts);
            CHECK(watts > -1e-4f, "speed %.0f target %.0f: %.3f W back into the step-up", speed, target, watts);
        }
    }

}

static void test_sun(void) {
    printf("sun angle\n");
    for (float a = -40; a <= 40; a += 5) {
        float l = cosf((a - 45) * DEG) * 3000, r = cosf((a + 45) * DEG) * 3000;
        sun_t s = sun_estimate(l, r, DARK_LUX);
        CHECK(s.view == SUN_AHEAD && fabsf(s.error / DEG - a) < 0.1f, "%f gives %f", a, s.error / DEG);
    }
    CHECK(sun_estimate(10, 12, DARK_LUX).view == SUN_NONE, "dark room");
}

// The flashlight calibration (pointing.h): a sensor pair that is nothing like the ideal one in sun_estimate, tilted
// 35 deg with a sharper cos^1.6 view and the right one 20 % weaker. The table is made the way the station makes it:
// the angle each rho means, here worked out by bisection on the model instead of from flashlight readings.
static float cal_rho(float a) {
    float l = powf(fmaxf(0, cosf((a - 35) * DEG)), 1.6f), r = 0.8f * powf(fmaxf(0, cosf((a + 35) * DEG)), 1.6f);
    return (l - r) / (l + r);
}
static void test_suncal(void) {
    printf("calibrated sun angle\n");
    for (int i = 0; i < SUNCAL_N; i++) {
        float rho = -1 + 2.0f * i / (SUNCAL_N - 1), lo = -55, hi = 55; // both see it from -55 to +55
        for (int k = 0; k < 40; k++) { float m = (lo + hi) / 2; if (cal_rho(m) < rho) lo = m; else hi = m; }
        float a = (lo + hi) / 2;
        suncal.ang[i] = a * DEG; // past the edge only one sensor sees it: the station holds the edge there too
    }
    suncal.room[0] = 150, suncal.room[1] = 90, suncal.min = 20;
    suncal.on = true;
    float worst = 0;
    for (float a = -50; a <= 50; a += 2.5f)
        for (float bright = 100; bright <= 10000; bright *= 4) { // near and far: brightness must not matter
            float l = bright * powf(fmaxf(0, cosf((a - 35) * DEG)), 1.6f) + 150;
            float r = 0.8f * bright * powf(fmaxf(0, cosf((a + 35) * DEG)), 1.6f) + 90;
            sun_t s = sun_estimate(l, r, DARK_LUX);
            float e = fabsf(s.error / DEG - a);
            if (e > worst) worst = e;
            CHECK(s.view == SUN_AHEAD && e < 2.0f, "%.1f deg at %.0f lux reads %.2f", a, bright, s.error / DEG);
        }
    printf("  worst error -50..50 deg, 100 to 6400 lux: %.2f deg\n", worst);
    CHECK(sun_estimate(160, 95, DARK_LUX).view == SUN_NONE, "room light only: no sun");
    sun_t edge = sun_estimate(3000, 90, DARK_LUX);
    CHECK(edge.view == SUN_AHEAD && fabsf(edge.error / DEG - 55) < 0.5f, "only the left sees it: the left edge, %.1f", edge.error / DEG);
    edge = sun_estimate(150, 3000, DARK_LUX);
    CHECK(fabsf(edge.error / DEG + 55) < 0.5f, "only the right sees it: the right edge, %.1f", edge.error / DEG);
    CHECK(suncal_angle(NAN) == suncal.ang[0], "NaN rho does not leak out");
    suncal.on = false;
    sun_t old = sun_estimate(cosf(-35 * DEG) * 3000, cosf(55 * DEG) * 3000, DARK_LUX);
    CHECK(fabsf(old.error / DEG - 10) < 0.1f, "off: back to the uncalibrated angle, %.2f", old.error / DEG);
}

// The tracker (pointing.c) on its own: body still apart from a gyro bias, a dim flashlight (100 lux over a 50 lux
// room, like the bench) read in the BH1750's 4 lux steps, moving at 3 deg/s. The tracked angle must be steadier
// than the raw one, keep up with the light, and learn its rate. The 50 lux room is taken off by the flashlight
// calibration, as on the satellite (before 2026-12-11 the test let the rear sensor, now removed, take it off).
static void calibrate_for(float room);
static void test_track(void) {
    printf("tracker: dim moving light, 4 lux steps\n");
    calibrate_for(50);
    pointing_cfg_t cfg = default_cfg();
    pointing_t p;
    pointing_init(&p, &cfg);
    float sum_raw = 0, sum_aim = 0, worst_aim = 0;
    int n = 0;
    for (int i = 0; i < 1000; i++) { // 10 s at 100 Hz
        float t = i * 0.01f, a = (-15.0f + 3.0f * t) * DEG;
        float l = roundf((100 * fmaxf(0, cosf(a - 45 * DEG)) + 50 + noise(1)) / 4) * 4;
        float r = roundf((100 * fmaxf(0, cosf(a + 45 * DEG)) + 50 + noise(1)) / 4) * 4;
        pointing_step(&p, l, r, 0.002f, 0.01f);
        if (t > 2) {
            float er = (p.sun.error - a) / DEG, ea = (p.aim - a) / DEG;
            sum_raw += er * er, sum_aim += ea * ea, n++;
            if (fabsf(ea) > worst_aim) worst_aim = fabsf(ea);
        }
    }
    float rms_raw = sqrtf(sum_raw / n), rms_aim = sqrtf(sum_aim / n);
    printf("  raw angle off by %.2f deg rms, tracked %.2f rms (worst %.2f); sun rate learnt %.2f deg/s (+0.11 gyro bias)\n",
           rms_raw, rms_aim, worst_aim, p.sun_rate / DEG);
    CHECK(rms_aim < 0.6f * rms_raw, "tracked %.2f is not steadier than raw %.2f", rms_aim, rms_raw);
    CHECK(worst_aim < 3.0f, "tracked angle %.2f deg off", worst_aim);
    CHECK(fabsf(p.sun_rate / DEG - 3.11f) < 0.5f, "sun rate %.2f deg/s, should be about 3.1", p.sun_rate / DEG);

    // A jump (the flashlight moved): it starts again from the new reading
    pointing_init(&p, &cfg);
    for (int i = 0; i < 100; i++) pointing_step(&p, 150, 150, 0, 0.01f);
    float l = 100 * cosf(50 * DEG - 45 * DEG) + 50, r = 100 * fmaxf(0, cosf(50 * DEG + 45 * DEG)) + 50;
    pointing_step(&p, l, r, 0, 0.01f);
    CHECK(fabsf(p.aim / DEG - p.sun.error / DEG) < 0.01f && p.sun_rate == 0, "after a 50 deg jump the tracker restarts (%.1f)", p.aim / DEG);
    // Dark: forgotten
    pointing_step(&p, 10, 10, 0, 0.01f);
    CHECK(!p.tracking && p.sun_rate == 0, "dark: tracker stops");
    suncal.on = false;
}

static void report(const char *name, run_t r) {
    printf("  %-36s settled %5.1f s  final err %6.2f deg  peak wheel %5.0f rpm  final wheel %6.0f rpm\n", name, r.settle_s,
           r.final_err, r.peak_wheel, r.final_wheel);
}

typedef struct {
    const char *name;
    float start, seconds, scale_i, drag, ohms, sun, room, drift;
    float settle_limit, err_limit;
} scenario_t;

static const scenario_t scenarios[] = {
    {"sealed, 60 deg", 60, 40, 1, 1, 5, 3000, 100, 0, 8, 4},
    {"sealed, -90 deg", -90, 40, 1, 1, 5, 3000, 100, 0, 8, 4},
    {"seals out, 60 deg", 60, 40, 1, 0.2f, 5, 3000, 100, 0, 8, 4},
    {"seals out, -90 deg", -90, 40, 1, 0.2f, 5, 3000, 100, 0, 8, 4},
    {"seals out, sun behind", 170, 60, 1, 0.2f, 5, 3000, 100, 0, 15, 4},
    // Sealed bearings take about 25 s for this turn on the 12 V step-up with its 4 W budget (28 s straight off 2S).
    // Pat Pat flies with the seals out; this case only has to show it still gets there.
    {"sealed, sun behind", 170, 60, 1, 1, 5, 3000, 100, 0, 30, 4},
    {"seals out, sun moves 3 deg/s", 10, 60, 1, 0.2f, 5, 3000, 100, 0.05f, 8, 6},
    {"sealed, sun moves 0.5 deg/s", 10, 120, 1, 1, 5, 3000, 100, 0.0087f, 8, 6},
    {"body inertia +50 %", 60, 40, 1.5f, 1, 5, 3000, 100, 0, 10, 4},
    {"body inertia -40 %", 60, 40, 0.6f, 1, 5, 3000, 100, 0, 10, 4},
    {"bearings 50 % stiffer", 60, 40, 1, 1.5f, 5, 3000, 100, 0, 10, 4},
    {"bearings 20 x looser", 60, 40, 1, 0.05f, 5, 3000, 100, 0, 10, 4},
    {"motor R 2.5 ohm", 60, 40, 1, 1, 2.5f, 3000, 100, 0, 10, 4},
    {"motor R 10 ohm", 60, 40, 1, 1, 10, 3000, 100, 0, 10, 4},
    {"weak bulb, bright room", 60, 40, 1, 1, 5, 300, 100, 0, 10, 4},
};

// The flashlight calibration for the simulated sensors (cosines 45 deg either side, so rho = tan(angle)), as the
// station sends it on connect. Without it the satellite can't tell room light from a light ahead.
static void calibrate_for(float room) {
    for (int i = 0; i < SUNCAL_N; i++) suncal.ang[i] = atanf(-1 + 2.0f * i / (SUNCAL_N - 1));
    suncal.room[0] = suncal.room[1] = room;
    suncal.min = 20;
    suncal.on = true;
}

// Angle mode (`angle <deg>`): turn to a heading from the gyro alone and hold it, on the same plants
static void test_angle(void) {
    printf("angle mode: steps to a heading from the gyro\n");
    static const float to[] = {90, -45, 180, 20, 5, -2};
    fly_angle = true;
    for (int b = 0; b < 3; b++) {
        float drag = b == 0 ? 1.0f : b == 1 ? 0.2f : 1.5f;
        const char *bear = b == 0 ? "sealed" : b == 1 ? "seals out" : "50 % stiffer";
        for (size_t i = 0; i < sizeof to / sizeof to[0]; i++) {
            srand(99 + (unsigned)i);
            run_t r = fly(to[i], 20, plant(1, drag, 5), 3000, 100, 0, false);
            printf("  %-14s to %+5.0f deg: settled %4.1f s  final err %5.2f deg  peak wheel %4.0f rpm\n", bear, to[i],
                   r.settle_s, r.final_err, r.peak_wheel);
            // Long turns on sticky bearings fill the wheel and wait for it to wind down (the momentum limit): slower
            float limit = b != 1 && fabsf(to[i]) > 60 ? 18.0f : 5.0f;
            CHECK(r.settle_s < limit && fabsf(r.final_err) < 5, "angle %s to %.0f: settled %.1f s, %.2f deg off", bear, to[i],
                  r.settle_s, r.final_err);
        }
    }
    fly_angle = false;
}

// Point mode following a flashlight swung back and forth in front of it (the light's own rate is up to
// 2 pi amp / period). The tracker learns the light's rate and the controller turns with it.
static void test_follow(void) {
    printf("following a light swung back and forth\n");
    static const struct { float amp, period; } sw[] = {{20, 12}, {25, 10}, {40, 16}};
    for (size_t k = 0; k < sizeof sw / sizeof sw[0]; k++) {
        for (int b = 0; b < 2; b++) {
            float drag = b == 0 ? 0.2f : 1.0f;
            calibrate_for(100);
            swing_amp = sw[k].amp * DEG;
            swing_period = sw[k].period;
            srand(311 + (unsigned)k * 7 + (unsigned)b);
            run_t r = fly(0, 4 * sw[k].period, plant(1, drag, 5), 3000, 100, 0, false);
            float peak = 2 * PI_F * sw[k].amp / sw[k].period;
            printf("  +-%2.0f deg every %2.0f s (up to %4.1f deg/s), %-9s: rms %5.1f deg, worst %5.1f deg, wheel peak %4.0f rpm\n",
                   sw[k].amp, sw[k].period, peak, b == 0 ? "seals out" : "sealed", r.rms_late, r.worst_late, r.peak_wheel);
            // It has to stay with the light: the light never ends up out of view (about 45 deg off) and on average
            // it's a good deal closer than the swing itself
            CHECK(r.worst_late < 40 && r.rms_late < 0.5f * sw[k].amp, "follow +-%.0f/%.0f s %s: rms %.1f worst %.1f",
                  sw[k].amp, sw[k].period, b == 0 ? "seals out" : "sealed", r.rms_late, r.worst_late);
        }
    }
    swing_amp = swing_period = 0;
}

static void test_closed_loop(void) {
    printf("closed loop on the Studio plant. Firmware numbers stay fixed, the plant changes\n");
    for (size_t i = 0; i < sizeof scenarios / sizeof scenarios[0]; i++) {
        const scenario_t *c = &scenarios[i];
        calibrate_for(c->room);
        for (int seed = 0; seed < 5; seed++) {
            srand(4760 + (unsigned)seed * 17);
            run_t r = fly(c->start, c->seconds, plant(c->scale_i, c->drag, c->ohms), c->sun, c->room, c->drift, false);
            if (seed == 0) report(c->name, r);
            CHECK(r.settle_s < c->settle_limit, "%s seed %d settled at %.1f s", c->name, seed, r.settle_s);
            CHECK(fabsf(r.final_err) < c->err_limit, "%s seed %d ended %.1f deg off", c->name, seed, r.final_err);
            CHECK(r.peak_wheel < 2300, "%s seed %d wheel hit %.0f rpm", c->name, seed, r.peak_wheel);
        }
    }    suncal.on = false;
}


// --- Solar wings --------------------------------------------------------------------------------------
// A wing whose power goes as the cosine of its angle off the light, plus room light and reading noise. The
// servo slews at about 500 deg/s, like an unloaded MG90S. `noise` is a fraction of the peak power.
typedef struct {
    float mean_err, worst_err, final_angle;
    float travel_last; // degrees commanded over the last 10 s
} wing_run_t;

static wing_cfg_t wing_cfg(void) {
    return (wing_cfg_t){.limit_deg = WING_LIMIT_DEG, .sweep_step_deg = WING_SWEEP_STEP_DEG,
                        .start_step_deg = WING_START_STEP_DEG,
                        .min_step_deg = WING_MIN_STEP_DEG, .max_step_deg = WING_MAX_STEP_DEG,
                        .period_s = WING_PERIOD_S, .settle_s = WING_SETTLE_S, .dark_uw = WING_DARK_UW,
                        .sweep_period_s = WING_SWEEP_PERIOD_S, .sweep_settle_s = WING_SWEEP_SETTLE_S,
                        .noise = WING_NOISE};
}

// sun2 takes over from sun at `switch_s` (pass a big number to keep one light)
static wing_run_t fly_wing(float sun, float sun2, float switch_s, float peak_uw, float noise_frac, float seconds) {
    wing_cfg_t cfg = wing_cfg();
    wing_t w;
    wing_init(&w, &cfg);
    wing_start(&w);
    float actual = 0.0f, dt = 1.0f / POINT_HZ, sum = 0.0f, worst = 0.0f, travel = 0.0f, last_cmd = 0.0f;
    int n = 0;
    for (float t = 0.0f; t < seconds; t += dt) {
        float light = t < switch_s ? sun : sun2;
        float off = (actual - light) * DEG;
        float p = peak_uw * fmaxf(0.0f, cosf(off)) + 0.02f * peak_uw + noise(noise_frac * peak_uw);
        float cmd = wing_step(&w, fmaxf(p, 0.0f), dt);
        float slew = 500.0f * dt;
        actual += fmaxf(-slew, fminf(slew, cmd - actual));
        if (t > seconds - 10.0f) { // the last 10 s
            travel += fabsf(cmd - last_cmd); // (was after last_cmd = cmd, so it always added 0)
            float e = fabsf(actual - fmaxf(-WING_LIMIT_DEG, fminf(WING_LIMIT_DEG, light)));
            sum += e;
            n++;
            if (e > worst) worst = e;
        }
        last_cmd = cmd;
    }
    return (wing_run_t){sum / (float)n, worst, actual, travel};
}

// A cell read as volts: room light underneath, the light's share on top, ADC jitter in mV. Ambient calibrated.
static wing_run_t fly_wing_room(float sun, float room_mv, float light_mv, float jitter_mv, float seconds) {
    wing_cfg_t cfg = wing_cfg();
    cfg.dark_uw = WING_DARK_MV;
    cfg.noise_abs = WING_NOISE_MV;
    wing_t w;
    wing_init(&w, &cfg);
    w.ambient = room_mv;
    wing_start(&w);
    float actual = 0.0f, dt = 1.0f / POINT_HZ, sum = 0.0f, worst = 0.0f, travel = 0.0f, last_cmd = 0.0f;
    int n = 0;
    for (float t = 0.0f; t < seconds; t += dt) {
        float p = room_mv + light_mv * fmaxf(0.0f, cosf((actual - sun) * DEG)) + noise(jitter_mv);
        float cmd = wing_step(&w, p, dt);
        float slew = 500.0f * dt;
        actual += fmaxf(-slew, fminf(slew, cmd - actual));
        if (t > seconds - 10.0f) {
            travel += fabsf(cmd - last_cmd);
            float e = fabsf(actual - fmaxf(-WING_LIMIT_DEG, fminf(WING_LIMIT_DEG, sun)));
            sum += e;
            n++;
            if (e > worst) worst = e;
        }
        last_cmd = cmd;
    }
    return (wing_run_t){sum / (float)n, worst, actual, travel};
}

static void test_wings(void) {
    printf("solar wings: step-and-compare tracking on a cosine wing\n");
    const float suns[] = {0.0f, 40.0f, -60.0f, 75.0f};
    for (int seed = 0; seed < 5; seed++) {
        srand(4760 + (unsigned)seed * 31);
        for (size_t i = 0; i < sizeof suns / sizeof suns[0]; i++) {
            wing_run_t quiet = fly_wing(suns[i], suns[i], 1e9f, 500.0f, 0.005f, 40.0f);
            wing_run_t loud = fly_wing(suns[i], suns[i], 1e9f, 500.0f, 0.02f, 40.0f);
            if (seed == 0)
                printf("  light at %+4.0f deg   0.5%% noise: mean off %4.1f worst %4.1f   2%% noise: mean off %4.1f "
                       "worst %4.1f\n", suns[i], quiet.mean_err, quiet.worst_err, loud.mean_err, loud.worst_err);
            CHECK(quiet.mean_err < 6.0f, "light %.0f seed %d, 0.5%% noise: %.1f deg off on average", suns[i], seed,
                  quiet.mean_err);
            CHECK(quiet.worst_err < 12.0f, "light %.0f seed %d, 0.5%% noise: %.1f deg off at worst", suns[i], seed,
                  quiet.worst_err);
            CHECK(loud.mean_err < 12.0f, "light %.0f seed %d, 2%% noise: %.1f deg off on average", suns[i], seed,
                  loud.mean_err);
        }
        wing_run_t moved = fly_wing(30.0f, -30.0f, 30.0f, 500.0f, 0.005f, 60.0f);
        if (seed == 0) printf("  light jumps +30 -> -30 at 30 s: mean off %.1f after\n", moved.mean_err);
        CHECK(moved.mean_err < 6.0f, "seed %d: light moved, %.1f deg off after", seed, moved.mean_err);
        wing_run_t past = fly_wing(120.0f, 120.0f, 1e9f, 500.0f, 0.005f, 40.0f);
        CHECK(past.final_angle > WING_LIMIT_DEG - 15.0f && past.final_angle <= WING_LIMIT_DEG + 0.01f,
              "seed %d: light past the end stop, wing at %.1f deg", seed, past.final_angle);
        wing_run_t dark = fly_wing(50.0f, 50.0f, 1e9f, WING_DARK_UW * 0.5f, 0.005f, 20.0f);
        CHECK(dark.travel_last < 0.01f, "seed %d: dark, but the wing kept moving (%.1f deg)", seed, dark.travel_last);
        // WING_DIRECT: the cell's own volts, big room light underneath (2000 mV) and only 300 mV more from the
        // light. With the room calibrated off and the 5 mV floor it still finds the light.
        for (size_t i = 0; i < sizeof suns / sizeof suns[0]; i++) {
            wing_run_t mv = fly_wing_room(suns[i], 2000.0f, 300.0f, 3.0f, 40.0f);
            if (seed == 0) printf("  cell volts, room 2000 mV + 300 mV of light at %+4.0f deg: mean off %4.1f worst %4.1f\n",
                                  suns[i], mv.mean_err, mv.worst_err);
            CHECK(mv.mean_err < 8.0f, "room-light wing, light %.0f seed %d: %.1f deg off on average", suns[i], seed, mv.mean_err);
        }
        wing_run_t room_only = fly_wing_room(50.0f, 2000.0f, 0.0f, 3.0f, 20.0f);
        CHECK(room_only.travel_last < 0.01f, "seed %d: room light only, but the wing kept moving (%.1f deg)", seed,
              room_only.travel_last);
    }
}

int main(int argc, char **argv) {
    if (argc > 1) { // test_logic <scenario number> prints one run in detail
        const scenario_t *c = &scenarios[atoi(argv[1])];
        trace = true;
        calibrate_for(c->room);
        srand(4760);
        fly(c->start, c->seconds, plant(c->scale_i, c->drag, c->ohms), c->sun, c->room, c->drift, false);
        return 0;
    }
    srand(4760);
    test_svpwm();
    test_counts();
    test_alignment();
    test_wheel_limit();
    test_sun();
    test_suncal();
    test_track();
    test_angle();
    test_follow();
    test_closed_loop();
    test_wings();
    printf("%d checks, %d failed\n", checks, failed);
    return failed != 0;
}
