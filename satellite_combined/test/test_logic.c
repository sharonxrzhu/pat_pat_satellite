// Laptop tests for the firmware's pure logic. AI-written, see README.md.
//
// The plant is a straight port of web/src/lib/sim/reactionWheel.ts from Workbench Studio, so these runs
// are the same physics as the Studio slider, with the real firmware controllers closed around it.
// A pass here means the logic holds together on an assumed model. It says nothing about the real build.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/config.h"
#include "../src/eyes.h"
#include "../src/foc_math.h"
#include "../src/hud.h"
#include "../src/ident.h"
#include "../src/pointing.h"
#include "../src/screens.h"
#include "../src/vbatt.h"
#include "../src/wings.h"

#define RPM_TO_RAD (TWO_PI_F / 60.0f)
#define DEG (PI_F / 180.0f)

static int checks, failed;
static bool trace;
#define CHECK(ok, ...) do { checks++; if (!(ok)) { failed++; printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static float noise(float size) {
    return size * ((float)rand() / (float)RAND_MAX * 2.0f - 1.0f);
}

// --- Plant ---------------------------------------------------------------------------------------------
// The body's inertia about the axle: the v2 CAD (2026-12-07, ~1083 g turning), was 1.24e-3 for v1. Kept apart from
// config.h's BODY_INERTIA so the tests can tell the controller's guess from the plant's truth.
#define PLANT_BODY_INERTIA 5.68e-3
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
    double iw = 1.71e-4, ib = PLANT_BODY_INERTIA * p->scale_i;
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

// --- v2 light sensors: two at each wing tip, one at the rear ---------------------------------------------------
// Body frame: x forward (the nose), y to the left, z up; anticlockwise from above is positive. A wing at servo angle t
// has its face normal tilted t upward about its hinge (the y axis). The bulb is a point bulb_mm from the axle (0: far
// away, a plain direction); the wing sensors sit SENSOR_SPAN_MM out along the hinge axis (left wing +y), the rear one
// on the axle.
typedef struct {
    float x, y, z;
} v3_t;

#define SENSOR_SPAN_MM 167.2f // v2 CAD: the wing sensors' distance from the axle
static float bulb_mm = 600.0f;  // where the plant's bulb is. The firmware does not need to know

static v3_t sun_dir(float az, float el) { // az + = to the left (anticlockwise), el + = up
    return (v3_t){cosf(el) * cosf(az), cosf(el) * sinf(az), sinf(el)};
}

static float dot(v3_t a, v3_t b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

// How the normals are built. 0: as pointing.h assumes, cos(cant) (cos(tilt) f +- sin(tilt) e) + sin(cant) o.
// 1: the other order, tilt about the hinge and then turn outward about the wing's vertical, to see what a print that
// leans the other way would cost.
static int head_order = 0;

// wing 0 right, 1 left; s 0 upper, 1 lower; both canted outward
static v3_t sensor_normal(int wing, int s, float wing_deg) {
    float t = wing_deg * DEG, a = (s ? -1.0f : 1.0f) * HEAD_TILT_DEG * DEG, c = HEAD_CANT_DEG * DEG;
    v3_t face = {cosf(t), 0.0f, sinf(t)}, edge = {-sinf(t), 0.0f, cosf(t)}, out = {0.0f, wing ? 1.0f : -1.0f, 0.0f};
    float kf = cosf(c) * cosf(a), ke = cosf(c) * sinf(a), ko = sinf(c);
    if (head_order) kf = cosf(a) * cosf(c), ke = sinf(a), ko = cosf(a) * sinf(c);
    return (v3_t){kf * face.x + ke * edge.x + ko * out.x, kf * face.y + ke * edge.y + ko * out.y,
                  kf * face.z + ke * edge.z + ko * out.z};
}

typedef struct {
    wing_light_t right, left;
    float rear;
} lights_t;

// Each sensor sees the bulb by a cosine (lux `sun` at the axle's distance, falling as the inverse square), plus even
// room light, then rounds to the BH1750's 4-lux low-res steps.
static float one_light(v3_t n, v3_t s, float sun, float room) {
    float c = dot(n, s);
    float lux = (c > 0 ? c * sun : 0) + room;
    lux *= 1.0f + noise(0.01f);
    return roundf(lux * 1.2f / 4.0f) * 4.0f / 1.2f;
}

static wing_light_t one_wing(int wing, v3_t s, float wing_deg, float sun, float room) {
    // From this wing's tip to the bulb
    v3_t u = s;
    float near = sun;
    if (bulb_mm > 0.0f) {
        float ty = (wing ? 1.0f : -1.0f) * SENSOR_SPAN_MM;
        v3_t v = {s.x * bulb_mm, s.y * bulb_mm - ty, s.z * bulb_mm};
        float d = sqrtf(dot(v, v));
        u = (v3_t){v.x / d, v.y / d, v.z / d};
        near = sun * (bulb_mm / d) * (bulb_mm / d);
    }
    wing_light_t w;
    for (int i = 0; i < SUN_N; i++) {
        w.lux[i] = one_light(sensor_normal(wing, i, wing_deg), u, near, room);
        w.ok[i] = true;
    }
    return w;
}

static lights_t lights_at(float az, float el, float wing_r, float wing_l, float sun, float room) {
    v3_t s = sun_dir(az, el);
    lights_t l;
    l.right = one_wing(0, s, wing_r, sun, room);
    l.left = one_wing(1, s, wing_l, sun, room);
    l.rear = one_light((v3_t){-1.0f, 0.0f, 0.0f}, s, sun, room);
    return l;
}

static lights_t lights(float sun_angle_from_nose, float sun, float room) {
    return lights_at(sun_angle_from_nose, 0.0f, 0.0f, 0.0f, sun, room);
}

static sun_geom_t geom(void) {
    return sun_geometry(HEAD_TILT_DEG, HEAD_CANT_DEG, DARK_LUX, WING_SENSOR_DARK_LUX);
}

static pointing_cfg_t default_cfg(void) {
    pointing_cfg_t c = {KP_ANGLE, KP_RATE, KI_RATE, MAX_RATE, SEARCH_RATE, LOCK_ENTER_DEG * DEG, LOCK_LEAVE_DEG * DEG,
                        BLEED_RATE, BODY_INERTIA, WHEEL_INERTIA,
                        WHEEL_LIMIT_RPM * RPM_TO_RAD};
    return c;
}

typedef struct {
    float settle_s;     // last moment the error was over 5 degrees
    float final_err;    // degrees
    float worst_after;  // degrees, after settling
    float peak_wheel;   // rpm
    float final_wheel;  // rpm
} run_t;

// sun_drift is rad/s, for a satellite going round the dome.
static wing_cfg_t wing_cfg(void);

// el_deg: the light's height. With it non-zero the wings aim on their sensors too, as on the satellite, through a
// servo that slews 500 deg/s, and the run also reports how far each wing ended from the light's height.
static float wing_end_err;
static run_t fly(float start_deg, float seconds, plant_t p, float sun, float room, float sun_drift, bool quiet,
                 float el_deg) {
    pointing_t ctl;
    pointing_cfg_t cfg = default_cfg();
    pointing_init(&ctl, &cfg);
    wheel_pi_t pi = {WHEEL_KP, WHEEL_KI, 0, false};
    motor_limits_t lim = {VBAT_NOMINAL / 1.732f * 0.95f, MOTOR_OHMS, MOTOR_MAX_AMPS, motor_lambda(MOTOR_KV)};
    float sun_angle = start_deg * DEG, wheel_cmd = 0, volts = 0, speed_est = 0;
    lights_t seen = lights(sun_angle, sun, room);
    sun_geom_t g = geom();
    sun_t est = sun_estimate(&seen.right, &seen.left, seen.rear, &g);
    wing_cfg_t wc = wing_cfg();
    wing_t wings[2];
    float wing_at[2] = {0.0f, 0.0f}; // where the servos really are
    for (int k = 0; k < 2; k++) {
        wing_init(&wings[k], &wc);
        if (el_deg != 0.0f) wing_start_sensed(&wings[k]);
    }
    float gyro_bias = 0.002f;
    run_t r = {0, 0, 0, 0, 0};
    const float dt = 0.0005f;
    long steps = (long)(seconds / dt);
    float out_since = 0;
    for (long i = 0; i < steps; i++) {
        float t = (float)i * dt;
        float err = wrap_pi(sun_angle + sun_drift * t - p.heading);
        if (i % 40 == 0) { // sensors refresh every 20 ms
            seen = lights_at(err, el_deg * DEG, wing_at[0], wing_at[1], sun, room);
            est = sun_estimate(&seen.right, &seen.left, seen.rear, &g);
        }
        if (i % 2 == 0) { // 1 kHz wheel loop
            float rel = p.wheel - p.body;
            float count = roundf(rel * 0.001f / RAD_PER_COUNT) * RAD_PER_COUNT / 0.001f; // encoder steps
            speed_est += 0.2f * (count - speed_est);
            volts = wheel_pi_step(&pi, wheel_cmd, speed_est, 0.001f, &lim);
        }
        if (i % 20 == 0) { // 100 Hz pointing
            float gy = roundf((p.body + gyro_bias + noise(0.004f)) * 57.3f * 131.0f) / (57.3f * 131.0f);
            wheel_cmd = pointing_step(&ctl, &est, gy, 0.01f);
            if (el_deg != 0.0f)
                for (int k = 0; k < 2; k++) {
                    float cmd = wing_step_sensed(&wings[k], est.tilt_ok[k], est.tilt[k] / DEG, 1000.0f, 0.01f);
                    wing_at[k] += fmaxf(-5.0f, fminf(5.0f, cmd - wing_at[k])); // 500 deg/s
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
    wing_end_err = fmaxf(fabsf(wing_at[0] - el_deg), fabsf(wing_at[1] - el_deg));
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
    motor_limits_t lim = {6.0f, 5.0f, 0.5f, motor_lambda(MOTOR_KV)};
    float v = wheel_pi_step(&pi, 200, 0, 0.001f, &lim);
    CHECK(fabsf(v - 2.5f) < 1e-4f, "stationary wheel gets R x Imax, got %f", v);
    v = wheel_pi_step(&pi, 200, 100, 0.001f, &lim);
    CHECK(fabsf(v - (2.5f + 100 * lim.lambda)) < 1e-3f, "room stays above back emf, got %f", v);
    CHECK(pi.limited && pi.integral == 0, "no windup while clamped");
}

static wing_light_t flat(float lux) { // every sensor the same, wing flat
    wing_light_t w;
    for (int i = 0; i < SUN_N; i++) w.lux[i] = lux, w.ok[i] = true;
    return w;
}

// The tilt error a wing at `wing_deg` really has for a light at az, el (deg): the light's angle above the wing's face
// in the plane square to its hinge. Off to the side, a light level with the wing is still a little above its face.
static float true_tilt(float az, float el, float wing_deg) {
    v3_t s = sun_dir(az * DEG, el * DEG);
    float t = wing_deg * DEG;
    return atan2f(-sinf(t) * s.x + cosf(t) * s.z, cosf(t) * s.x + sinf(t) * s.z) / DEG;
}

// The yaw error pointing.h's estimate means for a light at az, el (deg): atan2(sideways part, the rest)
static float want_yaw(float az, float el) {
    v3_t s = sun_dir(az * DEG, el * DEG);
    return atan2f(s.y, sqrtf(s.x * s.x + s.z * s.z)) / DEG;
}

static void test_sun(void) {
    printf("sun angle from the wing sensors (two a wing, canted %.0f deg out)\n", (double)HEAD_CANT_DEG);
    sun_geom_t g = geom();
    srand(1);
    // Wings flat, light level with them: exact for a far light, so only the 4-lux steps and 1 % noise remain (two
    // sensors a wing, the cant's 15 deg turning a small left/right difference into the angle: 2 deg allowed). A bulb
    // 600 or 300 mm away adds its parallax (the nearer tip also sees more): zero stays zero and the sign stays right,
    // the error reads bigger (WING_YAW_GAIN, `set yaw_gain`, can take that back out)
    const float dists[] = {0, 600, 300};
    for (int d = 0; d < 3; d++) {
        bulb_mm = dists[d];
        float worst = 0, at10 = 0;
        for (float a = -60; a <= 60; a += 5)
            for (int k = 0; k < 20; k++) {
                lights_t l = lights_at(a * DEG, 0, 0, 0, 3000, k & 1 ? 200 : 0);
                sun_t s = sun_estimate(&l.right, &l.left, l.rear, &g);
                CHECK(s.view == SUN_AHEAD && s.yaw_ok[0] && s.yaw_ok[1], "%f: not ahead", a);
                float got = s.error / DEG, off = fabsf(got - a);
                worst = fmaxf(worst, off);
                if (a == 10) at10 += got / 20.0f;
                if (!d) CHECK(off < 2.0f, "far light: yaw %.0f read %.1f", a, got);
                else if (a == 0) CHECK(off < 2.0f, "bulb %.0f mm: square on read %.1f", (double)bulb_mm, got);
                else CHECK(got * a > 0 && fabsf(got) > fabsf(a) - 2.0f, "bulb %.0f mm: yaw %.0f read %.1f",
                           (double)bulb_mm, a, got);
            }
        printf("  %s: yaw up to %.1f deg off over +-60; 10 deg reads %.1f\n", d ? (d == 1 ? "bulb 600 mm" : "bulb 300 mm")
               : "far light", worst, at10);
    }
    bulb_mm = 0;
    // The wings at different angles (each aims on its own): the yaw does not care
    for (float a = -40; a <= 40; a += 10) {
        lights_t l = lights_at(a * DEG, 10 * DEG, -10, 35, 3000, 100);
        sun_t s = sun_estimate(&l.right, &l.left, l.rear, &g);
        CHECK(fabsf(s.error / DEG - want_yaw(a, 10)) < 2.5f, "wings at -10 and 35 deg, yaw %.0f read %.1f want %.1f", a,
              s.error / DEG, want_yaw(a, 10));
        CHECK(fabsf(s.tilt[0] / DEG - true_tilt(a, 10, -10)) < 2.0f && fabsf(s.tilt[1] / DEG - true_tilt(a, 10, 35)) < 2.0f,
              "wings at -10 and 35 deg, yaw %.0f: tilts %.1f %.1f want %.1f %.1f", a, s.tilt[0] / DEG, s.tilt[1] / DEG,
              true_tilt(a, 10, -10), true_tilt(a, 10, 35));
    }
    // Tilt: light straight ahead in yaw, above or below the flat wings (two sensors with 1 % noise each: 2 deg allowed)
    for (float e = -50; e <= 50; e += 5) {
        lights_t l = lights_at(0, e * DEG, 0, 0, 3000, 100);
        sun_t s = sun_estimate(&l.right, &l.left, l.rear, &g);
        for (int w = 0; w < 2; w++)
            CHECK(s.tilt_ok[w] && fabsf(s.tilt[w] / DEG - e) < 2.0f, "tilt %.0f: wing %d read %.1f", e, w, s.tilt[w] / DEG);
        // one reading, 1 % noise a sensor: the far-off tilt's V^2 term adds to it
        CHECK(fabsf(s.error / DEG) < 3.0f + 0.05f * fabsf(e), "tilt %.0f: yaw read %.1f", e, s.error / DEG);
    }
    // Wings turned to a light 30 deg up and off to one side: the yaw reads the light's sideways angle (a little under
    // the heading error, which only slows the turn), each wing's tilt is exact in its own frame with the cant's share
    // taken out
    for (float a = -50; a <= 50; a += 10) {
        lights_t l = lights_at(a * DEG, 30 * DEG, 30, 30, 3000, 100);
        sun_t s = sun_estimate(&l.right, &l.left, l.rear, &g);
        CHECK(fabsf(s.error / DEG - want_yaw(a, 30)) < 2.5f, "yaw %.0f with the light 30 deg up read %.1f, want %.1f", a,
              s.error / DEG, want_yaw(a, 30));
        // in the wing's own frame the light is still a little above the face when off to the side (30 deg up, 50 deg
        // across: about 7 deg): that is the true tilt error for a wing that can only turn about its hinge. Two sensors
        // with 1 % noise each, the light oblique to them: about 1 deg of noise, so 2.5 deg allowed
        float want = true_tilt(a, 30, 30);
        for (int w = 0; w < 2; w++)
            CHECK(s.tilt_ok[w] && fabsf(s.tilt[w] / DEG - want) < 2.5f, "yaw %.0f, wings on the light: wing %d tilt "
                  "%.1f, want %.1f", a, w, s.tilt[w] / DEG, want);
    }
    // A wing turned 20 deg below the light sees +20 deg of tilt error, the other wing on the light sees 0
    lights_t l = lights_at(0, 25 * DEG, 5, 25, 3000, 100);
    sun_t s = sun_estimate(&l.right, &l.left, l.rear, &g);
    CHECK(fabsf(s.tilt[0] / DEG - 20) < 2.0f && fabsf(s.tilt[1] / DEG) < 2.0f, "per-wing tilt %.1f %.1f",
          s.tilt[0] / DEG, s.tilt[1] / DEG);
    // Out to the side: the estimate saturates but keeps its sign, so the body still turns the right way. Past 90 deg
    // the outward cant lets the near wing see the bulb to about 105 deg (ahead or behind, whichever of it and the rear
    // reads more), so the side is still known. Past that no wing sees it: never the wrong side, and the search turns
    // anticlockwise
    for (bulb_mm = 0; bulb_mm <= 600; bulb_mm += 600)
        for (float a = 60; a <= 120; a += 5) {
            lights_t r = lights_at(a * DEG, 0, 0, 0, 3000, 100), lf = lights_at(-a * DEG, 0, 0, 0, 3000, 100);
            sun_t sr = sun_estimate(&r.right, &r.left, r.rear, &g), sl = sun_estimate(&lf.right, &lf.left, lf.rear, &g);
            if (a < 90) {
                CHECK(sr.error > 45 * DEG && sr.view == SUN_AHEAD, "light %.0f deg left read %.1f, view %d", a,
                      sr.error / DEG, sr.view);
                CHECK(sl.error < -45 * DEG && sl.view == SUN_AHEAD, "light %.0f deg right read %.1f, view %d", a,
                      sl.error / DEG, sl.view);
            } else if (a <= 100) {
                CHECK(sr.error > 45 * DEG && sr.view != SUN_NONE, "light %.0f deg left read %.1f, view %d", a,
                      sr.error / DEG, sr.view);
                CHECK(sl.error < -45 * DEG && sl.view != SUN_NONE, "light %.0f deg right read %.1f, view %d", a,
                      sl.error / DEG, sl.view);
            } else {
                CHECK(sr.error >= 0 && sr.view != SUN_AHEAD, "light %.0f deg left read %.1f, view %d", a, sr.error / DEG,
                      sr.view);
                CHECK(sl.error <= 0 && sl.view != SUN_AHEAD, "light %.0f deg right read %.1f, view %d", a,
                      sl.error / DEG, sl.view);
            }
        }
    bulb_mm = 0;
    wing_light_t dim = flat(10);
    CHECK(sun_estimate(&dim, &dim, 9, &g).view == SUN_NONE, "dark room");
    wing_light_t room = flat(300);
    CHECK(sun_estimate(&room, &room, 300, &g).view == SUN_NONE, "bright room, no bulb: nothing to lock on");
    // Behind: the rear sensor reads most; never the wrong side, and no tilt
    for (float a = 120; a <= 175; a += 15) {
        lights_t bl = lights_at(a * DEG, 0, 0, 0, 3000, 100), br = lights_at(-a * DEG, 0, 0, 0, 3000, 100);
        sun_t sb = sun_estimate(&bl.right, &bl.left, bl.rear, &g);
        CHECK(sb.view == SUN_BEHIND && sb.error >= 0 && !sb.tilt_ok[0] && !sb.tilt_ok[1], "behind, %.0f left", a);
        sb = sun_estimate(&br.right, &br.left, br.rear, &g);
        CHECK(sb.view == SUN_BEHIND && sb.error <= 0, "behind, %.0f right", a);
    }
    wing_light_t lb = flat(800), rb = flat(100);
    CHECK(sun_estimate(&rb, &lb, 2000, &g).error > 0, "behind, left brighter");
    CHECK(sun_estimate(&lb, &rb, 2000, &g).error < 0, "behind, right brighter");

    // Dropouts. One sensor gone on a wing aimed at the light: no tilt from that wing (it tracks on power), the yaw
    // carries on roughly from the sensor left
    for (int w = 0; w < 2; w++)
        for (int i = 0; i < SUN_N; i++)
            for (float a = -30; a <= 30; a += 30) {
                lights_t d = lights_at(a * DEG, 15 * DEG, 15, 15, 3000, 100);
                (w ? &d.left : &d.right)->ok[i] = false;
                sun_t sd = sun_estimate(&d.right, &d.left, d.rear, &g);
                CHECK(sd.yaw_ok[w] && fabsf(sd.error / DEG - want_yaw(a, 15)) < 0.2f * fabsf(a) + 3.0f, "wing %d sensor "
                      "%d out: yaw %.0f read %.1f", w, i, a, sd.error / DEG);
                CHECK(!sd.tilt_ok[w] && sd.tilt_ok[!w], "wing %d sensor %d out: still aiming on it", w, i);
            }
    // A wing whose sensors all failed: no yaw at all (`point` stops), the other wing still aims
    lights_t f = lights_at(10 * DEG, 10 * DEG, 0, 0, 3000, 100);
    for (int i = 0; i < SUN_N; i++) f.left.ok[i] = false;
    sun_t sf = sun_estimate(&f.right, &f.left, f.rear, &g);
    CHECK(sf.tilt_ok[0] && !sf.tilt_ok[1] && !sf.yaw_ok[1] && sf.error == 0.0f, "failed left wing sensors still trusted");
    // Gain mismatch: one wing reading 5 % high turns into a yaw offset, which `cal`'s gains take back out
    lights_t m = lights_at(0, 0, 0, 0, 3000, 100);
    for (int i = 0; i < SUN_N; i++) m.left.lux[i] *= 1.05f;
    sun_t sm = sun_estimate(&m.right, &m.left, m.rear, &g);
    printf("  left wing 5 %% high: %.1f deg of yaw\n", sm.error / DEG);
    CHECK(sm.error / DEG > 1.0f, "a 5 %% gain error shows (%.2f)", sm.error / DEG);
    for (int i = 0; i < SUN_N; i++) m.left.lux[i] /= 1.05f;
    sm = sun_estimate(&m.right, &m.left, m.rear, &g);
    CHECK(fabsf(sm.error / DEG) < 2.0f, "gain corrected (%.2f)", sm.error / DEG);
    // Heads printed with the other order of rotations: still steers the right way and settles within a few degrees
    head_order = 1;
    for (float a = -40; a <= 40; a += 20) {
        lights_t o = lights_at(a * DEG, 20 * DEG, 20, 20, 3000, 100);
        sun_t so = sun_estimate(&o.right, &o.left, o.rear, &g);
        CHECK(fabsf(so.error / DEG - want_yaw(a, 20)) < 0.15f * fabsf(a) + 1.5f &&
              fabsf(so.tilt[0] / DEG - true_tilt(a, 20, 20)) < 3.0f, "other head order, yaw %.0f read %.1f, tilt %.1f", a,
              so.error / DEG, so.tilt[0] / DEG);
    }
    head_order = 0;
    bulb_mm = 600.0f;
}

static void report(const char *name, run_t r) {
    printf("  %-36s settled %5.1f s  final err %6.2f deg  peak wheel %5.0f rpm  final wheel %6.0f rpm\n", name, r.settle_s,
           r.final_err, r.peak_wheel, r.final_wheel);
}

typedef struct {
    const char *name;
    float start, seconds, scale_i, drag, ohms, sun, room, drift;
    float settle_limit, err_limit;
    float el; // light's height, deg: with it set, the wings aim on their sensors during the run
} scenario_t;

static const scenario_t scenarios[] = {
    {"sealed, 60 deg", 60, 40, 1, 1, 5, 3000, 100, 0, 8, 4, 0},
        {"sealed, -90 deg", -90, 40, 1, 1, 5, 3000, 100, 0, 8, 4, 0},
    {"seals out, 60 deg", 60, 40, 1, 0.2f, 5, 3000, 100, 0, 8, 4, 0},
    {"seals out, -90 deg", -90, 40, 1, 0.2f, 5, 3000, 100, 0, 8, 4, 0},
    {"seals out, sun behind", 170, 60, 1, 0.2f, 5, 3000, 100, 0, 15, 4, 0},
    // Sealed bearings eat wheel speed the whole turn: the wheel reaches its unload limit 25 deg short and has to bleed
    // down before finishing, about 21 s on the 3S pack. (On v1's 2S pack the motor ran out of voltage first: 28 s.)
    {"sealed, sun behind", 170, 60, 1, 1, 5, 3000, 100, 0, 25, 4, 0},
    // Behind on the right: no wing sees it, so the search goes the long way round, anticlockwise
    {"seals out, behind on the right", -150, 60, 1, 0.2f, 5, 3000, 100, 0, 25, 4, 0},
    {"sealed, behind on the right", -150, 60, 1, 1, 5, 3000, 100, 0, 40, 4, 0},
    {"seals out, sun moves 3 deg/s", 10, 60, 1, 0.2f, 5, 3000, 100, 0.05f, 8, 6, 0},
    {"sealed, sun moves 0.5 deg/s", 10, 120, 1, 1, 5, 3000, 100, 0.0087f, 8, 6, 0},
    {"body inertia +50 %", 60, 40, 1.5f, 1, 5, 3000, 100, 0, 10, 4, 0},
    {"body inertia -40 %", 60, 40, 0.6f, 1, 5, 3000, 100, 0, 10, 4, 0},
    {"bearings 50 % stiffer", 60, 40, 1, 1.5f, 5, 3000, 100, 0, 10, 4, 0},
    {"bearings 20 x looser", 60, 40, 1, 0.05f, 5, 3000, 100, 0, 10, 4, 0},
    {"motor R 2.5 ohm", 60, 40, 1, 1, 2.5f, 3000, 100, 0, 10, 4, 0},
    {"motor R 10 ohm", 60, 40, 1, 1, 10, 3000, 100, 0, 10, 4, 0},
    {"weak bulb, bright room", 60, 40, 1, 1, 5, 300, 100, 0, 10, 4, 0},
    // v2: the light above the satellite; the wings aim up at it on their own sensors while the body turns
    {"light 30 deg up, wings aim", 60, 40, 1, 1, 5, 3000, 100, 0, 10, 4, 30},
    {"light 45 deg up, seals out, -90", -90, 40, 1, 0.2f, 5, 3000, 100, 0, 10, 4, 45},
    {"light 20 deg down, behind", 170, 60, 1, 0.2f, 5, 3000, 100, 0, 15, 4, -20},
};

static void test_closed_loop(void) {
    printf("closed loop on the Studio plant. Firmware numbers stay fixed, the plant changes\n");
    for (size_t i = 0; i < sizeof scenarios / sizeof scenarios[0]; i++) {
        const scenario_t *c = &scenarios[i];
        for (int seed = 0; seed < 5; seed++) {
            srand(4760 + (unsigned)seed * 17);
            run_t r = fly(c->start, c->seconds, plant(c->scale_i, c->drag, c->ohms), c->sun, c->room, c->drift, false,
                          c->el);
            if (seed == 0) report(c->name, r);
            if (c->el != 0.0f) {
                if (seed == 0) printf("  %-36s wings ended %.1f deg from the light's height\n", "", wing_end_err);
                CHECK(wing_end_err < 3.0f, "%s seed %d: wings %.1f deg off the light's height", c->name, seed, wing_end_err);
            }
            CHECK(r.settle_s < c->settle_limit, "%s seed %d settled at %.1f s", c->name, seed, r.settle_s);
            CHECK(fabsf(r.final_err) < c->err_limit, "%s seed %d ended %.1f deg off", c->name, seed, r.final_err);
            CHECK(r.peak_wheel < 2300, "%s seed %d wheel hit %.0f rpm", c->name, seed, r.peak_wheel);
        }
    }
    // v2: the bulb's distance does not matter to the estimate: a far light, and one close up. Sealed, from 60 deg
    const float dists[] = {0, 300};
    for (int i = 0; i < 2; i++) {
        bulb_mm = dists[i];
        for (int seed = 0; seed < 5; seed++) {
            srand(4760 + (unsigned)seed * 17);
            run_t r = fly(60, 40, plant(1, 1, 5), 3000, 100, 0, false, 0);
            const char *name = i ? "bulb 300 mm away" : "far light";
            if (seed == 0) report(name, r);
            CHECK(r.settle_s < 8.0f, "%s seed %d settled at %.1f s", name, seed, r.settle_s);
            CHECK(fabsf(r.final_err) < 4.0f, "%s seed %d ended %.1f deg off", name, seed, r.final_err);
            CHECK(r.peak_wheel < 2300, "%s seed %d wheel hit %.0f rpm", name, seed, r.peak_wheel);
        }
    }
    bulb_mm = 600.0f;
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
                        .noise = WING_NOISE, .aim_gain = WING_AIM_GAIN, .aim_period_s = WING_AIM_PERIOD_S,
                        .aim_deadband_deg = WING_AIM_DEADBAND_DEG, .fallback_s = WING_FALLBACK_S};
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
    }
}

// v2: a wing aiming on its own two sensors, which read the light's height above the wing's face with a little noise.
// `ok_from`..`ok_to` is when the sensors work; `peak_uw` is what the cells make facing the light.
typedef struct {
    float err_after;   // mean |wing - light| over the window, deg
    float travel;      // deg commanded over the window
    wing_state_t state_end;
} aim_run_t;

static aim_run_t fly_aim(float light, float seconds, float bad_from, float bad_to, float peak_uw, float win_from,
                         float win_to) {
    wing_cfg_t cfg = wing_cfg();
    wing_t w;
    wing_init(&w, &cfg);
    wing_start_sensed(&w);
    float actual = 0.0f, dt = 1.0f / POINT_HZ, sum = 0.0f, travel = 0.0f, last = 0.0f;
    int n = 0;
    for (float t = 0.0f; t < seconds; t += dt) {
        bool ok = !(t >= bad_from && t < bad_to);
        float p = peak_uw * fmaxf(0.0f, cosf((actual - light) * DEG)) + noise(0.005f * peak_uw);
        float cmd = wing_step_sensed(&w, ok, light - actual + noise(0.3f), fmaxf(p, 0.0f), dt);
        actual += fmaxf(-5.0f, fminf(5.0f, cmd - actual));
        if (t >= win_from && t < win_to) {
            sum += fabsf(actual - light);
            n++;
            travel += fabsf(cmd - last);
        }
        last = cmd;
    }
    return (aim_run_t){n ? sum / (float)n : 0.0f, travel, w.state};
}

static void test_wing_aim(void) {
    printf("solar wings: aiming on the wing's own light sensors, and falling back to power\n");
    for (int seed = 0; seed < 5; seed++) {
        srand(4760 + (unsigned)seed * 7);
        const float lights_at_deg[] = {40.0f, -35.0f, 70.0f};
        for (size_t i = 0; i < 3; i++) {
            float L = lights_at_deg[i];
            aim_run_t r = fly_aim(L, 10.0f, 99.0f, 99.0f, 500.0f, 2.0f, 10.0f);
            if (seed == 0) printf("  light at %+3.0f deg: mean off %.2f deg from 2 s on, %.0f deg of servo travel\n", L,
                                  r.err_after, r.travel);
            CHECK(r.err_after < 1.5f && r.state_end == WING_AIM, "seed %d light %.0f: aimed %.1f deg off", seed, L,
                  r.err_after);
            CHECK(r.travel < 60.0f, "seed %d light %.0f: servo kept moving (%.0f deg)", seed, L, r.travel);
        }
        // A hand over the sensors for 0.3 s: holds, keeps aiming afterwards
        aim_run_t blip = fly_aim(30.0f, 6.0f, 3.0f, 3.3f, 500.0f, 3.0f, 6.0f);
        CHECK(blip.err_after < 1.5f && blip.state_end == WING_AIM, "seed %d: short dropout %.1f deg off", seed,
              blip.err_after);
        // Sensors dead from 5 s with the cells lit: power tracking from where it was
        aim_run_t fb = fly_aim(30.0f, 40.0f, 5.0f, 99.0f, 500.0f, 20.0f, 40.0f);
        if (seed == 0) printf("  sensors dead from 5 s: power tracking, mean off %.1f deg\n", fb.err_after);
        CHECK(fb.state_end == WING_TRACK && fb.err_after < 8.0f, "seed %d: fallback state %d, %.1f deg off", seed,
              fb.state_end, fb.err_after);
        // ... and back to aiming when they read again
        aim_run_t back = fly_aim(30.0f, 25.0f, 5.0f, 15.0f, 500.0f, 17.0f, 25.0f);
        CHECK(back.state_end == WING_AIM && back.err_after < 1.5f, "seed %d: after the sensors came back, state %d, "
              "%.1f deg off", seed, back.state_end, back.err_after);
        // Sensors unusable and the cells dark (sun behind, lamp off): hold still
        aim_run_t dark = fly_aim(30.0f, 20.0f, 3.0f, 99.0f, WING_DARK_UW * 0.5f, 10.0f, 20.0f);
        CHECK(dark.state_end == WING_DARK && dark.travel < 0.01f, "seed %d: dark, state %d, moved %.1f deg", seed,
              dark.state_end, dark.travel);
    }
}

static void test_vbatt(void) {
    printf("virtual battery\n");
    vbatt_t b;
    vbatt_init(&b, VBATT_CAPACITY_J, VBATT_LOAD_W, 0.0f);
    CHECK(vbatt_pct(&b) == 0.0f, "starts empty");
    // 1 V on each wing across 22 ohm: 90.9 mW in, less the load, for 60 s
    for (int i = 0; i < 6000; i++) vbatt_step(&b, 1.0f, 1.0f, WING_LOAD_OHMS, 0.01f);
    float want = (2.0f / WING_LOAD_OHMS - VBATT_LOAD_W) * 60.0f;
    CHECK(fabsf(b.energy_j - want) < 0.01f, "60 s at 1 V: %.3f J, want %.3f", b.energy_j, want);
    CHECK(fabsf(b.in_w - 2.0f / WING_LOAD_OHMS) < 1e-5f && vbatt_charging(&b), "power in %.4f W", b.in_w);
    // Long enough to fill: clamps at 100 %, and no longer counts as charging
    for (int i = 0; i < 60000; i++) vbatt_step(&b, 1.0f, 1.0f, WING_LOAD_OHMS, 0.01f);
    CHECK(vbatt_pct(&b) == 100.0f && !vbatt_charging(&b), "full: %.1f %%", vbatt_pct(&b));
    // How long the default fills from empty at 30 mW, which is about what a halogen bulb gives (README)
    vbatt_init(&b, VBATT_CAPACITY_J, VBATT_LOAD_W, 0.0f);
    float v30 = sqrtf(0.015f * WING_LOAD_OHMS), t = 0.0f;
    while (vbatt_pct(&b) < 100.0f && t < 3600.0f) vbatt_step(&b, v30, v30, WING_LOAD_OHMS, 0.1f), t += 0.1f;
    printf("  empty to full at 30 mW: %.0f s; full to empty in the dark: %.0f s\n", t, VBATT_CAPACITY_J / VBATT_LOAD_W);
    CHECK(t > 60.0f && t < 600.0f, "fills in %.0f s at 30 mW: should be minutes", t);
    // In the dark the load drains it, down to 0 and no further
    for (int i = 0; i < 100000; i++) vbatt_step(&b, 0.0f, 0.0f, WING_LOAD_OHMS, 0.1f);
    CHECK(vbatt_pct(&b) == 0.0f && b.net_w < 0.0f, "dark: %.1f %%", vbatt_pct(&b));
    vbatt_set_pct(&b, 150.0f);
    CHECK(vbatt_pct(&b) == 100.0f, "set past full clamps");
    vbatt_set_pct(&b, 40.0f);
    CHECK(fabsf(vbatt_pct(&b) - 40.0f) < 1e-3f, "set 40 %%");
}

// --- cal and id, on the same plant ---------------------------------------------------------------------------
// A wheel speed step under the firmware's own wheel loop, recorded at 100 Hz the way calib.c records it: the
// encoder's speed (relative to the body) and the gyro (with its noise and steps). Afterwards the wheel is held at the
// new speed while the body coasts to a stop on the stand's drag.
#define TRACE_N 1000
static float tr_t[TRACE_N], tr_rel[TRACE_N], tr_body[TRACE_N], tr_angle[TRACE_N];

// down_s > 0: the wheel goes back to 0 at that time (the cal pulse)
static int record_step(plant_t p, float step_rpm, float seconds, float down_s) {
    wheel_pi_t pi = {WHEEL_KP, WHEEL_KI, 0, false};
    motor_limits_t lim = {VBAT_NOMINAL / 1.732f * 0.95f, MOTOR_OHMS, MOTOR_MAX_AMPS, motor_lambda(MOTOR_KV)};
    const float dt = 0.0005f;
    float speed_est = 0, volts = 0, target = 0;
    int n = 0;
    for (long i = 0; i < (long)(seconds / dt) && n < TRACE_N; i++) {
        float t = (float)i * dt;
        target = t >= 0.5f && (down_s <= 0.0f || t < down_s) ? step_rpm * RPM_TO_RAD : 0.0f;
        if (i % 2 == 0) {
            float rel = p.wheel - p.body;
            float count = roundf(rel * 0.001f / RAD_PER_COUNT) * RAD_PER_COUNT / 0.001f;
            speed_est += 0.2f * (count - speed_est);
            volts = wheel_pi_step(&pi, target, speed_est, 0.001f, &lim);
        }
        if (i % 20 == 0) {
            tr_t[n] = t;
            tr_rel[n] = speed_est;
            tr_body[n] = roundf((p.body + noise(0.004f)) * 57.3f * 131.0f) / (57.3f * 131.0f);
            tr_angle[n] = p.heading;
            n++;
        }
        plant_step(&p, volts, dt);
    }
    return n;
}

static void test_ident(void) {
    printf("cal and id maths, on the plant\n");
    float sign, scale;
    // The gyro reads 7 % low and backwards (as v1's did): the compass's turn gives both back
    CHECK(ident_gyro_from_turn(-1.0f / 1.0764f, 1.0f, 0.2f, &sign, &scale) && sign == -1.0f &&
          fabsf(scale - 1.0764f) < 1e-4f, "gyro sign %.0f scale %.4f", sign, scale);
    CHECK(!ident_gyro_from_turn(0.05f, 0.05f, 0.2f, &sign, &scale), "too small a turn is refused");
    CHECK(ident_wheel_sign(50.0f, -0.5f, 5.0f, 0.1f) == 1.0f, "encoder up, body clockwise: wheel anticlockwise is up");
    CHECK(ident_wheel_sign(50.0f, 0.5f, 5.0f, 0.1f) == -1.0f, "encoder up, body anticlockwise: WHEEL_SIGN -1");
    CHECK(ident_wheel_sign(1.0f, 0.5f, 5.0f, 0.1f) == 0.0f, "too small to tell");

    // A calibration pulse on the plant: the body's turn by the gyro (raw) and by its true heading agree
    srand(77);
    for (int k = 0; k < 2; k++) {
        float drag = k ? 0.2f : 1.0f;
        int n = record_step(plant(1, drag, MOTOR_OHMS), CAL_PULSE_RPM, 3.0f, 0.5f + CAL_PULSE_MS / 1000.0f + 0.3f);
        float gyro_turn = 0;
        for (int i = 1; i < n; i++) gyro_turn += tr_body[i] * (tr_t[i] - tr_t[i - 1]);
        float truth = tr_angle[n - 1] - tr_angle[0];
        bool ok = ident_gyro_from_turn(gyro_turn, truth, 5 * DEG, &sign, &scale);
        printf("  cal pulse, %s: body turned %.1f deg, gyro says %.1f deg\n", k ? "seals out" : "sealed", truth / DEG,
               gyro_turn / DEG);
        CHECK(ok && sign == 1.0f && fabsf(scale - 1.0f) < 0.03f, "pulse %d: sign %.0f scale %.3f", k, sign, scale);
        int top = 0; // the wheel's fastest, as calib.c takes it
        for (int i = 0; i < n; i++)
            if (fabsf(tr_rel[i]) > fabsf(tr_rel[top])) top = i;
        CHECK(ident_wheel_sign(tr_rel[top] - tr_rel[0], truth, 5.0f, 2 * DEG) == 1.0f, "pulse %d: wheel sign", k);
    }

    // id inertia: J_body back from a step, whatever the inertia and the drag
    const float scales[] = {1.0f, 1.5f, 0.6f}, drags[] = {1.0f, 0.2f};
    for (int a = 0; a < 3; a++)
        for (int d = 0; d < 2; d++) {
            int n = record_step(plant(scales[a], drags[d], MOTOR_OHMS), ID_STEP_RPM, 6.0f, 0.0f);
            inertia_fit_t f;
            bool ok = ident_inertia_fit(tr_t, tr_rel, tr_body, n, 50, WHEEL_INERTIA, ID_STILL_RAD_S, &f);
            float truth = (float)PLANT_BODY_INERTIA * scales[a];
            printf("  id inertia, J x%.1f, drag x%.1f: J_body %.3g (true %.3g, drag-free sum %.3g), drag %.2f mN m "
                   "(true %.2f), %d samples\n", scales[a], drags[d], f.j_body, truth, f.simple, f.coulomb * 1e3f,
                   4.0f * drags[d], f.used);
            CHECK(ok && fabsf(f.j_body / truth - 1.0f) < 0.10f, "inertia x%.1f drag x%.1f: %.3g vs %.3g", scales[a],
                  drags[d], f.j_body, truth);
        }

    // id drag: the coast after the step, wheel held, body and wheel slowing together
    for (int d = 0; d < 2; d++) {
        int n = record_step(plant(1, drags[d], MOTOR_OHMS), ID_DRAG_RPM, 8.0f, 0.0f);
        int peak = 0;
        for (int i = 0; i < n; i++)
            if (fabsf(tr_body[i]) > fabsf(tr_body[peak])) peak = i;
        int from = peak + 20; // a little after the spin-up, as calib.c does
        drag_fit_t f;
        bool ok = ident_drag_fit(tr_t + from, tr_rel + from, tr_body + from, n - from, BODY_INERTIA, WHEEL_INERTIA,
                                 ID_STILL_RAD_S, &f);
        printf("  id drag, drag x%.1f: coulomb %.2f mN m (true %.2f), viscous %.2g (true 1e-06), r2 %.2f, %d samples\n",
               drags[d], f.coulomb * 1e3f, 4.0f * drags[d], f.viscous, f.r2, f.used);
        CHECK(ok && fabsf(f.coulomb / (0.004f * drags[d]) - 1.0f) < 0.15f, "drag x%.1f: coulomb %.4f", drags[d],
              f.coulomb);
    }
}

// --- v2: two eye screens ---------------------------------------------------------------------------------
static int pixels(const uint8_t *f, int x0, int x1, float *mean_x) {
    int n = 0;
    float sx = 0;
    for (int p = 0; p < 8; p++)
        for (int x = x0; x < x1; x++)
            for (int b = 0; b < 8; b++)
                if ((f[p * 128 + x] >> b) & 1) n++, sx += (float)x;
    if (mean_x) *mean_x = n ? sx / (float)n : -1;
    return n;
}

static uint8_t fake_screen[2][SCREEN_BYTES];
static int fake_bytes, fake_fail;
static bool fake_send(int screen, int page, int col, const uint8_t *data, int n) {
    CHECK(col >= 0 && n > 0 && col + n <= 128 && page >= 0 && page < 8, "send %d %d %d", page, col, n);
    fake_bytes += n;
    if (fake_fail) return false;
    memcpy(&fake_screen[screen][page * 128 + col], data, (size_t)n);
    return true;
}

static void test_screens(void) {
    printf("two eye screens\n");
    static uint8_t face[EYES_FRAME_BYTES], left[SCREEN_BYTES], right[SCREEN_BYTES];
    // Nina's eyes, every mood, looking left, ahead and right, settled and mid-blink: nothing lost in the split, one
    // eye on each screen, centred within a few columns when looking ahead
    int worst_off = 0;
    for (int m = 0; m < MOOD_COUNT; m++)
        for (int g = -1; g <= 1; g++) {
            eyes_reset();
            for (uint32_t ms = 0; ms <= 6000; ms += 80) {
                eyes_draw(face, (mood_t)m, (float)g, ms);
                screens_split(face, left, right);
                float lx, rx;
                int nf = pixels(face, 0, 128, 0), nl = pixels(left, 0, 128, &lx), nr = pixels(right, 0, 128, &rx);
                CHECK(nl + nr == nf, "mood %d gaze %d at %u ms: %d + %d pixels of %d", m, g, ms, nl, nr, nf);
                if (nf > 200) CHECK(nl > 0 && nr > 0, "mood %d gaze %d: an empty screen", m, g);
                if (g == 0 && nl > 200 && nr > 200 && m != MOOD_SEARCH && m != MOOD_IDLE) {
                    int off = (int)fmaxf(fabsf(lx - 63.5f), fabsf(rx - 63.5f));
                    if (off > worst_off) worst_off = off;
                }
            }
        }
    printf("  eyes split: worst centring %d columns off the screens' middle (looking ahead)\n", worst_off);
    CHECK(worst_off <= 8, "eyes %d columns off centre", worst_off);

    // Sending: a whole new frame goes out within the budget a call, in at most 16 calls; an unchanged frame sends
    // nothing; a failed write is tried again
    screens_tx_t tx;
    memset(&tx, 0, sizeof tx);
    screens_forget(&tx, 0);
    screens_forget(&tx, 1);
    memset(fake_screen, 0x33, sizeof fake_screen);
    const uint8_t *const target[2] = {left, right};
    int calls = 0;
    bool done = false;
    while (!done && calls < 40) {
        fake_bytes = 0;
        done = screens_send(&tx, target, 128, fake_send);
        CHECK(fake_bytes <= 128, "%d bytes in one call", fake_bytes);
        calls++;
    }
    CHECK(done && calls <= 16 && !memcmp(fake_screen[0], left, SCREEN_BYTES) && !memcmp(fake_screen[1], right, SCREEN_BYTES),
          "first frame: %d calls", calls);
    fake_bytes = 0;
    CHECK(screens_send(&tx, target, 128, fake_send) && fake_bytes == 0, "unchanged frame sent %d bytes", fake_bytes);
    // A blink: only the changed columns go
    int total = 0;
    eyes_reset();
    for (uint32_t ms = 0; ms <= 8000; ms += 80) {
        eyes_draw(face, MOOD_IDLE, 0, ms);
        screens_split(face, left, right);
        for (int k = 0; k < 6 && !screens_send(&tx, target, 128, fake_send); k++) {
        }
        total += fake_bytes;
        fake_bytes = 0;
        CHECK(!memcmp(fake_screen[0], left, SCREEN_BYTES) && !memcmp(fake_screen[1], right, SCREEN_BYTES),
              "idle eyes at %u ms not all out in 6 ticks", ms);
    }
    printf("  idle eyes for 8 s: %d bytes sent, %.0f a frame (a full frame for both screens is 2048)\n", total,
           (float)total / 100.0f);
    CHECK(total < 100 * 2048 / 2, "idle eyes cost %d bytes", total);
    memset(left, 0xFF, 128);
    fake_fail = 1;
    CHECK(!screens_send(&tx, target, 128, fake_send), "failed write counted as sent");
    fake_fail = 0;
    CHECK(screens_send(&tx, target, 128, fake_send) && !memcmp(fake_screen[0], left, SCREEN_BYTES), "retried");
}

// --- v2 portrait: each screen stands on end, header toward the other eye ------------------------------------------
static bool pbit(const uint8_t *f, int w, int x, int y) {
    return (f[(y / 8) * w + x] >> (y & 7)) & 1;
}

static int count_bits(const uint8_t *f) {
    int n = 0;
    for (int i = 0; i < SCREEN_BYTES; i++)
        for (int b = 0; b < 8; b++) n += (f[i] >> b) & 1;
    return n;
}

static void test_portrait(void) {
    printf("portrait eye screens\n");
    static uint8_t p[SCREEN_BYTES], n[SCREEN_BYTES];
    // One lit viewer pixel at each corner lands on the module pixel the mounting says (screens.c to_module):
    // left u = y, v = 63 - x; right u = 127 - y, v = x; flipped, both turned 180 degrees
    const int cx[4] = {0, SCREEN_PW - 1, 0, SCREEN_PW - 1}, cy[4] = {0, 0, SCREEN_PH - 1, SCREEN_PH - 1};
    for (int s = 0; s < 2; s++)
        for (int k = 0; k < 4; k++)
            for (int flip = 0; flip < 2; flip++) {
                memset(p, 0, sizeof p);
                p[(cy[k] / 8) * SCREEN_PW + cx[k]] = (uint8_t)(1u << (cy[k] & 7));
                screens_to_native(s, p, n, flip);
                int u = s == SCREEN_LEFT ? cy[k] : 127 - cy[k], v = s == SCREEN_LEFT ? 63 - cx[k] : cx[k];
                if (flip) u = 127 - u, v = 63 - v;
                CHECK(count_bits(n) == 1 && pbit(n, 128, u, v), "screen %d corner (%d, %d) flip %d: not at module (%d, %d)",
                      s, cx[k], cy[k], flip, u, v);
            }
    // The left screen's viewer top (y 0) is its module's column 0 (header edge toward the viewer's right); the right
    // screen's viewer top is its module's column 127
    memset(p, 0, sizeof p);
    for (int x = 0; x < SCREEN_PW; x++) p[x] |= 1; // the top row
    screens_to_native(SCREEN_LEFT, p, n, false);
    CHECK(n[0] == 0xFF && n[7 * 128] == 0xFF && count_bits(n) == 64, "left top row not module column 0");
    screens_to_native(SCREEN_RIGHT, p, n, false);
    CHECK(n[127] == 0xFF && n[7 * 128 + 127] == 0xFF && count_bits(n) == 64, "right top row not module column 127");

    // Nina's eyes, every mood, looking left, ahead and right, settled and mid-blink: nothing falls outside the 64
    // columns each screen shows, the stretch doubles every pixel, and turning to the module loses none
    static uint8_t face[EYES_FRAME_BYTES], sl[SCREEN_BYTES], sr[SCREEN_BYTES], pl[SCREEN_BYTES], pr[SCREEN_BYTES];
    int lost = 0, worst_off = 0, short_eyes = 0;
    for (int m = 0; m < MOOD_COUNT; m++)
        for (int g = -1; g <= 1; g++) {
            eyes_reset();
            for (uint32_t ms = 0; ms <= 6000; ms += 80) {
                eyes_draw(face, (mood_t)m, (float)g, ms);
                screens_split(face, sl, sr);
                screens_portrait(SCREEN_LEFT, sl, pl);
                screens_portrait(SCREEN_RIGHT, sr, pr);
                int nl = count_bits(sl), nr = count_bits(sr);
                if (count_bits(pl) != 2 * nl || count_bits(pr) != 2 * nr) lost++;
                screens_to_native(SCREEN_LEFT, pl, n, false);
                CHECK(count_bits(n) == count_bits(pl), "left: pixels lost turning to the module");
                screens_to_native(SCREEN_RIGHT, pr, n, true);
                CHECK(count_bits(n) == count_bits(pr), "right (flipped): pixels lost turning to the module");
                if (g == 0 && ms == 1200 && m != MOOD_IDLE && m != MOOD_SEARCH) {
                    for (int s = 0; s < 2; s++) {
                        const uint8_t *f = s ? pr : pl;
                        int x0 = 99, x1 = -1, y0 = 999, y1 = -1;
                        for (int y = 0; y < SCREEN_PH; y++)
                            for (int x = 0; x < SCREEN_PW; x++)
                                if (pbit(f, SCREEN_PW, x, y)) {
                                    if (x < x0) x0 = x;
                                    if (x > x1) x1 = x;
                                    if (y < y0) y0 = y;
                                    if (y > y1) y1 = y;
                                }
                        if (x1 < 0) continue;
                        int off = abs((x0 + x1) - (SCREEN_PW - 1)) / 2;
                        if (off > worst_off) worst_off = off;
                        if (m != MOOD_HAPPY && m != MOOD_TIRED && m != MOOD_FAULT && y1 - y0 <= x1 - x0) short_eyes++;
                    }
                }
            }
        }
    printf("  every mood and glance: %d frames lost pixels at the 64-column edge; worst centring %d px (looking ahead)\n",
           lost, worst_off);
    CHECK(lost == 0, "%d frames clipped", lost);
    CHECK(worst_off <= 2, "eye %d px off the screen's middle", worst_off);
    CHECK(short_eyes == 0, "%d eyes not taller than wide", short_eyes);

    // The gauge and CAL NEEDED fit the 64-px canvas whole: the same pixels as on the 128-wide face, all inside
    static uint8_t wide[SCREEN_BYTES];
    const float pcts[3] = {100.0f, 47.0f, 5.0f};
    for (int k = 0; k < 3; k++) {
        memset(p, 0, sizeof p), memset(wide, 0, sizeof wide);
        hud_battery(p, SCREEN_PW, SCREEN_PH, pcts[k], k == 1, 0);
        hud_battery(wide, 128, 64, pcts[k], k == 1, 0);
        CHECK(count_bits(p) == count_bits(wide) && count_bits(p) > 20, "gauge at %.0f %% clipped on the portrait screen",
              pcts[k]);
        bool top_right = true;
        for (int y = 8; y < SCREEN_PH; y++)
            for (int x = 0; x < SCREEN_PW; x++)
                if (pbit(p, SCREEN_PW, x, y)) top_right = false;
        CHECK(top_right, "gauge below the top 8 rows");
    }
    memset(p, 0, sizeof p), memset(wide, 0, sizeof wide);
    hud_text(p, SCREEN_PW, SCREEN_PH, 1, 1, "CAL NEEDED");
    hud_text(wide, 128, 64, 1, 1, "CAL NEEDED");
    CHECK(count_bits(p) == count_bits(wide) && count_bits(p) > 30, "CAL NEEDED clipped on the portrait screen");

    // What the firmware sends: idle eyes for 8 s through split, portrait and the turn to each module
    static uint8_t nl[SCREEN_BYTES], nr[SCREEN_BYTES];
    screens_tx_t tx;
    memset(&tx, 0, sizeof tx);
    screens_forget(&tx, 0), screens_forget(&tx, 1);
    const uint8_t *const target[2] = {nl, nr};
    int total = 0, slow = 0;
    eyes_reset();
    for (uint32_t ms = 0; ms <= 8000; ms += 80) {
        eyes_draw(face, MOOD_IDLE, 0, ms);
        screens_face_to_portraits(face, pl, pr);
        screens_to_native(SCREEN_LEFT, pl, nl, false), screens_to_native(SCREEN_RIGHT, pr, nr, false);
        fake_bytes = 0;
        int k = 0;
        while (k < 16 && !screens_send(&tx, target, 128, fake_send)) k++;
        if (k > 6) slow++;
        if (ms > 0) total += fake_bytes;
        CHECK(!memcmp(fake_screen[0], nl, SCREEN_BYTES) && !memcmp(fake_screen[1], nr, SCREEN_BYTES), "portrait frame at %u ms not sent", ms);
    }
    printf("  portrait idle eyes for 8 s: %d bytes sent, %.0f a frame; %d frames took over 6 ticks\n", total,
           (float)total / 100.0f, slow);
    CHECK(total < 100 * 2048 / 2, "portrait idle eyes cost %d bytes", total);
}

int main(int argc, char **argv) {
    if (argc > 1) { // test_logic <scenario number> prints one run in detail
        const scenario_t *c = &scenarios[atoi(argv[1])];
        trace = true;
        srand(4760);
        fly(c->start, c->seconds, plant(c->scale_i, c->drag, c->ohms), c->sun, c->room, c->drift, false, c->el);
        return 0;
    }
    srand(4760);
    test_svpwm();
    test_counts();
    test_alignment();
    test_wheel_limit();
    test_sun();
    test_closed_loop();
    test_wings();
    test_wing_aim();
    test_vbatt();
    test_ident();
    test_screens();
    test_portrait();
    printf("%d checks, %d failed\n", checks, failed);
    return failed != 0;
}
