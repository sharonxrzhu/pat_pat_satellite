#include "pointing.h"

#include <math.h>

#include "foc_math.h"

#define STUCK_RATE 0.03f // rad/s, slower than this the bearing counts as stuck
#define STUCK_RAMP 16.0f // rad/s^3, how fast the push grows while stuck
#define LET_GO_S 0.03f   // s, how quickly the push drops once the body goes faster than asked
#define BLEED_START 3.0f  // rad/s^2
#define BLEED_MIN 1.0f    // rad/s^2
#define BLEED_GROW 2.0f   // rad/s^3
#define UNLOAD_START 0.95f // of the wheel limit: the wheel has no room left
#define UNLOAD_STOP 0.4f   // of the wheel limit: enough room to steer again
#define MAX_PUSH 8.0f    // rad/s^2, the most the rate loop's memory can hold

sun_geom_t sun_geometry(float tilt_deg, float cant_deg, float dark_lux, float wing_dark_lux) {
    float t = tilt_deg * PI_F / 180.0f, c = cant_deg * PI_F / 180.0f;
    sun_geom_t g = {tanf(t), tanf(c), cosf(t), sinf(t), cosf(c), sinf(c), dark_lux, wing_dark_lux};
    return g;
}

static float maxf(float a, float b) {
    return a > b ? a : b;
}

static float minf(float a, float b) {
    return a < b ? a : b;
}

// In the wing's own frame (f, e, o)
static void wing_normal(const sun_geom_t *g, int s, float n[3]) {
    float up = (s & 1) ? -1.0f : 1.0f, out = (s >> 1) ? 1.0f : -1.0f;
    n[0] = g->cc * g->ct;
    n[1] = up * g->cc * g->st;
    n[2] = out * g->sc;
}

// Wing frame to body frame: f = (cos a, 0, sin a), e = (-sin a, 0, cos a), o = (0, +-1, 0) (left wing's tip is +y)
static void to_body(int wing, float angle, const float v[3], float b[3]) {
    float ca = cosf(angle), sa = sinf(angle), out = wing ? 1.0f : -1.0f;
    b[0] = ca * v[0] - sa * v[1];
    b[1] = out * v[2];
    b[2] = sa * v[0] + ca * v[1];
}

void sun_sensor_normal(const sun_geom_t *g, int wing, int s, float angle, float n[3]) {
    float w[3];
    wing_normal(g, s, w);
    to_body(wing, angle, w, n);
}

// Least squares for v from readings r_i = n_i . v: solve (sum n n^T) v = sum n r. False if the normals don't span
// all three directions well enough (fewer than three, or all in one plane).
typedef struct {
    float m[3][3], b[3];
    int n;
} fit_t;

static void fit_add(fit_t *f, const float n[3], float r) {
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) f->m[i][j] += n[i] * n[j];
        f->b[i] += n[i] * r;
    }
    f->n++;
}

static float det3(float m[3][3]) {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

static bool fit_solve(fit_t *f, float v[3]) {
    if (f->n < 3) return false;
    float d = det3(f->m), tr = (f->m[0][0] + f->m[1][1] + f->m[2][2]) / 3.0f;
    // Eight sensors at 20/15 degrees give det / (trace/3)^3 near 0.15; three from different corners near 0.02;
    // a plane of normals gives 0
    if (tr <= 0.0f || d < 0.005f * tr * tr * tr) return false;
    for (int k = 0; k < 3; k++) { // Cramer's rule
        float mk[3][3];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) mk[i][j] = j == k ? f->b[i] : f->m[i][j];
        v[k] = det3(mk) / d;
    }
    return true;
}

sun_t sun_estimate(const wing_light_t *right, const wing_light_t *left, float rear, const sun_geom_t *g) {
    sun_t s = {SUN_NONE, 0.0f, {0.0f, 0.0f}, {false, false}, {false, false}};
    const wing_light_t *w[2] = {right, left};
    float front = 0.0f, room = rear;
    for (int k = 0; k < 2; k++)
        for (int i = 0; i < SUN_N; i++)
            if (w[k]->ok[i]) {
                front = maxf(front, w[k]->lux[i]);
                room = minf(room, w[k]->lux[i]);
            }
    if (maxf(front, rear) < g->dark_lux) return s;

    // Sensors past their own horizon read only room light and would pull the fit: leave out any under 3 % of the
    // brightest, unless that leaves too few
    float top = front - room, cut = 0.03f * top;
    fit_t both = {0}, both_all = {0};
    float yaw_x = 0.0f, yaw_y = 0.0f, rough[3] = {0, 0, 0};
    for (int k = 0; k < 2; k++) {
        fit_t own = {0}, own_all = {0};
        float sum = 0.0f;
        for (int i = 0; i < SUN_N; i++) {
            if (!w[k]->ok[i]) continue;
            float r = w[k]->lux[i] - room, n[3], nb[3];
            wing_normal(g, i, n);
            to_body(k, w[k]->angle, n, nb);
            sum += r;
            for (int j = 0; j < 3; j++) rough[j] += r * nb[j];
            fit_add(&own_all, n, r);
            fit_add(&both_all, nb, r);
            if (r > cut) {
                fit_add(&own, n, r);
                fit_add(&both, nb, r);
            }
        }
        float v[3];
        bool solved = fit_solve(&own, v) || fit_solve(&own_all, v);
        bool lit = sum >= g->wing_dark_lux;
        if (solved) {
            if (v[0] <= 0.0f) continue; // the light is behind this wing's face
            s.tilt[k] = atan2f(v[1], v[0]);
            s.tilt_ok[k] = lit;
            float b[3];
            to_body(k, w[k]->angle, v, b);
            s.yaw_ok[k] = true;
            float len = sqrtf(b[0] * b[0] + b[1] * b[1]);
            if (len > 0.0f) { // weighted by how much light the wing sees
                yaw_x += sum * b[0] / len;
                yaw_y += sum * b[1] / len;
            }
        } else {
            // One pair left (or a pair and a sensor too dim to fit): its (U - D) / (U + D) gives the tilt
            for (int p = 1; p >= 0 && !s.tilt_ok[k]; p--) {
                int u = p * 2, d = p * 2 + 1;
                if (!w[k]->ok[u] || !w[k]->ok[d]) continue;
                float ru = w[k]->lux[u] - room, rd = w[k]->lux[d] - room;
                s.tilt[k] = atan2f(ru - rd, (ru + rd) * g->tilt_tan);
                s.tilt_ok[k] = lit && ru + rd > 0.0f;
            }
        }
    }
    float v[3];
    if (s.yaw_ok[0] || s.yaw_ok[1]) s.error = atan2f(yaw_y, yaw_x);
    else if (fit_solve(&both, v) || fit_solve(&both_all, v)) s.error = atan2f(v[1], v[0]);
    else s.error = atan2f(rough[1], rough[0]);
    s.view = rear > front ? SUN_BEHIND : SUN_AHEAD;
    if (s.view == SUN_BEHIND) s.tilt_ok[0] = s.tilt_ok[1] = false;
    return s;
}

void pointing_init(pointing_t *p, const pointing_cfg_t *cfg) {
    p->cfg = *cfg;
    pointing_reset(p, 0.0f);
}

void pointing_reset(pointing_t *p, float wheel_speed) {
    p->state = POINT_SEARCH;
    p->sun = (sun_t){SUN_NONE, 0.0f, {0.0f, 0.0f}, {false, false}, {false, false}};
    p->wheel_cmd = wheel_speed;
    p->rate_cmd = 0.0f;
    p->rate_integral = 0.0f;
    p->search_dir = 1.0f;
    p->last_error_sign = 1.0f;
    p->bleed = BLEED_START;
}

static float signf(float v) {
    return v < 0.0f ? -1.0f : 1.0f;
}

// Which way and how fast the body should turn, or 0 when it should sit still.
static float choose_rate(pointing_t *p) {
    const pointing_cfg_t *c = &p->cfg;
    float size = fabsf(p->sun.error);

    float wheel = fabsf(p->wheel_cmd);
    if (p->state == POINT_UNLOAD && wheel > UNLOAD_STOP * c->wheel_limit) return 0.0f;

    if (p->sun.view == SUN_AHEAD) {
        p->last_error_sign = signf(p->sun.error);
        if (p->state == POINT_LOCKED && size < c->lock_leave) return 0.0f;
        if (size < c->lock_enter) {
            p->state = POINT_LOCKED;
            return 0.0f;
        }
        p->state = POINT_TURN;
        return clampf(c->kp_angle * p->sun.error, -c->max_rate, c->max_rate);
    }

    p->state = POINT_SEARCH;
    if (p->sun.view == SUN_BEHIND) p->search_dir = signf(p->sun.error);

    // Bearing drag eats wheel speed all the time the body turns. When the wheel runs out, go back the
    // other way, which winds it down again.
    if (p->wheel_cmd > 0.9f * c->wheel_limit) p->search_dir = 1.0f;
    if (p->wheel_cmd < -0.9f * c->wheel_limit) p->search_dir = -1.0f;
    return p->search_dir * c->search_rate;
}

// Slow the wheel with a torque too small to shift the bearing: friction holds the body and swallows the
// momentum, so the wheel gets its range back. The right size depends on the bearing, so creep upwards
// until the gyro sees the body slip, then back off.
static void bleed_wheel(pointing_t *p, float gyro, float dt) {
    p->rate_integral = 0.0f;
    if (fabsf(gyro) > STUCK_RATE) p->bleed = p->bleed * 0.9f > BLEED_MIN ? p->bleed * 0.9f : BLEED_MIN;
    else p->bleed = clampf(p->bleed + BLEED_GROW * dt, 0.0f, p->cfg.bleed_rate);
    float step = p->bleed * dt;
    p->wheel_cmd -= clampf(p->wheel_cmd, -step, step);
}

float pointing_step(pointing_t *p, const sun_t *sun, float gyro, float dt) {
    const pointing_cfg_t *c = &p->cfg;
    p->sun = *sun;
    p->rate_cmd = choose_rate(p);

    if (p->state == POINT_TURN && fabsf(p->wheel_cmd) > UNLOAD_START * c->wheel_limit) {
        p->state = POINT_UNLOAD;
        p->rate_cmd = 0.0f;
    }

    if (p->state == POINT_LOCKED || p->state == POINT_UNLOAD) {
        bleed_wheel(p, gyro, dt);
        return p->wheel_cmd;
    }

    // Bearing friction is unknown and a small error alone would never unstick it. So while the body is
    // stuck, keep pushing harder until the gyro sees it move. Once moving, that push stays in here and
    // cancels the drag, which saves measuring the friction at all.
    float rate_error = p->rate_cmd - gyro;
    bool stuck = fabsf(gyro) < STUCK_RATE;
    float growth = stuck ? STUCK_RAMP * signf(p->rate_cmd) : c->ki_rate * rate_error;
    p->rate_integral = clampf(p->rate_integral + growth * dt, -MAX_PUSH, MAX_PUSH);

    // Breaking free takes more push than staying moving. Going faster than asked means the push is
    // too big now, so let go of it quickly or the body overshoots and sticks on the far side.
    bool too_fast = gyro * p->rate_cmd > 0.0f && fabsf(gyro) > fabsf(p->rate_cmd);
    if (too_fast) p->rate_integral *= 1.0f - dt / LET_GO_S;

    float torque = c->body_inertia * (c->kp_rate * rate_error + p->rate_integral);

    // Whatever the body gains, the wheel has to lose
    p->wheel_cmd -= (torque / c->wheel_inertia) * dt;
    p->wheel_cmd = clampf(p->wheel_cmd, -c->wheel_limit, c->wheel_limit);
    return p->wheel_cmd;
}
