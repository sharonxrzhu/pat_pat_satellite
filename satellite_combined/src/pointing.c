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
    sun_geom_t g = {tanf(t), tanf(c) / cosf(t), dark_lux, wing_dark_lux};
    return g;
}

static float maxf(float a, float b) {
    return a > b ? a : b;
}

static float minf(float a, float b) {
    return a < b ? a : b;
}

sun_t sun_estimate(const wing_light_t *right, const wing_light_t *left, float rear, const sun_geom_t *g) {
    sun_t s = {SUN_NONE, 0.0f, {0.0f, 0.0f}, {false, false}};
    float front = maxf(maxf(right->upper, right->lower), maxf(left->upper, left->lower));
    if (maxf(front, rear) < g->dark_lux) return s;

    float room = minf(rear, minf(minf(right->upper, right->lower), minf(left->upper, left->lower)));
    const wing_light_t *w[2] = {right, left};
    float sum[2];
    for (int i = 0; i < 2; i++) {
        float u = w[i]->upper - room, d = w[i]->lower - room;
        sum[i] = u + d;
        s.tilt_ok[i] = w[i]->ok && sum[i] >= g->wing_dark_lux;
        if (s.tilt_ok[i]) s.tilt[i] = atan2f(u - d, sum[i] * g->tilt_tan);
    }
    s.error = atan2f(sum[1] - sum[0], (sum[0] + sum[1]) * g->yaw_k);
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
    p->sun = (sun_t){SUN_NONE, 0.0f, {0.0f, 0.0f}, {false, false}};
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
