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
static float signf(float v);
#define RATCHET_TO 0.9f  // of the wheel limit, on the far side: where a ratchet unload winds the wheel to

sun_t sun_estimate(float left, float right, float rear, float dark_lux) {
    sun_t s = {SUN_NONE, 0.0f};
    float front = left > right ? left : right;
    if ((front > rear ? front : rear) < dark_lux) return s;

    float room = rear;
    if (left < room) room = left;
    if (right < room) room = right;

    s.error = atan2f(left - right, (left - room) + (right - room));
    s.view = rear > front ? SUN_BEHIND : SUN_AHEAD;
    return s;
}

void pointing_init(pointing_t *p, const pointing_cfg_t *cfg) {
    p->cfg = *cfg;
    pointing_reset(p, 0.0f);
}

void pointing_reset(pointing_t *p, float wheel_speed) {
    p->state = POINT_SEARCH;
    p->sun.view = SUN_NONE;
    p->sun.error = 0.0f;
    p->wheel_cmd = wheel_speed;
    p->rate_cmd = 0.0f;
    p->rate_integral = 0.0f;
    p->search_dir = 1.0f;
    p->last_error_sign = 1.0f;
    p->bleed = BLEED_START;
    p->unload_sign = 1.0f;
}

// Where unloading takes the wheel: down to UNLOAD_STOP, or with the ratchet across to the far side
static bool unloaded(const pointing_t *p) {
    const pointing_cfg_t *c = &p->cfg;
    if (c->ratchet) return p->wheel_cmd * p->unload_sign <= -RATCHET_TO * c->wheel_limit;
    return fabsf(p->wheel_cmd) <= UNLOAD_STOP * c->wheel_limit;
}

static void start_unload(pointing_t *p) {
    p->state = POINT_UNLOAD;
    p->unload_sign = signf(p->wheel_cmd);
    p->rate_cmd = 0.0f;
}

static float signf(float v) {
    return v < 0.0f ? -1.0f : 1.0f;
}

// Which way and how fast the body should turn, or 0 when it should sit still.
static float choose_rate(pointing_t *p) {
    const pointing_cfg_t *c = &p->cfg;
    float size = fabsf(p->sun.error);

    if (p->state == POINT_UNLOAD && !unloaded(p)) return 0.0f;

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
    // other way, which winds it down again. The ratchet unloads instead (pointing_step) and keeps going.
    if (c->ratchet) return p->search_dir * c->search_rate;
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
    float to = p->state == POINT_UNLOAD && p->cfg.ratchet ? -p->unload_sign * RATCHET_TO * p->cfg.wheel_limit : 0.0f;
    p->wheel_cmd -= clampf(p->wheel_cmd - to, -step, step);
}

float pointing_step(pointing_t *p, float left, float right, float rear, float gyro, float dt) {
    const pointing_cfg_t *c = &p->cfg;
    p->sun = sun_estimate(left, right, rear, c->dark_lux);
    p->rate_cmd = choose_rate(p);

    bool may_unload = p->state == POINT_TURN || (c->ratchet && p->state == POINT_SEARCH);
    if (may_unload && fabsf(p->wheel_cmd) > UNLOAD_START * c->wheel_limit) start_unload(p);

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
