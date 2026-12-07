// drive.c - the remote's turn rate -> wheel speed. Copied from Nina's
// pointing.c rate loop (same constants), so manual turns feel like her pointing.
#include "drive.h"
#include <math.h>
#include "foc_math.h"

#define STUCK_RATE 0.03f
#define STUCK_RAMP 16.0f
#define LET_GO_S   0.03f
#define BLEED_START 3.0f
#define BLEED_MIN  1.0f
#define BLEED_GROW 2.0f
#define MAX_PUSH   8.0f
#define SETTLE_S   0.3f   // still this long after the stick is let go before the wheel starts to bleed

static float signf(float v) { return v < 0.0f ? -1.0f : 1.0f; }

void drive_reset(drive_t *d, float wheel_speed) {
    d->wheel_cmd = wheel_speed;
    d->integral = 0.0f;
    d->bleed = BLEED_START;
    d->still_s = 0.0f;
}

float drive_step(drive_t *d, const pointing_cfg_t *c, float rate, float gyro, float dt) {
    if (rate == 0.0f) {
        d->integral = 0.0f;
        // Stick released: first brake the body to rest with the rate loop (rate 0), as Nina's pointing does
        // before it bleeds. Bleeding straight away barely slowed it (about 4 s from 30 deg/s), and with the wheel
        // spun the other way it even sped the body up.
        d->still_s = fabsf(gyro) < STUCK_RATE ? d->still_s + dt : 0.0f;
        if (d->still_s < SETTLE_S) {
            float torque = c->body_inertia * c->kp_rate * (0.0f - gyro);
            d->wheel_cmd -= (torque / c->wheel_inertia) * dt;
            d->wheel_cmd = clampf(d->wheel_cmd, -c->wheel_limit, c->wheel_limit);
            d->bleed = BLEED_START;
            return d->wheel_cmd;
        }
        // Then, like Nina's LOCKED state, slow the wheel gently so the bearing's friction holds the body and
        // soaks up the momentum.
        if (fabsf(gyro) > STUCK_RATE) d->bleed = d->bleed * 0.9f > BLEED_MIN ? d->bleed * 0.9f : BLEED_MIN;
        else d->bleed = clampf(d->bleed + BLEED_GROW * dt, 0.0f, c->bleed_rate);
        float step = d->bleed * dt;
        d->wheel_cmd -= clampf(d->wheel_cmd, -step, step);
        return d->wheel_cmd;
    }
    d->still_s = 0.0f;
    rate = clampf(rate, -c->max_rate, c->max_rate);
    float err = rate - gyro;
    bool stuck = fabsf(gyro) < STUCK_RATE;
    float growth = stuck ? STUCK_RAMP * signf(rate) : c->ki_rate * err;
    d->integral = clampf(d->integral + growth * dt, -MAX_PUSH, MAX_PUSH);
    bool too_fast = gyro * rate > 0.0f && fabsf(gyro) > fabsf(rate);
    if (too_fast) d->integral *= 1.0f - dt / LET_GO_S;
    float torque = c->body_inertia * (c->kp_rate * err + d->integral);
    d->wheel_cmd -= (torque / c->wheel_inertia) * dt;
    d->wheel_cmd = clampf(d->wheel_cmd, -c->wheel_limit, c->wheel_limit);
    return d->wheel_cmd;
}
