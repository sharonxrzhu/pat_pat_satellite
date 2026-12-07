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
    sun_geom_t g = {tanf(t), cosf(c) * cosf(t), sinf(c), 1.0f, dark_lux, wing_dark_lux};
    return g;
}

static float maxf(float a, float b) {
    return a > b ? a : b;
}

static float minf(float a, float b) {
    return a < b ? a : b;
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

    // Each wing's sum S = U + D and difference V = U - D, room light taken off. A wing down to one sensor: taken as
    // aimed at the light (it tracks on power), so S = twice that sensor and V = 0.
    float sum[2] = {0.0f, 0.0f}, dif[2] = {0.0f, 0.0f};
    bool both[2] = {false, false};
    for (int k = 0; k < 2; k++) {
        bool ou = w[k]->ok[SUN_UPPER], od = w[k]->ok[SUN_LOWER];
        float u = ou ? maxf(w[k]->lux[SUN_UPPER] - room, 0.0f) : 0.0f;
        float d = od ? maxf(w[k]->lux[SUN_LOWER] - room, 0.0f) : 0.0f;
        both[k] = ou && od;
        s.yaw_ok[k] = ou || od;
        sum[k] = both[k] ? u + d : 2.0f * (u + d);
        dif[k] = both[k] ? u - d : 0.0f;
    }

    float lit = sum[0] + sum[1];
    if (rear > front) {
        // Behind: only the sign is any use, and only if one wing clearly sees more of the light coming round (the
        // outward cant lets a wing see to about 105 deg). Otherwise 0, which searches anticlockwise (a noisy sign
        // would flip the search every tick)
        s.view = SUN_BEHIND;
        float diff = sum[1] - sum[0];
        if (fabsf(diff) > maxf(g->wing_dark_lux, 0.2f * lit)) s.error = diff > 0.0f ? PI_F / 2 : -PI_F / 2;
        return s;
    }
    if (lit < g->wing_dark_lux) {
        // Room light only, or the bulb past about 105 deg to the side where no wing sensor sees it
        s.view = SUN_NONE;
        return s;
    }
    s.view = SUN_AHEAD;

    // pointing.h: with y the light's sideways part (left +), P its part in the plane square to the hinge,
    //     S_right = A P cos(tau_r) - B y,  S_left = A P cos(tau_l) + B y,  V = C P sin(tau)
    // P is the same for both wings whatever their servo angles, which gives y in closed form.
    float y = 0.0f;
    bool yaw = s.yaw_ok[0] && s.yaw_ok[1];
    if (yaw) {
        if (sum[0] < g->wing_dark_lux || sum[1] < g->wing_dark_lux) {
            // One wing sees nothing: the light is far round on the other wing's side (past the dim wing's horizon,
            // where the cosine model no longer holds). Turn toward the lit side, as hard as the estimate allows
            s.error = sum[1] > sum[0] ? PI_F / 2 : -PI_F / 2;
            yaw = false;
        } else {
            float k = (dif[0] * dif[0] - dif[1] * dif[1]) / (g->tilt_tan * g->tilt_tan);
            y = (sum[1] - sum[0] - k / lit) / (4.0f * g->sc);
        }
    }
    for (int k = 0; k < 2; k++) {
        if (!both[k]) continue;
        float lo = k ? y : -y; // the light's part toward this wing's tip
        float face = sum[k] - 2.0f * g->sc * lo;
        s.tilt_ok[k] = sum[k] >= g->wing_dark_lux;
        if (s.tilt_ok[k]) s.tilt[k] = atan2f(dif[k], face * g->tilt_tan);
    }
    if (yaw) {
        // P from whichever wing has both sensors (the mean if both); a wing on one sensor is taken as aimed
        float p = 0.0f;
        int n = 0;
        for (int k = 0; k < 2; k++) {
            float lo = k ? y : -y, f = (sum[k] - 2.0f * g->sc * lo) / (2.0f * g->cc_ct),
                  e = both[k] ? dif[k] / (2.0f * g->cc_ct * g->tilt_tan) : 0.0f;
            p += sqrtf(f * f + e * e), n++;
        }
        s.error = atan2f(g->yaw_gain * y, p / (float)n);
    }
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
