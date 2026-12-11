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
// Tracker. Between light readings the sun's angle moves by the sun's own rate minus the body's (the gyro); each
// reading pulls the estimate towards it. track_w sets how hard: lower is smoother but slower to notice a jump.
// The second gain learns the sun's own rate from what the gyro can't explain, so a moving light is followed
// instead of trailed. Critically damped, about 0.5 s to settle.
float track_w = 3.0f;
float kick_rpm = 0.0f; // set from KICK_RPM at start-up (main.c)
float unload_at = 0.6f;
float light_sign = 1.0f; // set from LIGHT_SIGN at start-up (main.c)
float lost_hold = 0.8f;
#define SLOW_RATE 0.05f // rad/s, about 3 deg/s: slow enough to wind the wheel down
#define STILL_FOR 0.15f // s stuck before a kick: a body reversing passes through 0 for a tick (bench 2026-12-10)
#define SLOW_FOR 0.5f   // s slow before winding the wheel down
#define KICK_MOVING 0.15f // rad/s, about 9 deg/s: the kick has freed the body
#define GYRO_TAU 0.25f    // s, smoothing for the still/slow/bleed decisions only (the rate loop uses the raw gyro)
#define SAT_FOR 1.0f      // s at the wheel limit before winding it down whatever the gyro says
#define KICK_WAIT 0.4f // s: the N20 takes about 0.2 s to get there, then the body either moves or doesn't
#define KICK_RPM_TO_RAD 0.104719755f                  // rad/s, `set track_w` (pointing.h)
#define TRACK_JUMP (40.0f * 0.0174533f) // rad: a reading this far from the estimate starts it again (light moved)
#define TRACK_MAX_RATE 0.5f            // rad/s, about 29 deg/s: the fastest light it will believe (a hand-swung
                                       // flashlight; was 0.2 for the sun alone)
#define TRACK_EDGE (0.5f * 0.0174533f) // rad: this near the calibrated edge, the reading only says "at least"
#define LOCK_RATE 0.01f                // rad/s, about 0.6 deg/s: a sun moving faster than this is followed, not locked on

suncal_t suncal;

float suncal_angle(float rho) {
    if (!(rho > -1.0f)) return suncal.ang[0]; // also NaN
    if (rho >= 1.0f) return suncal.ang[SUNCAL_N - 1];
    float x = (rho + 1.0f) * 0.5f * (SUNCAL_N - 1);
    int i = (int)x;
    if (i > SUNCAL_N - 2) i = SUNCAL_N - 2;
    float f = x - i;
    return suncal.ang[i] + f * (suncal.ang[i + 1] - suncal.ang[i]);
}

static sun_t sun_calibrated(float left, float right, float rear, float dark_lux) {
    sun_t s = {SUN_NONE, 0.0f};
    float l = left - suncal.room[0], r = right - suncal.room[1];
    if (l < 0.0f) l = 0.0f;
    if (r < 0.0f) r = 0.0f;
    float front = left > right ? left : right;
    bool behind = rear >= dark_lux && rear > front;
    if (l + r < suncal.min && !behind) return s;
    s.error = light_sign * (l + r > 0.0f ? suncal_angle((l - r) / (l + r)) : 0.0f);
    s.view = behind ? SUN_BEHIND : SUN_AHEAD;
    return s;
}

sun_t sun_estimate(float left, float right, float rear, float dark_lux) {
    if (suncal.on) return sun_calibrated(left, right, rear, dark_lux);
    sun_t s = {SUN_NONE, 0.0f};
    float front = left > right ? left : right;
    if ((front > rear ? front : rear) < dark_lux) return s;

    float room = rear;
    if (left < room) room = left;
    if (right < room) room = right;

    s.error = light_sign * atan2f(left - right, (left - room) + (right - room));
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
    p->kick_wait = 0.0f;
    p->stuck_s = 0.0f;
    p->still_s = 0.0f;
    p->slow_s = 0.0f;
    p->sat_s = 0.0f;
    p->gyro_f = 0.0f;
    p->lost_s = 0.0f;
    p->tracking = false;
    p->aim = 0.0f;
    p->sun_rate = 0.0f;
}

// Keeps p->aim and p->sun_rate (see TRACK_W). Only while the sun is ahead: behind or dark it starts again.
static void track(pointing_t *p, float gyro, float dt) {
    if (p->sun.view != SUN_AHEAD) {
        p->tracking = false;
        p->sun_rate = 0.0f;
        p->aim = p->sun.error;
        return;
    }
    float seen = p->sun.error;
    if (!p->tracking || fabsf(seen - p->aim) > TRACK_JUMP) {
        p->tracking = true;
        p->aim = seen;
        p->sun_rate = 0.0f;
        return;
    }
    p->aim += (p->sun_rate - gyro) * dt;
    float miss = seen - p->aim;
    // Past the calibrated edge only one sensor sees the light and the reading holds at the edge: it only says the
    // sun is at least that far out, so an estimate further out is left alone.
    if (suncal.on) {
        float hi = light_sign > 0.0f ? suncal.ang[SUNCAL_N - 1] : -suncal.ang[0]; // the calibrated range's ends,
        float lo = light_sign > 0.0f ? suncal.ang[0] : -suncal.ang[SUNCAL_N - 1]; // the right way round
        if (seen >= hi - TRACK_EDGE && miss < 0.0f) miss = 0.0f;
        if (seen <= lo + TRACK_EDGE && miss > 0.0f) miss = 0.0f;
    }
    p->aim += 2.0f * track_w * miss * dt; // critically damped: gains 2 w and w^2
    p->sun_rate = clampf(p->sun_rate + track_w * track_w * miss * dt, -TRACK_MAX_RATE, TRACK_MAX_RATE);
}

// Where unloading takes the wheel: down to UNLOAD_STOP, or with the ratchet across to the far side
static bool unloaded(const pointing_t *p) {
    const pointing_cfg_t *c = &p->cfg;
    if (kick_rpm > 0.0f) return fabsf(p->wheel_cmd) <= 0.25f * c->wheel_limit; // near rest: room to kick again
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
        // Steer on the tracked angle, and turn with the sun when it moves (sun_rate) instead of trailing it
        size = fabsf(p->aim);
        bool still = fabsf(p->sun_rate) < LOCK_RATE;
        p->last_error_sign = signf(p->aim);
        if (p->state == POINT_LOCKED && size < c->lock_leave && fabsf(p->sun_rate) < 2.0f * LOCK_RATE) return 0.0f;
        if (size < c->lock_enter && still) {
            p->state = POINT_LOCKED;
            return 0.0f;
        }
        p->state = POINT_TURN;
        return clampf(p->sun_rate + c->kp_angle * p->aim, -c->max_rate, c->max_rate);
    }

    // Lost it: look the way it went. With no rear sensor (REAR_LIGHT 0) that is the side it was last seen on.
    if (p->state == POINT_TURN || p->state == POINT_LOCKED) p->search_dir = p->last_error_sign;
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
    float to = p->state == POINT_UNLOAD && p->cfg.ratchet && kick_rpm <= 0.0f ? -p->unload_sign * RATCHET_TO * p->cfg.wheel_limit : 0.0f;
    p->wheel_cmd -= clampf(p->wheel_cmd - to, -step, step);
}

static float steer(pointing_t *p, float gyro, float dt);

float pointing_step(pointing_t *p, float left, float right, float rear, float gyro, float dt) {
    p->sun = sun_estimate(left, right, rear, p->cfg.dark_lux);
    // A moving light slips out of view now and then (past the sensors' edge, or a fast swing): for lost_hold, steer
    // on where the tracker says it went (its own rate, minus the body's) instead of giving up and searching
    if (p->sun.view == SUN_NONE && p->tracking && p->lost_s < lost_hold) {
        p->lost_s += dt;
        p->aim += (p->sun_rate - gyro) * dt;
        p->sun.view = SUN_AHEAD;
        p->sun.error = p->aim;
        return steer(p, gyro, dt);
    }
    if (p->sun.view != SUN_NONE) p->lost_s = 0.0f;
    track(p, gyro, dt);
    return steer(p, gyro, dt);
}

float pointing_step_angle(pointing_t *p, float error, float gyro, float dt) {
    p->sun.view = SUN_AHEAD;
    p->sun.error = error;
    p->tracking = true; // the gyro's heading is already smooth and exact: nothing to track
    p->aim = error;
    p->sun_rate = 0.0f; // the target stays put
    return steer(p, gyro, dt);
}

// Angle error (p->aim) -> body rate -> wheel speed, the same for the sun and for a heading
static float steer(pointing_t *p, float gyro, float dt) {
    const pointing_cfg_t *c = &p->cfg;
    p->rate_cmd = choose_rate(p);
    p->gyro_f += (gyro - p->gyro_f) * dt / (GYRO_TAU + dt);

    // With kicks, the wheel sits near its limit right after one: there it just stays at the limit while the body
    // moves, and the kick itself winds the wheel over when it has no room (steer). Unloading mid-turn stopped turns.
    bool may_unload = kick_rpm <= 0.0f && (p->state == POINT_TURN || (c->ratchet && p->state == POINT_SEARCH));
    if (may_unload && fabsf(p->wheel_cmd) > UNLOAD_START * c->wheel_limit) start_unload(p);

    if (p->state == POINT_LOCKED || p->state == POINT_UNLOAD) {
        bleed_wheel(p, kick_rpm > 0.0f ? p->gyro_f : gyro, dt);
        return p->wheel_cmd;
    }

    // Bearing friction is unknown and a small error alone would never unstick it. So while the body is
    // stuck, keep pushing harder until the gyro sees it move. Once moving, that push stays in here and
    // cancels the drag, which saves measuring the friction at all.
    float rate_error = p->rate_cmd - gyro;
    bool stuck = fabsf(gyro) < STUCK_RATE;

    // Kick a stuck body free (see kick_rpm), then wait to see whether it went
    // Only from a wheel near rest, and the wait runs its full length: a twitch mid-kick used to end it early and
    // fire a second kick with no room, which unloaded (bench, 2026-12-10)
    if (kick_rpm > 0.0f) {
        p->still_s = fabsf(p->gyro_f) < STUCK_RATE ? p->still_s + dt : 0.0f;
        p->slow_s = fabsf(p->gyro_f) < SLOW_RATE ? p->slow_s + dt : 0.0f;
        p->sat_s = fabsf(p->wheel_cmd) > 0.98f * c->wheel_limit ? p->sat_s + dt : 0.0f;
        if (p->sat_s > SAT_FOR && p->kick_wait <= 0.0f) { // pinned at the limit: no use to anyone
            p->sat_s = 0.0f;
            start_unload(p);
            return p->wheel_cmd;
        }
        if (p->kick_wait > 0.0f) {
            p->kick_wait -= dt;
            // Once the body is really moving, steer (and brake) at once: with the changed wheel it reached
            // 178 deg/s within the wait and flew 75 deg past (bench 2026-12-10). A twitch can't fire a second kick
            // any more (STILL_FOR), so ending the wait early is safe.
            if (fabsf(gyro) > KICK_MOVING) p->kick_wait = 0.0f;
            else return p->wheel_cmd; // the wheel gets there and the body goes or not: steer after
        }
        float kick = kick_rpm * KICK_RPM_TO_RAD;
        if (p->still_s > STILL_FOR && p->rate_cmd != 0.0f && fabsf(p->wheel_cmd) < 0.3f * c->wheel_limit) {
            float dir = -signf(p->rate_cmd); // the wheel goes the other way
            p->wheel_cmd = clampf(p->wheel_cmd + dir * kick, -c->wheel_limit, c->wheel_limit);
            p->rate_integral = 0.0f;
            p->kick_wait = KICK_WAIT;
            p->stuck_s = 0.0f;
            return p->wheel_cmd;
        }
        // Wheel far from rest and the body barely moving: wind it back to rest now, before it hits the limit
        if (p->slow_s > SLOW_FOR && fabsf(p->wheel_cmd) > unload_at * c->wheel_limit) {
            start_unload(p);
            return p->wheel_cmd;
        }
        // Stuck with the wheel far from rest: after a while, wind it back to rest (slowly, the bearing holds) to
        // kick again
        p->stuck_s = fabsf(p->gyro_f) < STUCK_RATE && p->rate_cmd != 0.0f ? p->stuck_s + dt : 0.0f;
        if (p->stuck_s > 1.5f) {
            p->stuck_s = 0.0f;
            start_unload(p);
            return p->wheel_cmd;
        }
    }
    float growth = stuck && kick_rpm <= 0.0f ? STUCK_RAMP * signf(p->rate_cmd) : c->ki_rate * rate_error;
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
