// Solar wing tracking. AI-written, see README.md.
#include "wings.h"

static float clamp(float x, float lo, float hi) {
    return x < lo ? lo : x > hi ? hi : x;
}

void wing_init(wing_t *w, const wing_cfg_t *cfg) {
    *w = (wing_t){.cfg = *cfg, .state = WING_OFF, .dir = 1.0f, .step_deg = cfg->start_step_deg};
}

static void restart_window(wing_t *w) {
    w->t = 0.0f;
    w->sum = 0.0f;
    w->n = 0;
}

void wing_start(wing_t *w) {
    w->sensed = false;
    w->state = WING_SWEEP;
    w->sweep_i = -1;
    w->best_uw = -1.0f;
    w->angle_deg = -w->cfg.limit_deg;
    w->step_deg = w->cfg.start_step_deg;
    w->have_last = false;
    restart_window(w);
}

// One sweep spot measured: remember the best, then the next spot, or fine tracking from the best.
static void sweep(wing_t *w, float power) {
    const wing_cfg_t *c = &w->cfg;
    w->power_uw = power;
    if (w->sweep_i >= 0 && power > w->best_uw) { // the first period is the trip out to the start, not a reading
        w->best_uw = power;
        w->best_deg = w->angle_deg;
    }
    w->sweep_i++;
    float next = -c->limit_deg + (float)w->sweep_i * c->sweep_step_deg;
    if (w->sweep_i == 0) next = w->angle_deg; // now at the first spot: measure it
    if (next > c->limit_deg + 0.01f) {
        w->state = WING_TRACK;
        w->angle_deg = w->best_deg;
        w->have_last = false;
        w->step_deg = c->start_step_deg;
        return;
    }
    w->angle_deg = next;
}

void wing_stop(wing_t *w) {
    w->state = WING_OFF;
    w->sensed = false;
}

void wing_hold(wing_t *w, float angle) {
    w->state = WING_OFF;
    w->sensed = false;
    w->angle_deg = clamp(angle, -w->cfg.limit_deg, w->cfg.limit_deg);
}

// One decision, from the power at the spot the wing has just been sitting at.
static void decide(wing_t *w, float power) {
    const wing_cfg_t *c = &w->cfg;
    w->power_uw = power;
    if (w->state == WING_SWEEP) {
        sweep(w, power);
        return;
    }
    if (w->state == WING_DARK && power >= c->dark_uw) {
        bool sensed = w->sensed;
        wing_start(w); // light again, maybe somewhere else: sweep
        w->sensed = sensed; // (still aims the moment its sensors read again)
        return;
    }
    if (power < c->dark_uw) {
        w->state = WING_DARK; // hold still until light comes back
        return;
    }
    w->state = WING_TRACK;
    // Compared with the best spot since the last turn, not just the one before: near the peak a single small step
    // changes the power by less than the noise, but a few steps in a row do not.
    if (!w->have_last) {
        w->last_uw = power;
    } else if (power > w->last_uw * (1.0f + c->noise)) {
        w->last_uw = power; // better: keep going, faster
        w->step_deg = clamp(w->step_deg * 1.5f, c->min_step_deg, c->max_step_deg);
    } else if (power < w->last_uw * (1.0f - c->noise)) {
        w->dir = -w->dir; // worse: past the peak, so go back the other way, more finely
        w->step_deg = clamp(w->step_deg * 0.5f, c->min_step_deg, c->max_step_deg);
        w->last_uw = power;
    } else {
        // Too close to tell: keep going the same way, but more finely, since this is what the peak looks like
        if (power > w->last_uw) w->last_uw = power;
        w->step_deg = clamp(w->step_deg * 0.7f, c->min_step_deg, c->max_step_deg);
    }
    w->have_last = true;

    float next = w->angle_deg + w->dir * w->step_deg;
    if (next > c->limit_deg || next < -c->limit_deg) {
        // At the end stop: step back inward instead, so every decision still compares two different spots.
        // If inward is worse, the next one heads out again, and the wing rocks just inside the stop.
        w->dir = -w->dir;
        next = clamp(w->angle_deg + w->dir * w->step_deg, -c->limit_deg, c->limit_deg);
    }
    w->angle_deg = next;
}

float wing_step(wing_t *w, float power_uw, float dt) {
    if (w->state == WING_OFF) return w->angle_deg;
    w->t += dt;
    if (w->t >= w->cfg.settle_s) {
        w->sum += power_uw;
        w->n++;
    }
    if (w->t >= w->cfg.period_s) {
        float avg = w->n > 0 ? w->sum / (float)w->n : power_uw;
        restart_window(w);
        decide(w, avg);
    }
    return w->angle_deg;
}

// --- v2: aiming on the wing's own light sensors ---------------------------------------------------------

static void restart_aim(wing_t *w) {
    w->aim_t = 0.0f;
    w->aim_sum = 0.0f;
    w->aim_n = 0;
}

void wing_start_sensed(wing_t *w) {
    w->state = WING_AIM;
    w->sensed = true;
    w->bad_s = 0.0f;
    restart_aim(w);
}

// Power tracking from where the wing is now, with no sweep: the sensors had it near the light until a moment ago
static void fall_back(wing_t *w) {
    w->state = WING_TRACK;
    w->have_last = false;
    w->step_deg = w->cfg.start_step_deg;
    restart_window(w);
}

float wing_step_sensed(wing_t *w, bool tilt_ok, float tilt_deg, float power_uw, float dt) {
    if (w->state == WING_OFF) return w->angle_deg;
    if (!w->sensed) return wing_step(w, power_uw, dt);
    const wing_cfg_t *c = &w->cfg;

    if (tilt_ok) {
        w->bad_s = 0.0f;
        if (w->state != WING_AIM) {
            w->state = WING_AIM;
            restart_aim(w);
        }
        w->aim_t += dt;
        w->aim_sum += tilt_deg;
        w->aim_n++;
        if (w->aim_t >= c->aim_period_s) {
            float err = w->aim_sum / (float)w->aim_n;
            restart_aim(w);
            if (err > c->aim_deadband_deg || err < -c->aim_deadband_deg)
                w->angle_deg = clamp(w->angle_deg + c->aim_gain * err, -c->limit_deg, c->limit_deg);
        }
        w->power_uw = power_uw;
        return w->angle_deg;
    }

    // No usable sensor reading. A moment of it (a hand, a shadow) just holds the wing; for longer, track on power if
    // the cells see light, or hold still in the dark (the sun is behind, or the lamp is off).
    w->bad_s += dt;
    if (w->state == WING_AIM) {
        restart_aim(w);
        if (w->bad_s < c->fallback_s) return w->angle_deg;
        if (power_uw < c->dark_uw) {
            w->state = WING_DARK;
            return w->angle_deg;
        }
        fall_back(w);
    }
    return wing_step(w, power_uw, dt);
}
