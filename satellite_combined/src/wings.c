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
    w->state = WING_SWEEP;
    w->sweep_i = -1;
    w->best_uw = -1.0f;
    w->angle_deg = -w->cfg.limit_deg;
    w->step_deg = w->cfg.start_step_deg;
    w->have_last = false;
    w->peak = 0.0f;
    w->low_n = 0;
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
        w->peak = w->best_uw;
        w->low_n = 0;
        return;
    }
    w->angle_deg = next;
}

void wing_stop(wing_t *w) {
    w->state = WING_OFF;
}

void wing_hold(wing_t *w, float angle) {
    w->state = WING_OFF;
    w->angle_deg = clamp(angle, -w->cfg.limit_deg, w->cfg.limit_deg);
}

// Light above the room at full flashlight (Calibration tab sweep), or 0 when not calibrated
static float span(const wing_t *w) {
    return w->full > w->ambient ? w->full - w->ambient : 0.0f;
}

// Smaller changes than this count as no change: a fraction of the reading, but never under the ADC's own jitter,
// nor under 1.5 % of the calibrated span (the flashlight's own flicker and the hand holding it)
static float tol(const wing_t *w, float level) {
    const wing_cfg_t *c = &w->cfg;
    float t = c->noise * level, floor = c->noise_abs, s = 0.015f * span(w);
    if (s > floor) floor = s;
    return t > floor ? t : floor;
}

// Below this much light above the room there's nothing to aim at: wing_dark, or 10 % of the calibrated span
static float dark_level(const wing_t *w) {
    float d = 0.1f * span(w);
    return d > w->cfg.dark_uw ? d : w->cfg.dark_uw;
}

// One decision, from the power at the spot the wing has just been sitting at.
static void decide(wing_t *w, float power) {
    const wing_cfg_t *c = &w->cfg;
    w->power_uw = power;
    if (w->state == WING_SWEEP) {
        sweep(w, power);
        return;
    }
    if (w->state == WING_DARK && power >= dark_level(w)) {
        wing_start(w); // light again, maybe somewhere else: sweep
        return;
    }
    if (power < dark_level(w)) {
        w->state = WING_DARK; // hold still until light comes back
        return;
    }
    w->state = WING_TRACK;
    // The light moved somewhere the small steps won't find (or the satellite turned): sweep the range again
    // The peak fades (about 4 % a second) so a light that dims slowly is followed, not chased with sweeps. A sweep
    // only after 3 s in a row under 40 % of it: a hand-held light wobbles, and the body turning in Follow the
    // light moves the light past the panels; sweeping at every dip kept them sweeping all the time (2026-12-11).
    w->peak *= 0.985f;
    if (power > w->peak) w->peak = power;
    w->low_n = power < 0.4f * w->peak ? w->low_n + 1 : 0;
    if (w->low_n >= 8) {
        wing_start(w);
        return;
    }
    // Compared with the best spot since the last turn, not just the one before: near the peak a single small step
    // changes the power by less than the noise, but a few steps in a row do not.
    if (!w->have_last) {
        w->last_uw = power;
    } else if (power > w->last_uw + tol(w, w->last_uw)) {
        w->last_uw = power; // better: keep going, faster
        w->step_deg = clamp(w->step_deg * 1.5f, c->min_step_deg, c->max_step_deg);
    } else if (power < w->last_uw - tol(w, w->last_uw)) {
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
    power_uw -= w->ambient; // light above the room: only that changes with the wing's angle
    if (power_uw < 0.0f) power_uw = 0.0f;
    // Sweep hops are 10 deg and quick, but the trip out to the first spot can be the whole range: normal timing
    bool hop = w->state == WING_SWEEP && w->sweep_i >= 0 && w->cfg.sweep_period_s > 0.0f;
    float settle = hop ? w->cfg.sweep_settle_s : w->cfg.settle_s, period = hop ? w->cfg.sweep_period_s : w->cfg.period_s;
    if (w->t >= settle) {
        w->sum += power_uw;
        w->n++;
    }
    if (w->t >= period) {
        float avg = w->n > 0 ? w->sum / (float)w->n : power_uw;
        restart_window(w);
        decide(w, avg);
    }
    return w->angle_deg;
}
