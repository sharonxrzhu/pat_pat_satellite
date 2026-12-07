// control.c - see control.h
#include "control.h"
#include "config.h"

// Placeholder dance: bounded (about 3.7 s), interruptible by STOP or the joystick.
// Nina can swap these steps for whatever looks good on the real base.
typedef struct { int16_t rate_cdps; uint16_t ms; } dance_step_t;
static const dance_step_t DANCE[] = {
    { 2000, 600}, {-2000, 600}, { 2000, 600}, {-2000, 600},
    {    0, 300}, { 3000, 1000},
};
#define DANCE_STEPS (sizeof DANCE / sizeof DANCE[0])

static void go(ctl_t *c, pp_mode_t mode, int16_t rate, uint64_t now) {
    c->mode = mode;
    c->rate_cdps = rate;
    c->mode_start_us = now;
}

void ctl_init(ctl_t *c) {
    *c = (ctl_t){0};
    c->mode = MODE_IDLE;
}

void ctl_set_fault(ctl_t *c, bool fault) {
    c->fault = fault;
    if (fault) go(c, MODE_SAFE, 0, c->last_rx_us);
}

bool ctl_link_ok(const ctl_t *c, uint64_t now) {
    return c->owner != 0 && now - c->last_rx_us < PP_LINK_TIMEOUT_US;
}

pp_result_t ctl_apply(ctl_t *c, const pp_cmd_msg_t *m, uint64_t now) {
    // 0. STOP from anyone: a second remote or pp_send.py must be able to stop the satellite even while another
    //    session owns it. It changes no ownership and needs no sequence check (stopping twice is harmless).
    if (m->cmd == CMD_STOP && c->owner != 0 && m->session != c->owner && now - c->last_rx_us <= PP_OWNER_RELEASE_US) {
        go(c, c->fault ? MODE_SAFE : MODE_IDLE, 0, now);
        return RES_OK;
    }
    // 1. Ownership: first remote to talk owns the satellite. A different session
    //    can take over only after the owner has been silent for 2 s (e.g. the
    //    remote rebooted). Never silently steal an active session.
    if (c->owner == 0 || now - c->last_rx_us > PP_OWNER_RELEASE_US) {
        if (c->owner != m->session) {
            c->owner = m->session;
            c->last_seq = m->seq - 1;
            go(c, c->mode == MODE_AUTO ? MODE_AUTO : MODE_IDLE, 0, now); // no stale resume
        }
    } else if (m->session != c->owner) {
        c->rx_rejected++;
        return RES_NOT_OWNER;
    }

    // 2. Freshness: drop duplicates and out-of-order packets.
    if (!pp_seq_newer(m->seq, c->last_seq)) {
        c->rx_rejected++;
        return RES_STALE_SEQ;
    }
    uint32_t gap = m->seq - c->last_seq - 1;
    if (gap < 100000) c->seq_gaps += gap;
    c->last_seq = m->seq;
    c->last_rx_us = now;
    c->rx_ok++;

    // 3. Faults: only STOP is meaningful while the motor code reports a fault.
    if (c->fault && m->cmd != CMD_STOP) return RES_SAFE_MODE;

    // 4. The command itself.
    switch (m->cmd) {
    case CMD_STOP:
        go(c, c->fault ? MODE_SAFE : MODE_IDLE, 0, now);
        break;
    case CMD_LEFT:
        go(c, MODE_NUDGE, -PP_NUDGE_RATE_CDPS, now);
        break;
    case CMD_RIGHT:
        go(c, MODE_NUDGE, PP_NUDGE_RATE_CDPS, now);
        break;
    case CMD_AUTO:
        go(c, MODE_AUTO, 0, now);
        break;
    case CMD_DANCE:
        // A retransmitted DANCE has a new seq, so "already dancing" is what
        // stops a held/repeated button from restarting the routine.
        if (c->mode != MODE_DANCE) go(c, MODE_DANCE, DANCE[0].rate_cdps, now);
        break;
    case CMD_SET_RATE:
        if (m->value != 0) {
            // deliberate joystick push takes over from AUTO / DANCE / IDLE
            if (c->mode != MODE_MANUAL) go(c, MODE_MANUAL, m->value, now);
            c->rate_cdps = m->value;
            c->last_manual_us = now;
        } else if (c->mode == MODE_MANUAL) {
            // released stick: hold zero; timeout then drops us to IDLE
            c->rate_cdps = 0;
            c->last_manual_us = now;
        }
        // a zero rate while in AUTO/DANCE is ignored: centring the stick
        // must never cancel autonomous behaviour.
        break;
    case CMD_HEARTBEAT:
    default:
        break;   // liveness only; never extends a manual command
    }
    return RES_OK;
}

void ctl_tick(ctl_t *c, uint64_t now) {
    if (c->fault) { c->mode = MODE_SAFE; c->rate_cdps = 0; return; }

    bool link = ctl_link_ok(c, now);
    uint64_t t = now - c->mode_start_us;

    switch (c->mode) {
    case MODE_MANUAL:
        if (now - c->last_manual_us > PP_MANUAL_TIMEOUT_US) go(c, MODE_IDLE, 0, now);
        break;
    case MODE_NUDGE:
        if (t > PP_NUDGE_US || !link) go(c, MODE_IDLE, 0, now);
        break;
    case MODE_DANCE: {
        if (!link) { go(c, MODE_IDLE, 0, now); break; }
        uint64_t ms = t / 1000, acc = 0;
        unsigned i = 0;
        while (i < DANCE_STEPS && ms >= acc + DANCE[i].ms) acc += DANCE[i++].ms;
        if (i >= DANCE_STEPS) go(c, MODE_IDLE, 0, now);
        else c->rate_cdps = DANCE[i].rate_cdps;
        break;
    }
    case MODE_AUTO:
        if (!PP_AUTO_SURVIVES_LINK_LOSS && !link) go(c, MODE_IDLE, 0, now);
        break;
    case MODE_SAFE:
        go(c, MODE_IDLE, 0, now);   // fault cleared
        break;
    default:
        break;
    }
}
