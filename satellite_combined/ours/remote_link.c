// remote_link.c - the satellite end of Ashee's remote link, moved from
// satellite/main.c into Nina's firmware. Nina's lwIP runs in polled mode from
// her main loop, so the UDP callback below runs inside link_poll(): no locks.
#include "remote_link.h"

#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"

#include "../../common/config.h"   // OUR config (ports, timeouts), not Nina's src/config.h
#include "protocol.h"
#include "control.h"
#include "patpat_state.h"

#define DEG_TO_RAD 0.017453293f

static ctl_t           ctl;
static struct udp_pcb *cmd_pcb, *tlm_pcb;
static ip_addr_t       owner_addr;
static bool            have_owner_addr;
static uint32_t        rx_bad;
static bool            stop_evt;
static rl_facts_t      facts;
static uint8_t         last_mode = 0xFF;
static bool            enabled;

static void send_tlm(const ip_addr_t *to, uint32_t ack_seq, pp_result_t res, uint64_t now) {
    pp_tlm_msg_t t = {
        .mode = ctl.mode, .session = ctl.owner, .ack_seq = ack_seq,
        .rate = ctl.rate_cdps, .result = res,
        .flags = (ctl_link_ok(&ctl, now) ? PP_FLAG_LINK_OK : 0) | (ctl.fault ? PP_FLAG_FAULT : 0)
               | (facts.patted ? PP_FLAG_PATTED : 0),
    };
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, PP_TLM_LEN, PBUF_RAM);
    if (!p) return;
    pp_encode_tlm(&t, (uint8_t *)p->payload);
    udp_sendto(tlm_pcb, p, to, PP_TLM_PORT);
    pbuf_free(p);
}

static void cmd_recv(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *addr, u16_t port) {
    (void)arg; (void)pcb; (void)port;
    if (!p) return;
    uint8_t buf[PP_CMD_LEN];
    pp_cmd_msg_t m;
    pp_result_t res = RES_BAD_LEN;
    if (p->tot_len == PP_CMD_LEN && pbuf_copy_partial(p, buf, PP_CMD_LEN, 0) == PP_CMD_LEN)
        res = pp_decode_cmd(buf, PP_CMD_LEN, &m);
    pbuf_free(p);
    if (res != RES_OK) { rx_bad++; return; }

    uint64_t now = time_us_64();
    pp_result_t r = ctl_apply(&ctl, &m, now);
    if (r == RES_OK && m.session == ctl.owner) {
        ip_addr_copy(owner_addr, *addr);
        have_owner_addr = true;
    }
    if (r == RES_OK && m.cmd == CMD_STOP) stop_evt = true;
    if (m.cmd != CMD_HEARTBEAT && m.cmd != CMD_SET_RATE)
        printf("remote: %s seq=%lu -> %s\n", pp_cmd_name(m.cmd), (unsigned long)m.seq, pp_result_name(r));
    send_tlm(addr, m.seq, r, now);          // ACK every command (the remote measures RTT)
}

void remote_link_init(bool on) {
    ctl_init(&ctl);
    enabled = on;
    if (!on) {
        printf("remote: off (REMOTE_ENABLE 0): turn from the ground station's Controller page\n");
        return;
    }
    cmd_pcb = udp_new_ip_type(IPADDR_TYPE_ANY);
    tlm_pcb = udp_new_ip_type(IPADDR_TYPE_ANY);
    if (!cmd_pcb || !tlm_pcb || udp_bind(cmd_pcb, IP_ANY_TYPE, PP_CMD_PORT) != ERR_OK) {
        printf("remote: could not open UDP %d\n", PP_CMD_PORT);
        return;
    }
    udp_recv(cmd_pcb, cmd_recv, NULL);
    printf("remote: listening for the X15 remote on UDP %d\n", PP_CMD_PORT);
}

void remote_link_tick(const rl_facts_t *f) {
    static uint64_t next_tlm;
    uint64_t now = time_us_64();
    facts = *f;
    if (!enabled) return; // the face reads `facts`; the remote's state machine and telemetry stay quiet
    ctl_set_fault(&ctl, f->fault);
    ctl_tick(&ctl, now);
    if (ctl.mode != last_mode) {
        printf("remote: mode -> %s\n", pp_mode_name(ctl.mode));
        last_mode = ctl.mode;
    }
    if (now >= next_tlm) {
        next_tlm = now + PP_TLM_PERIOD_US;
        if (have_owner_addr && ctl_link_ok(&ctl, now)) send_tlm(&owner_addr, ctl.last_seq, RES_OK, now);
    }
}

rl_mode_t remote_link_mode(void) {
    switch (ctl.mode) {
    case MODE_MANUAL: case MODE_NUDGE: return RL_TURN;
    case MODE_DANCE:  return RL_DANCE;
    case MODE_AUTO:   return RL_AUTO;
    case MODE_SAFE:   return RL_SAFE;
    default:          return RL_IDLE;
    }
}

float remote_link_rate(void) { return -(ctl.rate_cdps / 100.0f) * DEG_TO_RAD; }

bool remote_link_take_stop(void) {
    bool s = stop_evt;
    stop_evt = false;
    return s;
}

bool remote_link_connected(void) { return ctl_link_ok(&ctl, time_us_64()); }

void remote_link_print_status(void) {
    if (!enabled) {
        printf("remote: off (REMOTE_ENABLE 0)\n");
        return;
    }
    printf("remote: mode %s, rate %d cdeg/s, linked %d, owner %08lx, ok %lu, rejected %lu, bad %lu, gaps %lu\n",
           pp_mode_name(ctl.mode), ctl.rate_cdps, remote_link_connected(), (unsigned long)ctl.owner,
           (unsigned long)ctl.rx_ok, (unsigned long)ctl.rx_rejected, (unsigned long)rx_bad,
           (unsigned long)ctl.seq_gaps);
}

// Xinrong's face reads this (it was in satellite/main.c before).
void patpat_get_snapshot(patpat_snapshot_t *out) {
    uint64_t now = time_us_64();
    static const pp_mode_t from_rl[] = {[RL_IDLE] = MODE_IDLE, [RL_TURN] = MODE_MANUAL, [RL_AUTO] = MODE_AUTO,
                                        [RL_DANCE] = MODE_DANCE, [RL_SAFE] = MODE_SAFE};
    *out = (patpat_snapshot_t){
        .mode = enabled ? (pp_mode_t)ctl.mode : from_rl[facts.face_mode],
        .target_rate_cdps = enabled ? ctl.rate_cdps : facts.face_rate_cdps,
        .last_command_ms = (uint32_t)(ctl.last_rx_us / 1000),
        .link_ok = enabled ? ctl_link_ok(&ctl, now) : facts.station,
        .fault = facts.fault,
        .measured_rate_cdps = facts.measured_rate_cdps,
        .sun = facts.sun,
        .sun_err_pct = facts.sun_err_pct,
        .light_pct = facts.light_pct,
        .energy = facts.energy,
        .last_bump_ms = 0,
    };
}
