// tools/test_host.c - laptop unit tests for the protocol and satellite state machine.
// Build + run (from patpat/):
//   cc -std=c11 -Wall -Icommon -Isatellite tools/test_host.c common/protocol.c satellite/control.c -o /tmp/pp_test && /tmp/pp_test
#include <stdio.h>
#include <string.h>
#include "protocol.h"
#include "control.h"
#include "config.h"

static int fails, checks;
#define CHECK(cond) do { checks++; if (!(cond)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #cond); } } while (0)

static pp_cmd_msg_t cmd(uint8_t c, uint32_t s, uint32_t q, int16_t v) {
    return (pp_cmd_msg_t){.cmd = c, .session = s, .seq = q, .value = v};
}

int main(void) {
    // ---- CRC check value ----
    CHECK(pp_crc16((const uint8_t *)"123456789", 9) == 0x29B1);

    // ---- encode/decode round trip ----
    uint8_t b[PP_CMD_LEN];
    pp_cmd_msg_t in = cmd(CMD_SET_RATE, 0xA1B2C3D4, 42, -1500), out;
    pp_encode_cmd(&in, b);
    CHECK(b[0] == 0x50 && b[1] == 0x50 && b[3] == CMD_SET_RATE);
    CHECK(b[4] == 0xA1 && b[7] == 0xD4);                       // big-endian
    CHECK(pp_decode_cmd(b, PP_CMD_LEN, &out) == RES_OK);
    CHECK(out.session == in.session && out.seq == 42 && out.value == -1500);

    // ---- rejections ----
    CHECK(pp_decode_cmd(b, 15, &out) == RES_BAD_LEN);
    uint8_t bad[PP_CMD_LEN];
    memcpy(bad, b, PP_CMD_LEN); bad[0] = 0;  CHECK(pp_decode_cmd(bad, PP_CMD_LEN, &out) == RES_BAD_MAGIC);
    memcpy(bad, b, PP_CMD_LEN); bad[2] = 9;  CHECK(pp_decode_cmd(bad, PP_CMD_LEN, &out) == RES_BAD_VERSION);
    memcpy(bad, b, PP_CMD_LEN); bad[9] ^= 1; CHECK(pp_decode_cmd(bad, PP_CMD_LEN, &out) == RES_BAD_CRC);
    pp_cmd_msg_t m = cmd(9, 1, 1, 0); pp_encode_cmd(&m, bad);
    CHECK(pp_decode_cmd(bad, PP_CMD_LEN, &out) == RES_BAD_CMD);
    m = cmd(CMD_SET_RATE, 1, 1, PP_MAX_RATE_CDPS + 1); pp_encode_cmd(&m, bad);
    CHECK(pp_decode_cmd(bad, PP_CMD_LEN, &out) == RES_BAD_VALUE);

    // ---- telemetry round trip ----
    uint8_t tb[PP_TLM_LEN]; pp_tlm_msg_t t = {MODE_DANCE, 7, 99, -300, PP_FLAG_LINK_OK, RES_OK}, t2;
    pp_encode_tlm(&t, tb);
    CHECK(pp_decode_tlm(tb, PP_TLM_LEN, &t2) == RES_OK && t2.ack_seq == 99 && t2.rate == -300);

    // ---- sequence wraparound ----
    CHECK(pp_seq_newer(1, 0xFFFFFFFF));
    CHECK(!pp_seq_newer(5, 5));

    // ---- state machine ----
    ctl_t c; ctl_init(&c);
    uint64_t now = 1000000; const uint32_t S = 0x1234;
    pp_cmd_msg_t k;

    k = cmd(CMD_SET_RATE, S, 1, 2000);
    CHECK(ctl_apply(&c, &k, now) == RES_OK && c.mode == MODE_MANUAL && c.rate_cdps == 2000);
    CHECK(ctl_apply(&c, &k, now) == RES_STALE_SEQ);            // duplicate dropped

    // manual timeout: no command for > 300 ms -> IDLE
    ctl_tick(&c, now + 250000); CHECK(c.mode == MODE_MANUAL);
    ctl_tick(&c, now + 310000); CHECK(c.mode == MODE_IDLE && c.rate_cdps == 0);

    // a heartbeat does NOT keep manual alive
    now += 400000;
    k = cmd(CMD_SET_RATE, S, 2, 1000); ctl_apply(&c, &k, now);
    k = cmd(CMD_HEARTBEAT, S, 3, 0);   ctl_apply(&c, &k, now + 200000);
    ctl_tick(&c, now + 310000); CHECK(c.mode == MODE_IDLE);

    // centred stick (rate 0) must not cancel AUTO
    now += 1000000;
    k = cmd(CMD_AUTO, S, 4, 0);      ctl_apply(&c, &k, now); CHECK(c.mode == MODE_AUTO);
    k = cmd(CMD_SET_RATE, S, 5, 0);  ctl_apply(&c, &k, now); CHECK(c.mode == MODE_AUTO);
    // but pushing the stick takes over
    k = cmd(CMD_SET_RATE, S, 6, -800); ctl_apply(&c, &k, now); CHECK(c.mode == MODE_MANUAL && c.rate_cdps == -800);

    // DANCE runs once, a repeated DANCE does not restart it, STOP cancels it
    now += 1000000;
    k = cmd(CMD_DANCE, S, 7, 0); ctl_apply(&c, &k, now); CHECK(c.mode == MODE_DANCE);
    uint64_t start = c.mode_start_us;
    k = cmd(CMD_DANCE, S, 8, 0); ctl_apply(&c, &k, now + 500000); CHECK(c.mode_start_us == start);
    k = cmd(CMD_HEARTBEAT, S, 9, 0); ctl_apply(&c, &k, now + 650000);
    ctl_tick(&c, now + 700000); CHECK(c.mode == MODE_DANCE && c.rate_cdps == -2000);   // 2nd step
    k = cmd(CMD_STOP, S, 10, 0); ctl_apply(&c, &k, now + 700000);
    ctl_tick(&c, now + 710000); CHECK(c.mode == MODE_IDLE && c.rate_cdps == 0);

    // dance ends by itself (bounded): keep link alive with heartbeats
    now += 1000000;
    k = cmd(CMD_DANCE, S, 11, 0); ctl_apply(&c, &k, now);
    uint32_t q = 12;
    for (uint64_t dt = 0; dt < 4000000; dt += 100000) {
        k = cmd(CMD_HEARTBEAT, S, q++, 0); ctl_apply(&c, &k, now + dt); ctl_tick(&c, now + dt);
    }
    CHECK(c.mode == MODE_IDLE);

    // nudge is bounded
    now += 5000000;
    k = cmd(CMD_RIGHT, S, q++, 0); ctl_apply(&c, &k, now); CHECK(c.mode == MODE_NUDGE && c.rate_cdps > 0);
    ctl_tick(&c, now + PP_NUDGE_US + 10000); CHECK(c.mode == MODE_IDLE);

    // another remote can't steal an active session...
    k = cmd(CMD_SET_RATE, 0x9999, 1, 1000);
    CHECK(ctl_apply(&c, &k, now + 100000) == RES_NOT_OWNER);
    // ...but anyone's STOP stops it, without taking ownership
    { uint32_t owner = c.owner; k = cmd(CMD_AUTO, owner, q++, 0); ctl_apply(&c, &k, now + 100000);
      k = cmd(CMD_STOP, 0x9999, 7, 0);
      CHECK(ctl_apply(&c, &k, now + 150000) == RES_OK && c.mode == MODE_IDLE && c.owner == owner); }
    // ...but can take over after the owner is silent for 2 s, starting IDLE
    k = cmd(CMD_HEARTBEAT, 0x9999, 1, 0);
    CHECK(ctl_apply(&c, &k, now + 2500000) == RES_OK && c.owner == 0x9999 && c.mode == MODE_IDLE);

    // faults block motion, STOP still accepted
    ctl_set_fault(&c, true);
    k = cmd(CMD_SET_RATE, 0x9999, 2, 1000); CHECK(ctl_apply(&c, &k, now + 2500000) == RES_SAFE_MODE);
    ctl_tick(&c, now + 2510000); CHECK(c.mode == MODE_SAFE && c.rate_cdps == 0);

    printf("%d/%d checks passed\n", checks - fails, checks);
    return fails != 0;
}
