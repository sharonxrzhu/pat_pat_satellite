// control.h - satellite command arbitration + safety state machine.
// Pure logic: no hardware calls, time is passed in. That makes it testable on a
// laptop (tools/test_host.c) and keeps the network callback out of motor code.
#ifndef PATPAT_CONTROL_H
#define PATPAT_CONTROL_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"

// Open team question: should light tracking keep running if the remote
// disconnects? 1 = yes (AUTO is autonomous), 0 = remote loss stops everything.
#ifndef PP_AUTO_SURVIVES_LINK_LOSS
#define PP_AUTO_SURVIVES_LINK_LOSS 1
#endif

typedef struct {
    // what the motor should do right now
    pp_mode_t mode;
    int16_t   rate_cdps;        // centi-deg/s, + = clockwise. Ignored in AUTO.
    bool      fault;            // set by motor code via ctl_set_fault()

    // controller ownership + freshness (receiver-local timestamps only)
    uint32_t  owner;            // session id that owns the satellite, 0 = none
    uint32_t  last_seq;
    uint64_t  last_rx_us;       // last accepted packet of any kind
    uint64_t  last_manual_us;   // last accepted SET_RATE
    uint64_t  mode_start_us;    // when NUDGE / DANCE began

    // statistics for the results table
    uint32_t  rx_ok, rx_rejected, seq_gaps;
} ctl_t;

void        ctl_init(ctl_t *c);
pp_result_t ctl_apply(ctl_t *c, const pp_cmd_msg_t *m, uint64_t now_us);
void        ctl_tick(ctl_t *c, uint64_t now_us);     // call every 10 ms
bool        ctl_link_ok(const ctl_t *c, uint64_t now_us);
void        ctl_set_fault(ctl_t *c, bool fault);

#endif
