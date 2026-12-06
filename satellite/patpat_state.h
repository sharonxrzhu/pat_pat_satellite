// patpat_state.h - read-only view of the satellite state for teammates.
// Xinrong: call patpat_get_snapshot() from the face code (any core) to pick an
// expression, e.g. MANUAL -> focused, AUTO -> curious, DANCE -> happy,
// link_ok == false -> sad/lonely, fault -> worried.
#ifndef PATPAT_STATE_H
#define PATPAT_STATE_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"

typedef struct {
    pp_mode_t mode;
    int16_t   target_rate_cdps;   // centi-deg/s, + = clockwise
    uint32_t  last_command_ms;    // ms since boot of last accepted packet
    bool      link_ok;            // remote heard within the last 0.5 s
    bool      fault;
} patpat_snapshot_t;

// Thread/core safe copy of the latest state (updated every 10 ms).
void patpat_get_snapshot(patpat_snapshot_t *out);

#endif
