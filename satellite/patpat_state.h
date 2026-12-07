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
    // from motion.c (turntable)
    int16_t   measured_rate_cdps; // gyro, + = clockwise (0 if no IMU)
    uint8_t   sun;                // sun_state_t: SUN_OFF/SWEEP/TRACK/HOLD/ECLIPSE
    int8_t    sun_err_pct;        // -100..100, + = light is to the clockwise side
    uint8_t   light_pct;          // 0..100 average light
    uint8_t   energy;             // 0..100 virtual battery
    uint32_t  last_bump_ms;       // last accelerometer jolt (0 = never)
} patpat_snapshot_t;

// Thread/core safe copy of the latest state (updated every 10 ms).
void patpat_get_snapshot(patpat_snapshot_t *out);

#endif
