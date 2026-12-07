// motion.h - turntable motion: the receiver's interface to the motor side.
//
// The receiver calls motion_update() every 10 ms with what the satellite should
// do. motion.c (motor + gyro + light sensors) does the rest: closed-loop speed,
// sun tracking in AUTO, stall / wrong-direction protection.
// motion_mock.c (two LEDs) still implements the first three functions, for
// testing the radio side without the motor hardware.
#ifndef PATPAT_MOTION_H
#define PATPAT_MOTION_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"

void motion_init(void);

// mode: IDLE -> brake (hold still). SAFE -> motor off.
// MANUAL/NUDGE/DANCE -> turn at rate_cdps (centi-deg/s, + = clockwise).
// AUTO -> sweep 360 deg with the light sensor, then face the brightest direction.
void motion_update(pp_mode_t mode, int16_t rate_cdps);

// True while the motor code has shut the motor off (stall, wrong way, overspeed).
// Clears itself after FAULT_HOLD_S.
bool motion_fault(void);

// AUTO sub-states (the proposal's ACQUIRE / SUN_HOLD / ECLIPSE).
//   SWEEP: turning to measure light all around (full 360, or a small local check)
//   TRACK: turning back to the brightest yaw found
//   HOLD : facing it, watching for the light to move
typedef enum { SUN_OFF, SUN_SWEEP, SUN_TRACK, SUN_HOLD, SUN_ECLIPSE } sun_state_t;

typedef struct {
    bool        imu_ok;
    float       rate_dps;      // measured, + = clockwise
    float       target_dps;    // what the speed loop is aiming for
    float       yaw_deg;       // integrated gyro since boot (commanded rate if no gyro)
    float       accel_g;
    int16_t     duty;          // permille sent to the motor
    bool        light_ok;
    float       lux, peak_lux;  // latest reading; best found by the last sweep
    float       light_level;    // 0..1 log scale
    float       sun_err;        // -1..+1: where the target is (+ = clockwise), for the face
    sun_state_t sun;
    float       energy;        // 0..100 virtual battery ("hunger")
    uint32_t    bumps;         // accelerometer jolts since boot
    uint32_t    last_bump_ms;
    bool        fault;
    const char *fault_why;
} motion_status_t;

void        motion_get_status(motion_status_t *out);   // core 0 only
const char *motion_sun_name(sun_state_t s);

#endif
