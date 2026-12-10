// Turns light readings and the gyro into a wheel speed. No hardware in here either.
//
// Sign convention: everything is seen from above, anticlockwise positive. A positive sun error means
// the satellite has to turn anticlockwise (to its own left) to face the sun.
#pragma once
#include <stdbool.h>

typedef enum {
    SUN_NONE,   // too dark to see anything
    SUN_BEHIND, // the rear sensor is the brightest
    SUN_AHEAD,  // error is a real angle
} sun_view_t;

typedef struct {
    sun_view_t view;
    float error; // rad, sign is still usable when the sun is behind
} sun_t;

// `left` and `right` sit 45 degrees either side of the nose, so for a bare bulb they read cos(a - 45)
// and cos(a + 45). atan2 of their difference over their sum gives back the angle a. The rear sensor
// reads room light whenever the bulb is in front, so it gets taken off both.
sun_t sun_estimate(float left, float right, float rear, float dark_lux);

typedef struct {
    float kp_angle, kp_rate, ki_rate;
    float max_rate, search_rate;
    float lock_enter, lock_leave; // rad
    float bleed_rate;             // rad/s^2, the fastest the wheel may be slowed
    float body_inertia, wheel_inertia;
    float wheel_limit;       // rad/s
    float dark_lux;
    // Ratchet (the N20): a weak wheel on a sticky bearing. Unloading winds the wheel slowly right through to
    // the far side instead of stopping at UNLOAD_STOP, so the next push has the whole range to kick with, and
    // the search ratchets the same way instead of turning back. false: as before.
    bool ratchet;
} pointing_cfg_t;

typedef enum { POINT_SEARCH, POINT_TURN, POINT_LOCKED, POINT_UNLOAD } point_state_t;

typedef struct {
    pointing_cfg_t cfg;
    point_state_t state;
    sun_t sun;
    float wheel_cmd; // rad/s relative to the body
    float rate_cmd;  // rad/s the body should be turning at
    float rate_integral;
    float bleed;
    float search_dir;
    float last_error_sign;
    float unload_sign; // which side the wheel was on when unloading began
} pointing_t;

void pointing_init(pointing_t *p, const pointing_cfg_t *cfg);

// Start from the wheel's real speed, so taking over does not jerk the satellite.
void pointing_reset(pointing_t *p, float wheel_speed);

// One control step. `gyro` is the body rate, rad/s. Returns the wheel speed to ask for.
float pointing_step(pointing_t *p, float left, float right, float rear, float gyro, float dt);
