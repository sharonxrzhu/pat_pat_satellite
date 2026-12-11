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

// The flashlight calibration from the station's Calibration tab, which replaces the atan2 above when loaded.
// With the room light taken off each sensor, rho = (L - R) / (L + R) goes from -1 (only the right one sees it)
// to +1 (only the left), whatever the brightness or distance. The station measured which angle each rho means
// and sends the answer as a table at SUNCAL_N evenly spaced rho, which is read back with straight lines between
// them. Past the last angle the station recorded, the table holds the edge.
#define SUNCAL_N 41
typedef struct {
    bool on;
    float room[2];       // lux, left and right, measured with the flashlight off
    float min;           // lux above the room on both together: less than this is no light
    float ang[SUNCAL_N]; // rad, + to the left, at rho = -1 + 2 i / (SUNCAL_N - 1), never decreasing
} suncal_t;
extern suncal_t suncal;
float suncal_angle(float rho); // rad

// How hard each light reading pulls the tracked sun angle, rad/s (pointing.c). Lower is smoother, higher notices
// a moved light sooner. 3 by default; `set track_w` changes it live.
extern float track_w;

// Kick (the N20 on a sticky bearing, measured 2026-12-10): the bearing holds until the wheel's speed changes by about
// 700 rpm at once, and a slow push only fills the wheel. So when the body is stuck and has to move, the wheel is
// stepped by kick_rpm at once and the rate loop takes over as soon as the body moves. 0: the old slow push instead.
// `set kick <rpm>` live.
extern float kick_rpm;
// With kicks: a wheel past this fraction of its limit, with the body barely moving, is wound back to rest so the
// next kick has room (bench 2026-12-10: over a sequence the wheel crept to its limit). `set unload_at` live.
extern float unload_at;
// Which way a positive light angle turns the body: +1 or -1. Follow the light turned away from it on the bench
// (2026-12-11) with the spin-calibration table as it was, so the measured light angle is multiplied by this.
// `set light_sign -1` live; LIGHT_SIGN in config.h at start-up.
extern float light_sign;
// Following a moving light (a flashlight swung back and forth): when it slips out of the sensors' view, keep
// steering on where the tracker says it went for this long before searching. `set lost_hold` (s) live.
extern float lost_hold;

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
    float kick_wait;   // s left to see whether the last kick freed the body
    float stuck_s;     // s the body has been stuck with no kick possible
    float still_s;     // s the gyro has read stuck without a break (a reversal passes through 0 for one tick)
    float slow_s;      // s the body has been slower than SLOW_RATE without a break
    float lost_s;      // s the light has been out of view while following it (lost_hold)
    float sat_s;       // s the wheel has sat at its limit
    float gyro_f;      // gyro smoothed (GYRO_TAU): the wheel near full speed shakes the raw reading by 5-11 deg/s
    // Tracker: the sun's angle and how fast it moves, carried between light readings by the gyro (pointing.c)
    bool tracking;
    float aim;      // rad, the tracked sun error: what the controller steers on while the sun is ahead
    float sun_rate; // rad/s, how fast the sun itself moves (seen from above, anticlockwise +)
} pointing_t;

void pointing_init(pointing_t *p, const pointing_cfg_t *cfg);

// Start from the wheel's real speed, so taking over does not jerk the satellite.
void pointing_reset(pointing_t *p, float wheel_speed);

// One control step. `gyro` is the body rate, rad/s. Returns the wheel speed to ask for.
float pointing_step(pointing_t *p, float left, float right, float rear, float gyro, float dt);

// The same controller steering on an angle error that is already known, rad (+ = turn anticlockwise): a heading from
// the gyro in angle mode (`angle <deg>`), instead of the sun from the light sensors.
float pointing_step_angle(pointing_t *p, float error, float gyro, float dt);
