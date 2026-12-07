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
    float error;   // rad, the body's yaw error; sign is still usable when the sun is behind
    float tilt[2]; // rad, each wing's tilt error [0 right, 1 left]: + = the light is above the wing's face, toward
                   // its upper edge, so the wing should turn its cells upward
    bool tilt_ok[2];
} sun_t;

// v2: two light sensors at each wing tip, on a printed wedge. Seen in the wing's own frame (its face normal forward,
// its upper edge up), the upper sensor's normal is tilted `tilt` toward the upper edge about the hinge, the lower one
// `tilt` the other way, and both are canted `cant` outward toward their own wing tip. For a bulb (cosine response)
// with room light taken off, per wing (U - D) / (U + D) = tan(tilt error) * tan(tilt), and over both wings
// (L - R) / (L + R) = tan(yaw error) * tan(cant) / cos(tilt), with L and R each wing's U + D. (Exact while the wings
// face the light's height; the yaw gain falls as cos(elevation) away from that, which only slows the turn.)
typedef struct {
    float tilt_tan; // tan(tilt)
    float yaw_k;    // tan(cant) / cos(tilt)
    float dark_lux; // under this on every sensor, there is no sun
    float wing_dark_lux; // a wing's two sensors, room light taken off, must add up to this for its tilt to count
} sun_geom_t;

typedef struct {
    float upper, lower; // lux
    bool ok;            // both read
} wing_light_t;

sun_geom_t sun_geometry(float tilt_deg, float cant_deg, float dark_lux, float wing_dark_lux);

// The rear sensor reads room light whenever the bulb is in front, so the dimmest of all five is taken off each. Sun
// behind: the rear sensor reads more than any wing sensor (the error's sign then says which side is brighter).
sun_t sun_estimate(const wing_light_t *right, const wing_light_t *left, float rear, const sun_geom_t *g);

typedef struct {
    float kp_angle, kp_rate, ki_rate;
    float max_rate, search_rate;
    float lock_enter, lock_leave; // rad
    float bleed_rate;             // rad/s^2, the fastest the wheel may be slowed
    float body_inertia, wheel_inertia;
    float wheel_limit;       // rad/s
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
} pointing_t;

void pointing_init(pointing_t *p, const pointing_cfg_t *cfg);

// Start from the wheel's real speed, so taking over does not jerk the satellite.
void pointing_reset(pointing_t *p, float wheel_speed);

// One control step from this tick's sun estimate. `gyro` is the body rate, rad/s. Returns the wheel speed to ask for.
float pointing_step(pointing_t *p, const sun_t *sun, float gyro, float dt);
