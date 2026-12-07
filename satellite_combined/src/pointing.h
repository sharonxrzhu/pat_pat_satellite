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
    bool yaw_ok[2]; // that wing gave its own yaw (three or more sensors)
} sun_t;

// v2: four light sensors in a strip at each wing tip, like a 4-quadrant coarse sun sensor. In the wing's own frame
// (f = its face normal, forward at servo 0; e = toward its upper edge; o = outward, toward its tip) a sensor's normal is
//     n = cos(cant) * (cos(tilt) f +/- sin(tilt) e) +/- sin(cant) o
// with + for the upper (resp. outer) sensors and - for the lower (resp. inner) ones. For a bulb (cosine response) with
// room light taken off, over a wing's four sensors
//     (U - D) / (U + D) = (Le / Lf) * tan(tilt) = tan(tilt error) * tan(tilt)
//     (O - I) / (O + I) = (Lo / Lf) * tan(cant) / cos(tilt)
// where (Lf, Le, Lo) is the light's direction in the wing frame. sun_estimate() does the same thing more generally: a
// least-squares fit of (Lf, Le, Lo) to whichever of the wing's sensors read (three are enough), so a dropped sensor
// costs accuracy, not the answer. Each wing's tilt error is atan2(Le, Lf) in its own frame (immune to its servo's
// offset), and its yaw comes from turning that direction into the body frame with the wing's servo angle. The body's
// yaw error is the light-weighted average of the wings'.
//
// Dropouts: a wing with only one pair left (two sensors) still gets a tilt, from that pair's (U - D) / (U + D)
// (exact while the light is square to the wing in yaw), but no yaw. With no wing able to give a yaw, the sensors of
// both wings are fitted together in the body frame. With fewer than three useful sensors anywhere the yaw is a rough
// light-weighted average of the normals, good for its sign.
typedef struct {
    float tilt_tan, cant_tan; // tan(tilt), tan(cant)
    float ct, st, cc, sc;     // cos and sin of tilt and cant
    float dark_lux;           // under this on every sensor, there is no sun
    float wing_dark_lux;      // a wing's sensors, room light taken off, must add up to this for its tilt to count
} sun_geom_t;

// Sensor order on a wing, the same as winglight.h: index = pair * 2 + lower, pair 0 inner, 1 outer
enum { SUN_UI = 0, SUN_DI = 1, SUN_UO = 2, SUN_DO = 3, SUN_N = 4 };

typedef struct {
    float lux[SUN_N]; // gain applied
    bool ok[SUN_N];   // read, and not saturated
    float angle;      // rad, where the wing's servo is: + = cells up
} wing_light_t;

sun_geom_t sun_geometry(float tilt_deg, float cant_deg, float dark_lux, float wing_dark_lux);

// Sensor s's normal on wing w (0 right, 1 left) at servo angle `angle`, in the body frame (x nose, y left, z up)
void sun_sensor_normal(const sun_geom_t *g, int wing, int s, float angle, float n[3]);

// The rear sensor reads room light whenever the bulb is in front, so the dimmest of all nine is taken off each. Sun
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
