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
    bool yaw_ok[2]; // that wing's light went into the yaw (at least one of its sensors read)
} sun_t;

// v2: two light sensors at each wing tip, a two-head cosine sun sensor. In a wing's own frame (f its face normal,
// forward at servo 0; e toward its upper edge; o outward along the hinge, toward its tip) the normals are
//     n = cos(cant) (cos(tilt) f +/- sin(tilt) e) + sin(cant) o
// + for the upper sensor, - for the lower; both canted outward. o is the hinge axis, so a light's part along it (its
// sideways part y in the body, + left) is the same at any servo angle. For a bulb (cosine response) with room light
// taken off, with A = 2 cos(cant) cos(tilt), B = 2 sin(cant), C = 2 cos(cant) sin(tilt), P the light's part in the
// plane square to the hinge and tau each wing's tilt error:
//     S_right = U + D = A P cos(tau_r) - B y        S_left = A P cos(tau_l) + B y        V = U - D = C P sin(tau)
// P is the same for both wings whatever their servo angles, so equating P^2 from the two wings gives y in closed form:
//     y = (S_left - S_right - (V_right^2 - V_left^2) / (tan(tilt)^2 (S_left + S_right))) / 2B
// then each wing's tilt error is atan2(V, (S -/+ B y) tan(tilt)) (the cant's share taken back out) and the yaw error
// atan2(y, P). Exact for a cosine sensor at any servo angles and any distance. For a light level with the wings and
// both wings on it this is (S_left - S_right) / (S_left + S_right) = tan(cant) tan(yaw) / cos(tilt). With the light
// up at elevation el the error reads the light's sideways angle, a little under the heading error, which only slows the
// turn. A bulb close up adds its own parallax (the nearer tip is closer and sees more): zero is still zero, the error
// reads bigger (about 3x at 10 deg with the bulb 600 mm from the axle), which yaw_gain can take back out.
//
// Field of view: a wing sees the light until n.L reaches 0, about 90 + atan(tan(cant) / cos(tilt)) = 106 deg to its
// own side with the wing flat. Past 90 deg the rear sensor reads more (behind), and while one wing still sees it the
// side is known; past about 106 deg neither does and the search turns anticlockwise. One wing dark while the other
// sees the light (the light far round on its side): the error saturates at +-90 deg toward the lit wing.
//
// Dropouts: a wing with one sensor left gives no tilt (it tracks on power), and is taken as aimed for the yaw
// (S = twice its sensor, V = 0). With no sensor on a wing there is no yaw at all (error 0, yaw_ok false): `point` stops.
typedef struct {
    float tilt_tan; // tan(tilt)
    float cc_ct;    // cos(cant) cos(tilt)
    float sc;       // sin(cant)
    float yaw_gain; // the sideways part is scaled by this before the angle is taken: 1 (sun_geometry's) is exact for a
                    // far light; a bulb close up reads big (the nearer tip sees more too), which this can take out
    float dark_lux; // under this on every sensor, there is no sun
    float wing_dark_lux; // a wing's two sensors, room light taken off, must add up to this for its tilt to count
} sun_geom_t;

// Sensor order on a wing, the same as winglight.h
enum { SUN_UPPER = 0, SUN_LOWER = 1, SUN_N = 2 };

typedef struct {
    float lux[SUN_N]; // gain applied
    bool ok[SUN_N];   // read, and not saturated
} wing_light_t;

sun_geom_t sun_geometry(float tilt_deg, float cant_deg, float dark_lux, float wing_dark_lux);

// The rear sensor reads room light whenever the bulb is in front, so the dimmest of all five is taken off each. Sun
// behind: the rear sensor reads more than any wing sensor; the error is then +-90 deg toward a clearly brighter wing,
// else 0.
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
