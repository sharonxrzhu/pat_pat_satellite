// Turns each solar wing toward the light. No hardware in here, so the laptop tests can run it.
//
// v2, the main way (WING_AIM): each wing tip carries two light sensors tilted either side of the wing's face, so their
// ratio says how far the light is above or below the face (pointing.h, sun_estimate). The wing turns a fraction of that
// error each period, a plain closed loop. If the wing's sensors stop giving a usable reading (not answering, or dark
// while the cells still make power) for `fallback_s`, it falls back to tracking by feel on the panel power, below, and
// goes back to aiming as soon as the sensors read again.
//
// The fallback, and v1's only way (WING_TRACK):
// Both cells on a wing face the same way, so one reading cannot say which side the light is on. Instead the wing
// steps a few degrees, waits for the servo to settle, averages the power, and compares it with the best spot since
// it last turned round: better means keep going, faster; clearly worse means turn back with a smaller step. Near the
// peak it rocks a few degrees either side, centred on it, and if the light moves it speeds up again.
//
// Stepping only works where the power changes with angle. With the light behind the wing, most of the swing reads
// the same faint room light, so tracking starts with a sweep: the whole range in big steps, then fine tracking from
// the brightest spot. The same sweep runs again whenever light comes back after dark.
#pragma once
#include <stdbool.h>

typedef struct {
    float limit_deg;                        // never past this either way
    float sweep_step_deg;                   // spacing of the start-up sweep
    float start_step_deg, min_step_deg, max_step_deg;
    float period_s;                         // one step every period
    float settle_s;                         // ignore readings this long after a move, while the servo travels
    float dark_uw;                          // below this the wing holds still: nothing to aim at
    float noise;                            // changes smaller than this fraction count as no change
    // v2 sensor aiming
    float aim_gain;         // fraction of the measured error corrected each aim period
    float aim_period_s;     // the error is averaged over this, then the wing moves
    float aim_deadband_deg; // errors smaller than this leave the wing still (no servo buzz)
    float fallback_s;       // sensors unusable this long, with the cells making power: track on power instead
} wing_cfg_t;

typedef enum { WING_OFF, WING_TRACK, WING_DARK, WING_SWEEP, WING_AIM } wing_state_t;

typedef struct {
    wing_cfg_t cfg;
    wing_state_t state;
    float angle_deg; // where the servo is told to be
    float step_deg;
    float dir;       // +1 or -1
    float power_uw;  // average over the last period
    float last_uw;   // best since the last turn
    bool have_last;
    int sweep_i;          // -1 while travelling to the sweep's first spot
    float best_uw, best_deg;
    float t, sum;
    int n;
    float aim_t, aim_sum; // averaging the sensors' tilt error
    int aim_n;
    float bad_s;          // how long the sensors have been unusable
    bool sensed;          // started with wing_start_sensed: aim when the sensors allow
} wing_t;

void wing_init(wing_t *w, const wing_cfg_t *cfg);
void wing_start(wing_t *w);              // sweeps, then tracks
void wing_stop(wing_t *w);               // holds the angle it is at
void wing_hold(wing_t *w, float angle);  // stops, and moves to this angle

// Call every control step with the wing's power. Returns the angle to send to the servo. Tracks on power only.
float wing_step(wing_t *w, float power_uw, float dt);

// v2: aims on the wing's light sensors while `tilt_ok`, tracking on power when they fail. `tilt_deg` is the light's
// angle above the wing's face (+ = turn the cells up). Use instead of wing_step after wing_start_sensed.
void wing_start_sensed(wing_t *w);
float wing_step_sensed(wing_t *w, bool tilt_ok, float tilt_deg, float power_uw, float dt);
