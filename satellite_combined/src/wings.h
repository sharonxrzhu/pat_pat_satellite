// Turns each solar wing toward the light by feel. No hardware in here, so the laptop tests can run it.
//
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
    float sweep_period_s, sweep_settle_s;   // the same for the sweep's small hops: faster, so the body turns less meanwhile
    float dark_uw;                          // below this the wing holds still: nothing to aim at
    float noise;                            // changes smaller than this fraction count as no change
    float noise_abs;                        // ... or smaller than this (mV with WING_DIRECT): the ADC's own jitter
} wing_cfg_t;

typedef enum { WING_OFF, WING_TRACK, WING_DARK, WING_SWEEP } wing_state_t;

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
    float ambient;   // what the cell reads in room light alone (Calibration tab): taken off every reading
    float full;      // what it reads facing the flashlight (Calibration tab sweep); 0 = not calibrated
    float peak;      // the most light above the room seen since the last sweep
    int low_n;       // decisions in a row at under half of the peak: the light has moved, sweep again
} wing_t;

void wing_init(wing_t *w, const wing_cfg_t *cfg);
void wing_start(wing_t *w);              // sweeps, then tracks
void wing_stop(wing_t *w);               // holds the angle it is at
void wing_hold(wing_t *w, float angle);  // stops, and moves to this angle

// Call every control step with the wing's raw reading (ambient is taken off here). Returns the servo angle.
float wing_step(wing_t *w, float power_uw, float dt);
