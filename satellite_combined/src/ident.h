// The maths of `cal` and `id`, with no hardware in it, so the laptop tests can check it on the simulated plant.
// AI-written, see README.md.
//
// Everything is in the satellite's own sign convention unless it says raw: + = anticlockwise seen from above.
#pragma once
#include <stdbool.h>

// --- cal: directions and the gyro's scale -------------------------------------------------------------------------

// The gyro's sign and scale from one body turn seen two ways: `gyro_raw_rad`, the raw gyro (bias off, no sign, no
// scale) integrated over the turn, and `true_rad`, the same turn from a reference that already knows anticlockwise
// (the calibrated bottom compass). Needs a turn of at least `min_rad` on both, else returns false.
bool ident_gyro_from_turn(float gyro_raw_rad, float true_rad, float min_rad, float *sign, float *scale);

// WHEEL_SIGN from a wheel pulse: the wheel's raw speed change (encoder counting up is +) and the body's reaction in
// the satellite's convention. The body always turns against the wheel, so the wheel's true direction is the
// opposite of the body's. Returns 0 if either is too small to tell (under the minimums).
float ident_wheel_sign(float wheel_raw_change, float body_true_change, float min_wheel, float min_body);

// --- id inertia: body inertia from a wheel speed step --------------------------------------------------------------

// Angular momentum: J_wheel * (change in the wheel's speed over the ground) + J_body * (change in the body's rate)
// = -(the stand bearing's drag, integrated). The wheel's speed over the ground is its speed relative to the body plus
// the body's rate. Without drag one step would give J_body directly (ident_inertia). The bearing's drag is not small
// (sealed bearings: a third of the answer over a 0.2 s spin-up), so ident_inertia_fit fits J_body and a constant
// (coulomb) drag together, by least squares over the whole step: from the moment the body breaks free until it
// stops again or the trace ends. Samples at 100 Hz: t (s), rel (wheel relative to body, rad/s), body (rad/s).
float ident_inertia(float wheel_rel_change, float body_change, float j_wheel);

typedef struct {
    float j_body;   // kg m^2
    float coulomb;  // N m, the drag fitted alongside
    float simple;   // J_body from the plain momentum balance at the body's fastest, ignoring drag
    int used;
} inertia_fit_t;

bool ident_inertia_fit(const float *t, const float *rel, const float *body, int n, int i_step, float j_wheel,
                       float w_min, inertia_fit_t *fit);

// --- id drag: the stand bearing's drag from a coast-down ----------------------------------------------------------

// Fits the coast-down after a wheel step: the wheel is held at a speed relative to the body, so body and wheel slow
// together on the stand's drag alone. Angular momentum H = J_body w + J_wheel (rel + w) falls by the drag's integral:
// H(t0) - H(t) = coulomb * (integral of sign(w)) + viscous * (angle turned). Least squares for the two, in this integral
// form, so the wheel loop's small speed wobbles (which move momentum between wheel and body) do not bias it. From the
// first sample until the body stops (|w| < w_min, where the bearing sticks). r2: how much of H's fall the fit explains.
typedef struct {
    float coulomb;  // N m, constant drag
    float viscous;  // N m s/rad, drag that grows with speed
    float r2;
    int used;       // samples in the fit
} drag_fit_t;

bool ident_drag_fit(const float *t, const float *rel, const float *w, int n, float j_body, float j_wheel, float w_min,
                    drag_fit_t *fit);
