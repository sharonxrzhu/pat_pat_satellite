#include "foc_math.h"

#include <math.h>

#define SQRT3 1.73205080757f
#define RPM_TO_RAD (TWO_PI_F / 60.0f)

float clampf(float v, float lo, float hi) {
    return v < lo ? lo : v > hi ? hi : v;
}

float wrap_2pi(float angle) {
    float a = fmodf(angle, TWO_PI_F);
    return a < 0.0f ? a + TWO_PI_F : a;
}

float wrap_pi(float angle) {
    float a = wrap_2pi(angle);
    return a > PI_F ? a - TWO_PI_F : a;
}

duties_t svpwm(float uq, float theta_e, float vbus) {
    // q axis to fixed two-phase voltages, then to the three phases
    float s = sinf(theta_e), c = cosf(theta_e);
    float alpha = -uq * s, beta = uq * c;
    float a = alpha;
    float b = -0.5f * alpha + 0.5f * SQRT3 * beta;
    float c3 = -0.5f * alpha - 0.5f * SQRT3 * beta;

    // Only differences between phases reach the motor, so slide all three to sit centred in the supply.
    // That is what gains the extra 15 % over plain sine drive.
    float hi = a > b ? (a > c3 ? a : c3) : (b > c3 ? b : c3);
    float lo = a < b ? (a < c3 ? a : c3) : (b < c3 ? b : c3);
    float shift = -0.5f * (hi + lo);

    duties_t d = {
        clampf((a + shift) / vbus + 0.5f, 0.0f, 1.0f),
        clampf((b + shift) / vbus + 0.5f, 0.0f, 1.0f),
        clampf((c3 + shift) / vbus + 0.5f, 0.0f, 1.0f),
    };
    return d;
}

int16_t counts_delta(uint16_t now, uint16_t before) {
    int d = (int)now - (int)before;
    if (d > COUNTS_PER_TURN / 2) d -= COUNTS_PER_TURN;
    if (d < -COUNTS_PER_TURN / 2) d += COUNTS_PER_TURN;
    return (int16_t)d;
}

float motor_lambda(float kv) {
    return 1.0f / (kv * RPM_TO_RAD) / SQRT3;
}

float motor_torque_per_amp(float kv) {
    return 1.5f * motor_lambda(kv);
}

float wheel_pi_step(wheel_pi_t *pi, float target, float speed, float dt, const motor_limits_t *lim) {
    float error = target - speed;
    float wanted = pi->kp * error + pi->integral;
    float emf = lim->lambda * speed;
    float room = lim->max_amps * lim->ohms;
    float hi = emf + room < lim->vmax ? emf + room : lim->vmax;
    float lo = emf - room > -lim->vmax ? emf - room : -lim->vmax;
    if (lim->max_watts > 0.0f) {
        // Power 1.5 * v * (v - emf) / R stays under max_watts for v between the roots of
        // v^2 - emf v - max_watts R / 1.5 = 0. That window always holds 0..emf, where the power is negative.
        float s = sqrtf(emf * emf + 4.0f * lim->max_watts * lim->ohms / 1.5f);
        if (0.5f * (emf + s) < hi) hi = 0.5f * (emf + s);
        if (0.5f * (emf - s) > lo) lo = 0.5f * (emf - s);
    }
    float volts = clampf(wanted, lo, hi);
    if (lim->no_regen) {
        // Between 0 and the back emf the current runs against the volts: the motor is a generator. Coast instead.
        float a = emf < 0.0f ? emf : 0.0f, b = emf < 0.0f ? 0.0f : emf;
        if (volts > a && volts < b) volts = clampf(emf, -lim->vmax, lim->vmax);
    }
    pi->limited = volts != wanted;
    // Stop integrating while clamped, or the wheel overshoots badly once it catches up
    if (!pi->limited) pi->integral = clampf(pi->integral + pi->ki * error * dt, -lim->vmax, lim->vmax);
    return volts;
}

align_result_t align_check(int32_t moved_counts) {
    align_result_t r = {0, 0};
    int32_t size = moved_counts < 0 ? -moved_counts : moved_counts;
    if (size < COUNTS_PER_TURN / 64) return r; // under 5.6 degrees: it never moved
    r.dir = moved_counts > 0 ? 1 : -1;
    r.pole_pairs = (int)((float)COUNTS_PER_TURN / (float)size + 0.5f);
    return r;
}
