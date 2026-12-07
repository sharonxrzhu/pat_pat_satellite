// Calibration and system ID maths. AI-written, see README.md.
#include "ident.h"

#include <math.h>

bool ident_gyro_from_turn(float gyro_raw_rad, float true_rad, float min_rad, float *sign, float *scale) {
    if (fabsf(gyro_raw_rad) < min_rad || fabsf(true_rad) < min_rad) return false;
    *sign = (gyro_raw_rad > 0.0f) == (true_rad > 0.0f) ? 1.0f : -1.0f;
    *scale = fabsf(true_rad) / fabsf(gyro_raw_rad);
    return true;
}

float ident_wheel_sign(float wheel_raw_change, float body_true_change, float min_wheel, float min_body) {
    if (fabsf(wheel_raw_change) < min_wheel || fabsf(body_true_change) < min_body) return 0.0f;
    // true wheel = WHEEL_SIGN * raw, and its sign is the opposite of the body's
    return (wheel_raw_change > 0.0f) == (body_true_change > 0.0f) ? -1.0f : 1.0f;
}

float ident_inertia(float wheel_rel_change, float body_change, float j_wheel) {
    if (fabsf(body_change) < 1e-3f) return 0.0f;
    // J_w (d_rel + d_body) + J_b d_body = 0
    return -j_wheel * (wheel_rel_change + body_change) / body_change;
}

bool ident_inertia_fit(const float *t, const float *rel, const float *body, int n, int i_step, float j_wheel,
                       float w_min, inertia_fit_t *fit) {
    *fit = (inertia_fit_t){0};
    int i0 = i_step;
    while (i0 < n && fabsf(body[i0]) < w_min) i0++; // the body breaks free here
    if (i0 <= 0 || i0 >= n - 5) return false;
    int b = i0 - 1; // baseline: the last moment it was still
    float wabs0 = rel[b] + body[b];
    // y = -J_w * change in wheel-over-ground = J_b * x1 + c * x2, x1 = change in body rate, x2 = integral of sign(body)
    double s11 = 0, s12 = 0, s22 = 0, r1 = 0, r2 = 0, x2 = 0;
    int used = 0, peak = i0;
    for (int i = i0; i < n; i++) {
        if (fabsf(body[i]) < w_min) break; // stopped: the bearing holds it, the model no longer applies
        x2 += (body[i] > 0 ? 1.0 : -1.0) * (t[i] - t[i - 1]);
        double x1 = body[i] - body[b];
        double y = -j_wheel * ((rel[i] + body[i]) - wabs0);
        s11 += x1 * x1, s12 += x1 * x2, s22 += x2 * x2, r1 += x1 * y, r2 += x2 * y;
        used++;
        if (fabsf(body[i]) > fabsf(body[peak])) peak = i;
    }
    fit->used = used;
    fit->simple = ident_inertia(rel[peak] - rel[b], body[peak] - body[b], j_wheel);
    double det = s11 * s22 - s12 * s12;
    if (used < 10 || det <= 0) return false;
    fit->j_body = (float)((r1 * s22 - r2 * s12) / det);
    fit->coulomb = (float)((s11 * r2 - s12 * r1) / det); // x2 carries the direction, so drag comes out positive
    return fit->j_body > 0;
}

bool ident_drag_fit(const float *t, const float *rel, const float *w, int n, float j_body, float j_wheel, float w_min,
                    drag_fit_t *fit) {
    *fit = (drag_fit_t){0};
    if (n < 2) return false;
    double h0 = j_body * w[0] + j_wheel * (rel[0] + w[0]);
    double x1 = 0, x2 = 0, s11 = 0, s12 = 0, s22 = 0, r1 = 0, r2 = 0, syy = 0;
    int used = 0;
    for (int i = 1; i < n; i++) {
        if (fabsf(w[i]) < w_min) break;
        double dt = t[i] - t[i - 1];
        x1 += (w[i] > 0 ? 1.0 : -1.0) * dt;
        x2 += 0.5 * (w[i] + w[i - 1]) * dt;
        double y = h0 - (j_body * w[i] + j_wheel * (rel[i] + w[i]));
        s11 += x1 * x1, s12 += x1 * x2, s22 += x2 * x2, r1 += x1 * y, r2 += x2 * y, syy += y * y;
        used++;
    }
    fit->used = used;
    if (used < 10) return false;
    double det = s11 * s22 - s12 * s12;
    if (det <= 1e-15 * s11 * s22) { // the turn too short to tell the two apart: coulomb alone
        fit->coulomb = (float)(r1 / s11);
    } else {
        fit->coulomb = (float)((r1 * s22 - r2 * s12) / det);
        fit->viscous = (float)((s11 * r2 - s12 * r1) / det);
    }
    double a = fit->coulomb, b = fit->viscous;
    double res = syy - 2 * (a * r1 + b * r2) + (a * a * s11 + 2 * a * b * s12 + b * b * s22);
    fit->r2 = syy > 0 ? (float)(1.0 - res / syy) : 0.0f;
    return true;
}
