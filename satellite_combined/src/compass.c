#include "compass.h"

#include <math.h>
#include <string.h>

#define TWO_PI 6.283185307179586
#define PI 3.141592653589793

// Solves the 5 x 5 system a x = b by elimination with partial pivoting. False if it is singular.
static bool solve5(double a[5][5], double b[5], double x[5]) {
    for (int c = 0; c < 5; c++) {
        int p = c;
        for (int r = c + 1; r < 5; r++)
            if (fabs(a[r][c]) > fabs(a[p][c])) p = r;
        if (fabs(a[p][c]) < 1e-12) return false;
        if (p != c) {
            for (int k = 0; k < 5; k++) {
                double t = a[c][k];
                a[c][k] = a[p][k];
                a[p][k] = t;
            }
            double t = b[c];
            b[c] = b[p];
            b[p] = t;
        }
        for (int r = c + 1; r < 5; r++) {
            double f = a[r][c] / a[c][c];
            for (int k = c; k < 5; k++) a[r][k] -= f * a[c][k];
            b[r] -= f * b[c];
        }
    }
    for (int r = 4; r >= 0; r--) {
        double v = b[r];
        for (int k = r + 1; k < 5; k++) v -= a[r][k] * x[k];
        x[r] = v / a[r][r];
    }
    return true;
}

bool compass_fit(const int16_t (*s)[3], int n, compass_cal_t *cal, float *fit_err_deg) {
    cal->ok = false;
    if (n < 20) return false;

    // The two axes that swing most are the plane the field turns in
    int lo[3] = {32767, 32767, 32767}, hi[3] = {-32768, -32768, -32768};
    for (int i = 0; i < n; i++)
        for (int k = 0; k < 3; k++) {
            if (s[i][k] < lo[k]) lo[k] = s[i][k];
            if (s[i][k] > hi[k]) hi[k] = s[i][k];
        }
    int small = 0;
    for (int k = 1; k < 3; k++)
        if (hi[k] - lo[k] < hi[small] - lo[small]) small = k;
    int ax = small == 0 ? 1 : 0, ay = small == 2 ? 1 : 2;
    double span = fmax(hi[ax] - lo[ax], hi[ay] - lo[ay]);
    if (span < 8) return false; // the field hardly changed: the body did not turn, or nothing is there

    // Work in scaled units round the middle, so the sums of fourth powers stay well inside a double
    double mx = 0.5 * (hi[ax] + lo[ax]), my = 0.5 * (hi[ay] + lo[ay]), k = 0.5 * span;

    // Least squares for the conic A u^2 + B uv + C v^2 + D u + E v = 1
    double m[5][5] = {{0}}, rhs[5] = {0}, p[5];
    for (int i = 0; i < n; i++) {
        double u = (s[i][ax] - mx) / k, v = (s[i][ay] - my) / k;
        double row[5] = {u * u, u * v, v * v, u, v};
        for (int r = 0; r < 5; r++) {
            rhs[r] += row[r];
            for (int c = 0; c < 5; c++) m[r][c] += row[r] * row[c];
        }
    }
    if (!solve5(m, rhs, p)) return false;
    double A = p[0], B = p[1], C = p[2], D = p[3], E = p[4];

    // An ellipse needs a positive definite quadratic part
    double det = A * C - 0.25 * B * B;
    if (A <= 0 || C <= 0 || det <= 0) return false;
    // Centre: where the gradient is zero, [2A B; B 2C] [u0 v0] = -[D E]
    double d2 = 4 * A * C - B * B;
    double u0 = (-2 * C * D + B * E) / d2, v0 = (B * D - 2 * A * E) / d2;
    double g = 1 + A * u0 * u0 + B * u0 * v0 + C * v0 * v0; // (q - q0)^T M (q - q0) = g
    if (g <= 0) return false;

    // W = sqrt(M / g): for a 2 x 2 positive matrix, sqrt(M) = (M + sqrt(det) I) / sqrt(trace + 2 sqrt(det))
    double a = A / g, b = 0.5 * B / g, c = C / g, sd = sqrt(a * c - b * b), t = sqrt(a + c + 2 * sd);
    double w00 = (a + sd) / t, w01 = b / t, w11 = (c + sd) / t;
    // A very flat ellipse means the field barely turns in this plane: the angle would be mostly noise
    double l1 = 0.5 * (a + c) + sqrt(0.25 * (a - c) * (a - c) + b * b), l2 = a * c - b * b;
    l2 = l2 / l1;
    if (l1 / l2 > 400.0) return false; // axes more than 20:1

    cal->ax = ax;
    cal->ay = ay;
    cal->cx = (float)(mx + k * u0);
    cal->cy = (float)(my + k * v0);
    cal->w00 = (float)(w00 / k);
    cal->w01 = (float)(w01 / k);
    cal->w11 = (float)(w11 / k);

    // How far each reading lands from the unit circle, as an angle: a radius error r is worth about r radians.
    // A cloud of noise from a body that never turned fits some ellipse too, but lands nowhere near it.
    double sum = 0;
    for (int i = 0; i < n; i++) {
        double dx = s[i][ax] - cal->cx, dy = s[i][ay] - cal->cy;
        double x = cal->w00 * dx + cal->w01 * dy, y = cal->w01 * dx + cal->w11 * dy;
        double r = sqrt(x * x + y * y) - 1.0;
        sum += r * r;
    }
    float err = (float)(sqrt(sum / n) * 180.0 / PI);
    if (fit_err_deg) *fit_err_deg = err;
    if (err > 10.0f) return false;
    cal->ok = true;
    return true;
}

float compass_raw_angle(const compass_cal_t *cal, const int16_t v[3]) {
    float dx = v[cal->ax] - cal->cx, dy = v[cal->ay] - cal->cy;
    return atan2f(cal->w01 * dx + cal->w11 * dy, cal->w00 * dx + cal->w01 * dy);
}

float compass_angle(const compass_cal_t *cal, const int16_t v[3]) {
    float a = cal->sign * (compass_raw_angle(cal, v) - cal->zero);
    a = fmodf(a, (float)TWO_PI);
    if (a < 0) a += (float)TWO_PI;
    return a;
}

float compass_turned(const compass_cal_t *cal, const int16_t (*s)[3], int n) {
    if (n < 2) return 0;
    double total = 0;
    float last = compass_raw_angle(cal, s[0]);
    for (int i = 1; i < n; i++) {
        float now = compass_raw_angle(cal, s[i]);
        double d = now - last;
        while (d > PI) d -= TWO_PI;
        while (d < -PI) d += TWO_PI;
        total += d;
        last = now;
    }
    return (float)total;
}

float compass_biggest_gap(const compass_cal_t *cal, const int16_t (*s)[3], int n) {
    enum { BINS = 72 }; // 5 degrees each
    bool hit[BINS];
    memset(hit, 0, sizeof hit);
    for (int i = 0; i < n; i++) {
        int b = (int)((compass_raw_angle(cal, s[i]) + PI) / TWO_PI * BINS);
        hit[b < 0 ? 0 : b >= BINS ? BINS - 1 : b] = true;
    }
    int worst = 0, run = 0;
    for (int i = 0; i < 2 * BINS; i++) { // twice round, so a gap across the wrap counts whole
        run = hit[i % BINS] ? 0 : run + 1;
        if (run > worst) worst = run;
    }
    if (worst > BINS) worst = BINS;
    return (float)(worst * TWO_PI / BINS);
}
