// Laptop tests for the bottom compass's calibration maths (src/compass.c). AI-written, see README.md.
//
// Each case makes up the field a GY-271 would see as the body turns: a centre offset (Earth, steel nearby), plus
// two directions the axle magnet's field swings along, which squash and tilt the circle, plus noise. The test
// fits a calibration from one uneven hand-turned spin, then checks the angle on fresh readings.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "../src/compass.h"

#define PI 3.14159265358979
static int checks, failed;
#define CHECK(ok, ...) do { checks++; if (!(ok)) { failed++; printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static double noise(double size) {
    return size * ((double)rand() / RAND_MAX * 2.0 - 1.0);
}

typedef struct {
    double c[3], u[3], v[3], noise;
} field_t;

static void reading(const field_t *f, double th, int16_t out[3]) {
    for (int k = 0; k < 3; k++) {
        double x = f->c[k] + f->u[k] * cos(th) + f->v[k] * sin(th) + noise(f->noise);
        out[k] = (int16_t)lround(x < -32768 ? -32768 : x > 32767 ? 32767 : x);
    }
}

static double wrap(double a) {
    while (a > PI) a -= 2 * PI;
    while (a < -PI) a += 2 * PI;
    return a;
}

// Calibrates like the firmware does: fit, sign from which way the body really turned, zero at the start.
static void run(const char *name, const field_t *f, double turns, double want_err_deg) {
    enum { N = 1500 };
    static int16_t s[N][3];
    double dir = turns > 0 ? 1 : -1;
    // An uneven hand spin: fast, then slow, then fast
    for (int i = 0; i < N; i++) {
        double x = (double)i / (N - 1);
        double th = 0.3 + dir * fabs(turns) * 2 * PI * (x + 0.12 * sin(2 * PI * x));
        reading(f, th, s[i]);
    }
    compass_cal_t cal = {0};
    float fit_err;
    bool ok = compass_fit(s, N, &cal, &fit_err);
    CHECK(ok, "%s: fit failed", name);
    if (!ok) return;
    float turned = compass_turned(&cal, s, N);
    cal.sign = (turned > 0) == (dir > 0) ? 1.0f : -1.0f;
    cal.zero = compass_raw_angle(&cal, s[0]);
    CHECK(fabs(fabs(turned) - fabs(turns) * 2 * PI) < 0.2, "%s: turned %.2f rad, wanted %.2f", name, fabs(turned),
          fabs(turns) * 2 * PI);
    CHECK(compass_biggest_gap(&cal, s, N) < 0.2, "%s: gap %.2f rad after a full turn", name,
          compass_biggest_gap(&cal, s, N));

    // Fresh readings all the way round: body angle should match the true turn from the start position
    double worst = 0;
    for (int i = 0; i < 360; i++) {
        double th = 0.3 + i * PI / 180;
        int16_t v[3];
        reading(f, th, v);
        double err = wrap(compass_angle(&cal, v) - (th - 0.3)) * 180 / PI;
        if (fabs(err) > worst) worst = fabs(err);
    }
    printf("  %-34s worst %.2f deg, fit says %.2f deg\n", name, worst, fit_err);
    CHECK(worst < want_err_deg, "%s: worst angle error %.2f deg", name, worst);
}

int main(void) {
    srand(7);
    // Board flat over the magnet: a near circle in X-Y, Earth adding a fixed offset
    field_t flat = {{150, -90, 1300}, {9000, 0, 0}, {0, 9000, 0}, 15};
    run("flat over the magnet", &flat, 1.2, 0.5);
    run("flat, turned the other way", &flat, -1.3, 0.5);

    // Beside the magnet, level with it: radial field twice the tangential one (2:1 ellipse)
    field_t beside = {{-400, 220, 800}, {6000, 0, 0}, {0, 0, -3000}, 15};
    run("beside the magnet (2:1, X-Z)", &beside, 1.1, 0.8);

    // Tilted board, steel close by: a tilted, squashed ellipse leaking into all three axes
    field_t tilted = {{2100, -1500, 600}, {4200, 1300, 700}, {-900, 2600, -1600}, 20};
    run("tilted, squashed, steel nearby", &tilted, 1.05, 1.0);

    // Earth's field alone (no magnet): small, so noise matters more
    field_t earth = {{60, -40, -1400}, {550, 0, 0}, {0, 550, 0}, 8};
    run("Earth only, no magnet", &earth, 1.5, 3.0);

    // A body that never turned: must not pretend to be calibrated
    {
        static int16_t s[200][3];
        for (int i = 0; i < 200; i++) reading(&flat, 0.3, s[i]);
        compass_cal_t cal = {0};
        CHECK(!compass_fit(s, 200, &cal, NULL) || compass_biggest_gap(&cal, s, 200) > 3.0,
              "still body: accepted as a calibration");
        printf("  %-34s rejected\n", "body never turned");
    }
    // Half a turn: the fit may work, but the gap check has to catch it
    {
        enum { N = 600 };
        static int16_t s[N][3];
        for (int i = 0; i < N; i++) reading(&flat, PI * i / (N - 1), s[i]);
        compass_cal_t cal = {0};
        bool ok = compass_fit(s, N, &cal, NULL);
        CHECK(!ok || compass_biggest_gap(&cal, s, N) > 2.0, "half turn: gap check missed it");
        printf("  %-34s %s\n", "half a turn", ok ? "fit, but the gap check refuses it" : "rejected");
    }

    printf("%d checks, %d failed\n", checks, failed);
    return failed != 0;
}
