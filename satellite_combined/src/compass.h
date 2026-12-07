// Bottom compass maths (GY-271 under the body, magnet on the stand's axle), with no hardware in it, so it can be
// tested on a laptop. AI-written, see README.md.
//
// As the body turns on the stand, the field the chip sees (the axle magnet, Earth, and the steel near it) traces
// an ellipse: an off-centre, squashed, tilted circle. Calibration fits that ellipse once from a full turn. After
// that, un-squashing a reading back onto a circle gives the body's angle with atan2.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool ok;
    int ax, ay;          // the two chip axes the field turns in (0 X, 1 Y, 2 Z): the pair that changes most
    float cx, cy;        // ellipse centre, raw counts
    float w00, w01, w11; // symmetric matrix that maps the ellipse onto a unit circle
    float sign;          // +1 or -1, so the angle grows as the body turns anticlockwise from above
    float zero;          // raw angle that reads as 0
} compass_cal_t;

// Fits the ellipse to n readings (x, y, z counts) taken over at least one full turn. Fills in ax..w11 and sets
// ok; leaves sign and zero alone. Returns false (ok false) if the readings don't make a usable ellipse.
// fit_err_deg, if not NULL, gets the RMS angle error the fit leaves, a rough guide to the angle's accuracy.
bool compass_fit(const int16_t (*s)[3], int n, compass_cal_t *cal, float *fit_err_deg);

// Angle of one reading on the fitted circle, -pi..pi, before sign and zero
float compass_raw_angle(const compass_cal_t *cal, const int16_t v[3]);

// The body angle, 0..2 pi
float compass_angle(const compass_cal_t *cal, const int16_t v[3]);

// How far the readings went round the circle, in order, unwrapped (radians, signed)
float compass_turned(const compass_cal_t *cal, const int16_t (*s)[3], int n);

// Largest gap round the circle with no reading in it, radians. A full turn leaves only small gaps.
float compass_biggest_gap(const compass_cal_t *cal, const int16_t (*s)[3], int n);
