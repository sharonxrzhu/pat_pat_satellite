// Calibration (`cal`) and system identification (`id inertia`, `id drag`). AI-written, see README.md.
//
// Both run on core 0 from a command and hold the main loop meanwhile, as the self-tests do, sampling the gyro and the
// bottom compass at 100 Hz themselves while core 1 runs the wheel. They report as TEST lines (TEST BEGIN cal ...), so
// the ground station's Health page lists them, and finish with a plain table.
//
// `cal`, the whole calibration. The wheel moves, so the battery must be on and the body free to turn on its stand;
// typing `cal` is the go-ahead. Steps:
//   cal.gyro_bias   the gyro's bias, held still for 2 s (fails if it is moving)
//   cal.compass     the bottom compass answers, sees the stand's magnet, is steady, and is calibrated (`calbody`)
//   cal.lights      the four wing sensors and the rear sensor answer and are not saturated; the wing cells' volts
//   cal.align       the motor aligns
//   cal.gyro_sign / cal.gyro_scale   a gentle wheel pulse turns the body; the gyro's turn against the compass's
//   cal.wheel_sign  the wheel's encoder direction against the body's reaction (the body always turns the other way)
//   cal.save        to flash (calstore.h); loaded at every power-on, config.h's values are only the defaults
// `cal still` runs only the steps that move nothing. At power-on with nothing saved, `cal still` runs by itself, the
// screen says CAL NEEDED, and the satellite waits for `cal`: it never spins the wheel without it.
// `cal show` prints what is in use and what is saved, `cal save` saves the current values (and the compass's fit from
// `calbody`), `cal forget` erases the record.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#include "selftest.h"

typedef struct {
    bool saved;           // a record was found in flash at power-on (or `cal` saved one since)
    bool needed;          // no saved wheel calibration: CAL NEEDED on the screen until `cal` runs
    uint32_t have;        // CAL_HAVE_* in the saved record
    float saved_bias;     // rad/s raw, from the record
    const char *last;     // verdict of the last `cal` this power-on: "none", "PASS", "WARN", "FAIL"
    float j_body;         // last `id inertia` result, 0 if none
    float drag_nm;        // last `id drag` coulomb drag, N m, 0 if none
} cal_state_t;

extern cal_state_t cal_state;

void calib_boot(void);              // at power-on, before anything reads the gyro: load the record
void calib_boot_bias(float noise);  // after the power-on bias: if it was moving then, use the saved bias
void calib_command(const char *arg, const selftest_ctx_t *ctx); // `cal [still|show|save|forget]`
void ident_command(const char *arg, const selftest_ctx_t *ctx); // `id inertia|drag`
