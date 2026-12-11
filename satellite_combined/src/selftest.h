// Checks every part of the satellite, one line per check. AI-written, see README.md.
//
// Each check prints "TEST <name> <verdict> <what it saw>", verdict PASS, FAIL, WARN (works, but look at it) or
// LOOK (only your eyes can tell: the screen, a moving wing). Then "TEST END pass=.. fail=.. ...".
// The ground station reads these lines; over USB they are plain text.
#pragma once
#include <stdbool.h>

typedef struct {
    bool idle;        // nothing running: no wheel, no pointing
    bool wings_limp;  // wing servos not being driven
    float vbat;       // battery volts, 0 if none read
} selftest_ctx_t;

// which: "all" (everything that doesn't move), or one of: i2c, imu, adc, light, oled, enc, driver, wifi,
// and the ones that move: servos, wheel, phases. Returns false if `which` is unknown.
bool selftest_run(const char *which, const selftest_ctx_t *ctx);
void selftest_list(void);
