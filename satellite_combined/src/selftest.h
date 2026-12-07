// Checks every part of the satellite, one line per check. AI-written, see README.md.
//
// Each check prints "TEST <name> <verdict> <what it saw>", verdict PASS, FAIL, WARN (works, but look at it) or
// LOOK (only your eyes or ears can tell: a light, a beep, a moving wing). Then "TEST END pass=.. fail=.. ...".
// The ground station reads these lines; over USB they are plain text.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool idle;        // nothing running: no wheel, no pointing
    bool wings_limp;  // wing servos not being driven
    float vbat;       // battery volts, 0 if none read
} selftest_ctx_t;

// which: "all" (everything that doesn't move), or one of: i2c, imu, adc, light, oled, enc, led, buzzer,
// driver, wifi, and the two that move: servos, wheel. Returns false if `which` is unknown.
bool selftest_run(const char *which, const selftest_ctx_t *ctx);
void selftest_list(void);

// For other routines that report the same way (calib.c: `cal`, `id`): TEST BEGIN, one line per check, TEST END
void selftest_begin(const char *name);
void selftest_result(const char *name, const char *verdict, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
void selftest_end(void);
void selftest_wait_ms(uint32_t ms); // keeps the link and core 1's watchdog going
int selftest_failed(void);          // FAILs since selftest_begin
