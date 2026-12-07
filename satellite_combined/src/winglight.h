// The four wing light sensors (BH1750 / GY-302), two at each wing tip on that wing's own software I2C bus. Core 0.
// AI-written, see README.md.
//
// On each wing the "upper" sensor (0x23) is tilted toward the wing's upper edge and the "lower" one (0x5C) toward
// its lower edge, both canted outward toward the wing tip: pointing.h turns the four readings into the body's yaw
// error and each wing's tilt error.
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { WL_RIGHT = 0, WL_LEFT = 1 };  // wing
enum { WL_UPPER = 0, WL_LOWER = 1 }; // sensor on it

typedef struct {
    float lux[2][2];        // [wing][sensor]
    uint16_t raw[2][2];     // last count; 65535 means saturated
    bool ok[2][2];          // last read worked
    bool seen[2][2];        // answered at least once since power-on
    uint32_t errors[2][2];  // failed reads since power-on
    uint32_t reinits[2][2]; // times it was set up again after failing
    bool bus_clear[2];      // both lines high at start-up
} winglight_t;

extern winglight_t winglight;

void winglight_init(void);
// Reads one sensor per call, round robin, so a 100 Hz caller refreshes each sensor 25 times a second (the BH1750 makes
// a new low-resolution reading every 16 ms). About 0.3 ms.
void winglight_poll(void);
// For the self-tests: does anything answer at this address on this wing's bus
bool winglight_probe(int wing, uint8_t addr);
bool winglight_wing_ok(int wing); // both sensors on that wing reading
