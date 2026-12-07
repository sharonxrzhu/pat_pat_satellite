// The four wing light sensors (BH1750 / GY-302), two at each wing tip on that wing's own software I2C bus. Core 0.
// AI-written, see README.md.
//
// On each wing the "upper" sensor (0x23) is tilted toward the wing's upper edge and the "lower" one (0x5C) toward
// its lower edge, both about the hinge axis, and both canted 15 deg outward: pointing.h turns the four readings into each wing's
// tilt error and the body's yaw error.
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { WL_RIGHT = 0, WL_LEFT = 1 };  // wing
enum { WL_UPPER = 0, WL_LOWER = 1, WL_N = 2 }; // sensor on it

typedef struct {
    float lux[2][WL_N];        // [wing][sensor], as read (no gain)
    float gain[2][WL_N];       // `cal`'s equalising gains, 1 until then; pointing uses lux * gain
    uint16_t raw[2][WL_N];     // last count; 65535 means saturated
    bool ok[2][WL_N];          // last read worked
    bool seen[2][WL_N];        // answered at least once since power-on
    uint32_t errors[2][WL_N];  // failed reads since power-on
    uint32_t reinits[2][WL_N]; // times it was set up again after failing
    bool bus_clear[2];         // [wing] both lines high at start-up
} winglight_t;

extern winglight_t winglight;

void winglight_init(void);
// Reads two sensors per call (one on each wing's bus), round robin, so a 100 Hz caller refreshes each of the four 50
// times a second (the BH1750 makes a new low-resolution reading every 16 ms). About 0.6 ms.
void winglight_poll(void);
// For the self-tests: does anything answer at this address on this wing's bus
bool winglight_probe(int wing, uint8_t addr);
bool winglight_wing_ok(int wing);  // both sensors on that wing reading: it can aim on its own
int winglight_count_ok(int wing);  // sensors reading on that wing, 0..2
