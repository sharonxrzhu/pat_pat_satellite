// The eight wing light sensors (BH1750 / GY-302): four in a strip at each wing tip, laid out like a 4-quadrant coarse
// sun sensor. Core 0. AI-written, see README.md.
//
// Each wing has an inner pair (toward the body) and an outer pair (toward the wing tip), each pair on its own
// software I2C bus: the upper sensor (0x23) tilted toward the wing's upper edge, the lower one (0x5C) toward its lower
// edge. pointing.h turns the readings into the body's yaw error and each wing's tilt error.
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { WL_RIGHT = 0, WL_LEFT = 1 }; // wing
enum { WL_INNER = 0, WL_OUTER = 1 }; // pair, one bus each
// Sensor index on a wing: pair * 2 + (lower ? 1 : 0)
enum { WL_UI = 0, WL_DI = 1, WL_UO = 2, WL_DO = 3, WL_N = 4 };

typedef struct {
    float lux[2][WL_N];        // [wing][sensor], as read (no gain)
    float gain[2][WL_N];       // `cal`'s equalising gains, 1 until then; pointing uses lux * gain
    uint16_t raw[2][WL_N];     // last count; 65535 means saturated
    bool ok[2][WL_N];          // last read worked
    bool seen[2][WL_N];        // answered at least once since power-on
    uint32_t errors[2][WL_N];  // failed reads since power-on
    uint32_t reinits[2][WL_N]; // times it was set up again after failing
    bool bus_clear[2][2];      // [wing][pair] both lines high at start-up
} winglight_t;

extern winglight_t winglight;

void winglight_init(void);
// Reads two sensors per call (on different buses), round robin, so a 100 Hz caller refreshes each of the eight 25
// times a second (the BH1750 makes a new low-resolution reading every 16 ms). About 0.6 ms.
void winglight_poll(void);
// For the self-tests: does anything answer at this address on this wing pair's bus
bool winglight_probe(int wing, int pair, uint8_t addr);
bool winglight_pair_ok(int wing, int pair); // both sensors of that pair reading
bool winglight_wing_ok(int wing);           // at least one whole pair on that wing reading: it can aim on its own
int winglight_count_ok(int wing);           // sensors reading on that wing, 0..4
