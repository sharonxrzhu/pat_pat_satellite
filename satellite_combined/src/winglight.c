// Wing light sensors. AI-written, see README.md.
#include "winglight.h"

#include "config.h"
#include "swi2c.h"

#define BH_POWER_ON 0x01
#define BH_CONTINUOUS_LOW_RES 0x13 // 4 lux steps, a new reading about every 16 ms
#define BH_MTREG_HIGH 0x40         // | top 3 bits of the measurement time
#define BH_MTREG_LOW 0x60          // | bottom 5 bits
#define BH_MTREG_DEFAULT 69.0f
#define REINIT_AFTER 25            // failed reads in a row (one second at 25 a second) before setting it up again

winglight_t winglight;

static swi2c_t bus[2][2]; // [wing][pair]
static int fails[2][WL_N];
static unsigned turn;

static uint8_t addr_of(int s) {
    return (s & 1) ? ADDR_BH_WING_LOWER : ADDR_BH_WING_UPPER;
}

static swi2c_t *bus_of(int w, int s) {
    return &bus[w][s >> 1];
}

static bool setup(int w, int s) {
    uint8_t mt = (uint8_t)WING_BH_MTREG;
    uint8_t cmds[4] = {BH_POWER_ON, (uint8_t)(BH_MTREG_HIGH | (mt >> 5)), (uint8_t)(BH_MTREG_LOW | (mt & 0x1F)),
                       BH_CONTINUOUS_LOW_RES};
    bool ok = true;
    for (int i = 0; i < 4; i++) ok = swi2c_write(bus_of(w, s), addr_of(s), &cmds[i], 1) && ok;
    return ok;
}

void winglight_init(void) {
    swi2c_init(&bus[WL_RIGHT][WL_INNER], PIN_WING_RIGHT_INNER_SDA, PIN_WING_RIGHT_INNER_SCL, WING_I2C_HZ);
    swi2c_init(&bus[WL_RIGHT][WL_OUTER], PIN_WING_RIGHT_OUTER_SDA, PIN_WING_RIGHT_OUTER_SCL, WING_I2C_HZ);
    swi2c_init(&bus[WL_LEFT][WL_INNER], PIN_WING_LEFT_INNER_SDA, PIN_WING_LEFT_INNER_SCL, WING_I2C_HZ);
    swi2c_init(&bus[WL_LEFT][WL_OUTER], PIN_WING_LEFT_OUTER_SDA, PIN_WING_LEFT_OUTER_SCL, WING_I2C_HZ);
    for (int w = 0; w < 2; w++) {
        for (int p = 0; p < 2; p++) winglight.bus_clear[w][p] = bus[w][p].clear;
        for (int s = 0; s < WL_N; s++) {
            winglight.gain[w][s] = 1.0f;
            winglight.ok[w][s] = winglight.seen[w][s] = setup(w, s);
        }
    }
}

static void poll_one(int w, int s) {
    if (fails[w][s] >= REINIT_AFTER) { // it may have browned out and restarted powered down: set it up again
        fails[w][s] = 0;
        winglight.reinits[w][s]++;
        setup(w, s);
        return;
    }
    uint8_t b[2];
    bool ok = swi2c_read(bus_of(w, s), addr_of(s), b, 2);
    winglight.ok[w][s] = ok;
    if (!ok) {
        winglight.errors[w][s]++;
        fails[w][s]++;
        return;
    }
    fails[w][s] = 0;
    winglight.seen[w][s] = true;
    winglight.raw[w][s] = (uint16_t)((b[0] << 8) | b[1]);
    winglight.lux[w][s] = (float)winglight.raw[w][s] / 1.2f * (BH_MTREG_DEFAULT / (float)WING_BH_MTREG);
}

void winglight_poll(void) {
    // Four steps go round all eight: each step reads one sensor on the right wing and the same one on the left
    int s = (int)(turn & 3u);
    turn++;
    poll_one(WL_RIGHT, s);
    poll_one(WL_LEFT, s);
}

bool winglight_probe(int wing, int pair, uint8_t a) {
    return swi2c_write(&bus[wing][pair], a, 0, 0);
}

bool winglight_pair_ok(int wing, int pair) {
    return winglight.ok[wing][pair * 2] && winglight.ok[wing][pair * 2 + 1];
}

bool winglight_wing_ok(int wing) {
    return winglight_pair_ok(wing, WL_INNER) || winglight_pair_ok(wing, WL_OUTER);
}

int winglight_count_ok(int wing) {
    int n = 0;
    for (int s = 0; s < WL_N; s++) n += winglight.ok[wing][s];
    return n;
}
