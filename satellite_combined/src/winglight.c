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

static swi2c_t bus[2]; // [wing]
static const uint8_t addr[WL_N] = {ADDR_BH_WING_UPPER, ADDR_BH_WING_LOWER};
static int fails[2][WL_N];
static unsigned turn;

static bool setup(int w, int s) {
    uint8_t mt = (uint8_t)WING_BH_MTREG;
    uint8_t cmds[4] = {BH_POWER_ON, (uint8_t)(BH_MTREG_HIGH | (mt >> 5)), (uint8_t)(BH_MTREG_LOW | (mt & 0x1F)),
                       BH_CONTINUOUS_LOW_RES};
    bool ok = true;
    for (int i = 0; i < 4; i++) ok = swi2c_write(&bus[w], addr[s], &cmds[i], 1) && ok;
    return ok;
}

void winglight_init(void) {
    swi2c_init(&bus[WL_RIGHT], PIN_WING_RIGHT_SDA, PIN_WING_RIGHT_SCL, WING_I2C_HZ);
    swi2c_init(&bus[WL_LEFT], PIN_WING_LEFT_SDA, PIN_WING_LEFT_SCL, WING_I2C_HZ);
    for (int w = 0; w < 2; w++) {
        winglight.bus_clear[w] = bus[w].clear;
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
    bool ok = swi2c_read(&bus[w], addr[s], b, 2);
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
    // Two steps go round all four: each step reads one sensor on the right wing's bus and the same one on the left's
    int s = (int)(turn & 1u);
    turn++;
    poll_one(WL_RIGHT, s);
    poll_one(WL_LEFT, s);
}

bool winglight_probe(int wing, uint8_t a) {
    return swi2c_write(&bus[wing], a, 0, 0);
}

bool winglight_wing_ok(int wing) {
    return winglight.ok[wing][WL_UPPER] && winglight.ok[wing][WL_LOWER];
}

int winglight_count_ok(int wing) {
    int n = 0;
    for (int s = 0; s < WL_N; s++) n += winglight.ok[wing][s];
    return n;
}
