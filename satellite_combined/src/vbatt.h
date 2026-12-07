// The virtual battery: the solar wings "charge" a pretend battery, so the satellite has an energy story to show. No
// hardware in here, so the laptop tests can run it. AI-written, see README.md.
//
// Each wing's four cells (2S2P) push current through their 22 ohm load; the power that makes is V^2 / R, read every control step
// from the wing voltages (sensors.c). That power goes into the virtual battery, a constant bus load comes out, and the
// charge stays between empty and full. The real 3S pack is separate and is read by the divider on GP26.
#pragma once
#include <stdbool.h>

typedef struct {
    float capacity_j; // full, joules (1 mWh = 3.6 J)
    float load_w;     // modelled constant bus load
    float energy_j;   // now
    float in_w;       // last step's wing power, both wings
    float net_w;      // in - load
} vbatt_t;

void vbatt_init(vbatt_t *b, float capacity_j, float load_w, float start_pct);
// One step: the two wing voltages across `load_ohms` each, over dt seconds
void vbatt_step(vbatt_t *b, float volts_right, float volts_left, float load_ohms, float dt);
float vbatt_pct(const vbatt_t *b);
void vbatt_set_pct(vbatt_t *b, float pct);
bool vbatt_charging(const vbatt_t *b); // gaining charge (and not already full)
