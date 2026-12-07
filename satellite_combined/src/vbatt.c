// Virtual battery. AI-written, see README.md.
#include "vbatt.h"

static float clamp(float x, float lo, float hi) {
    return x < lo ? lo : x > hi ? hi : x;
}

void vbatt_init(vbatt_t *b, float capacity_j, float load_w, float start_pct) {
    *b = (vbatt_t){.capacity_j = capacity_j, .load_w = load_w};
    vbatt_set_pct(b, start_pct);
}

void vbatt_step(vbatt_t *b, float volts_right, float volts_left, float load_ohms, float dt) {
    b->in_w = (volts_right * volts_right + volts_left * volts_left) / load_ohms;
    b->net_w = b->in_w - b->load_w;
    if (b->capacity_j <= 0.0f) b->capacity_j = 1e-3f; // `set` could make it 0
    b->energy_j = clamp(b->energy_j + b->net_w * dt, 0.0f, b->capacity_j);
}

float vbatt_pct(const vbatt_t *b) {
    return b->capacity_j > 0.0f ? 100.0f * b->energy_j / b->capacity_j : 0.0f;
}

void vbatt_set_pct(vbatt_t *b, float pct) {
    b->energy_j = clamp(pct, 0.0f, 100.0f) / 100.0f * b->capacity_j;
}

bool vbatt_charging(const vbatt_t *b) {
    return b->net_w > 0.0f && b->energy_j < b->capacity_j;
}
