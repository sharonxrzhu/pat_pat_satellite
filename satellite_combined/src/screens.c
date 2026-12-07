// Two eye screens. AI-written, see README.md.
#include "screens.h"

#include <string.h>

#define W 128
#define PAGES 8

static bool column_empty(const uint8_t *f, int x) {
    for (int p = 0; p < PAGES; p++)
        if (f[p * W + x]) return false;
    return true;
}

int screens_split_column(const uint8_t *face) {
    // The empty column nearest the middle, looking as far as a full glance moves the gap (10 px since v2 portrait) and well beyond
    for (int d = 0; d <= 24; d++) {
        if (column_empty(face, W / 2 - d)) return W / 2 - d;
        if (column_empty(face, W / 2 + d)) return W / 2 + d;
    }
    return W / 2;
}

void screens_split(const uint8_t *face, uint8_t *left, uint8_t *right) {
    int cut = screens_split_column(face);
    memset(left, 0, SCREEN_BYTES);
    memset(right, 0, SCREEN_BYTES);
    for (int p = 0; p < PAGES; p++)
        for (int x = 0; x < W; x++) {
            int from = x - SCREENS_EYE_SHIFT; // the left eye moves right, toward its screen's middle
            if (from >= 0 && from < cut) left[p * W + x] = face[p * W + from];
            from = x + SCREENS_EYE_SHIFT;
            if (from >= cut && from < W) right[p * W + x] = face[p * W + from];
        }
}

// Viewer pixel (x right 0-63, y down 0-127) to the module's own pixel (u column 0-127, v row 0-63). THE ONE PLACE the
// mounting lives. Left screen: header to the viewer's right (turned 90 degrees clockwise seen from the front), so its
// column runs down the face and its row runs right to left. Right screen: header to the viewer's left (anticlockwise).
static void to_module(int screen, int x, int y, int *u, int *v) {
    if (screen == SCREEN_LEFT) *u = y, *v = SCREEN_PW - 1 - x;
    else *u = SCREEN_PH - 1 - y, *v = x;
}

void screens_portrait(int screen, const uint8_t *split, uint8_t *portrait) {
    int x0 = screen == SCREEN_LEFT ? SCREENS_CROP_LEFT : SCREENS_CROP_RIGHT;
    memset(portrait, 0, SCREEN_BYTES);
    for (int y = 0; y < SCREEN_PH; y++) {
        int sy = y / 2; // stretched 2x tall
        for (int x = 0; x < SCREEN_PW; x++)
            if ((split[(sy / 8) * W + x0 + x] >> (sy & 7)) & 1) portrait[(y / 8) * SCREEN_PW + x] |= (uint8_t)(1u << (y & 7));
    }
}

void screens_face_to_portraits(const uint8_t *face, uint8_t *left, uint8_t *right) {
    static uint8_t l[SCREEN_BYTES], r[SCREEN_BYTES];
    screens_split(face, l, r);
    screens_portrait(SCREEN_LEFT, l, left);
    screens_portrait(SCREEN_RIGHT, r, right);
}

void screens_to_native(int screen, const uint8_t *portrait, uint8_t *native, bool flip) {
    memset(native, 0, SCREEN_BYTES);
    for (int y = 0; y < SCREEN_PH; y++)
        for (int x = 0; x < SCREEN_PW; x++) {
            if (!((portrait[(y / 8) * SCREEN_PW + x] >> (y & 7)) & 1)) continue;
            int u, v;
            to_module(screen, x, y, &u, &v);
            if (flip) u = W - 1 - u, v = PAGES * 8 - 1 - v;
            native[(v / 8) * W + u] |= (uint8_t)(1u << (v & 7));
        }
}

void screens_forget(screens_tx_t *tx, int screen) {
    for (int p = 0; p < PAGES; p++) tx->stale[screen][p] = true;
}

bool screens_send(screens_tx_t *tx, const uint8_t *const target[2], int budget, screens_send_fn send) {
    int used = 0, sent = 0;
    for (int k = 0; k < 2 * PAGES; k++) {
        int slot = (tx->slot + k) % (2 * PAGES), s = slot / PAGES, p = slot % PAGES;
        const uint8_t *want = target[s] + p * W;
        uint8_t *have = tx->shown[s] + p * W;
        int first = 0, last = W - 1;
        if (!tx->stale[s][p]) {
            while (first < W && want[first] == have[first]) first++;
            if (first == W) continue;
            while (want[last] == have[last]) last--;
        }
        int n = last - first + 1;
        if (sent && used + n > budget) { // over budget: carry on from this slot next time
            tx->slot = slot;
            return false;
        }
        if (send(s, p, first, want + first, n)) {
            memcpy(have + first, want + first, (size_t)n);
            tx->stale[s][p] = false;
        }
        used += n;
        sent++;
    }
    tx->slot = 0;
    for (int k = 0; k < 2 * PAGES; k++)
        if (tx->stale[k / PAGES][k % PAGES]) return false;
    return !memcmp(tx->shown[0], target[0], SCREEN_BYTES) && !memcmp(tx->shown[1], target[1], SCREEN_BYTES);
}
