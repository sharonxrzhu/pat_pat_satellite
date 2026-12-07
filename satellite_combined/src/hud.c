// Battery gauge over the face. AI-written, see README.md.
#include "hud.h"

#define W 128

static void pixel(uint8_t *f, int x, int y, bool on) {
    if (x < 0 || x >= W || y < 0 || y >= 64) return;
    uint8_t mask = (uint8_t)(1u << (y & 7));
    if (on) f[x + (y / 8) * W] |= mask;
    else f[x + (y / 8) * W] &= (uint8_t)~mask;
}

static void box(uint8_t *f, int x0, int y0, int w, int h, bool on) {
    for (int y = y0; y < y0 + h; y++)
        for (int x = x0; x < x0 + w; x++) pixel(f, x, y, on);
}

// 3 x 5 digits, each column a 5-bit row mask (bit 0 at the top); index 10 is '%'
static const uint8_t font[11][3] = {
    {0x1F, 0x11, 0x1F}, {0x12, 0x1F, 0x10}, {0x1D, 0x15, 0x17}, {0x15, 0x15, 0x1F}, {0x07, 0x04, 0x1F},
    {0x17, 0x15, 0x1D}, {0x1F, 0x15, 0x1D}, {0x01, 0x01, 0x1F}, {0x1F, 0x15, 0x1F}, {0x17, 0x15, 0x1F},
    {0x19, 0x04, 0x13},
};

static void glyph(uint8_t *f, int x, int y, int g) {
    for (int c = 0; c < 3; c++)
        for (int r = 0; r < 5; r++)
            if (font[g][c] & (1u << r)) pixel(f, x + c, y + r, true);
}

void hud_battery(uint8_t *f, float pct, bool charging, uint32_t ms) {
    int p = pct < 0.0f ? 0 : pct > 100.0f ? 100 : (int)(pct + 0.5f);
    char digits[4];
    int n = 0;
    if (p >= 100) digits[n++] = 1, digits[n++] = 0, digits[n++] = 0;
    else if (p >= 10) digits[n++] = (char)(p / 10), digits[n++] = (char)(p % 10);
    else digits[n++] = (char)p;

    // Icon: body 12 x 7 at the right edge less its 2-px nub; text to its left, then a percent sign
    const int bx = W - 2 - 12, by = 0, bw = 12, bh = 7;
    int text_w = (n + 1) * 4; // digits and '%', 3 px each plus a 1 px gap
    int tx = bx - 2 - text_w;
    box(f, tx - 1, 0, W - (tx - 1), 8, false); // black margin under all of it (page 0 only)

    bool blink_off = p < 10 && !charging && (ms / 400) % 2;
    if (!blink_off) {
        for (int x = bx; x < bx + bw; x++) pixel(f, x, by, true), pixel(f, x, by + bh - 1, true);
        for (int y = by; y < by + bh; y++) pixel(f, bx, y, true), pixel(f, bx + bw - 1, y, true);
        box(f, bx + bw, by + 2, 2, 3, true); // nub
    }
    const int inner = bw - 4; // 8 px of fill, one px of space inside the outline
    int fill = (p * inner + 50) / 100;
    if (p > 0 && fill == 0) fill = 1;
    box(f, bx + 2, by + 2, fill, bh - 4, true);
    if (charging && fill < inner) { // a bar stepping up the empty part
        int k = fill + (int)((ms / 250) % (uint32_t)(inner - fill));
        box(f, bx + 2 + k, by + 2, 1, bh - 4, true);
    }
    for (int i = 0; i < n; i++) glyph(f, tx + 4 * i, 1, digits[i]);
    glyph(f, tx + 4 * n, 1, 10);
}
