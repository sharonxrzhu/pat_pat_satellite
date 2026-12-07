// Battery gauge over the face. AI-written, see README.md.
#include "hud.h"

#include <stddef.h>

// The canvas being drawn on: 128 x 64 (the face) or 64 x 128 (v2's portrait eye screens), page format either way
static int W = 128, H = 64;

static void canvas(int w, int h) {
    W = w, H = h;
}

static void pixel(uint8_t *f, int x, int y, bool on) {
    if (x < 0 || x >= W || y < 0 || y >= H) return;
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

// The few letters the screen needs ("CAL NEEDED"), same format
static const struct {
    char ch;
    uint8_t col[3];
} letters[] = {
    {'A', {0x1E, 0x05, 0x1E}}, {'C', {0x0E, 0x11, 0x11}}, {'D', {0x1F, 0x11, 0x0E}}, {'E', {0x1F, 0x15, 0x11}},
    {'L', {0x1F, 0x10, 0x10}}, {'N', {0x1F, 0x01, 0x1E}}, {'?', {0x01, 0x15, 0x02}},
};

static void glyph_cols(uint8_t *f, int x, int y, const uint8_t col[3]) {
    for (int c = 0; c < 3; c++)
        for (int r = 0; r < 5; r++)
            if (col[c] & (1u << r)) pixel(f, x + c, y + r, true);
}

static void glyph(uint8_t *f, int x, int y, int g) {
    glyph_cols(f, x, y, font[g]);
}

void hud_text(uint8_t *f, int w, int h, int x, int y, const char *text) {
    canvas(w, h);
    int n = 0;
    while (text[n]) n++;
    box(f, x - 1, y - 1, n * 4 + 1, 7, false);
    for (int i = 0; text[i]; i++, x += 4) {
        char ch = text[i];
        if (ch >= '0' && ch <= '9') glyph(f, x, y, ch - '0');
        else if (ch == '%') glyph(f, x, y, 10);
        else
            for (size_t k = 0; k < sizeof letters / sizeof letters[0]; k++)
                if (letters[k].ch == ch) glyph_cols(f, x, y, letters[k].col);
    }
}

void hud_battery(uint8_t *f, int w, int h, float pct, bool charging, uint32_t ms) {
    canvas(w, h);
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
