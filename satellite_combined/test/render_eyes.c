// Draws the eyes on the laptop, so they can be looked at without an OLED. AI-written, see README.md.
//
//     build-test/render_eyes out.pgm
//
// Writes one picture: each mood settled (row by row, four to a row), then the easing from idle to happy, a blink and
// a search sweep, one frame every 80 ms as on the satellite, then the virtual battery gauge over the face: 100 %, 47 %
// charging (two frames), 5 %. Last row (v2): the two eye screens side by side, left then right, looking ahead with the
// gauge on the right eye, and glancing right. Each tile is the 128 x 64 screen with a 4 px border.
#include <stdio.h>
#include <string.h>

#include "../src/eyes.h"
#include "../src/hud.h"
#include "../src/screens.h"

#define TW 132 // tile: screen plus border
#define TH 68
#define COLS 4
#define ROWS 7

static unsigned char sheet[ROWS * TH][COLS * TW];

static void put(int tile, const uint8_t *f) {
    int ox = (tile % COLS) * TW + 2, oy = (tile / COLS) * TH + 2;
    for (int y = 0; y < 64; y++)
        for (int x = 0; x < 128; x++) sheet[oy + y][ox + x] = ((f[x + (y / 8) * 128] >> (y & 7)) & 1) ? 255 : 0;
}

// A mood after 1.2 s to settle, before the first blink
static void settled(uint8_t *f, mood_t mood, float gaze) {
    eyes_reset();
    for (uint32_t ms = 0; ms <= 1200; ms += 80) eyes_draw(f, mood, gaze, ms);
}

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: render_eyes out.pgm\n");
        return 1;
    }
    memset(sheet, 60, sizeof sheet); // grey between tiles
    uint8_t f[EYES_FRAME_BYTES];
    int tile = 0;

    // Rows 1-2: every mood. Turn looks to the right, to show the curious eye.
    for (int m = 0; m < MOOD_COUNT; m++) {
        settled(f, (mood_t)m, m == MOOD_TURN ? 0.8f : 0.0f);
        put(tile++, f);
    }
    // Row 3: idle easing into happy, 80 ms apart
    settled(f, MOOD_IDLE, 0.0f);
    for (uint32_t ms = 1280; tile < 12; ms += 80) {
        eyes_draw(f, MOOD_HAPPY, 0.0f, ms);
        put(tile++, f);
    }
    // Row 4: a blink, 40 ms apart (the first comes 2 s after a reset)
    eyes_reset();
    for (uint32_t ms = 0; ms <= 1960; ms += 80) eyes_draw(f, MOOD_TURN, 0.0f, ms);
    for (uint32_t ms = 2000; tile < 16; ms += 40) {
        eyes_draw(f, MOOD_TURN, 0.0f, ms);
        put(tile++, f);
    }
    // Row 5: the search sweep, 400 ms apart
    settled(f, MOOD_SEARCH, 0.0f);
    for (uint32_t ms = 1280, t = 0; tile < 20; ms += 80, t++) {
        eyes_draw(f, MOOD_SEARCH, 0.0f, ms);
        if (t % 5 == 0) put(tile++, f);
    }

    // Row 6: the battery gauge (hud.c) over a happy face and a glancing one
    settled(f, MOOD_HAPPY, 0.0f);
    hud_battery(f, 100.0f, false, 0);
    put(tile++, f);
    settled(f, MOOD_TURN, 0.8f);
    hud_battery(f, 47.0f, true, 0);
    put(tile++, f);
    settled(f, MOOD_TURN, 0.8f);
    hud_battery(f, 47.0f, true, 750);
    put(tile++, f);
    settled(f, MOOD_TIRED, 0.0f);
    hud_battery(f, 5.0f, false, 0);
    put(tile++, f);

    // Row 7: the v2 split onto two screens
    static uint8_t l[SCREEN_BYTES], r[SCREEN_BYTES];
    settled(f, MOOD_HAPPY, 0.0f);
    screens_split(f, l, r);
    hud_battery(r, 47.0f, false, 0);
    put(tile++, l);
    put(tile++, r);
    settled(f, MOOD_TURN, 0.8f);
    screens_split(f, l, r);
    put(tile++, l);
    put(tile++, r);

    FILE *o = fopen(argv[1], "wb");
    if (!o) return 1;
    fprintf(o, "P5\n%d %d\n255\n", COLS * TW, ROWS * TH);
    fwrite(sheet, 1, sizeof sheet, o);
    fclose(o);
    return 0;
}
