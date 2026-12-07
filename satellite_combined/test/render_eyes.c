// Draws the eyes on the laptop, so they can be looked at without an OLED. AI-written, see README.md.
//
//     build-test/render_eyes out.pgm
//
// Writes one picture: each mood settled (row by row, four to a row), then the easing from idle to happy, a blink and
// a search sweep, one frame every 80 ms as on the satellite, then the virtual battery gauge over the face: 100 %, 47 %
// charging (two frames), 5 %. Last band (v2 portrait): the two eye screens as the viewer sees them, 64 x 128 each, left
// then right: happy with the gauge on the right eye, glancing right, startled looking left, and CAL NEEDED over idle.
// Each face tile is the 128 x 64 screen with a 4 px border.
#include <stdio.h>
#include <string.h>

#include "../src/eyes.h"
#include "../src/hud.h"
#include "../src/screens.h"

#define TW 132 // tile: screen plus border
#define TH 68
#define COLS 4
#define ROWS 8 // 6 rows of face tiles, then the portrait band, two rows tall

static unsigned char sheet[ROWS * TH][COLS * TW];

static void put(int tile, const uint8_t *f) {
    int ox = (tile % COLS) * TW + 2, oy = (tile / COLS) * TH + 2;
    for (int y = 0; y < 64; y++)
        for (int x = 0; x < 128; x++) sheet[oy + y][ox + x] = ((f[x + (y / 8) * 128] >> (y & 7)) & 1) ? 255 : 0;
}

// A portrait eye screen at slot k (0-7) of the band under the face tiles
static void put_portrait(int k, const uint8_t *f) {
    int ox = (k / 2) * TW + (k % 2) * (SCREEN_PW + 2) + 2, oy = 6 * TH + 4;
    for (int y = 0; y < SCREEN_PH; y++)
        for (int x = 0; x < SCREEN_PW; x++)
            sheet[oy + y][ox + x] = ((f[x + (y / 8) * SCREEN_PW] >> (y & 7)) & 1) ? 255 : 0;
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
    hud_battery(f, 128, 64, 100.0f, false, 0);
    put(tile++, f);
    settled(f, MOOD_TURN, 0.8f);
    hud_battery(f, 128, 64, 47.0f, true, 0);
    put(tile++, f);
    settled(f, MOOD_TURN, 0.8f);
    hud_battery(f, 128, 64, 47.0f, true, 750);
    put(tile++, f);
    settled(f, MOOD_TIRED, 0.0f);
    hud_battery(f, 128, 64, 5.0f, false, 0);
    put(tile++, f);

    // Band: the v2 portrait screens, as the viewer sees them
    static uint8_t l[SCREEN_BYTES], r[SCREEN_BYTES];
    settled(f, MOOD_HAPPY, 0.0f);
    screens_face_to_portraits(f, l, r);
    hud_battery(r, SCREEN_PW, SCREEN_PH, 47.0f, false, 0);
    put_portrait(0, l), put_portrait(1, r);
    settled(f, MOOD_TURN, 1.0f);
    screens_face_to_portraits(f, l, r);
    put_portrait(2, l), put_portrait(3, r);
    settled(f, MOOD_STARTLED, -1.0f);
    screens_face_to_portraits(f, l, r);
    put_portrait(4, l), put_portrait(5, r);
    settled(f, MOOD_IDLE, 0.0f);
    screens_face_to_portraits(f, l, r);
    hud_text(l, SCREEN_PW, SCREEN_PH, 1, 1, "CAL NEEDED");
    put_portrait(6, l), put_portrait(7, r);

    FILE *o = fopen(argv[1], "wb");
    if (!o) return 1;
    fprintf(o, "P5\n%d %d\n255\n", COLS * TW, ROWS * TH);
    fwrite(sheet, 1, sizeof sheet, o);
    fclose(o);
    return 0;
}
