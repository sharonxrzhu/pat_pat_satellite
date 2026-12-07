// A small battery gauge drawn over the face, top right. Plain pixels, so the laptop can draw it too. AI-written.
//
// It sits in the canvas's top 8 rows. (v1: page 0, the yellow strip of a two-colour OLED. v2's portrait screens turn
// that strip into a stripe down the inner edge of each eye, so v2 wants single-colour modules.) A black margin keeps it
// readable wherever the eyes are. Shows the percent in a 3 x 5 font and a battery icon filled to match; while charging a bar sweeps up the
// empty part, and under 10 % the outline blinks.
#pragma once
#include <stdbool.h>
#include <stdint.h>

// `w` x `h`: the canvas, page format (128, 64 for the face; SCREEN_PW, SCREEN_PH for a v2 portrait eye screen). The
// gauge is 32 px wide, so it fits either way.
void hud_battery(uint8_t *frame, int w, int h, float pct, bool charging, uint32_t ms);

// Text in the same 3 x 5 font, on a black margin: digits, '%', and the letters A C D E L N '?' (others are left blank).
// Used for "CAL NEEDED" at the top left until `cal` has been run on this satellite.
void hud_text(uint8_t *frame, int w, int h, int x, int y, const char *text); // 4 px a character: "CAL NEEDED" is 40
