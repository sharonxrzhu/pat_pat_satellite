// A small battery gauge drawn over the face, top right. Plain pixels, so the laptop can draw it too. AI-written.
//
// It sits in the screen's top 8 rows (page 0): the yellow strip of a two-colour OLED, which Xinrong's face keeps clear
// (its eyes stay in rows 16-63). Nina's eyes can reach row 12, below it. A black margin keeps it readable wherever the
// eyes are. Shows the percent in a 3 x 5 font and a battery icon filled to match; while charging a bar sweeps up the
// empty part, and under 10 % the outline blinks.
#pragma once
#include <stdbool.h>
#include <stdint.h>

void hud_battery(uint8_t *frame, float pct, bool charging, uint32_t ms);

// Text in the same 3 x 5 font, on a black margin: digits, '%', and the letters A C D E L N '?' (others are left blank).
// Used for "CAL NEEDED" at the top left until `cal` has been run on this satellite.
void hud_text(uint8_t *frame, int x, int y, const char *text);
