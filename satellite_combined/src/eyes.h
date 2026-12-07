// Draws the satellite's eyes into a 128 x 64 SSD1306 frame. Plain pixels and plain C, so the laptop can draw them too
// (test/render_eyes.c, and the ground station's pretend satellite). AI-written, see README.md.
//
// The eyes ease from one shape to the next instead of jumping, blink at uneven times, glance around when idle, and the
// eye on the side they look toward grows a little, as if curious.
#pragma once
#include <stdint.h>

#define EYES_FRAME_BYTES 1024

typedef enum {
    MOOD_IDLE,     // resting: glances around now and then
    MOOD_SEARCH,   // eyes sweep side to side, looking for the light
    MOOD_TURN,     // wide open, looking toward the light
    MOOD_HAPPY,    // facing the light: smiling arches
    MOOD_WORRIED,  // searched a long time and still no light: lids slope down at the outer corners
    MOOD_STARTLED, // the wheel is spinning fast: big round eyes
    MOOD_TIRED,    // low battery: half shut
    MOOD_FAULT,    // motor fault: crosses
    MOOD_COUNT
} mood_t;

extern const char *const eyes_mood_names[MOOD_COUNT]; // "idle", "search", ...

// `gaze` runs -1 (looking off the screen's left) to +1 (right). Moods that look around on their own ignore it.
// Call once per frame with the time in ms; the motion is worked out from the time since the last call.
void eyes_draw(uint8_t *frame, mood_t mood, float gaze, uint32_t ms);

// Jump straight to the next frame's shape, with no easing (and restart the blink timer and glances).
void eyes_reset(void);
