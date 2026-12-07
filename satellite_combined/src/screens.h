// v2: two SSD1306 OLEDs, one eye each. Plain C with no hardware, so the laptop runs it too. AI-written, see README.md.
//
// Both faces (Nina's eyes.c and Xinrong's ours/face.c) draw two eyes side by side into one 128 x 64 frame. The split
// cuts that frame down the gap between the eyes (the empty column nearest the middle, which moves with the gaze) and
// gives each screen its eye moved SCREENS_EYE_SHIFT columns toward the screen's middle: a centred eye on each, and a
// glance to one side moves both eyes that way.
//
// The two screens share I2C0 with the gyro, the rear light sensor and the compass. A full page is 128 bytes, about
// 3 ms at 400 kHz, and one page a tick was what the single screen used. Two screens would double that, so instead
// screens_send() sends only the columns of each page that changed since that screen was last written, up to a byte
// budget a tick: eyes that hold still cost nothing, a blink a few pages. The caller draws a new frame only once the
// last one has gone out (or 12 a second at most), so a busy frame lowers the frame rate rather than the loop's.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define SCREEN_BYTES 1024
#define SCREENS_EYE_SHIFT 24 // columns: each eye's centre (about 25 from the frame's middle) to its screen's middle

enum { SCREEN_LEFT = 0, SCREEN_RIGHT = 1 }; // as you look at the satellite's face

void screens_split(const uint8_t *face, uint8_t *left, uint8_t *right);
int screens_split_column(const uint8_t *face); // where it cuts

// Writes `n` bytes of `page` from column `col` to that screen; false if the write failed
typedef bool (*screens_send_fn)(int screen, int page, int col, const uint8_t *data, int n);

typedef struct {
    uint8_t shown[2][SCREEN_BYTES]; // what each screen is believed to show
    bool stale[2][8];               // that page's contents unknown: send all of it
    int slot;                       // where the round robin over (screen, page) carries on
} screens_tx_t;

// Everything must be sent again (start-up, or the screen was set up again)
void screens_forget(screens_tx_t *tx, int screen);

// Sends changed spans, round robin over the 16 (screen, page) slots, until `budget` pixel bytes are used (always at
// least one span). A failed write leaves that span marked as not shown, to try again. True when both screens show
// `target` in full.
bool screens_send(screens_tx_t *tx, const uint8_t *const target[2], int budget, screens_send_fn send);
