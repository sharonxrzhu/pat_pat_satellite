// face.h - Xinrong's face + touch sensor inside Nina's firmware (see face.c).
#ifndef PATPAT_FACE_H
#define PATPAT_FACE_H

#include <stdint.h>
#include <stdbool.h>

#define FACE_FRAME_MS 30        // call face_step() about this often

void face_init(void);                   // touch pin; call once
void face_step(uint32_t now_ms);        // touch + expression + drawing into its own buffer
void face_copy_frame(uint8_t *frame);   // 1024-byte SSD1306 frame, same layout as Nina's eyes

// Wing gesture offsets in degrees (+ = cells up), on top of where the wings track.
// Returns false when no gesture/lean is wanted, so the wings just track the light.
bool face_wing_offsets(float *right_deg, float *left_deg);

uint32_t face_pat_count(void);                  // touches since boot
bool     face_patted_recently(uint32_t now_ms); // touched in the last 600 ms

#endif
