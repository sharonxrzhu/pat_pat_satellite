// face.h - Xinrong's OLED face + touch sensor + arm servos, running on core 1.
//
// Hardware (satellite board):
//   OLED SSD1306 128x64 I2C0 : SDA GP4 (pin 6), SCL GP5 (pin 7), addr 0x3C, 3V3
//   Touch sensor (TTP223)    : OUT -> GP15 (pin 20), 3V3
//   Servo 1 / Servo 2        : signal GP16 (pin 21) / GP17 (pin 22), 5 V from a
//                              separate supply, grounds tied together
//
// The face reads patpat_get_snapshot() to pick an expression from what the
// remote is doing. A touch ("pat") overrides it with one of Xinrong's reactions.
#ifndef PATPAT_FACE_H
#define PATPAT_FACE_H

#include <stdint.h>
#include <stdbool.h>

#define FACE_FRAME_MS 33        // ~30 fps

// Call once on core 1 before face_step().
void face_init(void);

// Draw one frame. Call every FACE_FRAME_MS from core 1. It never blocks for
// long: the I2C writes time out, and if the OLED is missing it retries every second.
void face_step(uint32_t now_ms);

// Safe to read from either core.
uint32_t face_pat_count(void);   // number of touches since boot
bool     face_patted_recently(uint32_t now_ms);   // touched in the last 600 ms
bool     face_oled_ok(void);     // false if the OLED isn't answering

#endif
