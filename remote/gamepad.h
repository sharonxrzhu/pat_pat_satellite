// gamepad.h - Bluetooth game controller input for the Pat Pat remote (Bluepad32).
//
// Tested target: EasySMX X15 in Bluetooth mode (it presents itself as an
// "Xbox Wireless Controller"). Any controller Bluepad32 supports should work.
//
// Bluepad32 calls us from the Bluetooth stack (background interrupt on core 0).
// We copy each report into a snapshot under a lock; the protothreads read it.
#ifndef PATPAT_GAMEPAD_H
#define PATPAT_GAMEPAD_H

#include <stdint.h>
#include <stdbool.h>

// Button bits in gamepad_t.buttons (Xbox layout: A bottom, B right, X left, Y top).
#define GP_A      (1u << 0)
#define GP_B      (1u << 1)
#define GP_X      (1u << 2)
#define GP_Y      (1u << 3)
#define GP_LB     (1u << 4)
#define GP_RB     (1u << 5)
#define GP_DUP    (1u << 6)
#define GP_DDOWN  (1u << 7)
#define GP_DLEFT  (1u << 8)
#define GP_DRIGHT (1u << 9)
#define GP_MENU   (1u << 10)   // "Start" / three lines
#define GP_VIEW   (1u << 11)   // "Select" / two squares
#define GP_HOME   (1u << 12)   // Xbox / home button

typedef struct {
    bool     connected;
    float    lx;          // left stick X, -1 (left) .. +1 (right), no dead zone applied
    float    lt, rt;      // triggers, 0 (released) .. 1 (fully pulled)
    uint32_t buttons;     // GP_* bits currently held
    uint32_t reports;     // reports received since boot (shows the link is alive)
} gamepad_t;

// Call once, after cyw43_arch_init(). Starts Bluetooth scanning; a controller in
// pairing mode connects automatically, and a paired one reconnects on power-up.
void gamepad_init(void);

// Start scanning for controllers. Call once Wi-Fi is up (see gamepad.c for why).
void gamepad_start_scanning(void);
// Stop scanning (Wi-Fi lost) so the rejoin gets the radio. A connected
// controller stays connected.
void gamepad_stop_scanning(void);

// Thread-safe copy of the latest state.
void gamepad_read(gamepad_t *out);

// Diagnostics: is Bluetooth scanning yet, and how many radio
// advertisements / inquiry replies it has heard (any device, not just controllers).
void gamepad_status(bool *bt_ready, uint32_t *heard);

// True while a controller is being connected / set up (up to ~25 s).
// Wi-Fi join scans steal the shared CYW43 radio and make the Bluetooth
// handshake time out, so the remote holds off on Wi-Fi joins meanwhile.
bool gamepad_connecting(void);

// Controller name once connected ("" otherwise).
const char *gamepad_name(void);

// Rumble the controller (if it supports it). Safe to call from the protothreads.
// weak/strong: 0..255 motor strength.
void gamepad_rumble(uint16_t ms, uint8_t weak, uint8_t strong);

#endif
