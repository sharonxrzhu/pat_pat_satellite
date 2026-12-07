// Flashing new firmware over Wi-Fi, with no USB cable. AI-written, see README.md ("Flashing over Wi-Fi").
//
// Uses the RP2350's two flash slots (partitions A and B, see partitions.json): the new firmware is written into
// the slot that is not running, checked, and booted on trial. If it does not get its radio going within the boot
// ROM's 16 s trial window it is thrown away and the old firmware boots again by itself.
#pragma once

#include <stdbool.h>

#define OTA_TCP_PORT 4244

// allowed(): may an update start now (motor stopped)? stop(): make everything safe before writing flash.
void ota_init(bool (*allowed)(void), void (*stop)(void));
void ota_poll(bool radio_ok); // every main-loop pass; keeps a trial firmware once it has run 5 s with the radio up
bool ota_busy(void);          // an update is coming in: the main loop should leave the motor and servos alone
void ota_print_status(void);
