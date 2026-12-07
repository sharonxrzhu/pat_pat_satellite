// Bluetooth LE link to the ground station: the Nordic UART service, carrying the same lines as USB serial.
// Started by link_init() once the radio is up; runs inside link_poll(). AI-written, see README.md.
#pragma once

#include <stdbool.h>

#define BLE_NAME "PatPat"

void ble_init(void);
void ble_poll(void);         // from link_poll(), after cyw43_arch_poll()
bool ble_connected(void); // a station is connected and listening
bool ble_on(void);        // the Bluetooth controller started
void ble_print_status(void);
