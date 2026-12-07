// Wi-Fi link to the ground station on the Mac. AI-written, see README.md.
//
// The Pico 2 W either joins a Wi-Fi network (when WIFI_SSID is set at build time) or, by default, makes its own
// network, "PatPat-Sat", for the Mac to join. Either way it listens for one ground station on TCP port 4242 and
// shouts "here I am" on UDP port 4243 once a second so the station can find it.
//
// The TCP connection is just another serial port: everything printed goes to it as well as USB, and lines
// typed on the station arrive like lines typed on USB. So every serial command works over Wi-Fi.
#pragma once
#include <stdbool.h>

#define LINK_TCP_PORT 4242
#define LINK_BEACON_PORT 4243

void link_init(void); // starts the radio; returns at once, joining carries on in link_poll()
void link_poll(void); // call every main loop tick: runs the network and sends what was printed
bool link_up(void);   // has an address
bool link_client(void); // a ground station is connected
int link_rssi(void);    // Wi-Fi signal in dBm when joined to a network, 0 when unknown or making its own
const char *link_mode(void); // "off", "joining", "station", "access point"...
unsigned long link_dropped(void); // bytes thrown away because the link was full
void link_print_status(void);
