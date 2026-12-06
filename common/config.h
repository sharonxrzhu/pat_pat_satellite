// config.h - settings shared by both boards. Change them here, rebuild BOTH boards.
#ifndef PATPAT_CONFIG_H
#define PATPAT_CONFIG_H

// ---- Wi-Fi (satellite is the access point, remote joins it) ----
#define PP_WIFI_SSID      "PatPat-Satellite"
#define PP_WIFI_PASSWORD  "patpat4760"          // >= 8 chars for WPA2. Change before demo.
#define PP_SAT_IP         "192.168.4.1"
#define PP_CMD_PORT       5000                  // remote -> satellite
#define PP_TLM_PORT       5001                  // satellite -> remote

// ---- Timing (microseconds) ----
#define PP_INPUT_PERIOD_US      10000   // joystick + buttons, 100 Hz
#define PP_TX_PERIOD_US         50000   // manual / heartbeat send, 20 Hz
#define PP_CONTROL_PERIOD_US    10000   // satellite control tick, 100 Hz
#define PP_TLM_PERIOD_US       100000   // satellite status broadcast, 10 Hz
#define PP_MANUAL_TIMEOUT_US   300000   // no valid manual cmd for this long -> stop
#define PP_LINK_TIMEOUT_US     500000   // no packet at all for this long -> link lost
#define PP_OWNER_RELEASE_US   2000000   // silent owner releases the satellite after 2 s
#define PP_NUDGE_US            500000   // LEFT/RIGHT gesture turn duration
#define PP_NUDGE_RATE_CDPS       1500   // 15 deg/s for nudges

#endif
