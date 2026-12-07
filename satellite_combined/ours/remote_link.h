// remote_link.h - Ashee's X15 remote receiver inside Nina's satellite firmware.
//
// Listens on UDP 5000 for the remote's 16-byte commands (common/protocol.h),
// runs the same ownership / timeout / dance state machine as before
// (satellite/control.c), ACKs every command and sends telemetry on UDP 5001.
// It only DECIDES what the remote wants; Nina's main.c turns that into wheel
// and pointing actions. Plain types only here, so main.c needn't include
// protocol.h (its MODE_* names would clash with Nina's).
#ifndef PATPAT_REMOTE_LINK_H
#define PATPAT_REMOTE_LINK_H

#include <stdint.h>
#include <stdbool.h>

typedef enum { RL_IDLE, RL_TURN, RL_AUTO, RL_DANCE, RL_SAFE } rl_mode_t;

// What the satellite is doing, for the telemetry and for Xinrong's face.
typedef struct {
    bool     fault;              // motor fault (with a battery attached)
    bool     patted;             // touch sensor in the last 0.6 s
    uint8_t  sun;                // 0 off, 1 searching, 2 turning to it, 3 locked, 4 dark
    int8_t   sun_err_pct;        // -100..100, + = light is to the clockwise side
    uint8_t  light_pct;          // 0..100
    uint8_t  energy;             // 0..100 (battery)
    int16_t  measured_rate_cdps; // gyro, + = clockwise
    // While the remote is off (remote_link_init(false)) the face follows these instead of the remote's state
    rl_mode_t face_mode;         // what the satellite is doing, in the remote's terms
    int16_t  face_rate_cdps;     // body rate asked for, + = clockwise
    bool     station;            // a ground station is connected: the face is awake
} rl_facts_t;

void      remote_link_init(bool enabled);         // after link_init(). false: no sockets, commands never arrive
void      remote_link_tick(const rl_facts_t *f);  // every 10 ms, from Nina's loop
rl_mode_t remote_link_mode(void);
float     remote_link_rate(void);     // body rate the remote asks for, rad/s, + = ANTICLOCKWISE (Nina's sign)
bool      remote_link_take_stop(void);// true once per accepted STOP
bool      remote_link_connected(void);
void      remote_link_print_status(void);

#endif
