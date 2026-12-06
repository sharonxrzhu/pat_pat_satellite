// motion.h - THE interface between Ashee's receiver and Nina's motor code.
//
// The receiver calls motion_update() every 10 ms with what the satellite should
// do. Nina owns the implementation: speed limits, direction, light tracking,
// local stop behaviour. motion_mock.c is a stand-in that drives two LEDs so the
// wireless side can be tested before the real motor code is merged.
//
// To integrate: delete motion_mock.c from satellite/CMakeLists.txt and add
// Nina's file that implements these three functions.
#ifndef PATPAT_MOTION_H
#define PATPAT_MOTION_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"

void motion_init(void);

// mode: IDLE/SAFE -> stop. MANUAL/NUDGE/DANCE -> turn at rate_cdps
// (centi-deg/s, + = clockwise). AUTO -> run your own light tracking.
void motion_update(pp_mode_t mode, int16_t rate_cdps);

// Return true if the motor code detects a hardware fault (stall, over-current).
bool motion_fault(void);

#endif
