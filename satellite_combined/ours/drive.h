// drive.h - turns the remote's stick (a body turn rate) into a reaction-wheel
// speed. The maths is Nina's rate loop from pointing.c (pointing_step), with
// the sun replaced by the stick, so it behaves the same as her sun pointing.
#ifndef PATPAT_DRIVE_H
#define PATPAT_DRIVE_H
#include "pointing.h"

typedef struct {
    float wheel_cmd;     // rad/s
    float integral;
    float bleed;
    float still_s;       // how long the body has been still since the stick was let go
} drive_t;

void  drive_reset(drive_t *d, float wheel_speed);
// rate: body rate wanted, rad/s, anticlockwise +. 0 = hold still and unload the wheel.
float drive_step(drive_t *d, const pointing_cfg_t *c, float rate, float gyro, float dt);

#endif
