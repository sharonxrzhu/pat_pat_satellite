// The two wing servos: 50 Hz pulses from one PWM slice.
#pragma once
#include <stdbool.h>

typedef enum { SERVO_RIGHT, SERVO_LEFT } servo_id_t;

void servos_init(void);                     // no pulses yet: the servos stay limp until told an angle
void servo_set(servo_id_t which, float deg); // 0 is the wing flat; clamped to WING_LIMIT_DEG
void servo_off(servo_id_t which);            // stops the pulses, so the servo goes limp
// Calibration, set from the ground station's Calibration tab (`set servo_r_center 1510` ...); start from config.h
extern float servo_center_us[2];  // pulse for the wing flat
extern float servo_us_per_deg[2]; // pulse change per degree
extern float servo_sign[2];       // +1 or -1: which way is cells up
extern float servo_pulse_us[2];   // the pulse being sent now, 0 = limp
