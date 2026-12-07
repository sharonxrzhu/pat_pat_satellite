// The two wing servos: 50 Hz pulses from one PWM slice.
#pragma once
#include <stdbool.h>

typedef enum { SERVO_RIGHT, SERVO_LEFT } servo_id_t;

void servos_init(void);                     // no pulses yet: the servos stay limp until told an angle
void servo_set(servo_id_t which, float deg); // 0 is the wing flat; clamped to WING_LIMIT_DEG
void servo_off(servo_id_t which);            // stops the pulses, so the servo goes limp
