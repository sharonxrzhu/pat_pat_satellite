// motor.h - TB6612FNG channel A driving the turntable gear motor.
#ifndef PATPAT_MOTOR_H
#define PATPAT_MOTOR_H
#include <stdint.h>

void    motor_init(void);
void    motor_set(int16_t duty);   // -1000..1000 permille, + = clockwise
void    motor_brake(void);         // short brake: holds position, stops fast
void    motor_coast(void);         // outputs off: free-wheels
int16_t motor_duty(void);          // last value set (0 when braked/coasting)

#endif
