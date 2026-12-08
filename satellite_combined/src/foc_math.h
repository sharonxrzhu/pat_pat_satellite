// Motor maths with no hardware in it, so it can be tested on a laptop.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define TWO_PI_F 6.28318530718f
#define PI_F 3.14159265359f
#define COUNTS_PER_TURN 4096
#define RAD_PER_COUNT (TWO_PI_F / COUNTS_PER_TURN)

typedef struct {
    float a, b, c; // PWM duty of each phase, 0 to 1
} duties_t;

float wrap_2pi(float angle); // into 0 .. 2 pi
float wrap_pi(float angle);  // into -pi .. pi
float clampf(float v, float lo, float hi);

// Phase duties that put `uq` volts at 90 electrical degrees ahead of the rotor. Biggest usable uq is
// vbus / sqrt(3).
duties_t svpwm(float uq, float theta_e, float vbus);

// Encoder change between two 12-bit readings, taking the shorter way round. Counts.
int16_t counts_delta(uint16_t now, uint16_t before);

// Flux linkage (V s/rad) and torque constant (N m/A), the same formulas the simulator uses.
float motor_lambda(float kv);
float motor_torque_per_amp(float kv);

// Wheel speed loop, the same shape as SimpleFOC's velocity mode and the simulator. There is no current
// sensor, so the current limit is done with voltage: |volts - back emf| / R stays under max_amps.
// max_watts > 0 also keeps the electrical power 1.5 * volts * amps under it (a step-up supply's budget), and
// no_regen never lets that power go negative (braking into a supply that can't take it back: the wheel coasts).
typedef struct {
    float kp, ki;
    float integral;
    bool limited;
} wheel_pi_t;

typedef struct {
    float vmax, ohms, max_amps, lambda;
    float max_watts; // 0: no power limit
    bool no_regen;
} motor_limits_t;

float wheel_pi_step(wheel_pi_t *pi, float target, float speed, float dt, const motor_limits_t *lim);

// Result of the startup sweep: the driver turned its field one full electrical turn forward and the
// rotor moved `moved_counts` on the encoder.
typedef struct {
    int dir;        // +1 the encoder counts up as the field goes forward, -1 down, 0 no movement
    int pole_pairs; // measured from how far one electrical turn moved the rotor
} align_result_t;

align_result_t align_check(int32_t moved_counts);
