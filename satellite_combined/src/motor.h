// The motor loop. It owns core 1 and the I2C1 bus (AS5600 and the two front light sensors), because a
// bus can only be used from one core at a time and the motor must never wait for core 0.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    MOTOR_OFF,
    MOTOR_ALIGN,
    MOTOR_RUN,
    MOTOR_FAULT,
} motor_state_t;

typedef enum {
    FAULT_NONE,
    FAULT_NO_ENCODER,   // AS5600 not answering
    FAULT_NO_MAGNET,    // AS5600 answers but sees no usable magnet
    FAULT_NO_MOVEMENT,  // alignment could not turn the rotor
    FAULT_POLE_PAIRS,   // alignment measured a different pole count from POLE_PAIRS
    FAULT_DRIVER,       // SimpleFOC pulled nFT low
    FAULT_OVERSPEED,    // wheel went past WHEEL_TRIP_RPM
    FAULT_STALL,        // full voltage, no movement
    FAULT_CORE0,        // the main loop stopped running
    FAULT_RUNAWAY,      // wheel speeding up the wrong way (field mis-aimed): on 2S it can't reach WHEEL_TRIP_RPM
} motor_fault_t;

// Shared between the cores. Each field is written by one core only and is a single 32-bit word, so a
// reader never sees half a value.
typedef struct {
    // core 0 writes
    volatile bool want_run;
    volatile float target;  // wheel speed, rad/s
    volatile float vbus;    // supply volts
    volatile bool clear_fault;
    volatile uint32_t core0_alive; // goes up every main loop
    volatile bool hold;            // diagnostic: hold the field still at hold_angle, ignoring the speed loop
    volatile float hold_angle;     // electrical radians
    volatile float hold_volts;
    // core 1 writes
    volatile motor_state_t state;
    volatile motor_fault_t fault;
    volatile float speed;   // wheel speed relative to the body, rad/s, encoder counting up is positive
    volatile float volts;   // q-axis volts now
    volatile float lux_left, lux_right;
    volatile bool left_ok, right_ok;
    volatile int pole_pairs_seen; // what alignment measured
    volatile int direction;
    volatile uint32_t ticks;
    volatile uint8_t enc_status, enc_agc; // AS5600 STATUS and AGC, read again once a second
    volatile uint16_t enc_magnitude;
    volatile uint32_t fault_tick;  // motor loop tick when the last fault tripped
    volatile float fault_speed;    // wheel speed then, rad/s
    volatile uint32_t worst_tick_us;
    volatile uint16_t enc_raw;     // last AS5600 raw angle, 0-4095
    volatile int16_t enc_jitter;   // counts the angle wandered over the last second with the wheel still; -1 turning
    volatile uint32_t enc_errors;  // failed encoder reads since power-on
    volatile uint32_t light_errors[2]; // failed front light reads since power-on: left, right
    uint32_t i2c1_baud; // I2C1 speed the SDK set
    bool i2c1_clear;    // SDA and SCL both high at start-up, or after the last recovery
    uint32_t i2c1_recoveries; // times the light sensors were set up again, or the bus freed, while running
    volatile uint32_t overruns;
} motor_shared_t;

extern motor_shared_t motor;

const char *motor_fault_name(motor_fault_t f);
void motor_start(void); // sets up the pins and I2C1, then launches core 1
