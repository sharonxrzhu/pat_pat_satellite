// A software (bit-banged) I2C master on any two GPIOs, for the wing light sensors. AI-written, see README.md.
//
// Each wing's two BH1750s sit on their own pair of pins (GP16/17 left, GP18/19 right), with 4.7k pull-ups on the board.
// The pins are only ever driven low or let go (open drain), and the clock waits for a chip that holds SCL low
// (clock stretching). 100 kHz: one BH1750 reading (address and two bytes) takes about 0.3 ms of core 0's time.
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    unsigned sda, scl;
    uint32_t half_us; // half a clock period
    bool clear;       // both lines high at start-up (false: a chip or a short holds the bus)
} swi2c_t;

void swi2c_init(swi2c_t *b, unsigned sda, unsigned scl, uint32_t hz);
// Write n bytes to addr (n may be 0: just see if anything answers). False on no answer or a stuck bus.
bool swi2c_write(swi2c_t *b, uint8_t addr, const uint8_t *data, int n);
// Read n bytes from addr. False on no answer or a stuck bus.
bool swi2c_read(swi2c_t *b, uint8_t addr, uint8_t *data, int n);

// A chip cut off mid-read (reset, Wi-Fi update reboot) can hold SDA low for ever and block a bus. Clocks SCL until it
// lets go, then sends a STOP; false if a line is still stuck. Used for the hardware buses too (sensors.c, motor.c).
bool i2c_bus_clear(unsigned sda, unsigned scl);
