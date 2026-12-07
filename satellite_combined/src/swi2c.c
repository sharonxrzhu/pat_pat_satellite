// Software I2C master. AI-written, see README.md.
#include "swi2c.h"

#include "hardware/gpio.h"
#include "pico/time.h"

#define STRETCH_TIMEOUT_US 1000 // a chip may hold SCL low this long at most

// Open drain: low is driven, high is let go and pulled up by the board's resistor
static inline void line_low(unsigned pin) {
    gpio_set_dir(pin, GPIO_OUT);
}

static inline void line_release(unsigned pin) {
    gpio_set_dir(pin, GPIO_IN);
}

// A chip cut off mid-read (reset, Wi-Fi update reboot) can hold SDA low for ever and block the bus.
// Clock SCL until it lets go (at most 9 bits), then send a STOP. Returns false if SDA is still stuck.
bool i2c_bus_clear(unsigned sda, unsigned scl) {
    gpio_init(sda);
    gpio_init(scl);
    gpio_pull_up(sda);
    gpio_pull_up(scl);
    gpio_set_dir(sda, GPIO_IN);
    gpio_set_dir(scl, GPIO_IN); // released: pulled high
    sleep_us(10);
    for (int i = 0; i < 9 && !gpio_get(sda); i++) {
        gpio_put(scl, 0);
        gpio_set_dir(scl, GPIO_OUT);
        sleep_us(5);
        gpio_set_dir(scl, GPIO_IN);
        sleep_us(5);
    }
    // STOP: SDA low to high while SCL is high
    gpio_put(sda, 0);
    gpio_set_dir(sda, GPIO_OUT);
    sleep_us(5);
    gpio_set_dir(sda, GPIO_IN);
    sleep_us(5);
    return gpio_get(sda) && gpio_get(scl);
}

static inline void half(const swi2c_t *b) {
    busy_wait_us_32(b->half_us);
}

// Let SCL go high and wait for any chip stretching the clock
static bool scl_high(const swi2c_t *b) {
    line_release(b->scl);
    uint32_t start = time_us_32();
    while (!gpio_get(b->scl))
        if (time_us_32() - start > STRETCH_TIMEOUT_US) return false;
    return true;
}

void swi2c_init(swi2c_t *b, unsigned sda, unsigned scl, uint32_t hz) {
    b->sda = sda;
    b->scl = scl;
    b->half_us = 500000u / hz;
    if (b->half_us < 1) b->half_us = 1;
    b->clear = i2c_bus_clear(sda, scl); // leaves both as pulled-up inputs
    gpio_put(sda, 0); // the output level stays low; the direction alone switches the line
    gpio_put(scl, 0);
}

static bool start(const swi2c_t *b) {
    line_release(b->sda);
    if (!scl_high(b)) return false;
    half(b);
    if (!gpio_get(b->sda)) return false; // someone else holds SDA
    line_low(b->sda);
    half(b);
    line_low(b->scl);
    return true;
}

static void stop(const swi2c_t *b) {
    line_low(b->sda);
    half(b);
    scl_high(b);
    half(b);
    line_release(b->sda);
    half(b);
}

// Sends one byte; true if the chip pulled SDA low for the acknowledge
static bool put_byte(const swi2c_t *b, uint8_t v) {
    for (int i = 7; i >= 0; i--) {
        if (v & (1u << i)) line_release(b->sda);
        else line_low(b->sda);
        half(b);
        if (!scl_high(b)) return false;
        half(b);
        line_low(b->scl);
    }
    line_release(b->sda);
    half(b);
    if (!scl_high(b)) return false;
    bool ack = !gpio_get(b->sda);
    half(b);
    line_low(b->scl);
    return ack;
}

static bool get_byte(const swi2c_t *b, uint8_t *v, bool ack) {
    uint8_t x = 0;
    line_release(b->sda);
    for (int i = 0; i < 8; i++) {
        half(b);
        if (!scl_high(b)) return false;
        x = (uint8_t)((x << 1) | (gpio_get(b->sda) ? 1 : 0));
        half(b);
        line_low(b->scl);
    }
    if (ack) line_low(b->sda);
    half(b);
    if (!scl_high(b)) return false;
    half(b);
    line_low(b->scl);
    line_release(b->sda);
    *v = x;
    return true;
}

bool swi2c_write(swi2c_t *b, uint8_t addr, const uint8_t *data, int n) {
    if (!start(b)) {
        stop(b);
        return false;
    }
    bool ok = put_byte(b, (uint8_t)(addr << 1));
    for (int i = 0; ok && i < n; i++) ok = put_byte(b, data[i]);
    stop(b);
    return ok;
}

bool swi2c_read(swi2c_t *b, uint8_t addr, uint8_t *data, int n) {
    if (!start(b)) {
        stop(b);
        return false;
    }
    bool ok = put_byte(b, (uint8_t)((addr << 1) | 1));
    for (int i = 0; ok && i < n; i++) ok = get_byte(b, &data[i], i < n - 1);
    stop(b);
    return ok;
}
