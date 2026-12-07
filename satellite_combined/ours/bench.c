// bench.c - hardware bench test for Nina's board, one part at a time.
//
// Spins the gimbal motor OPEN-LOOP through the SimpleFOC Mini, so it works with
// no AS5600 encoder and no battery reading (the main firmware needs the encoder).
// Also streams the IMU, OLED, light sensors and touch sensor, so you can watch
// each part come alive as you wire it. Uses Nina's pins from src/config.h.
//
// Keys over USB serial:
//   s  spin on / off            + / -  faster / slower
//   v / c  more / less voltage  r  reverse
//   h  hold (static field: the rotor should lock and resist turning by hand)
//   g  IMU readout on / off     o  OLED test on / off (border + two eyes)
//   l  light sensors on / off   t  touch sensor on / off (on at start)
//   i  scan both I2C buses      a  scan every pin pair
//   x  software I2C scan on pins 1/2 both ways round (SDA/SCL swapped?)
//   z  hardware I2C diagnostic  p  pin probe (floating / held low / held high)
//   w  wing servo sweep         n  both wings flat (hold) / off
//   f  driver fault line (nFT)  ?  help
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/i2c.h"
#include "hardware/clocks.h"
#include "config.h"
#include "servos.h"
#include "swi2c.h"

#define PWM_HZ     25000
#define VBUS_GUESS 12.6f   // full 3S pack (no battery reading on this test): the volts asked are never exceeded
#define VOLT_MAX   4.0f    // gimbal motors are high resistance, a few volts is plenty

static uint16_t top;
// v2 wing light sensors, four software buses: right inner GP18/19, right outer GP22/GP7, left inner GP16/17,
// left outer GP20/21; each with an upper (0x23) and a lower (0x5C) BH1750
static swi2c_t wing_bus[4];
static const char *const wing_bus_name[4] = {"right inner (GP18 SDA / GP19 SCL)", "right outer (GP22 SDA / GP7 SCL)",
                                             "left inner (GP16 SDA / GP17 SCL)", "left outer (GP20 SDA / GP21 SCL)"};
static void wing_buses_init(void) {
    swi2c_init(&wing_bus[0], PIN_WING_RIGHT_INNER_SDA, PIN_WING_RIGHT_INNER_SCL, WING_I2C_HZ);
    swi2c_init(&wing_bus[1], PIN_WING_RIGHT_OUTER_SDA, PIN_WING_RIGHT_OUTER_SCL, WING_I2C_HZ);
    swi2c_init(&wing_bus[2], PIN_WING_LEFT_INNER_SDA, PIN_WING_LEFT_INNER_SCL, WING_I2C_HZ);
    swi2c_init(&wing_bus[3], PIN_WING_LEFT_OUTER_SDA, PIN_WING_LEFT_OUTER_SCL, WING_I2C_HZ);
}
static bool spinning, holding;
static float elec_hz = 3.0f;   // electrical Hz; mechanical = elec / 7 pole pairs
static float volts = 3.0f;
static int dir = 1;
static float theta;

static void pwm_pin(uint pin) {
    gpio_set_function(pin, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(pin);
    pwm_config c = pwm_get_default_config();
    top = (uint16_t)(clock_get_hz(clk_sys) / (2u * PWM_HZ)) - 1;
    pwm_config_set_phase_correct(&c, true);
    pwm_config_set_wrap(&c, top);
    pwm_init(slice, &c, true);
    pwm_set_gpio_level(pin, 0);
}

static void set_field(float th, float uq) {
    float a = 0.5f * uq / VBUS_GUESS;
    pwm_set_gpio_level(PIN_IN1, (uint16_t)((0.5f + a * sinf(th)) * top));
    pwm_set_gpio_level(PIN_IN2, (uint16_t)((0.5f + a * sinf(th - 2.0944f)) * top));
    pwm_set_gpio_level(PIN_IN3, (uint16_t)((0.5f + a * sinf(th + 2.0944f)) * top));
}

static void driver(bool on) {
    gpio_put(PIN_EN, on);
    if (!on) {
        pwm_set_gpio_level(PIN_IN1, 0);
        pwm_set_gpio_level(PIN_IN2, 0);
        pwm_set_gpio_level(PIN_IN3, 0);
    }
}

static const char *who(int bus, uint8_t a) {
    switch (a) {
    case 0x68: return "MPU-6050";
    case 0x48: return "ADS1115";
    case 0x23: return bus ? "? (v2 has no light sensor on I2C1)" : "rear BH1750";
    case 0x5C: return "? (v2: 0x5C is a wing sensor, on its own bus)";
    case 0x3C: return "left eye OLED";
    case 0x3D: return "right eye OLED";
    case 0x36: return bus ? "wheel AS5600" : "bottom AS5600";
    default:   return "?";
    }
}

static void scan(void) {
    i2c_inst_t *buses[2] = {i2c0, i2c1};
    const char *names[2] = {"I2C0 (GP0 SDA / GP1 SCL)", "I2C1 (GP10 SDA / GP11 SCL)"};
    for (int b = 0; b < 2; b++) {
        printf("%s:", names[b]);
        int n = 0;
        for (uint8_t a = 0x08; a < 0x78; a++) {
            uint8_t x;
            if (i2c_read_timeout_us(buses[b], a, &x, 1, false, 2000) >= 0) {
                printf("  0x%02X %s", a, who(b, a));
                n++;
            }
        }
        printf(n ? "\n" : "  nothing\n");
    }
    printf("expected I2C0: 0x68 MPU, 0x23 rear light, 0x3C left eye OLED, 0x3D right eye OLED, bottom compass at 0x0D, "
           "0x1E or 0x2C\n");
    printf("expected I2C1: 0x36 wheel encoder only (v2)\n");
    for (int w = 0; w < 4; w++) {
        printf("wing bus %s:", wing_bus_name[w]);
        for (uint8_t a = 0x08; a < 0x78; a++)
            if (swi2c_write(&wing_bus[w], a, 0, 0)) printf("  0x%02X%s", a, a == 0x23 ? " upper BH1750" : a == 0x5C ? " lower BH1750" : " ?");
        printf("   (expected 0x23 upper, 0x5C lower)\n");
    }
}

static void status(void) {
    bool nft = gpio_get(PIN_NFT);
    printf("%s  %.1f elec Hz = %.0f rpm  %.1f V  dir %+d  nFT %s\n",
           spinning ? "SPIN" : holding ? "HOLD" : "off", elec_hz, elec_hz / POLE_PAIRS * 60.0f,
           volts, dir, nft ? "high (ok, or driver unpowered)" : "LOW = DRIVER FAULT");
}

// For each free GPIO, read it with the pull-up and then the pull-down. A pin that
// ignores both is held by something outside the Pico (a driver input clamp,
// a pull-up resistor on another board, GND, 3V3). Floating = nothing attached.
// (Re)start both I2C units on Nina's pins. Called after anything that borrows
// the pins as plain GPIO, because that leaves the I2C unit stuck mid-transfer.
static void i2c_setup(void) {
    i2c_deinit(i2c0); i2c_deinit(i2c1);
    i2c_init(i2c0, 100000); i2c_init(i2c1, 100000);
    uint pins[4] = {PIN_SDA0, PIN_SCL0, PIN_SDA1, PIN_SCL1};
    for (int k = 0; k < 4; k++) { gpio_set_function(pins[k], GPIO_FUNC_I2C); gpio_pull_up(pins[k]); }
    wing_buses_init();
}

static void probe(void) {
    bool was = spinning || holding;
    spinning = holding = false;
    driver(false);
    printf("pin probe (pull-up read / pull-down read):\n");
    for (uint pin = 0; pin <= 22; pin++) {
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_IN);
        gpio_pull_up(pin);   sleep_us(300); bool up = gpio_get(pin);
        // RP2350-E9: a weak pull-down can't pull a pad that was high back down,
        // so drive it low first, then let go with only the pull-down on.
        gpio_disable_pulls(pin); gpio_set_dir(pin, GPIO_OUT); gpio_put(pin, 0); sleep_us(50);
        gpio_set_dir(pin, GPIO_IN); gpio_pull_down(pin); sleep_us(300); bool dn = gpio_get(pin);
        const char *what = (up && !dn) ? "floating (nothing pulling it)" : (!up && !dn) ? "HELD LOW by something" : (up && dn) ? "HELD HIGH by something" : "odd";
        printf("  GP%-2u %d/%d  %s\n", pin, up, dn, what);
    }
    // put everything back
    gpio_init(PIN_EN); gpio_set_dir(PIN_EN, GPIO_OUT); gpio_put(PIN_EN, 0);
    gpio_init(PIN_NFT); gpio_set_dir(PIN_NFT, GPIO_IN); gpio_pull_up(PIN_NFT);
    gpio_init(PIN_LED); gpio_set_dir(PIN_LED, GPIO_OUT);
    gpio_init(PIN_TOUCH); gpio_set_dir(PIN_TOUCH, GPIO_IN); gpio_disable_pulls(PIN_TOUCH);
    pwm_pin(PIN_IN1); pwm_pin(PIN_IN2); pwm_pin(PIN_IN3);
    i2c_setup();
    printf("expected: GP2-GP5 = SimpleFOC IN1 IN2 IN3 EN, GP6 = nFT (HELD HIGH if the driver is powered)\n");
    (void)was;
}

// Live MPU-6050 readout for 10 s: tilt it and turn it by hand and watch the numbers.
__attribute__((unused)) static void imu(void) {
    uint8_t wake[2] = {0x6B, 0x00};           // PWR_MGMT_1: wake up
    uint8_t reg = 0x75, who = 0;
    if (i2c_write_timeout_us(i2c0, 0x68, wake, 2, false, 5000) < 0 ||
        i2c_write_timeout_us(i2c0, 0x68, &reg, 1, true, 5000) < 0 ||
        i2c_read_timeout_us(i2c0, 0x68, &who, 1, false, 5000) < 0) {
        printf("IMU: no answer at 0x68 on I2C0. Check VCC->3V3, GND, SDA->pin 1 (GP0), SCL->pin 2 (GP1)\n");
        return;
    }
    printf("IMU: answered, WHO_AM_I = 0x%02X (0x68 = real MPU-6050, 0x70/0x72/0x98 = clone, still fine)\n", who);
    printf("flat and still: az near +1.00 g, gyro near 0. Turn it by hand: gz goes + one way, - the other\n");
    for (int k = 0; k < 50; k++) {
        uint8_t r = 0x3B, b[14];
        if (i2c_write_timeout_us(i2c0, 0x68, &r, 1, true, 5000) < 0 ||
            i2c_read_timeout_us(i2c0, 0x68, b, 14, false, 5000) < 0) { printf("IMU: read failed\n"); return; }
        int16_t v[7];
        for (int i = 0; i < 7; i++) v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
        printf("ax %+5.2f ay %+5.2f az %+5.2f g | gx %+7.1f gy %+7.1f gz %+7.1f deg/s | %4.1f C\n",
               v[0] / 16384.0f, v[1] / 16384.0f, v[2] / 16384.0f,
               v[4] / 131.0f, v[5] / 131.0f, v[6] / 131.0f, v[3] / 340.0f + 36.53f);
        sleep_ms(200);
    }
}

// Try every SDA/SCL pin pair (skipping the motor pins GP2-GP6) to find
// I2C boards that are wired to other pins than Nina's map.
static void scan_all(void) {
    const uint pairs[][2] = {{0,1},{8,9},{12,13},{16,17},{20,21},{10,11},{14,15},{18,19},{26,27},{7,8},{1,0},{9,8},{11,10},{13,12},{15,14},{17,16},{19,18},{21,20}};
    printf("scanning every I2C pin pair (SDA/SCL), motor pins GP2-GP6 skipped...\n");
    int found = 0;
    for (unsigned k = 0; k < sizeof pairs / sizeof pairs[0]; k++) {
        uint sda = pairs[k][0], scl = pairs[k][1];
        i2c_inst_t *bus = (sda / 2) % 2 ? i2c1 : i2c0;
        if (((sda / 2) % 2) != ((scl / 2) % 2) || sda % 2 != 0 || scl % 2 != 1) continue; // not a valid hardware pair
        gpio_set_function(sda, GPIO_FUNC_I2C); gpio_set_function(scl, GPIO_FUNC_I2C);
        gpio_pull_up(sda); gpio_pull_up(scl);
        sleep_ms(2);
        for (uint8_t a = 0x08; a < 0x78; a++) {
            uint8_t x;
            if (i2c_read_timeout_us(bus, a, &x, 1, false, 2000) >= 0) {
                printf("  FOUND 0x%02X (%s) with SDA = GP%u (pin %u), SCL = GP%u (pin %u)\n", a, who(bus == i2c1, a),
                       sda, sda + 1 + sda / 4, scl, scl + 1 + scl / 4);
                found++;
            }
        }
        gpio_set_function(sda, GPIO_FUNC_SIO); gpio_set_function(scl, GPIO_FUNC_SIO);
        gpio_set_dir(sda, GPIO_IN); gpio_set_dir(scl, GPIO_IN);
    }
    // back to Nina's pins
    i2c_setup();
    if (!found) printf("  nothing on any pin pair: the board has no power (VCC/GND) or isn't plugged in\n");
}

// One IMU line, printed every 500 ms by the main loop while imu_stream is on.
static bool imu_stream = false;
static void imu_line(void) {
    uint8_t wake[2] = {0x6B, 0x00}, r = 0x3B, b[14];
    if (i2c_write_timeout_us(i2c0, 0x68, wake, 2, false, 3000) < 0 ||
        i2c_write_timeout_us(i2c0, 0x68, &r, 1, true, 3000) < 0 ||
        i2c_read_timeout_us(i2c0, 0x68, b, 14, false, 3000) < 0) {
        printf("IMU: NOT ANSWERING (needs VCC->pin 36, GND->pin 38, SDA->pin 1, SCL->pin 2)\n");
        return;
    }
    int16_t v[7];
    for (int i = 0; i < 7; i++) v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    printf("IMU OK: ax %+5.2f ay %+5.2f az %+5.2f g | gx %+7.1f gy %+7.1f gz %+7.1f deg/s | %4.1f C\n",
           v[0] / 16384.0f, v[1] / 16384.0f, v[2] / 16384.0f,
           v[4] / 131.0f, v[5] / 131.0f, v[6] / 131.0f, v[3] / 340.0f + 36.53f);
}

// OLED test, v2: the two eye SSD1306s at 0x3C (left) and 0x3D (right) on I2C0. Each gets a border and one eye
// (on the side toward the other screen's), and flips to inverted every second so you can see it is alive.
static bool oled_stream = false;
static uint8_t oled_addr;
static bool oled_cmds(uint8_t a, const uint8_t *c, int n) {
    uint8_t b[32]; b[0] = 0x00;
    for (int i = 0; i < n; i++) b[i + 1] = c[i];
    return i2c_write_timeout_us(i2c0, a, b, n + 1, false, 50000) == n + 1;
}
static void oled_line(void) {
    static const uint8_t setup[] = {0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14,
        0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF};
    static bool inv;
    inv = !inv;
    for (int d = 0; d < 2; d++) {
        oled_addr = d ? 0x3D : 0x3C;
        if (!oled_cmds(oled_addr, setup, sizeof setup)) {
            printf("OLED %s eye: NOT ANSWERING at 0x%02X%s\n", d ? "right" : "left", oled_addr,
                   d ? " (its address resistor moved to 0x3D?)" : "");
            continue;
        }
        for (int page = 0; page < 8; page++) {
            uint8_t where[3] = {(uint8_t)(0xB0 | page), 0x00, 0x10}, b[129];
            b[0] = 0x40;
            for (int x = 0; x < 128; x++) {
                uint8_t v = 0;
                if (x == 0 || x == 127) v = 0xFF;
                if (page == 0) v |= 0x01;
                if (page == 7) v |= 0x80;
                bool eye = d ? (x >= 40 && x < 64) : (x >= 64 && x < 88);
                if (eye && page >= 2 && page <= 4) v = 0xFF;
                b[x + 1] = v;
            }
            oled_cmds(oled_addr, where, 3);
            i2c_write_timeout_us(i2c0, oled_addr, b, sizeof b, false, 50000);
        }
        uint8_t c = inv ? 0xA7 : 0xA6;
        oled_cmds(oled_addr, &c, 1);
        printf("OLED %s eye OK at 0x%02X: a border + one eye, flashing every second\n", d ? "right" : "left", oled_addr);
    }
}

// Software I2C scan on GP0/GP1 both ways round, to catch SDA and SCL swapped.
static uint bb_sda, bb_scl;
static void bb_lo(uint p) { gpio_set_dir(p, GPIO_OUT); gpio_put(p, 0); }
static void bb_hi(uint p) { gpio_set_dir(p, GPIO_IN); }
static void bb_wait(void) { sleep_us(10); }
static bool bb_byte(uint8_t v) {
    for (int i = 7; i >= 0; i--) {
        if (v >> i & 1) bb_hi(bb_sda); else bb_lo(bb_sda);
        bb_wait(); bb_hi(bb_scl); bb_wait(); bb_lo(bb_scl);
    }
    bb_hi(bb_sda); bb_wait(); bb_hi(bb_scl); bb_wait();
    bool ack = !gpio_get(bb_sda);
    bb_lo(bb_scl); bb_wait();
    return ack;
}
static void bb_scan(uint sda, uint scl) {
    bb_sda = sda; bb_scl = scl;
    uint ps[2] = {sda, scl};
    for (int k = 0; k < 2; k++) { gpio_init(ps[k]); gpio_pull_up(ps[k]); gpio_put(ps[k], 0); bb_hi(ps[k]); }
    sleep_us(100);
    printf("  SDA=GP%u SCL=GP%u:", sda, scl);
    int n = 0;
    for (uint8_t a = 0x08; a < 0x78; a++) {
        bb_lo(bb_sda); bb_wait(); bb_lo(bb_scl); bb_wait();          // start
        bool ack = bb_byte((uint8_t)(a << 1));
        bb_lo(bb_sda); bb_wait(); bb_hi(bb_scl); bb_wait(); bb_hi(bb_sda); bb_wait(); // stop
        if (ack) { printf(" 0x%02X %s", a, who(0, a)); n++; }
    }
    printf(n ? "\n" : " nothing\n");
}
static void swap_test(void) {
    printf("software I2C scan on pins 1 and 2, both ways round:\n");
    bb_scan(PIN_SDA0, PIN_SCL0);
    bb_scan(PIN_SCL0, PIN_SDA0);
    i2c_setup();
}

// Hardware I2C diagnostic: fresh init, one write to 0x3C, print the error code.
static void hw_diag(void) {
    i2c_deinit(i2c0);
    uint br = i2c_init(i2c0, 100000);
    gpio_set_function(PIN_SDA0, GPIO_FUNC_I2C); gpio_set_function(PIN_SCL0, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_SDA0); gpio_pull_up(PIN_SCL0);
    sleep_ms(2);
    printf("hw I2C0: baud %u, fn SDA %d SCL %d, levels SDA %d SCL %d\n", br,
           gpio_get_function(PIN_SDA0), gpio_get_function(PIN_SCL0), gpio_get(PIN_SDA0), gpio_get(PIN_SCL0));
    uint8_t b[2] = {0x00, 0xAF};
    int r2 = i2c_write_blocking(i2c0, 0x3C, b, 2, false);
    int r1 = i2c_write_timeout_us(i2c0, 0x3C, b, 2, false, 20000);
    int r4 = i2c_write_timeout_us(i2c0, 0x3C, b, 2, false, 200000);
    printf("  timeout 200ms: %d\n", r4);
    uint8_t x; int r3 = i2c_read_blocking(i2c0, 0x23, &x, 1, false);
    printf("  write 0x3C timeout-ver %d, blocking %d; read 0x23 %d  (2 = ok, -1 = no ack, -2 = timeout)\n", r1, r2, r3);
}

// Light test, v2: the rear BH1750 on I2C0 at 0x23, and two on each of the four wing buses: upper at 0x23, lower at
// 0x5C (its ADDR pin tied to 3V3).
static bool light_stream = false;
static int light_read(i2c_inst_t *bus, uint8_t addr) {
    uint8_t on = 0x01, cont = 0x10, b[2];
    if (i2c_write_timeout_us(bus, addr, &on, 1, false, 5000) != 1) return -1;
    i2c_write_timeout_us(bus, addr, &cont, 1, false, 5000);   // continuous, 1 lux steps
    if (i2c_read_timeout_us(bus, addr, b, 2, false, 5000) != 2) return -1;
    return (int)(((b[0] << 8) | b[1]) / 1.2f);
}
static int wing_light_read(int w, uint8_t addr) {
    uint8_t on = 0x01, cont = 0x10, b[2];
    if (!swi2c_write(&wing_bus[w], addr, &on, 1)) return -1;
    swi2c_write(&wing_bus[w], addr, &cont, 1);
    if (!swi2c_read(&wing_bus[w], addr, b, 2)) return -1;
    return (int)(((b[0] << 8) | b[1]) / 1.2f);
}
static void light_line(void) {
    const char *names[9] = {"rear", "R UI", "R DI", "R UO", "R DO", "L UI", "L DI", "L UO", "L DO"};
    int lux[9] = {light_read(i2c0, 0x23)};
    for (int k = 0; k < 8; k++) lux[k + 1] = wing_light_read(k / 2, (k & 1) ? 0x5C : 0x23);
    printf("LIGHT:");
    for (int k = 0; k < 9; k++) {
        if (lux[k] < 0) printf("  %s NOT ANSWERING", names[k]);
        else printf("  %s %5d lux", names[k], lux[k]);
    }
    printf("\n");
}

// Touch test: TTP223 OUT on GP9 (pin 12). OUT is high while touched.
static bool touch_stream = true;
static void touch_check(uint32_t ms) {
    static int last = -1;
    static uint32_t next;
    int now = gpio_get(PIN_TOUCH);
    if (now != last) {
        printf(now ? "TOUCH: TOUCHED\n" : "TOUCH: released\n");
        last = now;
    } else if (ms >= next) {
        printf("TOUCH: %s (GP9 = %d)\n", now ? "touched" : "not touched, waiting", now);
    } else return;
    next = ms + 2000;
}

// Wing servo test: right wing (GP12) then left wing (GP13), each flat, cells up 30,
// down 30, flat, 0.7 s per step, like Nina's `test servos`. Needs the battery on:
// the servos' 5 V comes from the DROK converter, not USB.
static int sweep_step = -1;      // -1 idle
static uint32_t sweep_next;
static bool wings_flat;
static void sweep_start(uint32_t ms) {
    servos_init();               // the pin probe borrows GP12/13, so set them up again each time
    wings_flat = false;
    sweep_step = 0;
    sweep_next = ms;
    printf("SERVOS: sweep starting. Watch the right wing, then the left\n");
}
static void sweep_run(uint32_t ms) {
    static const float steps[4] = {0, 30, -30, 0};
    static const char *what[4] = {"flat", "cells UP 30 deg", "cells DOWN 30 deg", "flat"};
    if (sweep_step < 0 || ms < sweep_next) return;
    if (sweep_step == 8) {
        servo_off(SERVO_RIGHT); servo_off(SERVO_LEFT);
        printf("SERVOS: done, both limp. Wrong way? flip WING_RIGHT_SIGN / WING_LEFT_SIGN in config.h\n");
        sweep_step = -1;
        return;
    }
    servo_id_t w = sweep_step < 4 ? SERVO_RIGHT : SERVO_LEFT;
    if (sweep_step == 4) servo_off(SERVO_RIGHT);
    servo_set(w, steps[sweep_step % 4]);
    printf("SERVOS: %s wing (GP%d, pin %d) -> %s\n", w == SERVO_RIGHT ? "RIGHT" : "LEFT",
           w == SERVO_RIGHT ? PIN_SERVO_RIGHT : PIN_SERVO_LEFT, w == SERVO_RIGHT ? 16 : 17, what[sweep_step % 4]);
    sweep_step++;
    sweep_next = ms + 700;
}
static void flat_toggle(void) {
    sweep_step = -1;
    wings_flat = !wings_flat;
    if (wings_flat) { servos_init(); servo_set(SERVO_RIGHT, 0); servo_set(SERVO_LEFT, 0); printf("SERVOS: both wings held flat (1500 us)\n"); }
    else { servo_off(SERVO_RIGHT); servo_off(SERVO_LEFT); printf("SERVOS: both limp\n"); }
}

static void help(void) {
    printf("\nbench: s spin, +/- speed, v/c volts, r reverse, h hold, i I2C scan, g IMU print on/off, a scan all pins, w wing servo sweep, n wings flat/off, o OLED print on/off, l light print on/off, t touch print on/off, x SDA/SCL swap test, p pin probe, f nFT, ? help\n");
}

int main(void) {
    stdio_init_all();
    gpio_init(PIN_EN); gpio_set_dir(PIN_EN, GPIO_OUT); gpio_put(PIN_EN, 0);
    gpio_init(PIN_NFT); gpio_set_dir(PIN_NFT, GPIO_IN); gpio_pull_up(PIN_NFT);
    gpio_init(PIN_LED); gpio_set_dir(PIN_LED, GPIO_OUT);
    gpio_init(PIN_TOUCH); gpio_set_dir(PIN_TOUCH, GPIO_IN); gpio_disable_pulls(PIN_TOUCH);
    pwm_pin(PIN_IN1); pwm_pin(PIN_IN2); pwm_pin(PIN_IN3);
    i2c_init(i2c0, 100000); i2c_init(i2c1, 100000);
    uint pins[4] = {PIN_SDA0, PIN_SCL0, PIN_SDA1, PIN_SCL1};
    for (int k = 0; k < 4; k++) { gpio_set_function(pins[k], GPIO_FUNC_I2C); gpio_pull_up(pins[k]); }
    wing_buses_init();

    sleep_ms(1500);
    help();
    probe();
    scan();
    status();

    absolute_time_t last = get_absolute_time();
    uint32_t next_print = 0;
    for (;;) {
        int ch = getchar_timeout_us(0);
        if (ch != PICO_ERROR_TIMEOUT) {
            switch (ch) {
            case 's': spinning = !spinning; holding = false; driver(spinning); break;
            case 'h': holding = !holding; spinning = false; driver(holding); break;
            case '+': elec_hz = fminf(elec_hz * 1.4f, 60.0f); break;
            case '-': elec_hz = fmaxf(elec_hz / 1.4f, 0.5f); break;
            case 'v': volts = fminf(volts + 0.5f, VOLT_MAX); break;
            case 'c': volts = fmaxf(volts - 0.5f, 0.5f); break;
            case 'r': dir = -dir; break;
            case 'i': scan(); break;
            case 'p': probe(); break;
            case 'g': imu_stream = !imu_stream; break;
            case 'a': scan_all(); break;
            case 'x': swap_test(); break;
            case 'w': sweep_start(to_ms_since_boot(get_absolute_time())); break;
            case 'n': flat_toggle(); break;
            case 'l': light_stream = !light_stream; break;
            case 't': touch_stream = !touch_stream; break;
            case 'z': hw_diag(); break;
            case 'o': oled_stream = !oled_stream; break;
            case 'f': case '?': if (ch == '?') help(); break;
            default: continue;
            }
            status();
        }

        absolute_time_t now = get_absolute_time();
        float dt = absolute_time_diff_us(last, now) * 1e-6f;
        last = now;
        if (spinning) {
            theta += dir * 6.2832f * elec_hz * dt;
            if (theta > 6.2832f) theta -= 6.2832f;
            if (theta < 0.0f) theta += 6.2832f;
            set_field(theta, volts);
        } else if (holding) {
            set_field(theta, volts);
        }
        if (!gpio_get(PIN_NFT) && (spinning || holding)) {
            spinning = holding = false;
            driver(false);
            printf("nFT went LOW: driver fault, stopped. Check motor wires and supply.\n");
        }

        uint32_t ms = to_ms_since_boot(now);
        gpio_put(PIN_LED, spinning || holding ? (ms / 100) & 1 : (ms / 1000) & 1);
        if (ms >= next_print && (spinning || holding)) { next_print = ms + 2000; status(); }
        static uint32_t next_imu;
        if (imu_stream && ms >= next_imu) { next_imu = ms + 500; imu_line(); }
        sweep_run(ms);
        if (touch_stream) touch_check(ms);
        static uint32_t next_light;
        if (light_stream && ms >= next_light) { next_light = ms + 500; light_line(); }
        static uint32_t next_oled;
        if (oled_stream && ms >= next_oled) { next_oled = ms + 1000; oled_line(); }
        sleep_us(200);
    }
}
