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
//   1  motor only               2..6  combination test
//   m  move the satellite: wheel kicks the body, the IMU measures the turn
//   M  the same at max effort: about 1000 rpm, twice the acceleration, one more part each level (see combo_* below)
//   0  stop the combination test
//   F  run the full satellite firmware (in the satellite build; `bench` comes back)
//   f  driver fault line (nFT)  ?  help
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/i2c.h"
#include "hardware/clocks.h"
#include "config.h"
#include "servos.h"
#ifdef PATPAT_ALL
#include "boot_select.h"
#endif

#define PWM_HZ     25000
#define VBUS_GUESS 7.4f    // 2S pack, nominal (no battery reading on this test)
#define VOLT_MAX   7.0f    // the most the 2S pack can give (duty swing tops out at VBUS_GUESS)
#define SPEED_MAX  140.0f  // elec Hz: 1200 rpm. Open-loop, the motor may slip well before this

static uint16_t top;
static volatile bool spinning, holding;
static float elec_hz = 3.0f;   // electrical Hz; mechanical = elec / 7 pole pairs
static float volts = 3.0f;
static int dir = 1;
static volatile float theta;
// The field turns in a 10 kHz timer interrupt, not the main loop, so a slow USB print or I2C read
// can't freeze it (a frozen field makes the rotor drop out of step: jerks and a grinding sound).
#define FIELD_PERIOD_US 100
static volatile float field_hz;     // signed electrical Hz the field turns at while spinning/holding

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

static volatile uint32_t field_ticks;
static bool field_tick(struct repeating_timer *t) {
    (void)t;
    field_ticks++;
    if (!(spinning || holding)) return true;
    float th = theta + 6.2832f * field_hz * (FIELD_PERIOD_US * 1e-6f);
    if (th > 6.2832f) th -= 6.2832f;
    if (th < 0.0f) th += 6.2832f;
    theta = th;
    set_field(th, volts);
    return true;
}

static void driver(bool on) {
    gpio_put(PIN_EN, on);
    if (!on) {
        pwm_set_gpio_level(PIN_IN1, 0);
        pwm_set_gpio_level(PIN_IN2, 0);
        pwm_set_gpio_level(PIN_IN3, 0);
    }
}

// GPn -> physical Pico pin number (the board's pin 1 is top left with the USB up)
static unsigned pico_pin(unsigned gp) {
    static const uint8_t pin[29] = {1, 2, 4, 5, 6, 7, 9, 10, 11, 12, 14, 15, 16, 17, 19, 20,
                                    21, 22, 24, 25, 26, 27, 29, 0, 0, 0, 31, 32, 34};
    return gp < 29 ? pin[gp] : 0;
}

static const char *who(int bus, uint8_t a) {
    switch (a) {
    case 0x68: return "MPU-6050";
    case 0x48: return "ADS1115";
    case 0x23: return bus ? "front-right BH1750" : "rear BH1750";
    case 0x5C: return "front-left BH1750 (ADDR high)";
    case 0x3C: return "OLED";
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
    printf("expected I2C0: 0x68 MPU, 0x48 ADS, 0x23 rear light, 0x3C OLED, 0x36 bottom encoder\n");
    printf("expected I2C1: 0x36 wheel encoder, 0x23 front-right light, 0x5C front-left light\n");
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
                       sda, pico_pin(sda), scl, pico_pin(scl));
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

// OLED test: SSD1306 at 0x3C (or 0x3D) on I2C0. Draws a border and two eyes,
// and flips the screen to inverted every second so you can see it is alive.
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
    oled_addr = 0;
    if (oled_cmds(0x3C, setup, sizeof setup)) oled_addr = 0x3C;
    else if (oled_cmds(0x3D, setup, sizeof setup)) oled_addr = 0x3D;
    if (!oled_addr) {
        printf("OLED: NOT ANSWERING (needs VCC->pin 36, GND->pin 38, SDA->pin 1, SCL->pin 2)\n");
        return;
    }
    for (int page = 0; page < 8; page++) {
        uint8_t where[3] = {(uint8_t)(0xB0 | page), 0x00, 0x10}, b[129];
        b[0] = 0x40;
        for (int x = 0; x < 128; x++) {
            uint8_t v = 0;
            if (x == 0 || x == 127) v = 0xFF;
            if (page == 0) v |= 0x01;
            if (page == 7) v |= 0x80;
            bool eye = (x >= 28 && x < 52) || (x >= 76 && x < 100);
            if (eye && page >= 2 && page <= 4) v = 0xFF;
            b[x + 1] = v;
        }
        oled_cmds(oled_addr, where, 3);
        i2c_write_timeout_us(i2c0, oled_addr, b, sizeof b, false, 50000);
    }
    inv = !inv;
    uint8_t c = inv ? 0xA7 : 0xA6;
    oled_cmds(oled_addr, &c, 1);
    printf("OLED OK at 0x%02X: you should see a border + two eyes, flashing every second\n", oled_addr);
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
    printf("software I2C scan on pins 1/2 and 14/15, both ways round:\n");
    bb_scan(PIN_SDA0, PIN_SCL0);
    bb_scan(PIN_SCL0, PIN_SDA0);
    bb_scan(PIN_SDA1, PIN_SCL1);
    bb_scan(PIN_SCL1, PIN_SDA1);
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

// Light test: the three BH1750s. Rear on I2C0 at 0x23, front-right on I2C1 at
// 0x23, front-left on I2C1 at 0x5C (its ADDR pin tied to 3V3).
static bool light_stream = false;
static int light_read(i2c_inst_t *bus, uint8_t addr) {
    uint8_t on = 0x01, cont = 0x10, b[2];
    if (i2c_write_timeout_us(bus, addr, &on, 1, false, 5000) != 1) return -1;
    i2c_write_timeout_us(bus, addr, &cont, 1, false, 5000);   // continuous, 1 lux steps
    if (i2c_read_timeout_us(bus, addr, b, 2, false, 5000) != 2) return -1;
    return (int)(((b[0] << 8) | b[1]) / 1.2f);
}
static void light_line(void) {
    const char *names[3] = {"rear (I2C0 pins 1/2, 0x23)", "front-right (I2C1 pins 14/15, 0x23)", "front-left (I2C1 pins 14/15, 0x5C)"};
    int lux[3] = {light_read(i2c0, 0x23), light_read(i2c1, 0x23), light_read(i2c1, 0x5C)};
    printf("LIGHT:");
    for (int k = 0; k < 3; k++) {
        if (lux[k] < 0) printf("  %s NOT ANSWERING", names[k]);
        else printf("  %s %5d lux", names[k], lux[k]);
    }
    printf("\n");
}

// Encoder test: wheel AS5600 on I2C1 (pins 14/15) at 0x36. Prints the raw angle (0-4095 per turn)
// and how far it has turned since `e` was pressed, so you can see it follows the wheel.
static bool enc_stream = false;
static int enc_read(void) {
    uint8_t reg = 0x0C, b[2];
    if (i2c_write_timeout_us(i2c1, 0x36, &reg, 1, true, 5000) != 1) return -1;
    if (i2c_read_timeout_us(i2c1, 0x36, b, 2, false, 5000) != 2) return -1;
    return ((b[0] & 0x0F) << 8) | b[1];
}
static int enc_last = -1;
static int32_t enc_total;
// Read every 20 ms so fast spins don't alias (under half a turn per read up to 1500 rpm); print every 500 ms.
static void enc_line(void);
static void enc_track(uint32_t ms) {
    static uint32_t next_print;
    if (ms >= next_print) { next_print = ms + 500; enc_line(); return; }
    int a = enc_read();
    if (a < 0 || enc_last < 0) return;
    int d = a - enc_last;
    if (d > 2048) d -= 4096;
    if (d < -2048) d += 4096;
    enc_total += d;
    enc_last = a;
}
static void enc_line(void) {
    int a = enc_read();
    if (a < 0) { printf("ENC: wheel encoder (I2C1 pins 14/15, 0x36) NOT ANSWERING\n"); return; }
    if (enc_last >= 0) {
        int d = a - enc_last;
        if (d > 2048) d -= 4096;
        if (d < -2048) d += 4096;
        enc_total += d;
    }
    enc_last = a;
    // Magnet health from the chip itself: STATUS 0x0B (MD detected, ML too weak, MH too strong),
    // AGC 0x1A (0-128 on 3.3 V: low = strong field, high = weak/far), MAGNITUDE 0x1B-0x1C.
    uint8_t reg = 0x0B, st = 0, am[3] = {0};
    if (i2c_write_timeout_us(i2c1, 0x36, &reg, 1, true, 5000) == 1) i2c_read_timeout_us(i2c1, 0x36, &st, 1, false, 5000);
    reg = 0x1A;
    if (i2c_write_timeout_us(i2c1, 0x36, &reg, 1, true, 5000) == 1) i2c_read_timeout_us(i2c1, 0x36, am, 3, false, 5000);
    printf("ENC: angle %4d (%5.1f deg)  turned %+7.1f deg since e  | magnet %s%s%s  agc %3u  magnitude %4u\n",
           a, a * 360.0f / 4096, enc_total * 360.0f / 4096,
           (st & 0x20) ? "detected" : "NOT DETECTED", (st & 0x10) ? ", TOO WEAK/FAR" : "", (st & 0x08) ? ", TOO STRONG/CLOSE" : "",
           am[0], ((am[1] & 0x0F) << 8) | am[2]);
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

// ---- Combination test -----------------------------------------------------------------------------
// Each level runs everything from the level below at the same time, plus one part:
//   1 motor only          open-loop spin, nothing else running
//   2 OLED + touch        touch -> happy eyes
//   3 + light sensors     eyes look toward the brighter front sensor
//   4 + IMU               tilt moves the eyes up and down
//   5 + wing servos       a touch flaps both wings
//   6 + motor             open-loop spin at the bench speed while all the rest runs
// It counts I2C errors and the slowest loop, which is how parts that fight
// over the shared I2C wires or the shared 5 V show up.
// After a power dip the MPU-6050 restarts ASLEEP (register 0x6B bit 6 set) and its readings
// freeze. Spot that, count it, and wake it again. A climbing count means its 3.3 V dips.
static uint32_t imu_resets, imu_fails;
static bool imu_check_awake(void) {
    uint8_t r = 0x6B, v;
    if (i2c_write_timeout_us(i2c0, 0x68, &r, 1, true, 5000) != 1 ||
        i2c_read_timeout_us(i2c0, 0x68, &v, 1, false, 5000) != 1) { imu_fails++; return false; }
    if (v & 0x40) {
        imu_resets++;
        uint8_t wake[2] = {0x6B, 0x00};
        i2c_write_timeout_us(i2c0, 0x68, wake, 2, false, 5000);
        printf("IMU RESET #%lu: it lost power for a moment and restarted asleep (woken again)\n", (unsigned long)imu_resets);
    }
    return true;
}
static int combo;                    // 0 off, else the level
static uint8_t cframe[1024];
static int cpage;
static uint32_t c_next_sense, c_next_print, c_flap_until, c_worst_us, c_touches;
static uint32_t c_err_oled, c_err_light, c_err_imu;
static bool c_touch, c_touch_last;
static int c_lux[3] = {-1, -1, -1};
static float c_ax, c_ay, c_az, c_gz;
static bool c_imu_ok;

static void px(int x, int y) {
    if (x >= 0 && x < 128 && y >= 0 && y < 64) cframe[(y / 8) * 128 + x] |= (uint8_t)(1u << (y % 8));
}
static void unpx(int x, int y) {
    if (x >= 0 && x < 128 && y >= 0 && y < 64) cframe[(y / 8) * 128 + x] &= (uint8_t)~(1u << (y % 8));
}
static void combo_draw(void) {
    memset(cframe, 0, sizeof cframe);
    int dx = 0, dy = 0;
    if (combo >= 3 && c_lux[1] >= 0 && c_lux[2] >= 0) {      // look toward the brighter front sensor
        float l = (float)c_lux[2], r = (float)c_lux[1];
        if (l + r > 2.0f) dx = (int)(18.0f * (r - l) / (r + l));
    }
    if (combo >= 4 && c_imu_ok) dy = (int)(14.0f * c_ay);   // tilt -> eyes up/down
    if (dy > 14) dy = 14;
    if (dy < -14) dy = -14;
    for (int e = 0; e < 2; e++) {
        int x0 = (e ? 74 : 30) + dx, y0 = 18 + dy;
        for (int x = 0; x < 24; x++)
            for (int y = 0; y < 26; y++) px(x0 + x, y0 + y);
        if (c_touch || (int32_t)(c_flap_until - to_ms_since_boot(get_absolute_time())) > 0) {
            for (int x = 4; x < 20; x++)                     // happy: hollow out the bottom -> ^ shape
                for (int y = 10; y < 26; y++) unpx(x0 + x, y0 + y);
        }
    }
}
static void combo_send_page(void) {
    uint8_t where[3] = {(uint8_t)(0xB0 | cpage), 0x00, 0x10}, b[129];
    b[0] = 0x40;
    memcpy(b + 1, cframe + cpage * 128, 128);
    if (!oled_cmds(0x3C, where, 3) ||
        i2c_write_timeout_us(i2c0, 0x3C, b, sizeof b, false, 50000) != (int)sizeof b) c_err_oled++;
    cpage = (cpage + 1) % 8;
    if (cpage == 0) combo_draw();
}
static void combo_sense(void) {
    c_touch = gpio_get(PIN_TOUCH);
    if (c_touch && !c_touch_last) {
        c_touches++;
        if (combo >= 5) c_flap_until = to_ms_since_boot(get_absolute_time()) + 400;
    }
    c_touch_last = c_touch;
    if (combo >= 3) {
        i2c_inst_t *bus[3] = {i2c0, i2c1, i2c1};
        uint8_t addr[3] = {0x23, 0x23, 0x5C};
        for (int k = 0; k < 3; k++) {
            uint8_t b[2];
            if (i2c_read_timeout_us(bus[k], addr[k], b, 2, false, 5000) == 2) c_lux[k] = (int)(((b[0] << 8) | b[1]) / 1.2f);
            else { c_lux[k] = -1; c_err_light++; }
        }
    }
    if (combo >= 4) {
        imu_check_awake();
        uint8_t r = 0x3B, b[14];
        c_imu_ok = i2c_write_timeout_us(i2c0, 0x68, &r, 1, true, 5000) == 1 &&
                   i2c_read_timeout_us(i2c0, 0x68, b, 14, false, 5000) == 14;
        if (c_imu_ok) {
            c_ax = (int16_t)((b[0] << 8) | b[1]) / 16384.0f;
            c_ay = (int16_t)((b[2] << 8) | b[3]) / 16384.0f;
            c_az = (int16_t)((b[4] << 8) | b[5]) / 16384.0f;
            c_gz = (int16_t)((b[12] << 8) | b[13]) / 131.0f;
        } else c_err_imu++;
    }
    if (combo >= 5) {
        bool flap = (int32_t)(c_flap_until - to_ms_since_boot(get_absolute_time())) > 0;
        servo_set(SERVO_RIGHT, flap ? 30.0f : 0.0f);
        servo_set(SERVO_LEFT, flap ? 30.0f : 0.0f);
    }
}
static void combo_stop(void) {
    if (!combo) return;
    combo = 0;
    servo_off(SERVO_RIGHT); servo_off(SERVO_LEFT);
    spinning = holding = false;
    driver(false);
    printf("COMBO: stopped. Wings limp, motor off\n");
}
static void combo_start(int level) {
    static const char *adds[7] = {"", "motor only", "OLED + touch", "+ 3 light sensors", "+ IMU", "+ wing servos", "+ motor"};
    static const uint8_t setup[] = {0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14,
        0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF};
    imu_stream = oled_stream = light_stream = touch_stream = false;
    sweep_step = -1;
    spinning = holding = false; driver(false);
    i2c_setup();
    combo = level;
    c_err_oled = c_err_light = c_err_imu = c_worst_us = c_touches = 0;
    c_lux[0] = c_lux[1] = c_lux[2] = -1;
    c_imu_ok = false;
    cpage = 0;
    if (level == 1) {
        spinning = true; driver(true);
        printf("\nCOMBO LEVEL 1: motor only (battery on). It should turn slowly and smoothly.\n"
               "  + / - speed, v / c voltage, r reverse. Type 0 to stop\n");
        return;
    }
    if (!oled_cmds(0x3C, setup, sizeof setup)) { c_err_oled++; printf("COMBO: OLED did not answer at start\n"); }
    if (level >= 3) {                                       // the light sensors: on, continuous 1 lux
        i2c_inst_t *bus[3] = {i2c0, i2c1, i2c1};
        uint8_t addr[3] = {0x23, 0x23, 0x5C}, on = 0x01, cont = 0x10;
        for (int k = 0; k < 3; k++) {
            i2c_write_timeout_us(bus[k], addr[k], &on, 1, false, 5000);
            i2c_write_timeout_us(bus[k], addr[k], &cont, 1, false, 5000);
        }
    }
    if (level >= 4) { uint8_t wake[2] = {0x6B, 0x00}; i2c_write_timeout_us(i2c0, 0x68, wake, 2, false, 5000); }
    if (level >= 5) { servos_init(); servo_set(SERVO_RIGHT, 0); servo_set(SERVO_LEFT, 0); }
    if (level >= 6) { spinning = true; driver(true); }
    combo_draw();
    printf("\nCOMBO LEVEL %d: ", level);
    for (int k = 2; k <= level; k++) printf("%s%s", adds[k], k < level ? " " : "\n");
    printf("  try: touch the pad%s%s%s%s. Type 0 to stop\n",
           level >= 3 ? ", shade one front light sensor" : "", level >= 4 ? ", tilt the board" : "",
           level >= 5 ? ", touch again: the wings flap" : "", level >= 6 ? ", watch the motor keeps spinning" : "");
}
static void combo_step(uint32_t ms, uint32_t loop_us) {
    if (loop_us > c_worst_us) c_worst_us = loop_us;
    if (combo == 1) {
        if (ms >= c_next_print) {
            c_next_print = ms + 500;
            printf("COMBO 1 | motor %s %s, %.1f elec Hz = %.0f rpm, %.1f V | nFT %s | slowest loop %lu ms\n",
                   spinning ? "spinning" : "STOPPED", dir > 0 ? "forward" : "reverse", elec_hz, elec_hz * 60.0f / POLE_PAIRS,
                   volts, gpio_get(PIN_NFT) ? "ok" : "FAULT", (unsigned long)(c_worst_us / 1000));
            c_worst_us = 0;
        }
        return;
    }
    if (ms >= c_next_sense) { c_next_sense = ms + 100; combo_sense(); }
    combo_send_page();
    if (ms >= c_next_print) {
        c_next_print = ms + 500;
        printf("COMBO %d | touch %s (%lu)", combo, c_touch ? "YES" : "no ", (unsigned long)c_touches);
        if (combo >= 3) printf(" | lux rear %d FR %d FL %d", c_lux[0], c_lux[1], c_lux[2]);
        if (combo >= 4) {
            if (c_imu_ok) printf(" | IMU ax %+.2f ay %+.2f az %+.2f gz %+.0f", c_ax, c_ay, c_az, c_gz);
            else printf(" | IMU NOT ANSWERING");
        }
        if (combo >= 5) printf(" | wings %s", (int32_t)(c_flap_until - ms) > 0 ? "FLAP" : "flat");
        if (combo >= 6) printf(" | motor %s, nFT %s", spinning ? "spinning" : "STOPPED", gpio_get(PIN_NFT) ? "ok" : "FAULT");
        printf(" | IMU resets %lu", (unsigned long)imu_resets);
        printf(" | I2C errors oled %lu light %lu imu %lu | slowest loop %lu ms\n", (unsigned long)c_err_oled,
               (unsigned long)c_err_light, (unsigned long)c_err_imu, (unsigned long)(c_worst_us / 1000));
        c_worst_us = 0;
    }
}

// ---- Move the satellite ---------------------------------------------------------------------------
// The reaction wheel only pushes the body while its speed CHANGES, so this ramps the
// wheel up one way, holds, swings it through zero to the other way, holds, and stops.
// The body should turn the opposite way to each change. The IMU's gyro measures it:
// rate and angle on all three axes, and a summary at the end. Hang the satellite
// from a thread (or put it on its stand) first: on a table, friction wins.
#define MOVE_TOP_HZ   100.0f   // elec Hz at the top: about 860 rpm
#define MOVE_ACCEL    40.0f    // elec Hz per second: as hard as open-loop can follow
#define MOVE_VOLTS    7.0f
// Open-loop has no idea how much push the rotor needs, so full volts all the time just heats
// the motor and makes it buzz. Full volts only while the speed changes; at a steady speed, a
// cruise level that rises with speed (back-EMF), eased in so the step itself doesn't jerk.
#define CRUISE_VOLTS(hz) fminf(MOVE_VOLTS, 3.0f + 2.0f * fabsf(hz) / (1000.0f * POLE_PAIRS / 60.0f))
// While the speed changes: a bit above cruise, not a flat 7 V. Near standstill there is no back-EMF,
// so 7 V there is just heat and noise.
#define ACCEL_VOLTS(hz) fminf(MOVE_VOLTS, CRUISE_VOLTS(hz) + 1.5f)
#define VOLT_SLEW     3.0f     // volts per second
static void ease_volts(float want, float dt) {
    float step = VOLT_SLEW * dt;
    if (volts < want) volts = fminf(volts + step, want);
    else volts = fmaxf(volts - step, want);
}
#define MOVE_MAX_HZ   117.0f   // `M`: about 1000 rpm, a little under the 1200 rpm cap
static float move_top = MOVE_TOP_HZ, move_accel = MOVE_ACCEL; // `m` normal, `M` max effort
static int move_phase = -1;    // -1 idle; 0 settle; 1 up; 2 hold; 3 reverse; 4 hold; 5 down; 6 coast
static float move_hz;          // signed elec Hz
static uint32_t move_t0, move_next_imu, move_next_print;
static float m_bias[3], m_ang[3], m_rate[3], m_min[3], m_max[3], m_peak[3];
static int m_bias_n;
static bool m_imu;
static const char *move_names[7] = {"settle (keep it still)", "wheel up: body should turn", "hold",
    "wheel reverses: body turns back", "hold", "wheel down", "coast"};

static bool move_gyro(float g[3]) {
    if (!imu_check_awake()) return false;
    uint8_t r = 0x43, b[6];
    if (i2c_write_timeout_us(i2c0, 0x68, &r, 1, true, 5000) != 1 ||
        i2c_read_timeout_us(i2c0, 0x68, b, 6, false, 5000) != 6) return false;
    for (int k = 0; k < 3; k++) g[k] = (int16_t)((b[2 * k] << 8) | b[2 * k + 1]) / 131.0f;
    return true;
}
static void move_stop(const char *why) {
    if (move_phase < 0) return;
    move_phase = -1;
    spinning = holding = false;
    driver(false);
    printf("MOVE: %s, motor off\n", why);
}
static void move_start(uint32_t ms, bool max_effort) {
    move_top = max_effort ? MOVE_MAX_HZ : MOVE_TOP_HZ;    // about 1000 rpm vs 860 rpm
    move_accel = max_effort ? 2.0f * MOVE_ACCEL : MOVE_ACCEL;
    combo_stop();
    imu_stream = oled_stream = light_stream = touch_stream = false;
    sweep_step = -1;
    spinning = holding = false; driver(false);
    i2c_setup();
    uint8_t wake[2] = {0x6B, 0x00};
    m_imu = i2c_write_timeout_us(i2c0, 0x68, wake, 2, false, 5000) == 2;
    for (int k = 0; k < 3; k++) m_bias[k] = m_ang[k] = m_rate[k] = m_min[k] = m_max[k] = m_peak[k] = 0.0f;
    m_bias_n = 0;
    imu_resets = imu_fails = 0;
    move_hz = 0.0f;
    move_phase = 0;
    move_t0 = move_next_imu = move_next_print = ms;
    printf("\nMOVE%s: make the satellite turn with the reaction wheel (battery on, satellite free to turn)\n"
           "  wheel up to %.0f rpm, hold, reverse to -%.0f rpm, hold, stop. Type 0 to abort\n%s", max_effort ? " (MAX EFFORT)" : "",
           move_top * 60.0f / POLE_PAIRS, move_top * 60.0f / POLE_PAIRS,
           m_imu ? "" : "  IMU not answering: it will still run, but can't measure the turn\n");
}
static void move_step(uint32_t ms, float dt) {
    uint32_t in_phase = ms - move_t0;
    float target = 0.0f;
    bool next = false;
    switch (move_phase) {
    case 0: next = in_phase > 1500; break;
    case 1: target = move_top; next = move_hz >= move_top; break;
    case 2: target = move_top; next = in_phase > 2000; break;
    case 3: target = -move_top; next = move_hz <= -move_top; break;
    case 4: target = -move_top; next = in_phase > 2000; break;
    case 5: target = 0.0f; next = move_hz == 0.0f; break;
    case 6: next = in_phase > 2000; break;
    }
    // wheel speed toward the target at MOVE_ACCEL
    float step = move_accel * dt;
    if (move_phase == 1 && in_phase < 500) step = 0.0f;   // hold still 0.5 s first: the rotor settles in step
    if (move_hz < target) move_hz = fminf(move_hz + step, target);
    else if (move_hz > target) move_hz = fmaxf(move_hz - step, target);
    if (move_phase >= 1 && move_phase <= 5) {
        if (!holding) { volts = MOVE_VOLTS; holding = true; driver(true); }
        field_hz = move_hz;                           // the timer interrupt turns the field
        ease_volts(move_hz == target ? CRUISE_VOLTS(move_hz) : ACCEL_VOLTS(move_hz), dt);
    } else if (holding) {
        holding = false; driver(false);               // coast: no field, no braking
    }

    // body rate from the gyro, every 20 ms
    if (m_imu && ms >= move_next_imu) {
        float idt = (ms - (move_next_imu - 20)) * 1e-3f;
        move_next_imu = ms + 20;
        float g[3];
        if (move_gyro(g)) {
            for (int k = 0; k < 3; k++) {
                if (move_phase == 0) { m_bias[k] += g[k]; continue; }
                m_rate[k] = g[k] - m_bias[k];
                m_ang[k] += m_rate[k] * (idt > 0.1f ? 0.02f : idt);
                m_min[k] = fminf(m_min[k], m_ang[k]);
                m_max[k] = fmaxf(m_max[k], m_ang[k]);
                if (fabsf(m_rate[k]) > m_peak[k]) m_peak[k] = fabsf(m_rate[k]);
            }
            if (move_phase == 0) m_bias_n++;
        }
    }
    if (ms >= move_next_print) {
        move_next_print = ms + 250;
        printf("MOVE %d %-32s | wheel %+5.0f rpm | body rate x %+6.1f y %+6.1f z %+6.1f deg/s | angle x %+6.1f y %+6.1f z %+6.1f deg\n",
               move_phase, move_names[move_phase], move_hz * 60.0f / POLE_PAIRS,
               m_rate[0], m_rate[1], m_rate[2], m_ang[0], m_ang[1], m_ang[2]);
    }
    if (!next) return;
    if (move_phase == 0 && m_bias_n > 0)
        for (int k = 0; k < 3; k++) m_bias[k] /= (float)m_bias_n;
    move_phase++;
    move_t0 = ms;
    if (move_phase <= 6) return;

    move_stop("done");
    if (!m_imu) { printf("MOVE: no IMU, so no measurement. Did you see it turn?\n"); return; }
    int best = 0;
    for (int k = 1; k < 3; k++) if (m_max[k] - m_min[k] > m_max[best] - m_min[best]) best = k;
    float swing = m_max[best] - m_min[best];
    if (imu_resets || imu_fails)
        printf("MOVE: the IMU reset %lu times and missed %lu reads while the motor ran: its 3.3 V or GND dips. Measurement not trusted\n",
               (unsigned long)imu_resets, (unsigned long)imu_fails);
    printf("MOVE RESULT: the body swung %.1f deg on the IMU's %c axis (peak %.1f deg/s)\n",
           swing, "xyz"[best], m_peak[best]);
    if (swing > 5.0f) printf("MOVE RESULT: PASS, the wheel turns the satellite\n");
    else printf("MOVE RESULT: hardly moved. Is it free to turn (hanging / on the stand)? Did the wheel spin smoothly?\n");
}

#ifdef BENCH_AUTO_STEPS
// ---- bench_steps build: runs by itself at power-up, no keys needed ------------------------------
// 2 s still (gyro zero), ramp the wheel to STEP_TOP_RPM, then every STEP_HOLD_MS drop STEP_RPM
// quickly, down to 0. Each quick drop kicks the body the same way the wheel spins.
#ifndef STEP_TOP_RPM
#define STEP_TOP_RPM   1000.0f
#endif
#ifndef STEP_UP
#define STEP_UP        0        // 1: climb from STEP_START_RPM to STEP_TOP_RPM in STEP_RPM steps, then stop
#endif
#ifndef STEP_START_RPM
#define STEP_START_RPM 100.0f
#endif
#ifndef STEP_RUN_MS
#define STEP_RUN_MS    0u       // with STEP_RPM 0: spin this long, then stop (0: forever)
#endif
#ifndef STEP_COUNTDOWN_S
#define STEP_COUNTDOWN_S 10     // seconds before it starts, to open the monitor or pull the cable
#endif
#ifndef STEP_RPM
#define STEP_RPM       100.0f   // 0: no drops, just keep spinning at STEP_TOP_RPM
#endif
#ifndef STEP_HOLD_MS
#define STEP_HOLD_MS   5000u
#endif
#define STEP_UP_ACCEL  40.0f    // elec Hz/s on the way up: gentle, so it keeps up
#define STEP_DN_ACCEL  80.0f    // elec Hz/s on each drop: quick, for a sharp kick
static int st_phase;            // 0 settle, 1 ramp up, 2 hold, 3 dropping, 4 done
static float st_hz, st_target;
static uint32_t st_t0, st_next_print, st_next_imu;
static float st_bias, st_rate, st_ang;
static int st_bias_n;
#ifndef STEP_ROCK
#define STEP_ROCK 0           // 1: rock the wheel +TOP / -TOP, ROCK_SWINGS times, holding STEP_HOLD_MS each
#endif
#ifndef ROCK_SWINGS
#define ROCK_SWINGS 20
#endif
#define ROCK_ACCEL 60.0f      // elec Hz/s while swinging through zero
#define COAST_BELOW_HZ 11.7f   // stopping: under about 100 rpm, cut the drive and let the wheel coast (blind low-speed driving is rough and noisy)
#define ROCK_START_ACCEL 20.0f // elec Hz/s for the first spin-up from standstill: 0 -> 500 rpm in about 3 s
static int rock_swings;
// Rocking: the body swings back the other way at every reversal, so it's easy to see and
// friction never gets the chance to win a slow build-up.
static void rock_step(uint32_t ms, float dt, float rpm_to_hz) {
    if (st_phase == 1 || st_phase == 3) {               // heading for st_target, either direction
        float step = (rock_swings == 0 && st_phase == 1 ? ROCK_START_ACCEL : ROCK_ACCEL) * dt;
        if (st_hz < st_target) st_hz = fminf(st_hz + step, st_target);
        else st_hz = fmaxf(st_hz - step, st_target);
        if (st_phase == 3 && fabsf(st_hz) < COAST_BELOW_HZ) {
            st_phase = 4; holding = false; driver(false);
            printf("STEPS: done, motor off, the wheel coasts to a stop\n");
            return;
        }
        if (st_hz == st_target) {
            if (st_phase == 3) { st_phase = 4; holding = false; driver(false); printf("STEPS: done, motor off\n"); return; }
            st_phase = 2;
            st_t0 = ms;
        }
    } else if (st_phase == 2 && ms - st_t0 >= STEP_HOLD_MS) {
        if (++rock_swings >= ROCK_SWINGS) {
            st_target = 0.0f;
            st_phase = 3;
            printf("STEPS: %d swings done, stopping\n", rock_swings);
        } else {
            st_target = -st_target;
            st_phase = 1;
            printf("STEPS: SWING %d: wheel to %+.0f rpm  <- body swings the other way\n", rock_swings, st_target / rpm_to_hz);
        }
    }
}

static void steps_start(uint32_t ms) {
    imu_stream = oled_stream = light_stream = touch_stream = false;
    i2c_setup();
    uint8_t wake[2] = {0x6B, 0x00};
    m_imu = i2c_write_timeout_us(i2c0, 0x68, wake, 2, false, 5000) == 2;
    holding = false; driver(false);              // from rest every time (also for a rerun)
    st_phase = 0; st_hz = 0.0f; st_t0 = st_next_print = st_next_imu = ms;
    st_bias = st_rate = st_ang = 0.0f; st_bias_n = 0;
    rock_swings = 0;
    if (STEP_ROCK)
        printf("\nSTEPS: rock the wheel between +%.0f and -%.0f rpm, %d swings, %u s each. Watch the body swing. 0 stops, R reruns\n",
               STEP_TOP_RPM, STEP_TOP_RPM, ROCK_SWINGS, STEP_HOLD_MS / 1000);
    else if (STEP_UP)
        printf("\nSTEPS: %.0f rpm, then up %.0f rpm every %u s to %.0f rpm, then stop. 0 stops, R reruns\n",
               STEP_START_RPM, STEP_RPM, STEP_HOLD_MS / 1000, STEP_TOP_RPM);
    else if (STEP_RPM > 0.0f)
        printf("\nSTEPS: wheel to %.0f rpm, then down %.0f rpm every %u s. Watch the cubesat twitch at each drop. 0 stops\n",
               STEP_TOP_RPM, STEP_RPM, STEP_HOLD_MS / 1000);
    else
        printf("\nSTEPS: wheel to %.0f rpm and keep spinning there. 0 stops\n", STEP_TOP_RPM);
}
static void steps_step(uint32_t ms, float dt) {
    static const uint32_t run_ms = STEP_RUN_MS;   // a variable, so "0 means forever" compiles without a warning
    const float rpm_to_hz = POLE_PAIRS / 60.0f;
    if (STEP_ROCK && st_phase >= 1 && st_phase <= 3) {
        if (st_phase == 1 && st_hz == 0.0f && ms - st_t0 < 500) {}   // hold still 0.5 s first
        else rock_step(ms, dt, rpm_to_hz);
        if (st_phase == 4) return;
    } else switch (st_phase) {
    case 0:
        if (ms - st_t0 > 2000) {
            st_phase = 1;
            st_t0 = ms;                                   // hold still 0.5 s before ramping
            st_target = (STEP_UP ? STEP_START_RPM : STEP_TOP_RPM) * rpm_to_hz;
            volts = CRUISE_VOLTS(0.0f);                   // start soft: 3 V to settle the rotor
            holding = true;
            driver(true);
            if (st_bias_n) st_bias /= st_bias_n;
            printf("STEPS: ramping up\n");
        }
        break;
    case 1:
        if (st_hz == 0.0f && ms - st_t0 < 500) break;
        st_hz = fminf(st_hz + (st_hz < 20.0f ? 0.5f : 1.0f) * STEP_UP_ACCEL * dt, st_target); // softer off the line
        if (st_hz >= st_target) {
            st_phase = 2;
            st_t0 = ms;
            if (STEP_RPM > 0.0f) printf("STEPS: at %.0f rpm, holding %u s\n", st_hz / rpm_to_hz, STEP_HOLD_MS / 1000);
            else printf("STEPS: at %.0f rpm, holding\n", st_hz / rpm_to_hz);
        }
        break;
    case 2:
        if (STEP_UP && ms - st_t0 >= STEP_HOLD_MS) {
            float next = st_hz / rpm_to_hz + STEP_RPM;
            if (next > STEP_TOP_RPM + 1.0f) {
                st_target = 0.0f;
                st_phase = 3;
                printf("STEPS: all steps done, slowing to a stop\n");
            } else {
                st_target = next * rpm_to_hz;
                st_phase = 1;
                printf("STEPS: UP to %.0f rpm\n", next);
            }
        } else if (!STEP_UP && STEP_RPM <= 0.0f && run_ms && ms - st_t0 >= run_ms) {
            st_target = 0.0f;
            st_phase = 3;
            printf("STEPS: %u s up, slowing to a stop\n", STEP_RUN_MS / 1000);
        } else if (!STEP_UP && STEP_RPM > 0.0f && ms - st_t0 >= STEP_HOLD_MS) {
            st_target = fmaxf(st_hz - STEP_RPM * rpm_to_hz, 0.0f);
            st_phase = 3;
            printf("STEPS: DROP %.0f -> %.0f rpm  <- watch now\n", st_hz / rpm_to_hz, st_target / rpm_to_hz);
        }
        break;
    case 3:
        st_hz = fmaxf(st_hz - STEP_DN_ACCEL * dt, st_target);
        if (st_target == 0.0f && st_hz < COAST_BELOW_HZ) st_hz = 0.0f;   // the last bit: coast, don't drive
        if (st_hz <= st_target) {
            st_t0 = ms;
            if (st_hz <= 0.0f) { st_phase = 4; holding = false; driver(false); printf("STEPS: done, wheel at 0, motor off\n"); }
            else st_phase = 2;
        }
        break;
    default: return;
    }
    if (holding) {
        field_hz = st_hz;                             // the timer interrupt turns the field
        ease_volts(st_phase == 2 ? CRUISE_VOLTS(st_hz) : ACCEL_VOLTS(st_hz), dt);
    }
    if (m_imu && ms >= st_next_imu) {                    // body rate about z from the gyro
        st_next_imu = ms + 20;
        float g[3];
        if (move_gyro(g)) {
            if (st_phase == 0) { st_bias += g[2]; st_bias_n++; }
            else { st_rate = g[2] - st_bias; st_ang += st_rate * 0.02f; }
        }
    }
    if (ms >= st_next_print) {
        st_next_print = ms + 500;
        printf("STEPS | wheel %5.0f rpm | %.1f V | body z %+6.1f deg/s, angle %+6.1f deg\n",
               st_hz / rpm_to_hz, volts, st_rate, st_ang);
    }
}
#endif

static void help(void) {
    printf("\nbench: s spin, +/- speed, v/c volts, r reverse, h hold, i I2C scan, g IMU print on/off, a scan all pins, w wing servo sweep, n wings flat/off, 1 motor only, 2-6 combination test, m move the satellite, M move at max effort, F full satellite firmware, 0 stop it, o OLED print on/off, l light print on/off, e wheel encoder print on/off, t touch print on/off, x SDA/SCL swap test, p pin probe, f nFT, ? help\n");
}

#ifdef PATPAT_ALL
int bench_main(void) {
#else
int main(void) {
#endif
    stdio_init_all();
    gpio_init(PIN_EN); gpio_set_dir(PIN_EN, GPIO_OUT); gpio_put(PIN_EN, 0);
    gpio_init(PIN_NFT); gpio_set_dir(PIN_NFT, GPIO_IN); gpio_pull_up(PIN_NFT);
    gpio_init(PIN_LED); gpio_set_dir(PIN_LED, GPIO_OUT);
    gpio_init(PIN_TOUCH); gpio_set_dir(PIN_TOUCH, GPIO_IN); gpio_disable_pulls(PIN_TOUCH);
    pwm_pin(PIN_IN1); pwm_pin(PIN_IN2); pwm_pin(PIN_IN3);
    static struct repeating_timer field_timer;
    add_repeating_timer_us(-FIELD_PERIOD_US, field_tick, NULL, &field_timer);
    i2c_init(i2c0, 100000); i2c_init(i2c1, 100000);
    uint pins[4] = {PIN_SDA0, PIN_SCL0, PIN_SDA1, PIN_SCL1};
    for (int k = 0; k < 4; k++) { gpio_set_function(pins[k], GPIO_FUNC_I2C); gpio_pull_up(pins[k]); }

    sleep_ms(1500);
    help();
    probe();
    scan();
    status();

#ifdef BENCH_AUTO_STEPS
    // 10 s for the serial monitor to be opened; any key starts it straight away
    for (int left = STEP_COUNTDOWN_S; left > 0; left--) {
        printf("STEPS: starting in %d s (open the serial monitor now, any key starts it now)\n", left);
        if (getchar_timeout_us(1000000) != PICO_ERROR_TIMEOUT) break;
    }
    steps_start(to_ms_since_boot(get_absolute_time()));
#endif
#ifdef BENCH_AUTO_MAX
    // bench_max build: no keys needed. Motor only, 4 V, speed x1.4 every second up to the top.
    touch_stream = false;
    volts = 4.0f;                // 4 V up to 514 rpm, then the full 7 V for the rest of the climb
    combo_start(1);
    uint32_t next_ramp = to_ms_since_boot(get_absolute_time()) + 1000;
#endif
    absolute_time_t last = get_absolute_time();
    uint32_t next_print = 0;
    for (;;) {
        int ch = getchar_timeout_us(0);
        if (ch != PICO_ERROR_TIMEOUT) {
            switch (ch) {
            case 's': spinning = !spinning; holding = false; driver(spinning); break;
            case 'h': field_hz = 0.0f; holding = !holding; spinning = false; driver(holding); break;
            case '+': elec_hz = fminf(elec_hz * (elec_hz < 60.0f ? 1.4f : 1.15f), SPEED_MAX); break;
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
            case '1': case '2': case '3': case '4': case '5': case '6': combo_start(ch - '0'); break;
            case '0': combo_stop(); move_stop("aborted");
#ifdef BENCH_AUTO_STEPS
                if (st_phase < 4) { st_phase = 4; holding = false; driver(false); printf("STEPS: stopped\n"); }
#endif
                break;
            case 'F':
#ifdef PATPAT_ALL
                combo_stop(); move_stop("switching"); spinning = holding = false; driver(false);
                printf("\nstarting the FULL SATELLITE firmware... (type `bench` there to come back)\n");
                boot_into(true);
#else
                printf("this is the bench-only build: flash build/satellite.uf2 for the full firmware with both\n");
#endif
                break;
            case 'm': move_start(to_ms_since_boot(get_absolute_time()), false); break;
#ifdef BENCH_AUTO_STEPS
            case 'R': printf("STEPS: rerun\n"); steps_start(to_ms_since_boot(get_absolute_time())); break;
#endif
            case 'M': move_start(to_ms_since_boot(get_absolute_time()), true); break;
            case 'l': light_stream = !light_stream; break;
            case 'e': enc_stream = !enc_stream; enc_last = -1; enc_total = 0; break;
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
        if (spinning) field_hz = dir * elec_hz;          // the timer interrupt turns the field
        if (!gpio_get(PIN_NFT) && (spinning || holding)) {
            spinning = holding = false;
            driver(false);
            printf("nFT went LOW: driver fault, stopped. Check motor wires and supply.\n");
            move_phase = -1;
        }

        uint32_t ms = to_ms_since_boot(now);
        gpio_put(PIN_LED, spinning || holding ? (ms / 100) & 1 : (ms / 1000) & 1);
        if (ms >= next_print && (spinning || holding)) { next_print = ms + 2000; status(); }
        static uint32_t next_imu;
        if (imu_stream && ms >= next_imu) { next_imu = ms + 500; imu_line(); }
#ifdef BENCH_AUTO_MAX
        if (combo == 1 && elec_hz < SPEED_MAX && ms >= next_ramp) {
            next_ramp = ms + 1000;
            if (elec_hz >= 60.0f) volts = VOLT_MAX;
            elec_hz = fminf(elec_hz * (elec_hz < 60.0f ? 1.4f : 1.15f), SPEED_MAX);
        }
#endif
        if (combo) combo_step(ms, (uint32_t)(dt * 1e6f));
        if (move_phase >= 0) move_step(ms, dt);
#ifdef BENCH_AUTO_STEPS
        steps_step(ms, dt);
#endif
        sweep_run(ms);
        if (touch_stream) touch_check(ms);
        static uint32_t next_light;
        if (light_stream && ms >= next_light) { next_light = ms + 500; light_line(); }
        static uint32_t next_enc;
        if (enc_stream && ms >= next_enc) { next_enc = ms + 20; enc_track(ms); }
        static uint32_t next_oled;
        if (oled_stream && ms >= next_oled) { next_oled = ms + 1000; oled_line(); }
        sleep_us(200);
    }
}
