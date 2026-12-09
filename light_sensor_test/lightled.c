// Light-centre test: the Pico 2 W's own LED stays on while looking, and goes off once the flashlight sits straight
// ahead of the two front light sensors (sun found). Turn the satellite by hand: the LED goes out as the light
// crosses the middle. The gyro (new MPU-6050) is
// calibrated at power-up, and only while it is held still. The wheel stays off (DRV8833 asleep).
//
// Wiring, as on the satellite:
//   MPU-6050   I2C0: SDA GP0 (pin 1), SCL GP1 (pin 2), 3V3, GND, AD0 to GND (0x68)
//   BH1750 x2  I2C1: SDA GP10 (pin 14), SCL GP11 (pin 15), 3V3, GND; right ADDR to GND (0x23), left ADDR to 3V3 (0x5C)
//   LED        the Pico 2 W's own green LED (driven through the Wi-Fi chip), nothing to wire
//
// USB serial commands: cal (recalibrate gyro, keep still), room (re-read room light, flashlight off),
// width <deg> (how close to centre counts as found, default 5), bright <lux> (how much over room light is a flashlight), zero (heading back to 0).
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"

#define PIN_SDA0 0
#define PIN_SCL0 1
#define PIN_SDA1 10
#define PIN_SCL1 11
#define PIN_IN1 2
#define PIN_IN2 3
#define PIN_EEP 5

#define ADDR_MPU 0x68
#define ADDR_LEFT 0x5C
#define ADDR_RIGHT 0x23

#define GYRO_SIGN -1.0f    // satellite convention: + is anticlockwise seen from above
#define GYRO_SCALE 1.0764f // measured on the old IMU; check with a 360 deg hand turn
#define LSB_PER_DPS 131.0f
#define FLASHLIGHT_LUX 20.0f // default: above room light on either sensor, a flashlight is out there (`bright`)

static float bright_lux = FLASHLIGHT_LUX;
static float gyro_bias_dps, room_left, room_right, width_deg = 5.0f, heading_deg;
static bool gyro_ok, left_ok, right_ok;

static bool wr(i2c_inst_t *i2c, uint8_t addr, const uint8_t *b, int n) {
    return i2c_write_timeout_us(i2c, addr, b, n, false, 2000) == n;
}

static bool mpu_setup(void) {
    uint8_t who = 0, reg = 0x75;
    if (!wr(i2c0, ADDR_MPU, &reg, 1) || i2c_read_timeout_us(i2c0, ADDR_MPU, &who, 1, false, 2000) != 1) return false;
    printf("IMU answered, WHO_AM_I 0x%02x\n", who);
    const uint8_t cmds[][2] = {{0x6B, 0x01}, {0x19, 9}, {0x1A, 0x03}, {0x1B, 0x00}}; // wake, 100 Hz, 44 Hz filter, 250 dps
    bool ok = true;
    for (unsigned i = 0; i < 4; i++) ok = wr(i2c0, ADDR_MPU, cmds[i], 2) && ok;
    return ok;
}

static bool gyro_raw_dps(float *dps) {
    uint8_t reg = 0x47, b[2];
    if (!wr(i2c0, ADDR_MPU, &reg, 1) || i2c_read_timeout_us(i2c0, ADDR_MPU, b, 2, false, 2000) != 2) return false;
    *dps = (float)(int16_t)((b[0] << 8) | b[1]) / LSB_PER_DPS;
    return true;
}

// Body rate in deg/s, + anticlockwise
static bool gyro_dps(float *dps) {
    float raw;
    if (!gyro_raw_dps(&raw)) return false;
    *dps = GYRO_SIGN * GYRO_SCALE * (raw - gyro_bias_dps);
    return true;
}

// 2 s of readings; only kept if they hardly move (the satellite was still)
static void calibrate_gyro(void) {
    for (int attempt = 1;; attempt++) {
        float sum = 0, lo = 1e9f, hi = -1e9f, d;
        int n = 0;
        for (int i = 0; i < 200; i++) {
            if (gyro_raw_dps(&d)) {
                sum += d;
                n++;
                lo = fminf(lo, d);
                hi = fmaxf(hi, d);
            }
            sleep_ms(10);
        }
        if (n < 150) {
            printf("gyro: no readings (%d of 200), check its wires\n", n);
            gyro_ok = false;
            return;
        }
        if (hi - lo < 1.0f) {
            gyro_bias_dps = sum / n;
            gyro_ok = true;
            printf("gyro calibrated: offset %+.3f deg/s (spread %.2f)\n", gyro_bias_dps, hi - lo);
            return;
        }
        printf("gyro: satellite moving (spread %.1f deg/s), keep it still... try %d\n", hi - lo, attempt);
    }
}

static bool bh_setup(uint8_t addr) {
    const uint8_t on = 0x01, mode = 0x10; // power on, continuous high resolution (1 lux, new reading every 120 ms)
    return wr(i2c1, addr, &on, 1) && wr(i2c1, addr, &mode, 1);
}

static bool bh_read(uint8_t addr, float *lux) {
    uint8_t b[2];
    if (i2c_read_timeout_us(i2c1, addr, b, 2, false, 2000) != 2) return false;
    *lux = (float)((b[0] << 8) | b[1]) / 1.2f;
    return true;
}

static void read_room(void) {
    float l = 0, r = 0;
    sleep_ms(200);
    bh_read(ADDR_LEFT, &l);
    bh_read(ADDR_RIGHT, &r);
    room_left = l; // each sensor's own room light: they rarely see the room the same
    room_right = r;
    printf("room light: left %.0f, right %.0f lux (flashlight should be off for this)\n", l, r);
}

static void command(char *line) {
    char *word = strtok(line, " \t");
    char *arg = strtok(NULL, " \t");
    if (!word) return;
    if (!strcmp(word, "cal")) calibrate_gyro();
    else if (!strcmp(word, "room")) read_room();
    else if (!strcmp(word, "zero")) heading_deg = 0, printf("heading 0\n");
    else if (!strcmp(word, "width") && arg) width_deg = fmaxf(0.5f, (float)atof(arg)), printf("LED within +/- %.1f deg\n", width_deg);
    else if (!strcmp(word, "bright") && arg) bright_lux = fmaxf(1.0f, (float)atof(arg)), printf("light counts above room + %.0f lux\n", bright_lux);
    else printf("commands: cal, room, zero, width <deg>, bright <lux>\n");
}

int main(void) {
    stdio_init_all();
    // Wheel off: DRV8833 asleep, both inputs low
    const uint pins[] = {PIN_IN1, PIN_IN2, PIN_EEP};
    for (unsigned i = 0; i < 3; i++) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_OUT);
        gpio_put(pins[i], 0);
    }
    i2c_init(i2c0, 400000);
    i2c_init(i2c1, 400000);
    const uint i2c_pins[] = {PIN_SDA0, PIN_SCL0, PIN_SDA1, PIN_SCL1};
    for (unsigned i = 0; i < 4; i++) {
        gpio_set_function(i2c_pins[i], GPIO_FUNC_I2C);
        gpio_pull_up(i2c_pins[i]);
    }
    bool have_led = cyw43_arch_init() == 0; // the on-board LED hangs off the Wi-Fi chip
    for (int i = 0; have_led && i < 3; i++) { // LED check: three blinks
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
        sleep_ms(150);
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
        sleep_ms(150);
    }
    sleep_ms(1500); // time for the serial port to open
    printf("\nlight-centre LED test (on-board LED %s)\n", have_led ? "ready" : "NOT FOUND");
    gyro_ok = mpu_setup();
    if (!gyro_ok) printf("IMU not answering on GP0/GP1\n");
    left_ok = bh_setup(ADDR_LEFT);
    right_ok = bh_setup(ADDR_RIGHT);
    printf("left light %s, right light %s\n", left_ok ? "ok" : "NOT ANSWERING", right_ok ? "ok" : "NOT ANSWERING");
    if (gyro_ok) calibrate_gyro();
    read_room();

    char line[64];
    int len = 0;
    absolute_time_t next = get_absolute_time(), next_print = next;
    float l = 0, r = 0;
    for (;;) {
        int c = getchar_timeout_us(0);
        if (c == '\r' || c == '\n') {
            line[len] = 0;
            command(line);
            len = 0;
        } else if (c >= 0 && len < (int)sizeof line - 1) {
            line[len++] = (char)c;
        }

        if (absolute_time_diff_us(next, get_absolute_time()) < 0) continue;
        next = delayed_by_ms(next, 10); // 100 Hz

        float dps = 0;
        if (gyro_ok && gyro_dps(&dps)) heading_deg += dps * 0.01f;
        left_ok = bh_read(ADDR_LEFT, &l) || (bh_setup(ADDR_LEFT), false);
        right_ok = bh_read(ADDR_RIGHT, &r) || (bh_setup(ADDR_RIGHT), false);

        // Each sensor sits 45 deg off the nose and reads cos(angle - 45) of the light, so
        // atan2(L - R, L + R) gives the angle back. Room light comes off both first.
        float lb = fmaxf(l - room_left, 0), rb = fmaxf(r - room_right, 0);
        bool bright = left_ok && right_ok && fmaxf(lb, rb) > bright_lux;
        float err = bright ? atan2f(lb - rb, lb + rb) * 57.29578f : 0.0f;
        bool centred = bright && fabsf(err) <= width_deg;
        static int shown = -1; // only talk to the Wi-Fi chip when the LED changes
        if (have_led && shown != !centred) cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, shown = !centred); // off = found

        if (absolute_time_diff_us(next_print, get_absolute_time()) >= 0) {
            next_print = delayed_by_ms(next_print, 200);
            char where[24] = "no light";
            if (bright) snprintf(where, sizeof where, "%+6.1f deg %s", err, err > 0 ? "left" : "right");
            printf("L %6.0f  R %6.0f lux  %-16s %s  gyro %+7.1f deg/s  heading %+7.1f deg\n", l, r, where,
                   centred ? "FOUND, LED off" : "looking, LED on", dps, heading_deg);
        }
    }
}
