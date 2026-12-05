#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define OLED_I2C_PORT i2c0
#define OLED_SDA_PIN 4
#define OLED_SCL_PIN 5
#define OLED_I2C_ADDRESS 0x3C
#define OLED_WIDTH 128
#define OLED_HEIGHT 64
#define TOUCH_PIN 15
#define SERVO_1_PIN 16
#define SERVO_2_PIN 17
#define TOUCH_DEBOUNCE_MS 30
#define REACTION_MS 1400
#define ANNOYED_REACTION_MS 2200
#define TOUCH_STREAK_MS 1200
#define EMOTION_COOLDOWN_MS 1000
#define ANNOYED_TOUCH_COUNT 5
#define SERVO_CENTER_DEGREES 90
#define SERVO_GESTURE_DEGREES 30
#define SERVO_LEG_MS 350

#define EYE_WIDTH 36
#define EYE_HEIGHT 32
#define EYE_RADIUS 8
#define EYE_GAP 10
#define FRAME_TIME_MS 33

static uint8_t framebuffer[OLED_WIDTH * OLED_HEIGHT / 8];
static uint32_t random_state;

typedef enum {
    REACTION_HAPPY,
    REACTION_CONFUSED,
    REACTION_TIRED,
    REACTION_ANNOYED
} reaction_t;

static void set_servo_angle(uint pin, int degrees) {
    if (degrees < 0) degrees = 0;
    if (degrees > 180) degrees = 180;

    // Conservative SG90-compatible range: 1.0-2.0 ms at 50 Hz.
    uint16_t pulse_us = (uint16_t)(1000 + degrees * 1000 / 180);
    pwm_set_gpio_level(pin, pulse_us);
}

static void servos_init(void) {
    gpio_set_function(SERVO_1_PIN, GPIO_FUNC_PWM);
    gpio_set_function(SERVO_2_PIN, GPIO_FUNC_PWM);

    uint slice = pwm_gpio_to_slice_num(SERVO_1_PIN);
    pwm_config config = pwm_get_default_config();
    // A 20,000-count period with a 1 MHz counter gives standard 50 Hz PWM.
    pwm_config_set_clkdiv(&config, (float)clock_get_hz(clk_sys) / 1000000.0f);
    pwm_config_set_wrap(&config, 19999);
    pwm_init(slice, &config, true);

    set_servo_angle(SERVO_1_PIN, SERVO_CENTER_DEGREES);
    set_servo_angle(SERVO_2_PIN, SERVO_CENTER_DEGREES);
}

static void update_servo_gesture(uint32_t now, uint32_t started, bool *active) {
    if (!*active) return;

    uint32_t age = now - started;
    int offset;
    if (age < SERVO_LEG_MS) {
        offset = (int)(SERVO_GESTURE_DEGREES * age / SERVO_LEG_MS);
    } else if (age < SERVO_LEG_MS * 2) {
        offset = SERVO_GESTURE_DEGREES -
                 (int)(SERVO_GESTURE_DEGREES * (age - SERVO_LEG_MS) / SERVO_LEG_MS);
    } else {
        offset = 0;
        *active = false;
    }

    set_servo_angle(SERVO_1_PIN, SERVO_CENTER_DEGREES + offset);
    set_servo_angle(SERVO_2_PIN, SERVO_CENTER_DEGREES - offset);
}

static bool oled_write(const uint8_t *data, size_t length) {
    return i2c_write_blocking(OLED_I2C_PORT, OLED_I2C_ADDRESS, data, length, false) ==
           (int)length;
}

static bool oled_init(void) {
    static const uint8_t init_commands[] = {
        0x00, 0xAE,       // Command stream, display off
        0xD5, 0x80,       // Clock divider
        0xA8, 0x3F,       // Multiplex ratio: 64
        0xD3, 0x00, 0x40, // Display offset and start line
        0x8D, 0x14,       // Charge pump
        0x20, 0x02,       // Page addressing mode
        0xA1, 0xC8,       // Segment remap and COM scan direction
        0xDA, 0x12,       // COM pins
        0x81, 0x7F,       // Contrast
        0xD9, 0xF1,       // Pre-charge period
        0xDB, 0x40,       // VCOMH deselect level
        0xA4, 0xA6, 0xAF // RAM display, normal mode, display on
    };

    i2c_init(OLED_I2C_PORT, 400 * 1000);
    gpio_set_function(OLED_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(OLED_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(OLED_SDA_PIN);
    gpio_pull_up(OLED_SCL_PIN);
    return oled_write(init_commands, sizeof(init_commands));
}

static void clear_screen(void) {
    memset(framebuffer, 0, sizeof(framebuffer));
}

static void draw_pixel(int x, int y) {
    if (x >= 0 && x < OLED_WIDTH && y >= 0 && y < OLED_HEIGHT) {
        framebuffer[x + (y / 8) * OLED_WIDTH] |= (uint8_t)(1U << (y % 8));
    }
}

static void clear_pixel(int x, int y) {
    if (x >= 0 && x < OLED_WIDTH && y >= 0 && y < OLED_HEIGHT) {
        framebuffer[x + (y / 8) * OLED_WIDTH] &= (uint8_t)~(1U << (y % 8));
    }
}

static void fill_rect(int x, int y, int width, int height) {
    for (int dx = 0; dx < width; ++dx) {
        for (int dy = 0; dy < height; ++dy) {
            draw_pixel(x + dx, y + dy);
        }
    }
}

static void fill_circle(int center_x, int center_y, int radius) {
    for (int y = -radius; y <= radius; ++y) {
        for (int x = -radius; x <= radius; ++x) {
            if (x * x + y * y <= radius * radius) {
                draw_pixel(center_x + x, center_y + y);
            }
        }
    }
}

static void fill_rounded_rect(int x, int y, int width, int height, int radius) {
    if (radius > width / 2) radius = width / 2;
    if (radius > height / 2) radius = height / 2;

    fill_rect(x + radius, y, width - 2 * radius, height);
    fill_rect(x, y + radius, width, height - 2 * radius);
    fill_circle(x + radius, y + radius, radius);
    fill_circle(x + width - radius - 1, y + radius, radius);
    fill_circle(x + radius, y + height - radius - 1, radius);
    fill_circle(x + width - radius - 1, y + height - radius - 1, radius);
}

static bool oled_show(void) {
    uint8_t page_data[OLED_WIDTH + 1];
    for (int page = 0; page < OLED_HEIGHT / 8; ++page) {
        const uint8_t page_commands[] = {0x00, (uint8_t)(0xB0 | page), 0x00, 0x10};
        if (!oled_write(page_commands, sizeof(page_commands))) return false;

        page_data[0] = 0x40;
        memcpy(&page_data[1], &framebuffer[page * OLED_WIDTH], OLED_WIDTH);
        if (!oled_write(page_data, sizeof(page_data))) return false;
    }
    return true;
}

static uint32_t next_random(void) {
    random_state = random_state * 1664525u + 1013904223u;
    return random_state;
}

static uint32_t random_between(uint32_t minimum, uint32_t variation) {
    return minimum + next_random() % variation;
}

static bool deadline_reached(uint32_t now, uint32_t deadline) {
    return (int32_t)(now - deadline) >= 0;
}

static int tween_fixed(int current, int target) {
    // RoboEyes-style easing: cover one quarter of the remaining distance each frame.
    int difference = target - current;
    if (difference > -2 && difference < 2) return target;
    return current + difference / 4;
}

static int blink_height(uint32_t now, uint32_t blink_started) {
    const uint32_t half_blink_ms = 100;
    uint32_t age = now - blink_started;

    if (age < half_blink_ms) {
        return EYE_HEIGHT - (int)((EYE_HEIGHT - 2) * age / half_blink_ms);
    }
    if (age < half_blink_ms * 2) {
        return 2 + (int)((EYE_HEIGHT - 2) * (age - half_blink_ms) / half_blink_ms);
    }
    return EYE_HEIGHT;
}

static void draw_roboeyes(int left_x, int center_y, int left_height, int right_height) {
    int right_x = left_x + EYE_WIDTH + EYE_GAP;
    int left_y = center_y - left_height / 2;
    int right_y = center_y - right_height / 2;
    int left_radius = left_height < EYE_RADIUS * 2 ? left_height / 2 : EYE_RADIUS;
    int right_radius = right_height < EYE_RADIUS * 2 ? right_height / 2 : EYE_RADIUS;

    clear_screen();
    fill_rounded_rect(left_x, left_y, EYE_WIDTH, left_height, left_radius);
    fill_rounded_rect(right_x, right_y, EYE_WIDTH, right_height, right_radius);
}

static void draw_happy_roboeyes(int left_x, int center_y, int bounce) {
    const int happy_height = 24;
    int right_x = left_x + EYE_WIDTH + EYE_GAP;
    int top = center_y - happy_height / 2 + bounce;

    clear_screen();
    fill_rounded_rect(left_x, top, EYE_WIDTH, happy_height, EYE_RADIUS);
    fill_rounded_rect(right_x, top, EYE_WIDTH, happy_height, EYE_RADIUS);

    // Cut a shallow arch from the bottom of each eye. This produces the
    // characteristic cheerful, squinting RoboEyes expression.
    for (int eye = 0; eye < 2; ++eye) {
        int eye_x = eye == 0 ? left_x : right_x;
        for (int x = 0; x < EYE_WIDTH; ++x) {
            int distance_from_center = x > EYE_WIDTH / 2 ?
                                       x - EYE_WIDTH / 2 : EYE_WIDTH / 2 - x;
            int cut_from = top + 18 - distance_from_center / 3;
            for (int y = cut_from; y < top + happy_height; ++y) {
                clear_pixel(eye_x + x, y);
            }
        }
    }
}

static void draw_annoyed_roboeyes(int left_x, int center_y) {
    const int annoyed_height = 24;
    left_x -= 5;
    int right_x = left_x + EYE_WIDTH + EYE_GAP;
    int top = center_y - annoyed_height / 2;

    clear_screen();
    fill_rounded_rect(left_x, top, EYE_WIDTH, annoyed_height, EYE_RADIUS);
    fill_rounded_rect(right_x, top, EYE_WIDTH, annoyed_height, EYE_RADIUS);

    // Sloping upper lids make the eyes narrow toward the center.
    for (int x = 0; x < EYE_WIDTH; ++x) {
        int left_cut = x / 3;
        int right_cut = (EYE_WIDTH - 1 - x) / 3;
        for (int y = 0; y < left_cut; ++y) clear_pixel(left_x + x, top + y);
        for (int y = 0; y < right_cut; ++y) clear_pixel(right_x + x, top + y);
    }

    // Four bent strokes form the familiar comic/anime anger symbol.
    fill_rect(108, 27, 7, 2);
    fill_rect(113, 21, 2, 8);
    fill_rect(119, 27, 7, 2);
    fill_rect(119, 21, 2, 8);
    fill_rect(108, 33, 7, 2);
    fill_rect(113, 33, 2, 8);
    fill_rect(119, 33, 7, 2);
    fill_rect(119, 33, 2, 8);
}

static void draw_confused_roboeyes(int left_x, int center_y) {
    // Shift the eyes slightly left to make room for a question mark.
    draw_roboeyes(left_x - 5, center_y, 28, 28);

    static const uint8_t question_mark[7] = {
        0x0E, // .###.
        0x11, // #...#
        0x01, // ....#
        0x02, // ...#.
        0x04, // ..#..
        0x00, // .....
        0x04  // ..#..
    };
    const int mark_x = 112;
    const int mark_y = 23;
    const int scale = 2;

    for (int row = 0; row < 7; ++row) {
        for (int column = 0; column < 5; ++column) {
            if ((question_mark[row] & (1U << (4 - column))) != 0) {
                fill_rect(mark_x + column * scale, mark_y + row * scale, scale, scale);
            }
        }
    }
}

int main(void) {
    if (cyw43_arch_init()) return 1;
    if (!oled_init()) {
        panic("OLED I2C communication failed; check the wiring and address");
    }

    gpio_init(TOUCH_PIN);
    gpio_set_dir(TOUCH_PIN, GPIO_IN);
    gpio_pull_down(TOUCH_PIN);
    servos_init();

    random_state = time_us_32() ^ 0xA5C31E27u;

    // Positions use 8-bit fixed point so easing does not stall between pixels.
    int left_x_fp = 23 << 8;
    // Keep the eyes inside rows 16-63, the blue region of a two-color OLED.
    int center_y_fp = 40 << 8;
    int target_x_fp = left_x_fp;
    int target_y_fp = center_y_fp;
    uint32_t now = to_ms_since_boot(get_absolute_time());
    uint32_t next_gaze = now + random_between(700, 1300);
    uint32_t next_blink = now + random_between(1800, 2600);
    uint32_t blink_started = 0;
    bool blinking = false;
    bool raw_touch = gpio_get(TOUCH_PIN);
    bool stable_touch = raw_touch;
    uint32_t touch_changed_at = now;
    uint32_t reaction_started = 0;
    bool reaction_active = false;
    reaction_t reaction = REACTION_HAPPY;
    bool reaction_selected = false;
    uint32_t last_touch = 0;
    int touch_streak = 0;
    bool servo_gesture_active = false;
    uint32_t servo_gesture_started = 0;

    while (true) {
        uint32_t frame_started = to_ms_since_boot(get_absolute_time());
        now = frame_started;

        bool touch_sample = gpio_get(TOUCH_PIN);
        if (touch_sample != raw_touch) {
            raw_touch = touch_sample;
            touch_changed_at = now;
        }
        if (raw_touch != stable_touch && now - touch_changed_at >= TOUCH_DEBOUNCE_MS) {
            stable_touch = raw_touch;
            if (stable_touch) {
                uint32_t time_since_touch = last_touch == 0 ?
                                            TOUCH_STREAK_MS + 1 : now - last_touch;
                bool rapid_touch = time_since_touch < EMOTION_COOLDOWN_MS;

                if (last_touch != 0 && time_since_touch <= TOUCH_STREAK_MS) {
                    ++touch_streak;
                } else {
                    touch_streak = 1;
                }
                last_touch = now;

                bool emotion_changed = false;
                if (touch_streak >= ANNOYED_TOUCH_COUNT) {
                    // The streak threshold intentionally overrides the cooldown.
                    if (!reaction_selected || reaction != REACTION_ANNOYED) {
                        reaction = REACTION_ANNOYED;
                        emotion_changed = true;
                    }
                } else if (!rapid_touch) {
                    reaction_t next_reaction;
                    if (!reaction_selected || reaction == REACTION_ANNOYED) {
                        next_reaction = (reaction_t)(next_random() % 3u);
                    } else {
                        // Pick one of the other two faces so this is a real change.
                        int choice = (int)(next_random() % 2u);
                        if (choice >= (int)reaction) ++choice;
                        next_reaction = (reaction_t)choice;
                    }
                    reaction = next_reaction;
                    emotion_changed = true;
                }
                if (emotion_changed) {
                    reaction_selected = true;
                    servo_gesture_active = true;
                    servo_gesture_started = now;
                }
                // A rapid touch extends the current face without choosing another.
                reaction_active = true;
                reaction_started = now;
                blinking = false;
                target_x_fp = 23 << 8;
                target_y_fp = 40 << 8;
            }
        }
        uint32_t reaction_duration = reaction == REACTION_ANNOYED ?
                                     ANNOYED_REACTION_MS : REACTION_MS;
        if (reaction_active && now - reaction_started >= reaction_duration) {
            reaction_active = false;
            next_gaze = now + 250;
            next_blink = now + random_between(1400, 2200);
        }

        // Idle mode: choose any valid point on the screen, not just eight directions.
        if (!reaction_active && deadline_reached(now, next_gaze)) {
            target_x_fp = (int)random_between(3, 41) << 8;
            target_y_fp = (int)random_between(35, 10) << 8;
            next_gaze = now + random_between(900, 2200);
        }

        if (!reaction_active && !blinking && deadline_reached(now, next_blink)) {
            blinking = true;
            blink_started = now;
        }
        if (blinking && now - blink_started >= 200) {
            blinking = false;
            next_blink = now + random_between(1800, 3200);
        }

        update_servo_gesture(now, servo_gesture_started, &servo_gesture_active);

        left_x_fp = tween_fixed(left_x_fp, target_x_fp);
        center_y_fp = tween_fixed(center_y_fp, target_y_fp);
        int left_x = left_x_fp >> 8;
        int center_y = center_y_fp >> 8;
        int left_height = blinking ? blink_height(now, blink_started) : EYE_HEIGHT;
        int right_height = left_height;

        // Curiosity mode: the outside eye grows at extreme side glances.
        if (!blinking && (target_x_fp >> 8) <= 9) left_height += 6;
        if (!blinking && (target_x_fp >> 8) >= 37) right_height += 6;

        if (reaction_active) {
            uint32_t reaction_age = now - reaction_started;
            if (reaction == REACTION_HAPPY) {
                static const int8_t bounce_pattern[] = {0, -2, -4, -2, 0, 1, 0, -1};
                uint32_t frame = (reaction_age / 55u) %
                                 (sizeof(bounce_pattern) / sizeof(bounce_pattern[0]));
                draw_happy_roboeyes(left_x, center_y, bounce_pattern[frame]);
            } else if (reaction == REACTION_CONFUSED) {
                draw_confused_roboeyes(left_x, center_y);
            } else if (reaction == REACTION_TIRED) {
                // Slow, low eyelids with a gentle downward drift.
                int droop = (reaction_age / 240u) % 2u;
                draw_roboeyes(left_x, center_y + 3 + droop, 13, 13);
            } else {
                draw_annoyed_roboeyes(left_x, center_y);
            }
        } else {
            draw_roboeyes(left_x, center_y, left_height, right_height);
        }
        if (!oled_show()) panic("OLED update failed");

        // A short LED pulse is a quiet heartbeat and does not block the animation.
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, (now % 2000u) < 35u);

        uint32_t elapsed = to_ms_since_boot(get_absolute_time()) - frame_started;
        if (elapsed < FRAME_TIME_MS) sleep_ms(FRAME_TIME_MS - elapsed);
    }
}
