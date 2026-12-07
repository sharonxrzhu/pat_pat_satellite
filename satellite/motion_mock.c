// motion_mock.c - LED stand-in for the motor (replace with Nina's motion.c).
//   GP10 (pin 14) LED = counter-clockwise, brightness = speed
//   GP11 (pin 15) LED = clockwise,         brightness = speed
//   (moved from GP14/15 on 2026-12-05: GP15 is now Xinrong's touch sensor)
//   AUTO mode: both LEDs breathe slowly ("tracking light")
#include "motion.h"
#include "pico/stdlib.h"
#include "hardware/pwm.h"

#define PIN_CCW 10
#define PIN_CW  11
#define PWM_TOP 999

static void led_init(uint pin) {
    gpio_set_function(pin, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(pin);
    pwm_set_wrap(slice, PWM_TOP);
    pwm_set_enabled(slice, true);
    pwm_set_gpio_level(pin, 0);
}

void motion_init(void) {
    led_init(PIN_CCW);   // GP10 and GP11 share PWM slice 5 (servos use slice 0)
    led_init(PIN_CW);
}

void motion_update(pp_mode_t mode, int16_t rate) {
    uint16_t ccw = 0, cw = 0;
    if (mode == MODE_AUTO) {
        uint32_t t = to_ms_since_boot(get_absolute_time()) % 2000;
        cw = ccw = (uint16_t)((t < 1000 ? t : 2000 - t) * PWM_TOP / 1000);
    } else if (mode == MODE_MANUAL || mode == MODE_NUDGE || mode == MODE_DANCE) {
        int32_t level = (int32_t)rate * PWM_TOP / PP_MAX_RATE_CDPS;
        if (level > PWM_TOP) level = PWM_TOP;
        if (level < -PWM_TOP) level = -PWM_TOP;
        if (level > 0) cw = (uint16_t)level; else ccw = (uint16_t)(-level);
    }
    pwm_set_gpio_level(PIN_CCW, ccw);
    pwm_set_gpio_level(PIN_CW, cw);
}

bool motion_fault(void) { return false; }

// Stubs so main.c builds against the mock too.
void motion_get_status(motion_status_t *out) {
    *out = (motion_status_t){ .energy = 100, .sun = SUN_OFF };
}
const char *motion_sun_name(sun_state_t s) { (void)s; return "-"; }
