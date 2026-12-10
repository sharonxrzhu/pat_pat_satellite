// Wing servo pulses. AI-written, see README.md.
#include "servos.h"

#include "config.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"

static const unsigned pins[2] = {PIN_SERVO_RIGHT, PIN_SERVO_LEFT};
float servo_center_us[2] = {SERVO_CENTER_US, SERVO_CENTER_US};
float servo_us_per_deg[2] = {SERVO_US_PER_DEG, SERVO_US_PER_DEG};
float servo_sign[2] = {WING_RIGHT_SIGN, WING_LEFT_SIGN};
float servo_pulse_us[2];

void servos_init(void) {
    for (int i = 0; i < 2; i++) gpio_set_function(pins[i], GPIO_FUNC_PWM);
    // One count per microsecond, 20,000 counts per frame. GP12 and GP13 are slice 6's A and B.
    pwm_config c = pwm_get_default_config();
    pwm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / 1e6f);
    pwm_config_set_wrap(&c, 1000000 / SERVO_HZ - 1);
    for (int i = 0; i < 2; i++) pwm_set_gpio_level(pins[i], 0);
    pwm_init(pwm_gpio_to_slice_num(PIN_SERVO_RIGHT), &c, true); // only this slice: the motor's keep running
}

void servo_set(servo_id_t which, float deg) {
    if (deg > WING_LIMIT_DEG) deg = WING_LIMIT_DEG;
    if (deg < -WING_LIMIT_DEG) deg = -WING_LIMIT_DEG;
    float us = servo_center_us[which] + servo_sign[which] * deg * servo_us_per_deg[which];
    if (us < 500.0f) us = 500.0f; // the widest any hobby servo takes
    if (us > 2500.0f) us = 2500.0f;
    servo_pulse_us[which] = us;
    pwm_set_gpio_level(pins[which], (uint16_t)(us + 0.5f));
}

void servo_off(servo_id_t which) {
    pwm_set_gpio_level(pins[which], 0);
    servo_pulse_us[which] = 0.0f;
}
