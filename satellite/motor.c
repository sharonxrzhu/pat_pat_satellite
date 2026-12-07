// motor.c - TB6612FNG, channel A. Truth table (datasheet):
//   IN1 IN2 PWM  -> out
//    H   L   H      forward (CW after MOTOR_SIGN)
//    L   H   H      reverse
//    H   H   x      short brake
//    L   L   x      stop / high-Z (coast)
//   PWM low with IN1 != IN2 also short-brakes, so PWM duty = drive/brake ratio.
#include "motor.h"
#include "pins.h"
#include "motion_config.h"
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

static uint32_t wrap;
static int16_t  duty_now;

void motor_init(void) {
    gpio_init(PIN_MOT_IN1);  gpio_set_dir(PIN_MOT_IN1, GPIO_OUT);  gpio_put(PIN_MOT_IN1, 0);
    gpio_init(PIN_MOT_IN2);  gpio_set_dir(PIN_MOT_IN2, GPIO_OUT);  gpio_put(PIN_MOT_IN2, 0);
    gpio_init(PIN_MOT_STBY); gpio_set_dir(PIN_MOT_STBY, GPIO_OUT); gpio_put(PIN_MOT_STBY, 1);

    gpio_set_function(PIN_MOT_PWM, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(PIN_MOT_PWM);   // slice 1 (servos use slice 0)
    wrap = clock_get_hz(clk_sys) / MOTOR_PWM_HZ - 1;    // 150 MHz -> 7499
    pwm_set_clkdiv(slice, 1.0f);
    pwm_set_wrap(slice, (uint16_t)wrap);
    pwm_set_gpio_level(PIN_MOT_PWM, 0);
    pwm_set_enabled(slice, true);
}

void motor_set(int16_t duty) {
    if (duty > 1000) duty = 1000;
    if (duty < -1000) duty = -1000;
    if (duty == 0) { motor_brake(); return; }
    duty_now = duty;
    int32_t d = (int32_t)duty * MOTOR_SIGN;
    gpio_put(PIN_MOT_IN1, d > 0);
    gpio_put(PIN_MOT_IN2, d < 0);
    uint32_t mag = (uint32_t)(d < 0 ? -d : d);
    pwm_set_gpio_level(PIN_MOT_PWM, (uint16_t)(mag * (wrap + 1) / 1000));
}

void motor_brake(void) {
    duty_now = 0;
    gpio_put(PIN_MOT_IN1, 1);
    gpio_put(PIN_MOT_IN2, 1);
    pwm_set_gpio_level(PIN_MOT_PWM, (uint16_t)(wrap + 1));
}

void motor_coast(void) {
    duty_now = 0;
    gpio_put(PIN_MOT_IN1, 0);
    gpio_put(PIN_MOT_IN2, 0);
    pwm_set_gpio_level(PIN_MOT_PWM, 0);
}

int16_t motor_duty(void) { return duty_now; }
