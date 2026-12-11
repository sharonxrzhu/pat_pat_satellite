// The wheel as an N20 brushed gear motor on a DRV8833, open loop, no encoder (WHEEL_N20 1 in config.h).
// Same interface as motor.c (motor.h): core 1 runs it, core 0 sets motor.want_run and motor.target (rad/s).
// The DRV8833 channel A is an H-bridge: PWM on AIN1 with AIN2 low drives one way, the other way round drives back,
// both low coasts. The wheel speed has no sensor: the volts set it (N20_RATED_RPM at N20_RATED_V), and motor.speed
// is that estimate, lagged by N20_SPINUP_S. Core 1 still reads the two front light sensors on I2C1, as in motor.c.
#include "config.h"
#if WHEEL_N20

#include "motor.h"

#include <math.h>

#include "foc_math.h"
#include "sensors.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "pico/flash.h"
#include "pico/multicore.h"
#include "pico/time.h"

#define I2C_BUS i2c1
#define I2C_TIMEOUT_US 1000

#define BH_POWER_ON 0x01
#define BH_CONTINUOUS_LOW_RES 0x13 // new reading about every 16 ms
#define BH_LUX_PER_COUNT (1.0f / 1.2f)
#define BH_PERIOD_TICKS 100        // 20 ms at 5 kHz
#define RECOVER_AFTER 50           // failed reads in a row (1 s) before setting a sensor up again
#define RECOVER_GAP_TICKS 10000    // 2 s at 5 kHz between tries

#define CORE0_QUIET_TICKS 2500     // half a second
#define TICK_S (FOC_PERIOD_US * 1e-6f)
#define RPM_TO_RAD (TWO_PI_F / 60.0f)

motor_shared_t motor;

static uint16_t pwm_top;

static struct {
    float speed; // estimate, rad/s
    uint32_t light_tick;
    uint32_t fails[2], since_recover; // failed reads in a row per front sensor; ticks since the last try
    uint32_t core0_seen, core0_quiet;
} m;

// --- Hardware ---------------------------------------------------------------------------------------

static void pwm_setup(void) {
    gpio_set_function(PIN_IN1, GPIO_FUNC_PWM); // AIN1, slice 1 A
    gpio_set_function(PIN_IN2, GPIO_FUNC_PWM); // AIN2, slice 1 B
    uint slice = pwm_gpio_to_slice_num(PIN_IN1);
    pwm_top = (uint16_t)(clock_get_hz(clk_sys) / PWM_HZ - 1);
    pwm_config c = pwm_get_default_config();
    pwm_config_set_wrap(&c, pwm_top);
    pwm_init(slice, &c, true);
    pwm_set_gpio_level(PIN_IN1, 0);
    pwm_set_gpio_level(PIN_IN2, 0);
    // PIN_IN3 is not used by the DRV8833: hold it low
    gpio_init(PIN_IN3);
    gpio_set_dir(PIN_IN3, GPIO_OUT);
    gpio_put(PIN_IN3, false);
}

static void driver_enable(bool on) {
    gpio_put(PIN_EN, on); // DRV8833 EEP (nSLEEP): high wakes it
}

// Signed volts across the motor
static void set_volts(float v) {
    float vbus = motor.vbus > 1.0f ? motor.vbus : VBAT_NOMINAL;
    float d = v / vbus;
    if (d > 1.0f) d = 1.0f;
    if (d < -1.0f) d = -1.0f;
    pwm_set_gpio_level(PIN_IN1, (uint16_t)(fmaxf(d, 0.0f) * pwm_top));
    pwm_set_gpio_level(PIN_IN2, (uint16_t)(fmaxf(-d, 0.0f) * pwm_top));
}

static bool light_setup(uint8_t addr) {
    uint8_t on = BH_POWER_ON, mode = BH_CONTINUOUS_LOW_RES;
    return i2c_write_timeout_us(I2C_BUS, addr, &on, 1, false, I2C_TIMEOUT_US) == 1 &&
           i2c_write_timeout_us(I2C_BUS, addr, &mode, 1, false, I2C_TIMEOUT_US) == 1;
}

static bool light_read(uint8_t addr, volatile float *lux) {
    uint8_t b[2];
    if (i2c_read_timeout_us(I2C_BUS, addr, b, 2, false, I2C_TIMEOUT_US) != 2) return false;
    *lux = (float)((b[0] << 8) | b[1]) * BH_LUX_PER_COUNT;
    return true;
}

// A sensor whose power or plug came loose (J8 on the bench, 2026-12-10) comes back powered down, and an unpowered
// one holds SDA low and takes the bus with it. While running: a sensor failing for a second is set up again; both
// failing frees the bus (9 clocks and a STOP, i2c_bus_clear) and starts I2C1 again. Nothing frees SDA held by an
// unpowered chip: that needs the plug fixed.
static void i2c1_restart(void) {
    i2c_deinit(I2C_BUS);
    motor.i2c1_clear = i2c_bus_clear(PIN_SDA1, PIN_SCL1);
    i2c_init(I2C_BUS, I2C1_HZ);
    gpio_set_function(PIN_SDA1, GPIO_FUNC_I2C);
    gpio_set_function(PIN_SCL1, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_SDA1);
    gpio_pull_up(PIN_SCL1);
}

static void lights_recover(void) {
    if (++m.since_recover < RECOVER_GAP_TICKS) return;
    bool left_bad = part_on[PART_LEFT] && m.fails[0] >= RECOVER_AFTER;
    bool right_bad = part_on[PART_RIGHT] && m.fails[1] >= RECOVER_AFTER;
    if (!left_bad && !right_bad) return;
    m.since_recover = 0;
    motor.i2c1_recoveries++;
    bool all_bad = (left_bad || !part_on[PART_LEFT]) && (right_bad || !part_on[PART_RIGHT]);
    if (all_bad) i2c1_restart();
    if (left_bad && light_setup(ADDR_BH_FRONT_LEFT)) m.fails[0] = 0;
    if (right_bad && light_setup(ADDR_BH_FRONT_RIGHT)) m.fails[1] = 0;
}

static void lights_tick(void) {
    float lux;
    lights_recover();
    if (!part_on[PART_LEFT]) motor.lux_left = 0.0f; // switched off: not read
    if (!part_on[PART_RIGHT]) motor.lux_right = 0.0f;
    if (m.light_tick == 0 && part_on[PART_LEFT]) {
        if ((motor.left_ok = light_read(ADDR_BH_FRONT_LEFT, &lux))) motor.lux_left = lux * light_gain[0], m.fails[0] = 0;
        else motor.light_errors[0]++, m.fails[0]++;
    }
    if (m.light_tick == BH_PERIOD_TICKS / 2 && part_on[PART_RIGHT]) {
        if ((motor.right_ok = light_read(ADDR_BH_FRONT_RIGHT, &lux))) motor.lux_right = lux * light_gain[1], m.fails[1] = 0;
        else motor.light_errors[1]++, m.fails[1]++;
    }
    if (++m.light_tick >= BH_PERIOD_TICKS) m.light_tick = 0;
}

// --- The loop ---------------------------------------------------------------------------------------

static void fail(motor_fault_t why) {
    driver_enable(false);
    set_volts(0.0f);
    if (motor.state == MOTOR_FAULT) return;
    motor.fault_tick = motor.ticks;
    motor.fault_speed = m.speed;
    motor.fault = why;
    motor.state = MOTOR_FAULT;
}

static void check_core0(void) {
    if (motor.state != MOTOR_RUN) return;
    if (motor.core0_alive != m.core0_seen) {
        m.core0_seen = motor.core0_alive;
        m.core0_quiet = 0;
    } else if (++m.core0_quiet > CORE0_QUIET_TICKS) {
        fail(FAULT_CORE0);
    }
}

static void tick(void) {
    if (motor.clear_fault) {
        motor.fault = FAULT_NONE;
        motor.state = MOTOR_OFF;
        motor.clear_fault = false;
    }
    check_core0();
    // The DRV8833's ULT (nFAULT) pulls PIN_NFT low on overcurrent or overheating; unwired, the pull-up keeps it high
    if (!gpio_get(PIN_NFT) && motor.state == MOTOR_RUN) fail(FAULT_DRIVER);

    float v = 0.0f;
    if (motor.state == MOTOR_FAULT || !motor.want_run || motor.hold) { // no field to hold: `test phases` is a no-op
        driver_enable(false);
        set_volts(0.0f);
        if (motor.state != MOTOR_FAULT) motor.state = MOTOR_OFF;
    } else {
        motor.state = MOTOR_RUN;
        driver_enable(true);
        float top = N20_RATED_RPM * RPM_TO_RAD;
        float t = motor.target;
        float lim = WHEEL_LIMIT_RPM * RPM_TO_RAD;
        if (t > lim) t = lim;
        if (t < -lim) t = -lim;
        v = t / top * N20_RATED_V;
        float vmax = fminf(N20_MAX_V, motor.vbus);
        if (v > vmax) v = vmax;
        if (v < -vmax) v = -vmax;
        set_volts(v);
    }
    motor.volts = v;

    // Speed estimate: under N20_START_V the gearbox stays put; above it the speed follows the volts, lagged
    float settle = fabsf(v) >= N20_START_V ? v / N20_RATED_V * N20_RATED_RPM * RPM_TO_RAD : 0.0f;
    m.speed += (settle - m.speed) * (TICK_S / N20_SPINUP_S);
    motor.speed = m.speed;

    lights_tick();
}

static void core1_main(void) {
    flash_safe_execute_core_init(); // lets core 0 park this core while it writes flash
    uint64_t next = time_us_64();
    for (;;) {
        next += FOC_PERIOD_US;
        uint64_t start = time_us_64();
        tick();
        uint64_t end = time_us_64();
        motor.ticks++;
        uint32_t took = (uint32_t)(end - start);
        if (took > motor.worst_tick_us) motor.worst_tick_us = took;
        if (end > next) {
            motor.overruns++;
            next = end;
        }
        while (time_us_64() < next) tight_loop_contents();
    }
}

const char *motor_fault_name(motor_fault_t f) {
    static const char *names[] = {"none", "no encoder", "no magnet", "rotor did not move", "wrong pole pairs",
                                  "driver", "overspeed", "stall", "main loop stopped", "runaway (wrong way)"};
    return (unsigned)f < sizeof names / sizeof names[0] ? names[f] : "unknown";
}

void motor_start(void) {
    gpio_init(PIN_EN);
    gpio_set_dir(PIN_EN, GPIO_OUT);
    gpio_put(PIN_EN, false);
    gpio_init(PIN_NFT);
    gpio_set_dir(PIN_NFT, GPIO_IN);
    gpio_pull_up(PIN_NFT);
    pwm_setup();

    motor.i2c1_clear = i2c_bus_clear(PIN_SDA1, PIN_SCL1);
    motor.i2c1_baud = i2c_init(I2C_BUS, I2C1_HZ);
    gpio_set_function(PIN_SDA1, GPIO_FUNC_I2C);
    gpio_set_function(PIN_SCL1, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_SDA1);
    gpio_pull_up(PIN_SCL1);

    motor.vbus = VBAT_NOMINAL; // the pack feeds the DRV8833 directly; check_battery() keeps it up to date
    motor.enc_jitter = -1;
    motor.direction = 1;
    motor.fault = FAULT_NONE;
    motor.state = MOTOR_OFF;
    motor.left_ok = light_setup(ADDR_BH_FRONT_LEFT);
    motor.right_ok = light_setup(ADDR_BH_FRONT_RIGHT);
    multicore_launch_core1(core1_main);
}

#endif // WHEEL_N20
