#include "config.h"
#if !WHEEL_N20 // WHEEL_N20 1 uses motor_n20.c instead

#include "motor.h"

#include <math.h>

#include "config.h"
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

#define AS5600_RAW_ANGLE 0x0C
#define AS5600_STATUS 0x0B
#define AS5600_CONF 0x07
#define AS5600_MAGNET_FOUND 0x20

#define BH_POWER_ON 0x01
#define BH_CONTINUOUS_LOW_RES 0x13 // new reading about every 16 ms
#define BH_LUX_PER_COUNT (1.0f / 1.2f)
#define BH_PERIOD_TICKS 100        // 20 ms at 5 kHz

#define ALIGN_SETTLE_S 0.5f
#define ALIGN_SWEEP_S 1.0f
#define ALIGN_FINAL_HOLD_S 0.7f
#define ENCODER_FAILS_ALLOWED 50   // 10 ms worth
#define STALL_SECONDS 1.0f
#define CORE0_QUIET_TICKS 2500     // half a second
#define ENCODER_GAP_US (3 * FOC_PERIOD_US) // a longer gap between good reads may alias: leave it out of the speed
#define STALE_ANGLE_FAILS 2        // after this many missed reads the angle is too old to aim the field with
#define RUNAWAY_RAD_S 50.0f        // about 480 rpm against the target...
#define RUNAWAY_SLOWING 10.0f      // ...and not slowing by at least this much (rad/s)...
#define RUNAWAY_S 0.3f             // ...for this long: the field is pushing the wrong way

#define TICK_S (FOC_PERIOD_US * 1e-6f)
#define RPM_TO_RAD (TWO_PI_F / 60.0f)

motor_shared_t motor;

static uint slice_a, slice_b;
static uint16_t pwm_top;

// --- Hardware ---------------------------------------------------------------------------------------

static void pwm_setup(void) {
    gpio_set_function(PIN_IN1, GPIO_FUNC_PWM); // slice 1 A
    gpio_set_function(PIN_IN2, GPIO_FUNC_PWM); // slice 1 B
    gpio_set_function(PIN_IN3, GPIO_FUNC_PWM); // slice 2 A
    slice_a = pwm_gpio_to_slice_num(PIN_IN1);
    slice_b = pwm_gpio_to_slice_num(PIN_IN3);

    // Counting up then down keeps the pulses centred, so all three phases switch symmetrically
    pwm_top = (uint16_t)(clock_get_hz(clk_sys) / (2 * PWM_HZ) - 1);
    pwm_config c = pwm_get_default_config();
    pwm_config_set_phase_correct(&c, true);
    pwm_config_set_wrap(&c, pwm_top);
    pwm_init(slice_a, &c, false);
    pwm_init(slice_b, &c, false);
    pwm_set_gpio_level(PIN_IN1, 0);
    pwm_set_gpio_level(PIN_IN2, 0);
    pwm_set_gpio_level(PIN_IN3, 0);
    pwm_set_mask_enabled((1u << slice_a) | (1u << slice_b)); // both start on the same clock edge
}

static void set_phases(duties_t d) {
    pwm_set_gpio_level(PIN_IN1, (uint16_t)(d.a * pwm_top));
    pwm_set_gpio_level(PIN_IN2, (uint16_t)(d.b * pwm_top));
    pwm_set_gpio_level(PIN_IN3, (uint16_t)(d.c * pwm_top));
}

static void driver_enable(bool on) {
    gpio_put(PIN_EN, on);
}

static bool read_reg(uint8_t addr, uint8_t reg, uint8_t *buf, int n) {
    if (i2c_write_timeout_us(I2C_BUS, addr, &reg, 1, true, I2C_TIMEOUT_US) != 1) return false;
    return i2c_read_timeout_us(I2C_BUS, addr, buf, n, false, I2C_TIMEOUT_US) == n;
}

// The AS5600 keeps its pointer on RAW ANGLE, so after the first read a 2-byte read is all it takes.
static bool read_raw_angle(uint16_t *raw) {
    uint8_t b[2];
    if (i2c_read_timeout_us(I2C_BUS, ADDR_AS5600, b, 2, false, I2C_TIMEOUT_US) != 2) return false;
    *raw = (uint16_t)(((b[0] & 0x0F) << 8) | b[1]);
    return true;
}

static bool encoder_setup(void) {
    // Fastest slow filter, no hysteresis. Stays in RAM: never burn the chip's one-time memory for this.
    uint8_t conf[3] = {AS5600_CONF, 0x03, 0x00};
    if (i2c_write_timeout_us(I2C_BUS, ADDR_AS5600, conf, 3, false, I2C_TIMEOUT_US) != 3) return false;
    uint8_t status;
    if (!read_reg(ADDR_AS5600, AS5600_STATUS, &status, 1)) return false;
    uint8_t agc_mag[3];
    if (read_reg(ADDR_AS5600, 0x1A, agc_mag, 3)) { // AGC, then MAGNITUDE high and low
        motor.enc_agc = agc_mag[0];
        motor.enc_magnitude = (uint16_t)(((agc_mag[1] & 0x0F) << 8) | agc_mag[2]);
    }
    motor.enc_status = status;
    if (!(status & AS5600_MAGNET_FOUND)) {
        motor.fault = FAULT_NO_MAGNET;
        return false;
    }
    uint8_t reg = AS5600_RAW_ANGLE;
    return i2c_write_timeout_us(I2C_BUS, ADDR_AS5600, &reg, 1, false, I2C_TIMEOUT_US) == 1;
}

// Once a second the magnet is checked again, spread over three ticks so no tick runs long:
//   1: AGC and MAGNITUDE (no angle this tick: one skipped read, well inside ENCODER_GAP_US)
//   2: STATUS plus the angle, in one read starting at 0x0B
//   3: pointer back on RAW ANGLE, then the usual read
static bool read_agc_magnitude(void) {
    uint8_t b[3];
    if (!read_reg(ADDR_AS5600, 0x1A, b, 3)) return false;
    motor.enc_agc = b[0];
    motor.enc_magnitude = (uint16_t)(((b[1] & 0x0F) << 8) | b[2]);
    return true;
}

static bool read_status_angle(uint16_t *raw) {
    uint8_t b[3];
    if (!read_reg(ADDR_AS5600, AS5600_STATUS, b, 3)) return false; // STATUS, RAW ANGLE high, low
    motor.enc_status = b[0];
    *raw = (uint16_t)(((b[1] & 0x0F) << 8) | b[2]);
    return true;
}

static bool read_angle_after_status(uint16_t *raw) {
    uint8_t reg = AS5600_RAW_ANGLE;
    if (i2c_write_timeout_us(I2C_BUS, ADDR_AS5600, &reg, 1, false, I2C_TIMEOUT_US) != 1) return false;
    return read_raw_angle(raw);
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

// --- The loop ---------------------------------------------------------------------------------------

typedef enum { ALIGN_START, ALIGN_SWEEP, ALIGN_END, ALIGN_ZERO } align_step_t;

static struct {
    uint16_t raw, last_raw;
    bool have_angle; // last_raw holds a real reading from a set-up encoder
    int encoder_fails;
    float speed;
    int32_t window_counts;
    uint32_t window_us;   // time the counts in the window cover (good reads only)
    uint64_t last_read_us;
    float wrong_time, wrong_from; // runaway check
    int divider;
    uint32_t light_tick;
    uint32_t magnet_tick; // counts to a second, then the magnet check runs (steps 1-3)
    int magnet_step;
    int32_t pos, pos_lo, pos_hi; // encoder counts summed, and their range this second, for the jitter

    wheel_pi_t pi;
    motor_limits_t limits;
    float lambda;
    float volts;
    float stall_time;

    bool aligned;
    int dir;
    float offset;

    uint32_t core0_seen;
    uint32_t core0_quiet;

    align_step_t align_step;
    float align_time;
    int32_t moved_counts;
} m;

static void fail(motor_fault_t why) {
    driver_enable(false);
    if (motor.state == MOTOR_FAULT) return; // keep the first cause; later ones are usually its knock-on effects
    motor.fault_tick = motor.ticks;
    motor.fault_speed = m.speed;
    motor.fault = why;
    motor.state = MOTOR_FAULT;
}

static void drive(float uq, float theta_e) {
    set_phases(svpwm(uq, theta_e, motor.vbus));
}

static void speed_loop(void) {
    float dt = TICK_S * WHEEL_DIVIDER;
    // Counts over the time they really cover: a missed read no longer lumps two ticks' turning into one window
    if (m.window_us > 0) {
        float measured = (float)m.window_counts * RAD_PER_COUNT / ((float)m.window_us * 1e-6f);
        m.speed += 0.2f * (measured - m.speed); // about a 5 ms smoothing time
    }
    m.window_counts = 0;
    m.window_us = 0;
    motor.speed = m.speed;

    if (fabsf(m.speed) > WHEEL_TRIP_RPM * RPM_TO_RAD) {
        fail(FAULT_OVERSPEED);
        return;
    }
    if (motor.state != MOTOR_RUN) {
        m.wrong_time = 0.0f;
        return;
    }

    // Running away the wrong way: turning against the target, fast, and not slowing down. A mis-aimed field does
    // this, and on 2S the wheel tops out near 2000 rpm, under WHEEL_TRIP_RPM, so overspeed would never catch it.
    // Braking from the other direction slows by far more than RUNAWAY_SLOWING in RUNAWAY_S, so it is not caught.
    if (m.speed * motor.target < 0.0f && fabsf(m.speed) > RUNAWAY_RAD_S) {
        if (m.wrong_time == 0.0f) m.wrong_from = fabsf(m.speed);
        m.wrong_time += dt;
        if (fabsf(m.speed) < m.wrong_from - RUNAWAY_SLOWING) m.wrong_time = 0.0f; // slowing: braking, fine
        else if (m.wrong_time > RUNAWAY_S) {
            fail(FAULT_RUNAWAY);
            return;
        }
    } else {
        m.wrong_time = 0.0f;
    }

    m.limits.vmax = motor.vbus / 1.732f * 0.95f;
    m.volts = wheel_pi_step(&m.pi, motor.target, m.speed, dt, &m.limits);
    motor.volts = m.volts;

    // Lots of voltage and nothing moving means the wheel is jammed or the angles are wrong
    bool stalled = m.pi.limited && fabsf(m.speed) < 10.0f && fabsf(motor.target) > 30.0f;
    m.stall_time = stalled ? m.stall_time + dt : 0.0f;
    if (m.stall_time > STALL_SECONDS) fail(FAULT_STALL);
}

// One electrical turn forward to learn direction and pole count, then pull the rotor onto electrical
// zero to learn the offset. Runs one small step per tick so the encoder keeps being read.
static void align_tick(void) {
    m.align_time += TICK_S;
    switch (m.align_step) {
    case ALIGN_START:
        drive(ALIGN_VOLTS, 0.0f);
        if (m.align_time > ALIGN_SETTLE_S) {
            m.moved_counts = 0;
            m.align_time = 0.0f;
            m.align_step = ALIGN_SWEEP;
        }
        break;
    case ALIGN_SWEEP:
        drive(ALIGN_VOLTS, TWO_PI_F * m.align_time / ALIGN_SWEEP_S);
        if (m.align_time > ALIGN_SWEEP_S) {
            m.align_time = 0.0f;
            m.align_step = ALIGN_END;
        }
        break;
    case ALIGN_END:
        drive(ALIGN_VOLTS, 0.0f);
        if (m.align_time > ALIGN_SETTLE_S) {
            align_result_t r = align_check(m.moved_counts);
            motor.pole_pairs_seen = r.pole_pairs;
            motor.direction = r.dir;
            if (r.dir == 0) {
                fail(FAULT_NO_MOVEMENT);
            } else if (r.pole_pairs != POLE_PAIRS) {
                fail(FAULT_POLE_PAIRS);
            } else {
                m.dir = r.dir;
                m.align_time = 0.0f;
                m.align_step = ALIGN_ZERO;
            }
        }
        break;
    case ALIGN_ZERO:
        drive(ALIGN_VOLTS, 1.5f * PI_F); // puts the field exactly on the rotor's zero
        if (m.align_time > ALIGN_FINAL_HOLD_S) {
            m.offset = wrap_2pi((float)(POLE_PAIRS * m.dir) * (float)m.raw * RAD_PER_COUNT);
            m.aligned = true;
            m.pi.integral = 0.0f;
            motor.state = MOTOR_RUN;
        }
        break;
    }
}

static void lights_tick(void) {
    float lux;
    if (!part_on[PART_LEFT]) motor.lux_left = 0.0f; // switched off: not read
    if (!part_on[PART_RIGHT]) motor.lux_right = 0.0f;
    if (m.light_tick == 0 && part_on[PART_LEFT]) {
        if ((motor.left_ok = light_read(ADDR_BH_FRONT_LEFT, &lux))) motor.lux_left = lux * light_gain[0];
        else motor.light_errors[0]++;
    }
    if (m.light_tick == BH_PERIOD_TICKS / 2 && part_on[PART_RIGHT]) {
        if ((motor.right_ok = light_read(ADDR_BH_FRONT_RIGHT, &lux))) motor.lux_right = lux * light_gain[1];
        else motor.light_errors[1]++;
    }
    if (++m.light_tick >= BH_PERIOD_TICKS) m.light_tick = 0;
}

// Done here, not from core 0, so that only this core ever writes the state. Starts over from a fresh
// alignment, since whatever went wrong may have moved something.
static void clear_fault(void) {
    motor.fault = FAULT_NONE;
    m.aligned = false;
    m.speed = 0.0f;
    m.window_counts = 0;
    m.window_us = 0;
    m.encoder_fails = 0;
    m.last_read_us = time_us_64();
    m.have_angle = encoder_setup() && read_raw_angle(&m.last_raw);
    if (m.have_angle) {
        motor.state = MOTOR_OFF;
    } else {
        if (motor.fault == FAULT_NONE) motor.fault = FAULT_NO_ENCODER;
        motor.state = MOTOR_FAULT;
    }
    motor.clear_fault = false;
}

// Core 0 sets the wheel target. If it stops running, nothing is steering any more, so stop the wheel.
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
    if (motor.clear_fault) clear_fault();
    check_core0();

    uint16_t raw;
    bool got = false, skipped = false;
    if (m.have_angle) {
        if (m.magnet_step == 0 && ++m.magnet_tick >= 1000000 / FOC_PERIOD_US && motor.state != MOTOR_ALIGN &&
            m.light_tick == BH_PERIOD_TICKS / 4) { // clear of both light reads
            m.magnet_tick = 0;
            m.magnet_step = 1;
        }
        switch (m.magnet_step) {
        case 1:
            got = read_agc_magnitude(); // no angle this tick
            if (got) skipped = true;
            m.magnet_step = 2;
            got = false;
            break;
        case 2:
            got = read_status_angle(&raw);
            m.magnet_step = 3;
            break;
        case 3:
            got = read_angle_after_status(&raw);
            m.magnet_step = 0;
            break;
        default:
            got = read_raw_angle(&raw);
        }
        if (!got && !skipped) motor.enc_errors++;
    }
    if (skipped) {
        // nothing read this tick: the angle and speed carry on from the last read
    } else if (got) {
        int16_t d = counts_delta(raw, m.last_raw);
        m.last_raw = raw;
        m.raw = raw;
        motor.enc_raw = raw;
        uint64_t now = time_us_64();
        uint32_t gap = (uint32_t)(now - m.last_read_us);
        m.last_read_us = now;
        if (gap <= ENCODER_GAP_US) { // after a long gap the turn may have wrapped: keep the angle, not the speed
            m.window_counts += d;
            m.window_us += gap;
        }
        if (motor.state == MOTOR_ALIGN) m.moved_counts += d;
        // jitter: how far the reading wanders in a second. Still wheel: a few counts; a wobbly or weak magnet: more
        m.pos += d;
        if (m.pos < m.pos_lo) m.pos_lo = m.pos;
        if (m.pos > m.pos_hi) m.pos_hi = m.pos;
        if (m.magnet_tick == 0 && m.magnet_step == 3) { // once a second
            int32_t span = m.pos_hi - m.pos_lo;
            motor.enc_jitter = span < 60 ? (int16_t)span : -1; // -1: it was turning, so no jitter figure
            m.pos_lo = m.pos_hi = m.pos;
        }
        m.encoder_fails = 0;
    } else if (++m.encoder_fails > ENCODER_FAILS_ALLOWED && motor.state != MOTOR_FAULT) {
        fail(FAULT_NO_ENCODER);
    }

    if (!gpio_get(PIN_NFT) && motor.state != MOTOR_OFF && motor.state != MOTOR_FAULT) fail(FAULT_DRIVER);

    motor_state_t s = motor.state;
    if (motor.hold && s != MOTOR_FAULT && !motor.want_run) {
        // `test phases`: core 0 steps the field round by hand and watches where the rotor settles
        driver_enable(true);
        drive(motor.hold_volts, motor.hold_angle);
        m.aligned = false; // the rotor was dragged around: align again before running
    } else if (s == MOTOR_FAULT || !motor.want_run) {
        driver_enable(false);
        if (s != MOTOR_FAULT) motor.state = MOTOR_OFF;
        m.pi.integral = 0.0f;
        m.volts = 0.0f;
        m.stall_time = 0.0f;
        motor.volts = 0.0f;
    } else if (s == MOTOR_OFF) {
        if (!m.aligned && fabsf(m.speed) > 5.0f) {
            driver_enable(false); // still coasting: the alignment would count the coasting as its own sweep
        } else if (m.aligned) {
            driver_enable(true);
            motor.state = MOTOR_RUN;
        } else {
            driver_enable(true);
            m.align_step = ALIGN_START;
            m.align_time = 0.0f;
            motor.state = MOTOR_ALIGN;
        }
    } else if (s == MOTOR_ALIGN) {
        align_tick();
    } else {
        // Aim where the rotor is by now, not where it was when the encoder sampled it
        float mech = (float)m.raw * RAD_PER_COUNT + m.speed * SENSOR_LATENCY_S;
        float theta = wrap_2pi((float)(POLE_PAIRS * m.dir) * mech - m.offset);
        // Forward field turns the encoder the way `dir` says, so the volts follow that sign. With the angle a few
        // missed reads old the field could point anywhere: no push until the encoder answers again
        drive(m.encoder_fails > STALE_ANGLE_FAILS ? 0.0f : (float)m.dir * m.volts, theta);
    }

    if (++m.divider >= WHEEL_DIVIDER) {
        m.divider = 0;
        speed_loop();
    }
    lights_tick();
}

static void core1_main(void) {
    // Lets core 0 park this core in RAM for a moment while it writes flash (Wi-Fi update, Bluetooth pairing keys)
    flash_safe_execute_core_init();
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
            next = end; // running late: carry on rather than try to catch up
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
    gpio_pull_up(PIN_NFT); // the driver only ever pulls this low
    pwm_setup();

    motor.i2c1_clear = i2c_bus_clear(PIN_SDA1, PIN_SCL1);
    motor.i2c1_baud = i2c_init(I2C_BUS, I2C1_HZ); // I2C1_HZ in config.h: the BH1750s share the bus and top out at 400k
    gpio_set_function(PIN_SDA1, GPIO_FUNC_I2C);
    gpio_set_function(PIN_SCL1, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_SDA1); // weak backup for boards without their own pull-ups
    gpio_pull_up(PIN_SCL1);

    motor.vbus = MOTOR_VBUS_START;
    motor.enc_jitter = -1; // no figure until a still second has been seen
    m.pi.kp = WHEEL_KP;
    m.pi.ki = WHEEL_KI;
    m.lambda = motor_lambda(MOTOR_KV);
    m.limits.ohms = MOTOR_OHMS;
    m.limits.max_amps = MOTOR_MAX_AMPS;
    m.limits.lambda = m.lambda;
    m.limits.vmax = MOTOR_VBUS_START / 1.732f * 0.95f;
    m.limits.max_watts = MOTOR_SUPPLY_V > 0.0f ? MOTOR_SUPPLY_MAX_W : 0.0f;
    m.limits.no_regen = MOTOR_SUPPLY_V > 0.0f && MOTOR_SUPPLY_NO_REGEN;

    bool encoder_ok = false;
    for (int i = 0; i < 5 && !encoder_ok; i++) { // the first transaction after power-up can fail
        if (i) sleep_ms(20);
        encoder_ok = encoder_setup() && read_raw_angle(&m.raw);
    }
    if (encoder_ok) motor.fault = FAULT_NONE; // a retry that worked clears an earlier "no magnet"
    m.last_raw = m.raw;
    m.have_angle = encoder_ok;
    motor.left_ok = light_setup(ADDR_BH_FRONT_LEFT);
    motor.right_ok = light_setup(ADDR_BH_FRONT_RIGHT);
    if (!encoder_ok) {
        motor.fault = motor.fault == FAULT_NONE ? FAULT_NO_ENCODER : motor.fault;
        motor.state = MOTOR_FAULT;
    }
    multicore_launch_core1(core1_main);
}

#endif // !WHEEL_N20
