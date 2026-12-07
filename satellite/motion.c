// motion.c - turntable motion control (replaces motion_mock.c).
//
// Every 10 ms (called from the satellite control thread on core 0):
//   1. read the gyro + accelerometer (imu.c) and the BH1750 light sensor (light.c)
//   2. pick a target speed: the remote's rate in MANUAL/NUDGE/DANCE, the sun
//      tracker's in AUTO, zero otherwise
//   3. speed loop: duty = feed-forward + PI on (target - measured gyro rate)
//   4. safety: stall, wrong-way (a flipped sign) and overspeed -> motor off
//
// No gyro? The speed loop drops to feed-forward only (open loop) and keeps working.
#include "motion.h"
#include "motion_config.h"
#include "motor.h"
#include "imu.h"
#include "light.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "pico/stdlib.h"

static motion_status_t st;
static float    integ, duty_f;
static uint64_t last_us, fault_at_us;
static float    stall_s, wrong_s, over_s;

// sun tracker (one sensor: sweep, go to the peak, hold, re-check)
typedef enum { AFTER_HOLD, AFTER_LOCAL_SWEEP } after_t;
static float    sweep_start, sweep_len, sweep_dir, sweep_speed;
static float    goto_yaw, hold_ref, local_ref;
static bool     local_sweep;
static after_t  after_goto;
static uint64_t hold_since_us, dark_since_us;

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static float signf(float v) { return v > 0 ? 1.0f : (v < 0 ? -1.0f : 0.0f); }

const char *motion_sun_name(sun_state_t s) {
    switch (s) {
    case SUN_SWEEP:   return "SWEEP";
    case SUN_TRACK:   return "TRACK";
    case SUN_HOLD:    return "HOLD";
    case SUN_ECLIPSE: return "ECLIPSE";
    default:          return "-";
    }
}

void motion_init(void) {
    motor_init();
    motor_brake();
    bool ok = imu_init();                 // also starts the I2C1 bus
    light_init();
    printf("motion: MPU6050 %s (WHO_AM_I=0x%02x)\n", ok ? "found" : "NOT FOUND - speed loop runs open-loop",
           imu_who_am_i());
    printf("motion: BH1750 light sensor %s\n", light_ok() ? "found" : "NOT FOUND - AUTO will not move");
    st.energy = ENERGY_START;
    st.sun = SUN_OFF;
}

static void trip(const char *why, uint64_t now) {
    if (st.fault) return;
    st.fault = true;
    st.fault_why = why;
    fault_at_us = now;
    motor_coast();
    integ = 0; duty_f = 0;
    printf("motion: FAULT %s (rate=%.1f target=%.1f duty=%d) -> motor off for %.0f s\n",
           why, st.rate_dps, st.target_dps, st.duty, (double)FAULT_HOLD_S);
}

// ---------------------------------------------------------------- AUTO
static float wrap180(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static void sweep_begin(float len, float speed, bool local) {
    st.sun = SUN_SWEEP;
    sweep_start = st.yaw_deg;
    sweep_len = len;
    sweep_dir = 1.0f;
    sweep_speed = speed;
    local_sweep = local;
    st.peak_lux = -1.0f;
}

static void goto_begin(float yaw, after_t then) {
    st.sun = SUN_TRACK;
    goto_yaw = yaw;
    after_goto = then;
}

static void hold_begin(uint64_t now) {
    st.sun = SUN_HOLD;
    hold_ref = st.lux;
    hold_since_us = now;
}

// Local check around the current heading: back up DITHER_DEG, then sweep 2x that.
static void local_check(void) {
    local_ref = hold_ref;
    goto_begin(st.yaw_deg - DITHER_DEG, AFTER_LOCAL_SWEEP);
}

// Returns the target speed in deg/s. `fresh`: a new light reading arrived this tick.
static float sun_step(uint64_t now, bool fresh) {
    float lux = st.lux;
    st.sun_err = 0;

    if (!st.light_ok) { st.sun = SUN_OFF; return 0; }     // no sensor: stay put

    // Darkness (1 s debounce) -> ECLIPSE from any state.
    if (st.sun != SUN_ECLIPSE) {
        if (lux < DARK_LUX) {
            if (!dark_since_us) dark_since_us = now;
            if (now - dark_since_us > 1000000) { st.sun = SUN_ECLIPSE; return 0; }
        } else {
            dark_since_us = 0;
        }
    }

    switch (st.sun) {
    case SUN_OFF:                                          // just entered AUTO
        if (lux < DARK_LUX) st.sun = SUN_ECLIPSE;
        else sweep_begin(360.0f, SEARCH_DPS, false);
        return 0;

    case SUN_ECLIPSE:
        if (lux > DARK_LUX + DARK_HYST_LUX) { dark_since_us = 0; sweep_begin(360.0f, SEARCH_DPS, false); }
        return 0;

    case SUN_SWEEP:
        if (fresh && lux > st.peak_lux) {
            st.peak_lux = lux;
            // The reading describes where we pointed ~LIGHT_LAG_S ago.
            st.sun_err = 0;
            goto_yaw = st.yaw_deg - sweep_dir * sweep_speed * LIGHT_LAG_S;
        }
        if (fabsf(st.yaw_deg - sweep_start) >= sweep_len) {
            if (local_sweep && st.peak_lux < HOLD_DROP_FRAC * local_ref) {
                sweep_begin(360.0f, SEARCH_DPS, false);    // light moved far: look everywhere
                return SEARCH_DPS;
            }
            goto_begin(goto_yaw, AFTER_HOLD);
            return 0;
        }
        return sweep_dir * sweep_speed;

    case SUN_TRACK: {
        float e = wrap180(goto_yaw - st.yaw_deg);
        st.sun_err = clampf(e / 90.0f, -1.0f, 1.0f);
        if (fabsf(e) < ARRIVE_DEG) {
            if (after_goto == AFTER_LOCAL_SWEEP) sweep_begin(2.0f * DITHER_DEG, SEARCH_DPS * 0.5f, true);
            else hold_begin(now);
            return 0;
        }
        float r = GOTO_KP * e;
        if (fabsf(r) < TRACK_MIN_DPS) r = TRACK_MIN_DPS * signf(e);
        return clampf(r, -TRACK_MAX_DPS, TRACK_MAX_DPS);
    }

    case SUN_HOLD:
        if (fresh && lux > hold_ref) hold_ref = lux;
        if ((fresh && lux < HOLD_DROP_FRAC * hold_ref) ||
            (now - hold_since_us) / 1e6f > HOLD_RECHECK_S)
            local_check();
        return 0;

    default:
        return 0;
    }
}

// ---------------------------------------------------------------- main loop
void motion_update(pp_mode_t mode, int16_t rate_cdps) {
    uint64_t now = time_us_64();
    float dt = last_us ? (now - last_us) / 1e6f : 0.01f;
    dt = clampf(dt, 0.001f, 0.05f);
    last_us = now;

    // ---- sense
    imu_update(motor_duty() == 0, now);
    bool fresh = light_update(now);
    st.imu_ok   = imu_ok();
    st.rate_dps = st.imu_ok ? imu_rate_cw() : 0.0f;
    st.accel_g  = imu_accel_g();
    // Heading: gyro if we have one, otherwise assume we turn at the commanded speed.
    st.yaw_deg += (st.imu_ok ? st.rate_dps : st.target_dps) * dt;
    st.light_ok = light_ok();
    st.lux      = light_lux();
    st.light_level = light_level();

    uint32_t now_ms = (uint32_t)(now / 1000);
    if (st.imu_ok && fabsf(st.accel_g - 1.0f) > BUMP_G && now_ms - st.last_bump_ms > 400) {
        st.bumps++;
        st.last_bump_ms = now_ms;
    }

    // ---- virtual energy: light charges it, idling and the motor drain it
    // (frozen while the light sensor is missing, so the face doesn't go tired for no reason)
    if (st.light_ok) st.energy += dt * (ENERGY_CHARGE * clampf(st.light_level, 0, 1) - ENERGY_IDLE_DRAIN
                       - ENERGY_MOTOR_DRAIN * fabsf((float)st.duty) / 1000.0f);
    st.energy = clampf(st.energy, 0, 100);

    // ---- fault hold
    if (st.fault) {
        motor_coast();
        st.duty = 0; st.target_dps = 0;
        if ((now - fault_at_us) / 1e6f >= FAULT_HOLD_S) {
            st.fault = false;
            st.fault_why = NULL;
            stall_s = wrong_s = over_s = 0;
            printf("motion: fault cleared\n");
        }
        return;
    }

    // ---- target
    float target = 0;
    if (mode == MODE_MANUAL || mode == MODE_NUDGE || mode == MODE_DANCE) {
        target = rate_cdps / 100.0f;
        st.sun = SUN_OFF;
        st.sun_err = 0;
    } else if (mode == MODE_AUTO) {
        target = sun_step(now, fresh);
    } else {
        st.sun = SUN_OFF;
        st.sun_err = 0;
    }
    if (YAW_LIMIT_DEG > 0 && ((st.yaw_deg > YAW_LIMIT_DEG && target > 0) ||
                              (st.yaw_deg < -YAW_LIMIT_DEG && target < 0)))
        target = 0;
    st.target_dps = target;

    if (mode == MODE_SAFE) {
        motor_coast();
        integ = duty_f = 0; st.duty = 0;
        return;
    }
    if (target == 0) {
        motor_brake();                       // IDLE / HOLD: stop and hold position
        integ = duty_f = 0; st.duty = 0;
        stall_s = wrong_s = 0;
        if (st.imu_ok && fabsf(st.rate_dps) > OVERSPEED_DPS) trip("OVERSPEED while braking", now);
        return;
    }

    // ---- speed loop
    float u = signf(target) * MIN_DUTY + KFF * target;
    if (st.imu_ok) {
        float err = target - st.rate_dps;
        integ = clampf(integ + KI * err * dt, -I_LIMIT, I_LIMIT);
        u += KP * err + integ;
    }
    u = clampf(u, -DUTY_MAX, DUTY_MAX);
    duty_f += clampf(u - duty_f, -DUTY_SLEW, DUTY_SLEW);
    st.duty = (int16_t)duty_f;
    motor_set(st.duty);

    // ---- safety (needs the gyro)
    if (!st.imu_ok) return;
    float a = fabsf(st.rate_dps);
    stall_s = (abs(st.duty) >= STALL_DUTY && a < STALL_DPS) ? stall_s + dt : 0;
    wrong_s = (st.rate_dps * target < 0 && a > WRONG_WAY_DPS) ? wrong_s + dt : 0;
    over_s  = (a > OVERSPEED_DPS) ? over_s + dt : 0;
    if (stall_s > STALL_S)          trip("STALL (jammed? battery flat? check MIN_DUTY)", now);
    else if (wrong_s > WRONG_WAY_S) trip("WRONG WAY (flip MOTOR_SIGN or IMU_CW_SIGN)", now);
    else if (over_s > 0.3f)         trip("OVERSPEED", now);
}

bool motion_fault(void) { return st.fault; }

void motion_get_status(motion_status_t *out) { *out = st; }
