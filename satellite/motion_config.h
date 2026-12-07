// motion_config.h - every number you might need to change during bring-up.
// Run the satellite_hwtest firmware first; it tells you which of these are wrong.
#ifndef PATPAT_MOTION_CONFIG_H
#define PATPAT_MOTION_CONFIG_H

// ---- Directions (fix in software instead of rewiring) ----
// Convention everywhere: + = clockwise seen from ABOVE.
// hwtest: press 'w' -> the top must turn clockwise. If not, flip MOTOR_SIGN.
#define MOTOR_SIGN        (+1)
// hwtest: turn the top clockwise by hand -> "gz" must go positive. If not, flip.
// (-1 is right for an MPU6050 mounted chip-side UP: its +Z rotation is counter-clockwise.)
#define IMU_CW_SIGN       (-1)

// ---- Motor (TB6612FNG) ----
#define MOTOR_PWM_HZ      20000   // above hearing
#define DUTY_MAX          700     // permille. Cap so a bug can't fling the satellite.
#define DUTY_SLEW         40      // max change per 10 ms tick (0 -> 700 in ~0.2 s)

// ---- Rate controller: duty = sign*MIN + KFF*target + KP*err + integral ----
// Get MIN_DUTY and KFF from hwtest's 'k' sweep (duty -> measured deg/s table):
//   MIN_DUTY = lowest duty that keeps it turning; KFF = (duty slope) per deg/s.
#define MIN_DUTY          150     // permille, overcomes gearbox stiction
#define KFF               6.0f    // permille per deg/s
#define KP                8.0f    // permille per deg/s of error
#define KI                25.0f   // permille per (deg/s * s)
#define I_LIMIT           250.0f  // permille

// ---- Safety ----
#define STALL_DUTY        450     // pushing this hard ...
#define STALL_DPS         2.0f    // ... and turning slower than this ...
#define STALL_S           1.5f    // ... for this long = stalled -> SAFE
#define WRONG_WAY_DPS     8.0f    // turning the opposite way to the command ...
#define WRONG_WAY_S       1.0f    // ... for this long = a sign is flipped -> SAFE
#define OVERSPEED_DPS     120.0f  // far above PP_MAX_RATE (30 deg/s) -> SAFE
#define FAULT_HOLD_S      5.0f    // fault clears itself after this (back to IDLE)
#define YAW_LIMIT_DEG     0.0f    // 0 = spin forever. Set e.g. 170 if wires run
                                  // from base to top and must not wrap up.

// ---- Light sensor (one BH1750 on I2C1) ----
#define BH1750_ADDR       0x23    // ADDR pin unconnected/low. 0x5C if ADDR is tied to 3V3.
#define LUX_FULL          5000.0f // lux that counts as "full sun" for the face / energy
#define DARK_LUX          8.0f    // below this for 1 s = ECLIPSE (stop, sleep)
#define DARK_HYST_LUX     6.0f

// ---- AUTO: find the brightest direction with ONE sensor ----
// 1. SWEEP: turn a full 360 deg at SEARCH_DPS, remember the yaw where lux peaked.
// 2. TRACK: turn back to that yaw (gyro angle) and stop: HOLD.
// 3. HOLD: if lux drops below HOLD_DROP_FRAC of the best seen while holding, or
//    every HOLD_RECHECK_S, do a small local sweep (+-DITHER_DEG) and re-centre.
//    If the local sweep finds much less light, the lamp moved far: full sweep.
#define SEARCH_DPS        20.0f   // full sweep speed (360 deg in 18 s)
#define LIGHT_LAG_S       0.20f   // sensor integration + read delay, corrects the peak yaw
#define GOTO_KP           1.0f    // deg/s per deg of angle error
#define TRACK_MIN_DPS     5.0f
#define TRACK_MAX_DPS     25.0f
#define ARRIVE_DEG        3.0f
#define DITHER_DEG        25.0f
#define HOLD_DROP_FRAC    0.70f
#define HOLD_RECHECK_S    20.0f

// ---- Pats via the accelerometer ----
#define BUMP_G            0.35f   // |accel| deviates from 1 g by this = bump

// ---- Virtual energy ("hunger", 0..100) ----
#define ENERGY_START      70.0f
#define ENERGY_CHARGE     4.0f    // %/s in full light
#define ENERGY_IDLE_DRAIN 0.3f    // %/s always
#define ENERGY_MOTOR_DRAIN 2.0f   // %/s at full duty
#define ENERGY_LOW        20.0f   // below this the face looks tired

#endif
