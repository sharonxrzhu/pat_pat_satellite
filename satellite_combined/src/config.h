// Pins, addresses and tuning numbers for the sun-pointing satellite. AI-written, see README.md.
//
// Numbers marked ASSUMED come from the Studio simulator or a datasheet, not from the real satellite.
// Measure them on the bench and change them here (or live with the `set` serial command).
#pragma once

// --- Pico 2 W pins, matching the top-drawer perfboard (ece-satellite/boards/top-drawer) ----------
// I2C0 (core 0): MPU-6050, ADS1115, rear BH1750, OLED, bottom compass (GY-271: body angle on the stand)
#define PIN_SDA0 0
#define PIN_SCL0 1
// Pico ADC: each wing's load through its 10k guard (GP27/GP28), and the battery divider (GP26, only with
// VBAT_INA219 0). With WING_ADC_ADS1115 1 these pins are left alone and the nets go to its A0/A1/A3 instead.
#define PIN_ADC_BATTERY 26
#define PIN_ADC_WING_RIGHT 27
#define PIN_ADC_WING_LEFT 28
// I2C1 (core 1): wheel AS5600 under the motor, the two front BH1750s
#define PIN_SDA1 10
#define PIN_SCL1 11
// SimpleFOC Mini
#define PIN_IN1 2
#define PIN_IN2 3
#define PIN_IN3 4
#define PIN_EN 5
#define PIN_NFT 6 // low means the driver found a fault
#define PIN_MPU_INT 15 // wired, not used yet: the gyro is polled
// LED_ON / BUZZER_ON_AT_START 0 (2026-12-10, Nina: off for this build): the status LED and the buzzer start switched
// off. The Health page's switches (`part led on`, `part buzzer on`) still turn them on.
#define LED_ON_AT_START 0
#define BUZZER_ON_AT_START 0
#define PIN_TOUCH 9    // [combined] Xinrong's TTP223 touch sensor OUT (used in ours/face.c)
// Wing servos (MG90S): both on PWM slice 6, which the motor does not use. Their 5 V comes from the converter, not the Pico
#define PIN_SERVO_RIGHT 12
#define PIN_SERVO_LEFT 13
#define PIN_LED 8     // status LED D2, through 330 ohm
#define PIN_BUZZER 14 // active buzzer module BZ1, S pin
#define BUZZER_ON 1   // ASSUMED: the module sounds when S is high. Set 0 if it beeps all the time and stops on a beep
// Reset button SW1 pulls RUN low; no GPIO.

// --- Wi-Fi link to the ground station (link.c) --------------------------------------------------------
// Leave WIFI_SSID empty and the satellite makes its own network for the Mac to join. To have it join yours
// instead, put the name and password in satellite/wifi.local.cmake (see wifi.example.cmake; it stays out of git).
#ifndef WIFI_SSID
#define WIFI_SSID ""
#endif
#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD ""
#endif
#define WIFI_AP_SSID "PatPat-Sat"
#define WIFI_AP_PASSWORD "patpatsat" // WPA2 needs 8 or more characters
#define WIFI_HOSTNAME "patpat"
#define WIFI_AP_CHANNEL 1             // [combined] 2.4 GHz channel; try 6 or 11 if the remote drops
#define TELEMETRY_HZ 10              // `tele on` default; `tele on 20` for faster

// --- I2C addresses ---------------------------------------------------------------------------------
// Bus speeds. 400 kHz is the top for everything on them (MPU-6050, BH1750, SSD1306, QMC5883L; the
// AS5600 could do 1 MHz). Each breakout's own pull-ups make this work; drop to 100000 if reads fail with
// long wires or a board without pull-ups (the Pico's internal ones, ~50k, are too weak for 400 kHz).
#define I2C0_HZ 400000
#define I2C1_HZ 400000
#define ADDR_MPU 0x68
#define ADDR_BH_REAR 0x23
#define ADDR_OLED 0x3C
#define ADDR_ADS 0x48         // ADS1115, ADDR pin to GND
#define ADDR_INA219 0x40      // battery monitor, A0 and A1 open
#define ADDR_AS5600 0x36      // wheel encoder, on I2C1
// Bottom compass, a GY-271 on I2C0 in place of the lost bottom AS5600 (2026-12-07). GY-271 boards carry one of
// three chips; the firmware uses whichever answers.
// BODY_COMPASS 0: the final build does not use it. The firmware never talks to it, `status` says it is off, and
// `calbody`/`bodycal` refuse. Set to 1 to bring it back. The pointing never used it either way.
#define BODY_COMPASS 0
// REAR_LIGHT 0: no rear BH1750 in the build (Nina, 2026-12-10). It is never read, pointing gets 0 for it, so the
// sun behind reads as dark and the search turns the way the light was last seen going.
#define REAR_LIGHT 0
#define ADDR_QMC5883L 0x0D
#define ADDR_HMC5883L 0x1E
#define ADDR_QMC5883P 0x2C
// 2026-12-10, checked one at a time on the bench: the left sensor (green side) has ADDR open, the right one
// (orange side) has ADDR to 3V3
#define ADDR_BH_FRONT_RIGHT 0x5C // on I2C1
#define ADDR_BH_FRONT_LEFT 0x23  // on I2C1

// --- Signs. Check each one on the bench (README "Bring-up"), then flip what is wrong --------------
#define LIGHT_SIGN -1.0f // which way a positive light angle turns the body (pointing.h light_sign). -1: bench 2026-12-11,
                         // Follow the light turned away with +1 and follows with -1 (spin-calibration table of 12-10)
#define SUN_SIGN 1.0f   // +1 if a torch on the sensor called left reads a positive sun error (checked 2026-12-07: +1)
#define GYRO_SIGN -1.0f // +1 if turning the satellite anticlockwise from above reads positive. Measured 2026-12-07:
                        // clockwise read positive on this satellite, so -1
#define GYRO_SCALE 1.0764f // full hand turns against a marker read 335.3 and 333.6 deg for 360: this gyro reads 7 % low
// +1 if a positive wheel command turns the wheel anticlockwise seen from above (the body then turns clockwise).
// The 2204: measured 2026-12-07 by hand, the encoder counted down anticlockwise, so -1. The N20: +1, from the first
// angle steps on 2026-12-10, where -1 turned the body away from its target until the wheel hit its limit.
#define WHEEL_SIGN (WHEEL_N20 ? 1.0f : -1.0f)

// Bottom compass calibration. `calbody` measures it and prints a "BODYCAL ..." line; the ground station keeps that
// and sends it back each time it connects. To keep it with no station, paste the numbers after "BODYCAL v1" here:
// #define BODY_CAL_SAVED ax, ay, cx, cy, w00, w01, w11, sign, zero

// --- Motor -----------------------------------------------------------------------------------------
// Which wheel motor (2026-12-09, Nina: "no encoder, this motor and this driver").
// WHEEL_N20 1: an N20 brushed gear motor (720 rpm at its rated volts) on a DRV8833, run open loop with no encoder
//   (src/motor_n20.c). DRV8833 AIN1 = PIN_IN1 (GP2), AIN2 = PIN_IN2 (GP3), EEP/nSLEEP = PIN_EN (GP5, J1 open),
//   ULT (nFAULT, optional) = PIN_NFT (GP6). AOUT1/AOUT2 to the motor. VM straight from the 2S pack, NOT the 12 V
//   step-up: the DRV8833 takes 10.8 V at most. The wheel speed is estimated from the volts, not measured.
// WHEEL_N20 0: the 2204 gimbal BLDC on the SimpleFOC Mini with the AS5600 (src/motor.c), everything below.
#define WHEEL_N20 1
#define N20_RATED_V 6.0f      // ASSUMED: 6 V N20 (720 rpm at 6 V, as tested on the bench). Sets the speed model
// The most the N20 is driven with. Nina asked for 820 rpm (2026-12-10), which takes about 6.8 V: past the rated 6 V,
// so it runs warmer and wears faster. Back to N20_RATED_V to keep it within its rating.
#define N20_MAX_V 7.0f
#define N20_RATED_RPM 720.0f  // output shaft, no load, at N20_RATED_V
#define N20_START_V 1.2f      // below this the gearbox doesn't start turning (bench: 0.8 V sat still)
#define N20_SPINUP_S 0.2f     // ASSUMED: time constant of the speed estimate (wheel + flywheel)
#define N20_SUPPLY_V 0.0f     // > 0: the DRV8833 runs off a bench supply of this many volts, not the pack
#define POLE_PAIRS 7      // ASSUMED: 2204 with 14 poles. The startup alignment checks it
#define MOTOR_KV 260.0f    // listing value
#define MOTOR_OHMS 5.0f    // ASSUMED: measure phase to phase with a multimeter, then divide by 2
#define MOTOR_MAX_AMPS 2.0f
// Motor supply (2026-12-08). The SimpleFOC's DRV8313 wants 8-60 V and its undervoltage cutoff can sit anywhere from
// 6.3 to 8 V, so a 2S pack (8.4 V full, 6.6 V at cutoff) is under spec for the whole discharge. A Pololu U3V9F12
// step-up between the pack and the SimpleFOC holds it at 12 V. MOTOR_SUPPLY_V 0: the SimpleFOC runs straight off
// the pack again (vbus follows the pack, or a full pack while it isn't read).
#define MOTOR_SUPPLY_V 12.0f
// The U3V9F12 takes about 0.9 A in at most (Pololu's typical figure), so from a 2S pack near cutoff it gives about
// 5 W. The wheel loop keeps the motor's electrical power under this (0: no limit).
#define MOTOR_SUPPLY_MAX_W 4.0f
// A step-up can't take energy back: braking current would charge its 12 V output with nowhere to go. 1: the wheel
// loop never regenerates (it coasts instead, slowed by the bearings). 0 when the motor runs straight off the pack.
#define MOTOR_SUPPLY_NO_REGEN 1
// Volts the driver's PWM is scaled to
#define MOTOR_VBUS_START (MOTOR_SUPPLY_V > 0.0f ? MOTOR_SUPPLY_V : VBAT_NOMINAL)
#define ALIGN_VOLTS 2.0f   // ASSUMED: enough to pull the rotor round; raise it if alignment fails
#define WHEEL_KP 0.3f      // V per rad/s. The simulator uses 0.05, too slow to steer the body
#define WHEEL_KI 2.0f      // V per rad
#if WHEEL_N20
#define WHEEL_LIMIT_RPM 820.0f    // the N20 at about 6.8 V (N20_MAX_V); 720 rpm at its rated 6 V
#else
#define WHEEL_LIMIT_RPM 2000.0f   // pointing never asks for more than this
#endif
#define WHEEL_TRIP_RPM 2600.0f    // over this the motor is shut off
#define PWM_HZ 25000
#define FOC_PERIOD_US 200         // inner loop, 5 kHz
#define WHEEL_DIVIDER 5           // speed loop runs every 5th inner loop, 1 kHz
#define SENSOR_LATENCY_S 0.0003f  // ASSUMED: AS5600 filter plus the I2C read

// --- Battery ---------------------------------------------------------------------------------------
#define BATTERY_CELLS 2      // LiPo cells in series: 2 for the HRB 2S 2200 on the bench, 3 for a 3S pack
#define VBAT_NOMINAL (3.7f * BATTERY_CELLS)
#define VBAT_DIVIDER (122.0f / 22.0f) // 100k over 22k
#define VBAT_CUTOFF (3.3f * BATTERY_CELLS)
#define VBAT_PRESENT 5.0f  // under this there is no battery, only USB
// Battery reading (2026-12-08): an INA219 sits in the pack's + lead after the fuse and switch, before the split to
// the step-up and the buck, so it sees the pack's voltage and everything the satellite draws. VBAT_SENSE 1 turns on
// the low-battery cutoff, the refusal to run the motor on USB alone and the battery face.
// VBAT_SENSE 0: not read at all (the tired face comes from use instead), as before the INA219.
#define VBAT_SENSE 1
// 1: the INA219 (ADDR_INA219, I2C0) reads it. 0: the 100k/22k divider on GP26 (or ADS1115 A0 with WING_ADC_ADS1115 1).
#define VBAT_INA219 1
#define INA219_SHUNT_OHMS 0.1f // ASSUMED: the usual breakout's R100 shunt. Read yours; +/-3.2 A full scale with it
// [combined] Tiredness while VBAT_SENSE is 0: 0 fresh .. 100 worn out
#define TIRED_PER_PAT 5.0f    // each pat: tired after about 16 pats
#define TIRED_PER_RUN_S 1.0f  // per second the wheel runs: tired after about 80 s of turning
#define REST_AFTER_MS 5000    // resting starts after this long with no pats and the wheel off
#define REST_PER_S 2.0f       // then it recovers: tired to normal in about 20 s
#define TIRED_ON 80.0f        // tired face from here up
#define TIRED_OFF 40.0f       // normal face again once rested down to here
// [combined] Remote turning: after the stick is let go (or the remote is lost) the motor turns off once the
// wheel is under REMOTE_STOP_RPM and the body still for REMOTE_SETTLE_MS, or after REMOTE_IDLE_STOP_MS regardless
// [combined] REMOTE_ENABLE 0: Ashee's X15 remote is off for now (no UDP 5000/5001, its commands ignored). Turning
// comes from the ground station's Controller page instead (`turn <deg/s>`). Set 1 to bring the remote back.
#define REMOTE_ENABLE 0
#define TURN_HOLD_MS 1500 // `turn` not repeated for this long (page closed, link lost): the body holds still
#define REMOTE_STOP_RPM 150.0f
#define REMOTE_SETTLE_MS 2000
#define REMOTE_IDLE_STOP_MS 30000

// --- Satellite. ASSUMED: from the CAD and the simulator -------------------------------------------
#define BODY_INERTIA 1.24e-3f
#if WHEEL_N20
// MEASURED 2026-12-09 (bench kicks, gyro): the body turns about 0.035 rad/s per rad/s of N20 wheel change, so the
// wheel counts as 0.035 x the body. Value from the model fitted to those kicks (pointing tuning, n20 sim)
#define WHEEL_INERTIA 3.5e-5f
#else
#define WHEEL_INERTIA 1.71e-4f
#endif

// --- Sun pointing. Tuned against the simulated plant, not hardware --------------------------------
#define POINT_HZ 100
#define KI_RATE 2.0f           // 1/s^2
#if WHEEL_N20
// Bench-tuned 2026-12-10 over Bluetooth on the real satellite (angle mode, untethered): best run +20/-20/+45 deg
// ended 0.1/2.4/1.0 deg off, but a repeat swung 87 deg past and hit the safety stop, so not repeatable yet.
// Was KP_ANGLE 1.5, KP_RATE 10, MAX_RATE 1.0, KICK_RPM 800, lock 1.5/3 deg (tuned on the simulated plant)
#define KP_ANGLE 1.0f          // turn rate wanted per radian of error, 1/s
#define KP_RATE 20.0f          // body acceleration wanted per rad/s of rate error, 1/s
#define MAX_RATE 0.3f          // rad/s (0.5 until the wheel change, 2026-12-10)
#define SEARCH_RATE 0.3f       // rad/s, the same as MAX_RATE: faster flung the changed wheel (was 1.0)
#define POINT_RATCHET 1        // unload by winding the wheel to the far side, then kick across (pointing.h)
#define KICK_RPM 700.0f        // a stuck body gets a wheel step this big (pointing.h kick_rpm). Bench 2026-12-10:
                               // 600 rpm didn't move it, 700 moved it 1-4 deg, 800 swung it 175 deg. After the
                               // wheel change: 700 frees it, and it spins up to 270 deg/s at 800
#define LOCK_ENTER_DEG 3.0f    // close enough: stop correcting
#define LOCK_LEAVE_DEG 6.0f    // drifted away: correct again
#else
#define KP_ANGLE 1.5f          // turn rate wanted per radian of error, 1/s
#define KP_RATE 5.0f           // body acceleration wanted per rad/s of rate error, 1/s
#define MAX_RATE 0.6f          // rad/s
#define SEARCH_RATE 0.4f       // rad/s
#define POINT_RATCHET 0
#define KICK_RPM 0.0f          // the 2204's encoder loop turns slow pushes into torque: no kicks
#define LOCK_ENTER_DEG 1.5f    // close enough: stop correcting
#define LOCK_LEAVE_DEG 3.0f    // drifted away: correct again
#endif
#define BLEED_RATE (WHEEL_N20 ? 40.0f : 20.0f) // rad/s^2, top speed for slowing the wheel against bearing friction
#define DARK_LUX 80.0f         // ASSUMED: below this on every sensor there is no sun
#define AUTO_POINT 0           // 1 starts pointing by itself at power-on, with no laptop attached

// --- Eyes ------------------------------------------------------------------------------------------
#define STARTLED_RPM 1500.0f   // wheel faster than this: big round eyes
#define WORRIED_AFTER_MS 10000 // searching this long with no light found: worried eyes

// --- Solar wings ------------------------------------------------------------------------------------
// Each wing's two cells are in series (inner + to outer -) across a 47 ohm load, so the dimmer cell sets the current
// (about 2 V at most in full sun). The load's voltage is read through a 10k guard.
// WING_ADC_ADS1115 0 (2026-12-08, Nina: no ADS1115 in the build): the Pico ADC reads them, right wing GP27, left
// wing GP28, 12 bits over 3.3 V (about 0.8 mV a step, averaged over 32 samples).
// WING_ADC_ADS1115 1: an ADS1115 on I2C0 (0x48) reads them instead, right on A1, left on A3, 16 bits with its range
// picked per wing (down to 0.256 V full scale for dim light).
// SOLAR_SENSE 0: the wing voltages are not read (both read as 0), the wings do not track, and `point` leaves them
// where they are. `solar on|off` changes it until the next reset. `wing r|l <deg>` works either way.
#define WING_ADC_ADS1115 0
#define SOLAR_SENSE 1
#define WING_LOAD_OHMS 47.0f
#define SERVO_HZ 50
#define SERVO_CENTER_US 1500.0f   // ASSUMED: wing flat, as in the CAD. Check with `wing r 0`
#define SERVO_US_PER_DEG 10.0f    // ASSUMED: MG90S, about 900 us per 90 degrees. Check with `wing r 45`
#define WING_RIGHT_SIGN 1.0f      // flip so that positive turns each wing's cells upward
#define WING_LEFT_SIGN -1.0f      // the left servo is mirrored
#define WING_LIMIT_DEG 85.0f      // short of the servo's end stops, so it never stalls against them
#define WING_PERIOD_S 0.4f        // one tracking step per period
#define WING_SETTLE_S 0.25f       // ASSUMED: MG90S moves 12 degrees in about 0.1 s unloaded, so 0.25 s is generous
#define WING_SWEEP_STEP_DEG 15.0f // start-up sweep: about 5 s across the whole range
#define WING_START_STEP_DEG 6.0f
#define WING_MIN_STEP_DEG 1.0f
#define WING_MAX_STEP_DEG 12.0f
#define WING_DARK_UW 5.0f         // ASSUMED: about 0.3 mA into 47 ohm. Set it above the room with the bulb off
#define WING_NOISE 0.01f          // changes under 1 % count as no change
