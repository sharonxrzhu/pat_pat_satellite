// Pins, addresses and tuning numbers for the sun-pointing satellite. AI-written, see README.md.
//
// Numbers marked ASSUMED come from the Studio simulator or a datasheet, not from the real satellite.
// Measure them on the bench and change them here (or live with the `set` serial command).
#pragma once

// --- Pico 2 W pins, matching the top-drawer perfboard (ece-satellite/boards/top-drawer) ----------
// I2C0 (core 0): MPU-6050, rear BH1750, the two eye OLEDs, bottom compass (GY-271: body angle on the stand)
#define PIN_SDA0 0
#define PIN_SCL0 1
// Pico ADC: battery divider, and each wing's load through its 10k guard
#define PIN_ADC_BATTERY 26
#define PIN_ADC_WING_RIGHT 27
#define PIN_ADC_WING_LEFT 28
// I2C1 (core 1): only the wheel AS5600 under the motor. (v1's two front "ear" BH1750s are gone in v2)
#define PIN_SDA1 10
#define PIN_SCL1 11
// v2: two BH1750 (GY-302) at each wing tip, upper (0x23) and lower (0x5C), each wing on its own software I2C bus
// (core 0, bit-banged, 100 kHz). Pull-ups: the GY-302 boards' own (each has them); if the edges are slow on a scope,
// add 4.7k from SDA and SCL to 3V3. Free pins after this: GP7, GP20, GP21, GP22 (the eight-sensor draft's outer pairs).
#define PIN_WING_LEFT_SDA 16
#define PIN_WING_LEFT_SCL 17
#define PIN_WING_RIGHT_SDA 18
#define PIN_WING_RIGHT_SCL 19
#define WING_I2C_HZ 100000
// SimpleFOC Mini
#define PIN_IN1 2
#define PIN_IN2 3
#define PIN_IN3 4
#define PIN_EN 5
#define PIN_NFT 6 // low means the driver found a fault
#define PIN_MPU_INT 15 // wired, not used yet: the gyro is polled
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
// v2: two SSD1306 OLEDs, one eye each, both on I2C0. "Left" and "right" as you look at the satellite's face. The
// right one is moved to 0x3D with the address resistor on its back. Swap these two if the eyes come out crossed.
#define ADDR_OLED_LEFT 0x3C
#define ADDR_OLED_RIGHT 0x3D
// v2 portrait (2026-12-07): both screens stand on end, header pointing in toward the other eye (screens.c to_module()).
// If both eyes come out upside down, set this to 1: it turns both by 180 degrees. If only one is wrong, that module is
// fitted the other way round: turn it in the panel, or swap its two lines in to_module().
#ifndef SCREEN_ROT_FLIP // test/build_switches.sh builds both settings
#define SCREEN_ROT_FLIP 0
#endif
#define ADDR_AS5600 0x36      // wheel encoder, on I2C1
// Bottom compass, a GY-271 on I2C0 in place of the lost bottom AS5600 (2026-12-07). GY-271 boards carry one of
// three chips; the firmware uses whichever answers.
// BODY_COMPASS 1 (v2): read it, report the body's angle on the stand in `status`, telemetry and the Health page,
// and use it in `cal` to check the gyro's sign and scale. 0: the firmware never talks to it, `status` says it is off,
// `calbody`/`bodycal` refuse, and `cal` skips the gyro scale check. The pointing does not use it either way.
#ifndef BODY_COMPASS // test/build_switches.sh builds both settings of each switch
#define BODY_COMPASS 1
#endif
#define ADDR_QMC5883L 0x0D
#define ADDR_HMC5883L 0x1E
#define ADDR_QMC5883P 0x2C
// Wing light sensors, the same two addresses on each wing's bus
#define ADDR_BH_WING_UPPER 0x23 // ADDR pin low: the sensor tilted toward the wing's upper edge
#define ADDR_BH_WING_LOWER 0x5C // ADDR pin high: tilted toward the lower edge
// BH1750 measurement time, 31..254 (datasheet default 69). Lower reads brighter light before it saturates at 65535
// counts: 69 tops out near 54600 lux, 31 near 121000. ASSUMED: a halogen bulb at the dome's distance stays under it.
#define WING_BH_MTREG 69

// --- Signs. Check each one on the bench (README "Bring-up"), then flip what is wrong --------------
#define SUN_SIGN 1.0f   // +1 if a torch held out on the satellite's left (the left wing's side) reads a positive sun
                        // error. v1 checked its front pair 2026-12-07 (+1); v2's wing sensors are NOT checked yet
// v2: +1 if a torch above a wing's face (toward its upper edge) reads a positive tilt error for that wing in `status`.
// -1 if that wing's upper and lower sensors (0x23 / 0x5C) went on the other way round. NOT checked on hardware yet
#define WING_TILT_SIGN_RIGHT 1.0f
#define WING_TILT_SIGN_LEFT 1.0f
// v2: these three are the defaults. `cal` measures them (gyro against the bottom compass, wheel against the body's
// reaction) and saves them to flash; at power-on the saved ones replace these (calib.c). `cal show` prints both.
#define GYRO_SIGN_DEFAULT -1.0f // +1 if turning the satellite anticlockwise from above reads positive. Measured
                                // 2026-12-07: clockwise read positive on this satellite, so -1
#define GYRO_SCALE_DEFAULT 1.0764f // full hand turns against a marker read 335.3 and 333.6 deg for 360: 7 % low
#define WHEEL_SIGN_DEFAULT -1.0f // +1 if the encoder counts up when the wheel turns anticlockwise seen from above.
                                 // Measured 2026-12-07 by hand: anticlockwise counted down, so -1
// What the firmware uses: the defaults above, or what `cal` saved
extern float cal_gyro_sign, cal_gyro_scale, cal_wheel_sign;
#define GYRO_SIGN cal_gyro_sign
#define GYRO_SCALE cal_gyro_scale
#define WHEEL_SIGN cal_wheel_sign

// Bottom compass calibration. `calbody` measures it and prints a "BODYCAL ..." line; the ground station keeps that
// and sends it back each time it connects. To keep it with no station, paste the numbers after "BODYCAL v1" here:
// #define BODY_CAL_SAVED ax, ay, cx, cy, w00, w01, w11, sign, zero

// --- Motor -----------------------------------------------------------------------------------------
#define POLE_PAIRS 7       // ASSUMED: 2204 with 14 poles. The startup alignment checks it
#define MOTOR_KV 260.0f    // listing value
#define MOTOR_OHMS 5.0f    // ASSUMED: measure phase to phase with a multimeter, then divide by 2
#define MOTOR_MAX_AMPS 2.0f
#define ALIGN_VOLTS 2.0f   // ASSUMED: enough to pull the rotor round; raise it if alignment fails
#define WHEEL_KP 0.3f      // V per rad/s. The simulator uses 0.05, too slow to steer the body
#define WHEEL_KI 2.0f      // V per rad
#define WHEEL_LIMIT_RPM 2000.0f   // pointing never asks for more than this
#define WHEEL_TRIP_RPM 2600.0f    // over this the motor is shut off
#define PWM_HZ 25000
#define FOC_PERIOD_US 200         // inner loop, 5 kHz
#define WHEEL_DIVIDER 5           // speed loop runs every 5th inner loop, 1 kHz
#define SENSOR_LATENCY_S 0.0003f  // ASSUMED: AS5600 filter plus the I2C read

// --- Battery ---------------------------------------------------------------------------------------
#define BATTERY_CELLS 3      // LiPo cells in series. v2: Ovonic 3S 1300 (v1 bench pack was a 2S 2200)
#define VBAT_NOMINAL (3.7f * BATTERY_CELLS)
#define VBAT_DIVIDER (122.0f / 22.0f) // 100k over 22k: a full 3S pack (12.6 V) reads 2.27 V on GP26
#define VBAT_CUTOFF (3.3f * BATTERY_CELLS)
#define VBAT_PRESENT 5.0f  // under this there is no battery, only USB
// v2: the 100k/22k divider is back on GP26, so the battery is read: the motor needs a pack over VBAT_PRESENT, the
// cutoff (VBAT_CUTOFF, 9.9 V on 3S) stops it, and the motor's current limit uses the measured volts.
// 0: no divider (v1's final build). The motor then runs unread, assuming a full pack, and the tired face comes from
// use (TIRED_* below). Both settings build.
#ifndef VBAT_SENSE // test/build_switches.sh builds both settings of each switch
#define VBAT_SENSE 1
#endif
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
#ifndef REMOTE_ENABLE // test/build_switches.sh builds both settings of each switch
#define REMOTE_ENABLE 0
#endif
#define TURN_HOLD_MS 1500 // `turn` not repeated for this long (page closed, link lost): the body holds still
#define REMOTE_STOP_RPM 150.0f
#define REMOTE_SETTLE_MS 2000
#define REMOTE_IDLE_STOP_MS 30000

// --- Satellite. ASSUMED: from the CAD and the simulator -------------------------------------------
#define BODY_INERTIA 5.40e-3f // v2 CAD before the frame and skins (now 5.76e-3, ~1131 g); kept: the 10 ohm test case is on a knife edge (V2_REPORT). Measure it with `id inertia`
#define WHEEL_INERTIA 1.71e-4f

// --- Sun pointing. Tuned against the simulated plant, not hardware --------------------------------
#define POINT_HZ 100
#define KP_ANGLE 1.5f          // turn rate wanted per radian of error, 1/s
#define KP_RATE 5.0f           // body acceleration wanted per rad/s of rate error, 1/s
#define KI_RATE 2.0f           // 1/s^2
#define MAX_RATE 0.6f          // rad/s
#define SEARCH_RATE 0.4f       // rad/s
#define LOCK_ENTER_DEG 1.5f    // close enough: stop correcting
#define LOCK_LEAVE_DEG 3.0f    // drifted away: correct again
#define BLEED_RATE 20.0f       // rad/s^2, top speed for slowing the wheel against bearing friction
#define DARK_LUX 80.0f         // ASSUMED: below this on every sensor there is no sun
// v2 wing light sensors: two at each wing tip (see pointing.h for the maths)
#define HEAD_TILT_DEG 20.0f  // each normal tilted this far from the wing's face about the hinge: upper sensor toward
                             // the wing's upper edge, lower sensor toward its lower edge
#define HEAD_CANT_DEG 15.0f  // and both canted this far outward, toward their own wing tip: the left wing sees more of
                             // a light on the left at any distance, which gives the yaw
#define WING_YAW_GAIN 1.0f   // `set yaw_gain`: 1 is exact for a far light. A bulb close up reads the error bigger (host
                             // model, bulb 600 mm away: about 3x near zero), which turns faster; ASSUMED fine as it is.
                             // Lower it if the body overshoots under the real bulb
#define WING_SENSOR_DARK_LUX 40.0f // ASSUMED: a wing's two sensors (room light off) must add up to this to aim on them
#define WING_GAIN_MIN 0.5f   // `cal` equalises the four sensors under even light; a gain outside these is refused
#define WING_GAIN_MAX 2.0f   // (a covered or dirty sensor, or light that is not even)
#define WING_GAIN_AUTO_SPREAD 0.25f // plain `cal` (light not known to be even) takes gains only within +-25 %, about
                                    // the BH1750's own +-20 % sensitivity spread
#define AUTO_POINT 0           // 1 starts pointing by itself at power-on, with no laptop attached

// --- Eyes ------------------------------------------------------------------------------------------
#define STARTLED_RPM 1500.0f   // wheel faster than this: big round eyes
#define WORRIED_AFTER_MS 10000 // searching this long with no light found: worried eyes

// --- Calibration (`cal`, calib.c) and system ID (`id inertia`, `id drag`) -----------------------------------------
#define CAL_PULSE_RPM 300.0f    // the gentle wheel pulse: up to this and back. On the v2 body (5.2e-3 kg m^2) about
                                // 29 deg of body turn with seals out, 15 sealed (plant model; 150 was v1's)
#define CAL_PULSE_MS 300        // held this long at the top
#define CAL_STILL_NOISE_DPS 0.5f // gyro noise over this while "at rest": something is moving
#define ID_STEP_RPM 150.0f      // id inertia's wheel step. Body rate stays under the gyro's 250 deg/s range
#define ID_DRAG_RPM 200.0f      // id drag's wheel step, then the coast-down
#define ID_STILL_RAD_S 0.03f    // body slower than this counts as stopped (the bearing sticks)
#define ID_MAX_BODY_DPS 230.0f  // the body faster than this: abort, the gyro is about to saturate

// --- Virtual battery (vbatt.c): the wings' power charges a pretend battery, shown top right of the right eye -------
// ASSUMED, to be tuned under the bulb. The brief suggested 0.1 Wh, but two wings under a halogen bulb make tens of mW
// at most (2 V across 22 ohm is 180 mW a wing in full sun), so 0.1 Wh would take hours to fill. 2 mWh (7.2 J) fills
// in about 4 minutes at 30 mW, 2 minutes at 60 mW (what the 2S2P wings should give where 2S gave 30), and drains from
// full in an hour with the bulb off. `set vbatt_cap_j` and `set vbatt_load_w` change
// them live; `vbatt <pct>` sets the charge.
#define VBATT_CAPACITY_J 7.2f
#define VBATT_LOAD_W 0.002f      // modelled constant bus load
#define VBATT_START_PCT 50.0f    // at power-on
#define VBATT_TIRED_PCT 10.0f    // tired face under this...
#define VBATT_RESTED_PCT 25.0f   // ...until charged back to this
#define VBATT_ON_SCREEN 1        // draw the gauge over the face (`hud on|off`)

// --- Solar wings ------------------------------------------------------------------------------------
// Each wing's four AM-5412 cells are wired 2S2P (two series strings of two, the strings in parallel) across a 22 ohm
// load: the voltage stays where two in series put it (about 2 V at most in full sun, under the Pico ADC's 3.3 V full
// scale) while the current doubles. In each string the dimmer cell sets that string's current. Twice the current into
// a bit under half the old 47 ohm reads about the volts two cells on 47 ohm did, at about twice the power. The Pico
// reads the load's voltage through a 10k guard: right wing on GP27, left wing on GP28 (GP26 is the battery). Power is
// V squared over the load (up to 2^2 / 22 = 0.18 W a wing: a 1/2 W resistor).
// SOLAR_SENSE 1 (v2): both wings are wired and read from power-up. 0: the wing voltages are not read (GP27/GP28 left
// alone, both read as 0) until `solar on`; the virtual battery then gets nothing, and the wings' power fallback is off.
// `wing r|l <deg>` works either way.
#ifndef SOLAR_SENSE // test/build_switches.sh builds both settings of each switch
#define SOLAR_SENSE 1
#endif
#define WING_LOAD_OHMS 22.0f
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
#define WING_DARK_UW 10.0f        // ASSUMED: about 0.7 mA into 22 ohm (room light makes twice the power with 2S2P
                                  // than with two cells). Set it above the room with the bulb off
#define WING_NOISE 0.01f          // changes under 1 % count as no change
// v2: aiming each wing on its own two light sensors (the main way; the stepping above is the fallback)
#define WING_AIM_GAIN 0.6f        // fraction of the measured tilt error corrected each period
#define WING_AIM_PERIOD_S 0.1f    // average the error this long, then move
#define WING_AIM_DEADBAND_DEG 1.0f
#define WING_FALLBACK_S 1.0f      // sensors unusable this long while the cells make power: track on power instead
