# Satellite firmware

Keeps the satellite facing the bulb using the reaction wheel, for the Pico 2 W in the Studio build
(project `ece`, assembly "Final project"). Written in C on the Pico SDK.

**Nothing here has run on real hardware.** See "What has been tested".

**All of this code is AI-written** (Claude, 4 Nov 2026, from the request "write the firmware"). Cite it
and put it in the prompt log. See "Course notes" before handing any of it in.

## How it works

| | Core 1, `motor.c` | Core 0, `main.c` |
| --- | --- | --- |
| Rate | 5 kHz motor, 1 kHz wheel speed | 100 Hz |
| Bus | I2C1: wheel AS5600, two front light sensors | I2C0: gyro, rear light, OLED, bottom compass (GY-271); Pico ADC for the wings and battery; PWM to the wing servos; LED, buzzer |
| Job | Keep the wheel at the speed asked for | Work out what speed to ask for |

They are on separate cores because a bus can only be used by one core at a time, and the motor must never
wait for the OLED.

- **Finding the sun** (`sun_estimate`). The front sensors point 45° either side of the nose. Their
  difference over their sum, through `atan2`, gives the angle. The rear sensor reads room light while the
  bulb is in front, so it gets subtracted. If the rear sensor is brightest, the sun is behind. If all three
  are dim, it searches.
- **Steering** (`pointing_step`). Angle error sets the turn rate wanted, and the gyro says how far off that
  rate is. What the body gains, the wheel has to lose, so that becomes a wheel speed.
- **Stuck bearing.** While the gyro sees no movement, the push keeps growing until the body breaks free.
  Once it goes faster than asked, the push is dropped. So the bearing friction never has to be measured.
- **Unloading the wheel.** Once locked on, or when the wheel reaches its limit, the wheel slows gently enough
  that friction holds the body still and takes the momentum. It slows faster until the gyro sees slip, then
  backs off.
- **Motor** (`foc_math.c`). Field oriented control, aiming the field 90 electrical degrees ahead of the rotor.
  There is no current sensor, so the current limit is done with voltage.
- **Solar wings** (`wings.c`). The Pico's own ADC (no ADS1115 since 2026-12-07) reads both wings every 100 Hz
  step, right on GP27 and left on GP28, each the mean of 32 samples, and the battery (GP26) every tenth step.
  Each wing is the voltage across its 47 Ω load (0.8 mV a count, 3.3 V full scale), so dim light reads coarser
  than on the old ADS1115. Power is V² / 47 Ω. Each wing starts with a sweep across its whole ±85° in 15° steps (about 5 s), goes to the
  brightest spot, then steps a few degrees at a time: better keeps going, clearly worse (over 1 %) turns
  back with a smaller step. It ends up rocking a few degrees round the peak, which costs under 0.5 % of the
  power. Below `WING_DARK_UW` it holds still, and sweeps again when light comes back. The servos (GP12 right,
  GP13 left, 50 Hz) stay limp until told an angle, so the wings do not jump at power-on.
- **Body angle** (bottom compass, a GY-271 on I2C0, read every 20 ms). It replaced the lost bottom AS5600 on
  2026-12-07, on the same J18/J19 wires (VCC, GND, SCL, SDA; DRDY unused). It rides in the bottom of the frame and
  reads the field of the magnet on the stand's fixed axle, so it gives the satellite's angle on the stand. A
  GY-271 carries a QMC5883L (0x0D), HMC5883L (0x1E) or QMC5883P (0x2C); the firmware uses whichever answers, at
  +/- 8 gauss. The magnet must be far enough away not to max it out (the Ø4.26 x 2.11 mm one: about 18 mm).
  It needs a calibration: `calbody`, then turn the body slowly by hand a full turn and a bit. It fits an ellipse
  to the readings (src/compass.c), which cancels Earth's field, the steel nearby and the chip's tilt, and takes
  the direction from the gyro. The numbers are lost at power-off: the ground station keeps the last `BODYCAL`
  line and sends it back each time it connects, or paste them into `BODY_CAL_SAVED` in config.h. `status` and
  the log show the angle; the pointing does not use it.
- **LED and buzzer.** The status LED (GP8) blinks slowly when idle, fast on a fault or low battery, and stays
  on while locked on the sun. The buzzer (GP14) beeps at start, on a motor fault and when the battery runs
  low; `beep [ms]` sounds it by hand. If it beeps all the time and goes quiet on a beep, set `BUZZER_ON` to 0.
- **At startup** the motor turns its field once to learn its direction and check the pole count, then pulls
  onto zero to learn the angle offset. The wheel twitches for about 3 s. That is normal.

Motor shutoffs: AS5600 lost, no magnet, rotor did not move, wrong pole count, driver fault, over 2600 rpm,
stalled, main loop stopped, battery under 3.3 V per cell.

## Pins (top-drawer perfboard, ece-satellite/boards/top-drawer)

| Pico pin | GPIO | To |
| --- | --- | --- |
| 1, 2 | GP0, GP1 | I2C0 SDA, SCL: MPU-6050, rear BH1750 (J6), OLED (J5), bottom compass GY-271 (J18/J19) |
| 4-7, 9 | GP2-GP6 | SimpleFOC IN1, IN2, IN3, EN, nFT |
| 11 | GP8 | Status LED (D2, 330 Ω) |
| 14, 15 | GP10, GP11 | I2C1 SDA, SCL: wheel AS5600 (J7), front BH1750s (J8 right 0x23, J15 left 0x5C) |
| 16, 17 | GP12, GP13 | Servo right (J9), left (J10) |
| 19 | GP14 | Buzzer (BZ1, S) |
| 20 | GP15 | MPU-6050 INT (not used yet) |
| 30 | RUN | Reset button (SW1) |
| 31, 32, 34 | GP26, GP27, GP28 | ADC: battery divider (100k over 22k), right wing, left wing (each over 47 Ω, through 10k) |
| 36 | 3V3 | Every 3.3 V board |
| 39 | VSYS | 5 V from the converter (J1) through D1 |

No ADS1115 since 2026-12-07: the battery and wings are on the Pico ADC (GP26-GP28). On the breadboard stack the
jumpers are bb2 c3 to bb1 j10, bb2 g5 to bb1 j9, bb2 g8 to bb1 j7 (ece-satellite/boards/breadboard/guide).

## Build and flash

```bash
./build.sh
```

Hold BOOTSEL, plug in the Pico, and drag `build/satellite.uf2` onto the drive that appears.

```bash
test/run.sh
```

That runs the logic tests on the laptop. `build-test/test_logic 6` prints scenario 6 over time.

### Switched off for the final build (`src/config.h`)

| Switch | Now | What 0 means | To turn on |
| --- | --- | --- | --- |
| `BODY_COMPASS` | 0 | The bottom GY-271 is never talked to; `status` says it is off, `calbody`/`bodycal` refuse, its self-tests say SKIP | Set 1 and rebuild |
| `SOLAR_SENSE` | 0 | GP27/GP28 are not read, the wings read 0, `point` leaves the wings where they are and `wings on` refuses | `solar on` until the next reset, or set 1 and rebuild |

`wing r|l <deg>` moves the wings by hand either way. The wings go straight to the Pico ADC (GP27 right, GP28 left,
each across its 47 Ω load through a 10k guard): no ADS1115.

## Flashing over Wi-Fi

Once per Pico, over the USB cable (it wipes the flash and gives it two slots, A and B):

```bash
./flash_usb_first.sh
```

After that, with the Mac on the satellite's network (or the same Wi-Fi) and the wheel stopped:

```bash
./build.sh
python3 ../tools/flash_wifi.py --stop
```

The satellite writes the new build into the slot it is not running from, checks it twice (CRC as it arrives, and
again read back from flash), then reboots into it **on trial**. The new firmware keeps itself once it has run 5 s
with its radio up. If it crashes, hangs or never gets the radio going, the boot ROM's 16 s trial runs out and the
old firmware comes back by itself, so a bad build cannot strand the satellite out of reach. The boot ROM also
checks each build's hash, so a damaged copy is never started.

- `ota` (serial command) says which slot state it is in and the last update's result.
- The update is refused while the wheel runs; `--stop` sends `stop` first. While it comes in (about 10 s) other
  commands are refused, the servos go limp, and core 1 is parked for ~50 ms per 4 KB written.
- Drag-and-drop over USB still works after the first time: hold BOOTSEL and drop `build/satellite.uf2`.
- Without the A/B table (a Pico never run through `flash_usb_first.sh`) the update answers
  `ERR no A/B partition table` and nothing changes.

## Serial commands

Any serial monitor over USB, for example `screen /dev/tty.usbmodem* 115200`.

| Command | Does |
| --- | --- |
| `status` | Everything: mode, faults, sensors, loop timing |
| `wheel 300` | Runs the wheel at 300 rpm (needs the battery) |
| `point` | Starts sun pointing, and the wings tracking |
| `stop` | Motor off, the wheel coasts; the wings hold where they are |
| `wings on` / `wings off` | Wings track the light on their own / servos go limp. Needs `solar on` |
| `solar on` / `solar off` | Read the wing voltages (GP27/GP28) or not; off by default (`SOLAR_SENSE`) |
| `ota` | Wi-Fi flashing: ready, on trial or kept, and the last update's result |
| `wing r 30` / `wing l -20` | Holds one wing at an angle, 0 is flat |
| `clear` | Clears a fault |
| `log on` / `log off` | CSV at 10 Hz, for plots |
| `calgyro` | Measures gyro drift again, keep it still |
| `calbody` | Calibrates the body angle: stop first, then turn the body a full turn and a bit by hand. `calbody done` / `calbody stop` end it early |
| `calbody zero` | The body's angle here becomes 0 |
| `bodycal` / `bodycal <9 numbers>` | Prints / loads a calibration (the ground station sends it on connect) |
| `set kp_angle 2` | Changes a number until power-off. `set` alone lists them |
| `beep 200` | Buzzer on for 200 ms |
| `test` / `test all` / `test imu` | Self-tests (below). `test` alone lists them |
| `tele on 10` / `tele off` | `TEL {json}` lines at 10 Hz, for the ground station |
| `wifi` | Wi-Fi and Bluetooth: mode, address, signal, whether a ground station is connected |
| `ping` | Replies `pong <ms since boot>` |
| `mood happy` / `mood auto` | Holds the eyes in one mood to look at it; `auto` goes back to following the satellite |
| `screen on 4` / `screen off` | Sends the OLED's picture to the ground station 4 times a second (`EYES <base64>` lines) |

It does not start by itself at power-on. Set `AUTO_POINT` to 1 in `src/config.h` for the demo.

Every command also works over Bluetooth and Wi-Fi, from the ground station: the satellite's printouts go to all of
them.

## Bluetooth, Wi-Fi and the ground station

**Bluetooth** is the easy one: the satellite advertises as **PatPat** (Bluetooth LE, Nordic UART service), and
`python3 ground/station.py --ble` connects without the Mac leaving its own Wi-Fi. No pairing. About 10 m of range
and 10-20 kB/s, plenty for telemetry at 5 a second. It shares the radio with Wi-Fi; both run at once.

**Wi-Fi:**

The Pico 2 W makes its own network: **PatPat-Sat**, password `patpatsat`, at 192.168.4.1. Join it from the Mac and
run the ground station ([`../ground/README.md`](../ground/README.md)). It works anywhere, including where the
campus Wi-Fi won't let a Pico on.

To join a home network instead, copy `wifi.example.cmake` to `wifi.local.cmake` (git ignores it), fill in the name
and password, and build again. If it can't join within 20 s it falls back to its own network. Either way it
broadcasts `PATPAT <ip> 4242 free|busy` on UDP port 4243 once a second, so the ground station finds it.

| Port | What |
| --- | --- |
| TCP 4242 | Lines of text, the same as USB serial. One ground station at a time; a new one replaces the old |
| UDP 4243 | The beacon |

The radio (Wi-Fi and BTstack) is polled from the core 0 loop (`pico_cyw43_arch_lwip_poll`), so core 1's motor loop
is untouched.

## Eyes

The OLED shows two eyes (`src/eyes.c`). Their mood follows what the satellite is doing:

| Mood | When | Looks |
| --- | --- | --- |
| idle | resting | glances around every few seconds |
| search | pointing, no light yet | sweep side to side |
| worried | searching over 10 s (`WORRIED_AFTER_MS`) | lids slope down at the outer corners |
| turn | turning toward the light, or a manual wheel run | open, looking toward the light |
| happy | facing the light | smiling arches |
| startled | wheel over 1500 rpm (`STARTLED_RPM`) | big round eyes, no blinking |
| tired | battery low | half shut |
| fault | motor fault | crosses |

Shapes ease into each other over about 100 ms, the eyes blink every 2.5 to 5.5 s (sometimes twice), and the eye on the
side they look toward grows a little. `test/run.sh` draws every mood into `build-test/eyes.pgm`.

## Self-tests

`test all` checks every part that can be checked without moving anything, and prints one line each:
`TEST <name> PASS|FAIL|WARN|LOOK <what it saw>`. LOOK means the satellite can't tell by itself: watch or listen.

| Test | Checks |
| --- | --- |
| `i2c` | Who answers on I2C0: MPU-6050 0x68, rear BH1750 0x23, OLED 0x3C, bottom compass (0x0D, 0x1E or 0x2C) |
| `imu` | WHO_AM_I, the INT wire to GP15, then gyro drift and noise over 100 samples, kept still |
| `adc` | Battery voltage and both wings on the Pico ADC (over 3 V on a wing is flagged: two cells in series stay near 2 V) |
| `light` | All three BH1750s read and are in range |
| `enc` | Wheel AS5600: magnet found, not too weak or strong. Bottom compass: not maxed out, more than Earth's field, calibrated |
| `driver` | SimpleFOC nFT line and the motor loop's timing |
| `wifi` | Wi-Fi up, and Bluetooth advertising or connected |
| `oled`, `led`, `buzzer` | Shows white then a checkerboard, blinks 3 times, beeps 3 times (LOOK) |
| `servos` | **Moves.** Each wing 0, +30, -30, 0. Needs the motor stopped, wings limp and the battery |
| `wheel` | **Spins.** Aligns, runs 300 rpm, checks it holds within 25 %. Hold the satellite |

`servos` and `wheel` only run when asked by name, never in `test all`.

## Bring-up order

Do these in order, with the **wheel out of the way or the satellite held** until step 5. Each step tests one
thing, so a failure points at one cause.

0. **Any time:** `test all` gives a quick verdict on every part, and the ground station shows it as a table.
1. **Pico alone on USB.** `status` should print. Everything reads 0 in the `seen:` line, and the motor shows a
   fault. No crash means the build is good.
2. **Add I2C boards one at a time.** Each should flip to 1 in `seen:`. The OLED should show eyes; if upside
   down, change `0xA1, 0xC8` in `sensors.c` to `0xA0, 0xC0`.
3. **Check signs, motor off.** Run `status` after each and fix `src/config.h`:
   - Turn the satellite anticlockwise from above: gyro should read positive, otherwise flip `GYRO_SIGN`
     (this satellite: −1, and `GYRO_SCALE` 1.0764 from full turns against a marker).
   - Turn the wheel anticlockwise from above by hand: the wheel rpm should read positive, otherwise flip
     `WHEEL_SIGN` (this satellite: −1).
   - Torch on the left sensor: sun error should be positive, otherwise flip `SUN_SIGN`
     (this satellite: +1, checked with a torch on each sensor).
4. **Battery on, satellite resting.** `status` should read the true pack voltage (check with a multimeter).
5. **Motor, satellite held still.** `wheel 300`. It should twitch, then spin. `status` should say 7 pole
   pairs. `wheel 300` should spin the wheel anticlockwise from above (positive is anticlockwise everywhere). Look at `worst` in the motor loop line:
   it needs to stay under 200 us, with `late` near 0.
6. **Satellite free on its bearing.** `wheel 300`: the body should kick the other way. That is the whole
   principle working.
7. **Wings, motor off.** Power the servos (5 V), then `wing r 0` and `wing l 0`: both wings should sit flat,
   as in the CAD. If not, change `SERVO_CENTER_US`. `wing r 45` should tilt the right wing's cells up by 45°.
   If it goes the other way, flip `WING_RIGHT_SIGN`; if the angle is off, change `SERVO_US_PER_DEG`. The same
   for `wing l 45` and `WING_LEFT_SIGN`. Then bulb on, `wings on`, and `status`: each wing sweeps for about
   5 s, then tracks. Check the mV readings rise as a wing faces the bulb.
8. **`point`** with the bulb off to one side. Try `log on` and plot it.

## Numbers to measure

All in `src/config.h`, all currently guesses:

- Motor resistance. Measure phase to phase, divide by 2, set `MOTOR_OHMS`.
- Pole pairs. Alignment reports it, and a mismatch stops with a clear fault.
- `DARK_LUX`: set it above what the room reads with the bulb off.
- `WING_DARK_UW`: read `status` with the bulb off and set it above that (`set wing_dark 20` to try).
- `WING_NOISE`: watch the wing µW in `status` with everything still. If they jump more than 1 %, raise it
  (`set wing_noise 0.03`), or the wings will wander. LED bulbs flicker, which shows up here.
- Servo centre and scale: step 7 of the bring-up.
- Body and wheel inertia.
- Whether the bulb saturates the BH1750s. They top out near 54,600 lux. If the sensors sit at that value, the
  angle reads wrong, so move the bulb back.

## Take the seals out of the 608s

This is the biggest finding from the tests. With sealed bearings, every degree of turning costs a lot of wheel
speed: the wheel goes through about 1000 rpm for a 60° turn, against 140 rpm with the seals out. A sun moving
at 3°/s saturates sealed bearings in seconds, because the drag has to be paid for all the time the body turns.
With seals out it tracks 3°/s; sealed was only tested to 0.5°/s. That matters most for the orbit, which depends
on how fast the sun moves relative to the satellite.

## What has been tested

| Check | Result |
| --- | --- |
| Compiles for `pico2_w` (with Wi-Fi) and `pico`, no warnings | Yes |
| Ground station against a pretend satellite (`ground/fake_sat.py`) | Connects, telemetry, tests, page |
| Maths: duty cycles, encoder wrap, torque direction for any wiring order and mounting | 3980 checks pass |
| Closed loop: real firmware control code on the Studio physics | 15 scenarios, 5 noise seeds each, all pass |
| Eyes | Every mood, the easing and a blink rendered to a picture and looked at; also shown live on the ground station page from the pretend satellite |
| Sensor drivers, I2C, PWM, motor driver, multicore timing, Wi-Fi, self-tests | **Not tested. Needs hardware** |

Simulated results, from the same run the checks use (time is the last moment over 5° off):

| Scenario | Settled | Peak wheel |
| --- | --- | --- |
| Seals out, 60° | 2.7 s | 140 rpm |
| Seals out, -90° | 3.6 s | 184 rpm |
| Seals out, sun behind | 9.4 s | 447 rpm |
| Sealed, 60° | 3.6 s | 977 rpm |
| Sealed, sun behind | 21.3 s, wheel unloads partway | 1912 rpm |

These also passed with body inertia +50 % and -40 %, bearings 1.5× stiffer and 20× looser, and motor resistance
at half and double, with the firmware's numbers left alone.

The simulation leaves out wheel vibration reaching the gyro, gyro filter delay, wires dragging on the body,
sensor response that is not a clean cosine, and reflections off the dome. All of those will show up on the real
thing, so expect to retune. A pass here means the logic is sound on a model, and nothing more.

The wheel speed gains differ from the Studio simulator on purpose: `kp` 0.3 here, 0.05 there. At 0.05 the wheel
responds at about 2 rad/s, slower than the pointing loop, and the closed loop would not settle.

## Course notes

- The ECE 4760 repo says the student builds the code themselves from the course demos, in small steps, and the
  group writes code too. This firmware was written in one go on request. Check what the course allows before
  handing it in, and consider using it as a reference that you rebuild in stages.
- The report needs a prompt log for AI-generated code: words exchanged, plus additions, deletions and
  modifications. This folder is all new AI-written code.
- This firmware is for the Studio build. The proposals in `notes/final-project` describe a different design: a
  DC motor with a TB6612, a turntable with the AS5600 on a separate test stand Pico, a V of solar panels as the
  sun sensor and MPPT. Those are not in here; the Wi-Fi ground station is (`../ground`), but runs on the Mac. Nor are the proposal's tap
  detection or 12 mood faces: this has 5 moods.
