# Combined satellite firmware

One firmware for the real satellite: **Nina's hardware and firmware**, plus **Ashee's X15 remote receiver** and **Xinrong's face and touch reactions**. This branch (`v2`) is the build for the v2 hardware; what changed from v1 is in the next section.

| Part | From | Where |
| --- | --- | --- |
| Reaction wheel (FOC motor, AS5600), MPU-6050, sun pointing from the wing light sensors, solar wings and battery on the Pico ADC, bottom compass, buzzer, LED, self-tests, Wi-Fi/BLE ground-station link | Nina, [ninaa26/pat-pat-satellite](https://github.com/ninaa26/pat-pat-satellite) at `cab699b`, brought up to date on `ninas-branch`, then v2 | `src/` (see "Changes to Nina's files") |
| X15 remote receiver: UDP 5000 commands, ownership, 300 ms stop timeout, dance, ACK + telemetry on 5001 | Ashee | `ours/remote_link.c`, `../satellite/control.c`, `../common/protocol.c` |
| Stick → wheel speed (Nina's rate-loop maths, driven by the stick instead of the sun) | Ashee, from Nina's `pointing.c` | `ours/drive.c` |
| Face, touch reactions, arm gestures | Xinrong, from `emotion.c` | `ours/face.c` |

Nina's original README is in [`README_nina.md`](README_nina.md): her serial commands, bring-up order and self-tests still apply, but **its pin table and light sensors are v1's**: use the v2 pin table below.

## v2 (2026-12-07)

Written with Nina away: every decision made without her is listed under "Assumptions and decisions". **None of v2
has run on hardware.** Host tests: `zsh test/run.sh` (8768 checks in `test_logic`, 22 in `test_compass`, all
passing). Firmware: `zsh build.sh` (no warnings); `zsh test/build_switches.sh` builds each feature switch both ways
(no warnings).

### v2 pins (Pico 2 W)

| GPIO | What | Bus / notes |
| --- | --- | --- |
| GP0 / GP1 | I2C0 SDA / SCL, 400 kHz | MPU-6050 0x68, rear BH1750 0x23, **left eye OLED 0x3C**, **right eye OLED 0x3D**, bottom compass (GY-271: 0x0D, 0x1E or 0x2C) |
| GP2, GP3, GP4 | SimpleFOC Mini IN1, IN2, IN3 | PWM |
| GP5 | SimpleFOC EN | |
| GP6 | SimpleFOC nFT | low = driver fault |
| **GP7** | **Right wing, outer pair: SCL** | software I2C, 100 kHz |
| GP8 | Status LED (D2) | |
| GP9 | Touch pad (TTP223) OUT | |
| GP10 / GP11 | I2C1 SDA / SCL, 400 kHz (core 1) | wheel AS5600 0x36 only (v1's front "ear" BH1750s are gone) |
| GP12 / GP13 | Wing servos, right / left | 50 Hz |
| GP14 | Buzzer | |
| GP15 | MPU-6050 INT | wired, unused (the gyro is polled) |
| **GP16 / GP17** | **Left wing, inner pair: SDA / SCL** | software I2C, 100 kHz: upper (UI) 0x23, lower (DI) 0x5C |
| **GP18 / GP19** | **Right wing, inner pair: SDA / SCL** | software I2C, 100 kHz: upper 0x23, lower 0x5C |
| **GP20 / GP21** | **Left wing, outer pair: SDA / SCL** | software I2C, 100 kHz: upper (UO) 0x23, lower (DO) 0x5C |
| **GP22** | **Right wing, outer pair: SDA** | (its SCL is GP7) |
| GP26 | Battery divider (100k / 22k), ADC0 | `VBAT_SENSE 1`: read again |
| GP27 / GP28 | Right / left wing cells, ADC1 / ADC2 | 2 AM-5412 in series across 47 Ω, through a 10k guard; `SOLAR_SENSE 1` |

No GPIO is left free. Pull-ups on the four wing buses: the GY-302 boards' own. If the edges look slow on a scope
(or `test i2c` warns a wing bus was held low), add 4.7k from SDA and SCL to 3V3 on that bus.

### What changed from v1

| | v1 (`ninas-branch`) | v2 |
| --- | --- | --- |
| Battery | 2S, not measured (`VBAT_SENSE 0`) | **3S** (`BATTERY_CELLS 3`, cutoff 9.9 V), divider back on GP26 (`VBAT_SENSE 1`): the motor, `point` and the moving tests need a pack over 5 V |
| Sun sensing | Two front "ear" BH1750s on I2C1 + rear | **Eight BH1750s, a 4-quadrant strip at each wing tip** (upper/lower tilted ±20° about the hinge, inner/outer canted ±15°), four software I2C buses, + the rear one. Each wing fits the light's direction to its own sensors; yaw from both wings |
| Wings | Hill-climb on panel power (off: `SOLAR_SENSE 0`) | Each wing **aims on its own strip** (tilt error from upper vs lower); falls back to the power hill-climb when it has no whole pair left. `SOLAR_SENSE 1` |
| Bottom compass | Off (`BODY_COMPASS 0`) | **On**: body angle in `status`, telemetry and the Health page; `cal` checks the gyro against it |
| Screen | One SSD1306 | **Two, one eye each** (0x3C left, 0x3D right). Both faces are split across them (`src/screens.c`) |
| Battery face | Tiredness score | A **virtual battery** the wings charge (`vbatt`), gauge top right of the right eye; tired face when it runs low |
| Calibration | `GYRO_SIGN`, `GYRO_SCALE`, `WHEEL_SIGN` hard-coded | **`cal`** measures them (and the gyro bias, the compass fit, the eight light sensors' gains) and **saves them in flash**; "CAL NEEDED" blinks on the left eye until it has run |
| System ID | none | **`id inertia`**, **`id drag`** measure the body's inertia and the stand's bearing drag |
| Body inertia | 1.24e-3 kg m² (Studio) | **5.21e-3 kg m²** (v2 CAD, ~1003 g turning; check with `id inertia`) |
| Self-tests | | `test phases` (steps the field round one turn: finds a dead motor phase), wing bus and eight light checks, both screens |

Feature switches (each `#ifndef` in `config.h`, so `cmake -DPP_DEFINES="VBAT_SENSE=0"` overrides them; all build both
ways): `VBAT_SENSE 1`, `SOLAR_SENSE 1`, `BODY_COMPASS 1`, `REMOTE_ENABLE 0`.

### New and changed commands

| Command | Does |
| --- | --- |
| `cal` | Battery on, body free on the stand. Gyro bias (2 s still), compass check, the lights (and their gains, if the light looks even), motor line-up, a wheel pulse to 300 rpm and back: the gyro's sign and scale against the compass, the wheel's sign against the body's turn. Saves to flash. Prints a table and `TEST` lines |
| `cal still` | The checks that move nothing (runs by itself at the first power-on with nothing saved; does not save) |
| `cal gains` | Equalise the eight wing sensors: lay a sheet of paper over each strip (even light), then run it. Saved |
| `cal show`, `cal save`, `cal forget` | Show what is in use; save now; erase the record (back to `config.h`, CAL NEEDED) |
| `id inertia` | A wheel step to 150 rpm and back; fits the body's inertia and the drag together from the momentum balance |
| `id drag` | A wheel step to 200 rpm, then the body's coast-down; fits constant + speed-proportional drag |
| `vbatt [pct]` | Show the virtual battery, or set its charge |
| `hud on\|off` | The battery gauge on the right eye |
| `test phases` | Steps the field round one electrical turn each way, watching the encoder: a dead phase shows as a stall |
| `status` | Now also: the eight wing sensors (UI DI UO DO per wing, `--` = not reading), the sun estimate (which wings gave the yaw, each wing's tilt), the virtual battery, the calibration, both screens |

### How the sun is found (`src/pointing.c`)

Each wing's strip is a 4-quadrant coarse sun sensor. In the wing's frame (f its face normal, e toward its upper
edge, o toward its tip) the sensors' normals are `cos15 (cos20 f ± sin20 e) ± sin15 o`. With room light taken off
(the dimmest of all nine sensors), a bulb seen by a cosine gives `(U−D)/(U+D) = tan(tilt error)·tan20` and
`(O−I)/(O+I) = (Lo/Lf)·tan15/cos20`. The firmware does the general version: a least-squares fit of the light's
direction to whichever sensors read (three or more; exact for a cosine response, and a sensor dropping out costs
accuracy, not the answer). The wing's tilt error is read off in its own frame; its yaw comes from turning that
direction into the body frame with the wing's servo angle; the body's yaw error is the light-weighted mean of both
wings'. With no wing able to fit (each down to one pair), the two wings' sensors are fitted together in the body
frame; with fewer than three sensors, a rough weighted mean gives the sign. `cal` gains go in first: a sensor
reading 10 % high would otherwise be a few degrees of error.

### Assumptions and decisions (made without Nina)

Hardware and geometry:

- **The strip's normals are built tilt-then-cant** (the formula above). A print that leans the other way round
  (tilt about the hinge, then turn about the wing's vertical) still steers right: the host test with that order
  reads yaw within 15 % + 1.5° and tilt within 3°.
- **The columns' 16 mm offset along the wing (x 163.7 and 179.7 mm) is ignored**: the bulb is far enough that the
  parallax is well under a degree.
- **Left wing = right wing turned 180° about the front axis; sensors are named by where they really are** on each
  wing (upper = toward that wing's upper edge, outer = toward its tip). If the strips are identical boards with the
  same address straps, the left wing's 0x23 sensors end up physically *lower*: then set `WING_TILT_SIGN_LEFT -1`.
  `WING_INNER_SIGN -1` swaps inner and outer if the plugs went on the other way.
- **Signs not checked on hardware:** `SUN_SIGN` (a torch on the left must read + yaw error), `WING_TILT_SIGN_RIGHT`
  / `_LEFT` (a torch above a wing's face must read + tilt), `WING_INNER_SIGN`. `SUN_SIGN −1` now means the strips
  are on the other wing's buses: each wing's readings come from the other buses with its own servo angle. (The v2
  draft also swapped the tilts back afterwards, which would have steered each wing on the other wing's light: fixed.)
- **Wing face normal points at the nose with the servo at 0, + = cells up**; the yaw transform uses the servo
  angle the firmware commanded, not a measured one.
- **The rear BH1750 faces straight back**, level.
- BH1750s in low-resolution continuous mode, `WING_BH_MTREG 69` (saturates near 54 600 lux; assumed the bulb stays
  under it). Two wing sensors are read per 10 ms tick on different buses, so each of the eight refreshes at 25 Hz.
- **Dropouts:** a wing aims on its own strip while it has a whole pair (both sensors on one bus); with less it
  tracks on panel power. `point` needs at least 3 wing sensors reading anywhere and stops if they drop under 3 for
  0.2 s. A single pair's tilt is exact only square-on in yaw (25° off costs about 2°). Past about 105° to the side
  no wing sensor sees the bulb (the outer ones lean only 15° out), so the search turns anticlockwise by default.
- **Gains:** plain `cal` takes gains only within ±25 % (about a BH1750's own spread), because it cannot know the
  light is even; `cal gains` (paper over the strips) takes 0.5–2. Saved with the rest (record version 2).
- **Divider tapped after the power switch**: switched off reads as "no battery".
- **Body inertia 5.21e-3 kg m² from the CAD.** The test plant uses it too; its bearing drag is still v1's Studio
  numbers (4 mN m sealed, 0.8 with the seals out). With 4× the inertia the `cal` pulse went from 150 to 300 rpm so
  the body still turns enough (plant: 15° sealed, 29° seals out); `cal`'s gyro scale needs at least 15° of turn
  and otherwise keeps the old scale with a WARN.

Screens:

- **"Left" and "right" eye are as you look at the face.** Crossed? Swap `ADDR_OLED_LEFT` / `ADDR_OLED_RIGHT`.
- **The face is split, not redrawn:** both faces still draw one 128 × 64 two-eye frame; `screens_split()` cuts it at
  the empty column nearest the middle (it follows the gap as the eyes glance) and moves each eye 24 columns toward
  its screen's middle. Checked on the host for every mood of Nina's eyes (no pixel lost, each eye centred within a
  column). **Xinrong's face is not host-tested** (it needs the Pico); its eyes have a 10-column gap, which the split
  needs.
- **I2C0 time:** each tick sends at most 128 bytes of *changed* columns over both screens (the same wire time one
  full page took before); a new frame is drawn every 80 ms once the last one is out, else at most every 250 ms. Idle
  eyes cost about 34 bytes a frame, so it stays at 12 frames a second unless the whole face changes.
- **The battery gauge sits top right of the right eye; "CAL NEEDED" blinks top left of the left eye.**

Virtual battery and the rest:

- **Virtual battery 7.2 J with a 2 mW load** (`VBATT_*`), not a real 0.1 Wh: at the wings' few hundred µW a real
  size would take hours to move. Starts at 50 %. Tired face under 10 % until charged back to 25 %; the remote's
  energy figure is the lower of the real and virtual battery.
- **Calibration record at flash 0x3FC000** (one sector, clear of the A/B slots, the Bluetooth bank and the last
  sector). `flash_usb_first.sh` (`picotool erase -a`) wipes it, so the satellite asks for `cal` again.
- The ground station sends its saved compass fit (`bodycal`) on connect; that replaces the flash copy until the
  next power-off.
- `cal` derives the compass's turn direction from `calbody`, which ran with the `GYRO_SIGN` of its time.
- `id inertia` / `id drag` use `cal`'s signs (WARN if `cal` has not run).
- Telemetry keeps v1's keys where it can: `lux` is now [left wing mean, right wing mean, rear], `seen.left` /
  `seen.right` mean that wing has a whole pair reading. New keys are listed in [`../ground/README.md`](../ground/README.md).

**The 5 failing host tests (v1, "sealed, sun behind"), root cause:** not `BODY_INERTIA`. With the seals in, the
bearings eat wheel momentum all the way round, so the wheel hits its unload limit (0.95 × 2000 rpm) about 25° short
and has to bleed down to 800 rpm before finishing. On 2S the motor's phase voltage (~4.1 V against ~0.02 V per rad/s
of back EMF) could not reach that speed quickly: 27.6 s against a 25 s limit, on 5 seeds. On 3S it takes 21 s (and
with the v2 sensors and inertia, about 8 s); the limit is back to 25 s.

### Needs testing on hardware

Nothing in v2 has run on the satellite. In rough bring-up order:

1. **3S pack and the divider:** `status` volts against a meter; the 9.9 V cutoff; "no battery" with the switch off.
2. **Both eye screens:** 0x3D answers (resistor moved), the eyes come out uncrossed and centred, no stray lines,
   the gauge and CAL NEEDED; Xinrong's face split (`face xinrong`); the frame rate with both screens (watch a blink).
3. **The four wing buses** (`test i2c`, bench `i` / `l`): all eight sensors at the right addresses, edges fast enough
   with only the GY-302 pull-ups (add 4.7k if not), no read errors through the hinge wiring.
4. **The light signs:** torch left/right (`SUN_SIGN`), above/below each wing (`WING_TILT_SIGN_*`), and covering
   one outer sensor should shift the yaw outward (`WING_INNER_SIGN`).
5. **`cal gains`** under paper, then `cal`: the pulse turns the body enough, the signs it finds match the v1
   measurements (`GYRO_SIGN −1`, `GYRO_SCALE 1.0764`, `WHEEL_SIGN −1`), the record survives a power cycle.
6. **GY-271 compass** on the stand: field strength, `calbody`, steady angle at rest.
7. **Pointing and wing aim** together under the bulb; then with a pair unplugged (it should carry on).
8. **`id inertia` and `id drag`**: compare J with the CAD's 5.21e-3, and put the measured drag into the host plant.
9. **Virtual battery tuning:** charge and drain rates under the real bulb.
10. **Wi-Fi flashing** (`flash_usb_first.sh` once, then `flash_wifi.py`), now with the calibration sector.
11. `test phases`, the bench program's new wing-bus and two-screen tests, the software I2C timing on GP7/GP20-22.

## v1: `ninas-branch` (2026-12-07)

Kept as history: v2 changed the battery, light sensors, screens and switches (above). Nina's latest firmware merged in under the team's changes (every `[combined]` edit kept), plus fixes from a full
code review. Not run on hardware yet.

**Hardware choices for the final build** (`src/config.h`):

- **No ADS1115.** The battery divider and both solar wings go straight to the Pico ADC: GP26 battery, GP27 right
  wing, GP28 left wing (each across its 47 Ω load, through a 10k guard).
- **Solar reading off for now:** `SOLAR_SENSE 0`. The wings read 0, `point` leaves them where they are, and
  `wings on` refuses. Type `solar on` to read them until the next reset, or set `SOLAR_SENSE 1`.
- **Bottom compass (GY-271) off:** `BODY_COMPASS 0`. The firmware never talks to it. Set 1 to bring it back.

- **X15 remote off for now:** `REMOTE_ENABLE 0`. Nothing listens on UDP 5000. The body is turned from the
  ground station's **Controller** page instead, with `turn <deg/s>` (+ anticlockwise from above, up to about 34)
  and `turn off`. `turn` must be repeated within 1.5 s (`TURN_HOLD_MS`); when it stops coming the body holds still,
  the wheel unloads and the motor goes off. `turn 0` holds the body still with the motor on. Set
  `REMOTE_ENABLE 1` to give turning back to the remote (`turn` is then refused).
- **No battery divider:** `VBAT_SENSE 0`. GP26 is left unused, telemetry sends `"vbat": null`, `adc.battery`
  reports SKIP, and the driver check says nFT also reads high with the pack unplugged. Watch the DROK display.

**Ground station:** [`../ground`](../ground/README.md), with three pages: Dashboard, Controller and Health. The
Health page judges every part once a second from a new `HEALTH` telemetry line and turns red with the reason.

**Diagnostics added for the Health page:**

- I2C speeds moved to `I2C0_HZ` / `I2C1_HZ` in `config.h`. Both stay 400 kHz, the top speed of the MPU-6050,
  BH1750 and SSD1306 (the AS5600 could do 1 MHz). `status` prints the speed the SDK really set.
- At start-up each bus is checked for a chip holding SDA low (after a reset mid-read, such as a Wi-Fi update) and
  clocked free.
- The gyro counts frozen readings and failed reads, and is set up again after a second of either (it restarts
  asleep after a supply dip).
- The AS5600's STATUS, AGC and magnitude are read again once a second, spread over three motor ticks, and the
  angle's jitter with the wheel still is measured. The self-test's AGC is now out of 128 (3.3 V), not 255.
- Read errors are counted for the rear and front light sensors and the encoder; the last restart cause (brown-out,
  watchdog, power-on) is read from the RP2350's POWMAN.

**Directions and calibration, measured on the satellite (2026-12-07, over USB, motor off).** Everything reads
**+ = anticlockwise seen from above**: the gyro, the body rate, the wheel speed (`wheel <rpm>`, telemetry `wheel`
and `cmd`, `status`, the log), and `turn`.

| Setting (`src/config.h`) | Was | Now | How it was measured |
| --- | --- | --- | --- |
| `GYRO_SIGN` | 1 | **−1** | Turning the satellite clockwise read positive. With 1 the turn and pointing loops would push the body the wrong way |
| `GYRO_SCALE` | none | **1.0764** | Full hand turns against a marker read 335.3° and 333.6° for 360° (the gyro reads 7 % low). After the fix a full anticlockwise turn read +367° |
| `WHEEL_SIGN` | 1 | **−1** | Turning the wheel anticlockwise by hand counted the encoder down. Its meaning is now "+1 if the encoder counts up for anticlockwise"; with 1 the wheel's momentum was taken the wrong way round |

Also checked by hand: the wheel encoder counted 4109 for one turn (4096 is exact; stopped about 1° past the
mark), smoothly, with the magnet's field even all the way round (2056–2141, so it is centred) and AGC 69–85 of 128.
Gyro at rest: 0.03 °/s noise, 0.01° drift in 5 s.

Light sensors, torch on each with the other two covered: left read ~11000 lux (others 0), right ~20000 (left 13,
rear 0), rear ~10000 (fronts 0), so each address is on the side the code expects. Room light read 17/60/97. A
light on the left gives a sun error of about +45° (turn anticlockwise, towards it) and on the right about −45°,
so `SUN_SIGN` stays **+1**. Not checked yet: the wheel under power and the wings (battery was charging).

**OLED line fixed.** Each 129-byte screen page takes 2.9 ms at 400 kHz but I2C0 writes were cut off at 2 ms, so
every page was aborted part-way and left a dotted line on the screen. Writes now get twice their wire time:
0 failed writes measured, from about 100 a second.

**Flashing over Wi-Fi.** Once over USB: `./flash_usb_first.sh` (gives the flash two slots, A and B). After that,
with the wheel stopped: `./build.sh && python3 ../tools/flash_wifi.py --stop`. The new build goes into the spare
slot and boots on trial; if it doesn't get its radio up within the boot ROM's 16 s window, the old firmware comes
back by itself. Details in README_nina.md, "Flashing over Wi-Fi".

**Safety fixes from the review:**

| Where | Was | Now |
| --- | --- | --- |
| `src/motor.c` | Overspeed trip (2600 rpm) is out of reach on 2S, so a wheel running away the wrong way never stopped | New `runaway` fault: fast against the target and not slowing for 0.3 s |
| `src/motor.c` | A 10 ms encoder dropout read as 2700 rpm (false overspeed) and kept pushing on a frozen angle | Speed from the time the counts really cover; no push once the angle is 2 reads old |
| `src/motor.c` | Alignment could start on a coasting wheel | Waits for the wheel to stop |
| `src/main.c` | Gyro or light sensors dying mid-run kept their last value; a frozen gyro ramps the wheel to its limit | Pointing and remote turning stop after 0.2 s of failed reads |
| `src/main.c` | Nothing noticed if core 1 (motor loop) died with the driver on | Core 0 switches the driver off |
| `src/main.c` | `test` ran while pointing, freezing control for seconds; the loop then ran missed steps back to back | `test` needs `stop` first; a late loop restarts its clock |
| `src/main.c` (remote) | After any remote turn the motor stayed on forever, with no battery cutoff | Motor turns off once the wheel has bled down after the stick is let go (30 s at most) |
| `src/main.c` (remote) | The remote could turn the wheel with a dead gyro | Refused, as `point` is |
| `src/main.c` | No battery reading: vbus assumed 7.4 V, so a full pack ran ~13 % over the current limit | Assumes a full 8.4 V |
| `ours/drive.c` | Letting go of the stick barely braked (≈4 s from 30°/s), or sped the body up | Brakes the body to rest first, then unloads the wheel |
| `src/main.c` (gestures) | A wing flap during tracking skewed the tracking | Tracking pauses while a gesture plays |
| `remote/main.c`, `satellite/control.c` | STOP was given up after 250 ms, held back during the bench test, and refused from a second remote | Retried until ACKed (~10 s), ends the bench test, accepted from anyone |
| `src/link.c`, `src/ble.c` | A full output buffer spliced half-lines together | Whole printf or nothing |
| `src/link.c` | lwIP misuse after an abort in the receive callback | Returns `ERR_ABRT` |
| `src/main.c` | `status` read past the end of a string; `wheel nan` got through | Fixed |
| `CMakeLists.txt` | An open but unread USB terminal could block printf 500 ms and fault the motor | Gives up after 2 ms |
| `src/motor.c` | Bluetooth's flash writes were refused (core 1 couldn't be paused) | Core 1 can be paused for flash writes |

## What changes on the hardware

Nothing on Nina's perfboard moves. One thing is added:

- **Touch sensor (TTP223)**: VCC to 3V3, GND to GND, **OUT to GP9** (Pico pin 12). GP15 is Nina's gyro INT wire, so the touch sensor moved off it.

Xinrong's two arm servos are **not** used. Her gestures play on Nina's two wing servos instead: a pat makes both wings flap up, and turns and dances bank the wings.

## The remote (off in this build: `REMOTE_ENABLE 0`)

The remote joins Nina's network **PatPat-Sat** (password `patpatsat`, 192.168.4.1). The access point now runs on channel 1, set by `WIFI_AP_CHANNEL` in `src/config.h`.

| X15 | Satellite |
| --- | --- |
| Left stick / triggers / D-pad | Turns the body at the stick's rate (up to 30°/s) using the reaction wheel. Let go: holds still and slowly unloads the wheel. |
| Y | Nina's sun pointing (`point`) and wing tracking |
| B | Nina's `stop`: motor off, the wheel coasts |
| A | Dance: the body turns back and forth with the dance steps |
| Link lost | Same as letting go: holds still. AUTO keeps pointing on its own. |

Turning needs the battery, because the motor driver doesn't run from USB alone.

### Battery divider (back in v2)

v2 reads the 3S pack on GP26 through the 100k/22k divider (`VBAT_SENSE 1`). With `VBAT_SENSE 0` (no divider) the
firmware doesn't read the battery and lets the wheel, `point`, the remote and the self-tests run without a reading;
the tired face then comes from a tiredness score (each pat and each second the wheel runs; `TIRED_*` and `REST_*` in
`config.h`). No pins change either way.

## Face

v2 has two screens, one eye each (see "Assumptions and decisions", Screens): whichever face is on, its left eye goes to the left screen
(0x3C) and its right eye to the right one (0x3D). Xinrong's face is shown by default. `face nina` switches to Nina's eyes, and `face xinrong` switches back. In AUTO the face follows Nina's pointing:

| Pointing | Face |
| --- | --- |
| Searching | Scans around |
| Turning toward the light | Looks toward it |
| Locked on | Happy squint |
| Dark | Sleepy |

A motor fault shows the confused face, and a low battery shows tired eyes.

## Changes to Nina's files

v2 adds `src/swi2c.c` (bit-banged I2C), `src/winglight.c` (the eight wing sensors), `src/screens.c` (the two eye
screens), `src/vbatt.c` + `src/hud.c` (virtual battery and its gauge), `src/calib.c` + `src/calstore.c` (`cal`, `id`
and the flash record) and `src/ident.c` (the system-ID maths), and reworks `src/pointing.c` (the sun estimate) and
`src/wings.c` (aiming on the strips). The team's earlier changes are marked `[combined]`:

- **`src/main.c`:**
  - includes
  - a `MODE_TURN` run mode (was `MODE_REMOTE`) that drives the wheel from `ours/drive.c`, from the `turn` command or the remote
  - `remote_step()`, which maps the remote's commands onto her own `start_pointing()` and `stop()`
  - the wing-gesture override in `wings_step()`
  - Xinrong's face copied into her OLED frame
  - the `face` command
  - one extra line in `status`
- **`src/link.c`:** one line sets the access point channel.
- **`src/config.h`:** adds `WIFI_AP_CHANNEL`, `PIN_TOUCH`, `VBAT_SENSE` and the tiredness settings.
- **`src/main.c`, no divider:** with `VBAT_SENSE` 0, `battery_ready()` lets the motor run, `check_battery()` runs the tiredness score instead, and the tired face and the remote's energy follow it.
- **`src/selftest.c`:** one line reports the battery as not read when `VBAT_SENSE` is 0.

## Build

```bash
export PICO_SDK_PATH=~/.pico-sdk/sdk/2.3.1 PICO_TOOLCHAIN_PATH=~/.pico-sdk/toolchain/15_2_Rel1
cmake -S . -B build -G Ninja -DPICO_BOARD=pico2_w -DCMAKE_BUILD_TYPE=Release \
  -Dpicotool_DIR=$HOME/.pico-sdk/picotool/2.3.1/picotool
cmake --build build      # -> build/satellite.uf2
```

## Bench test

`ours/bench.c` builds to `build/bench.uf2` (`cmake --build build --target bench`). It tests Nina's board one part at a time over USB serial, with no encoder or battery reading needed:

| Key | Test |
| --- | --- |
| `h`, `s`, `+`/`-`, `v`/`c`, `r` | Motor open-loop through the SimpleFOC: hold, spin, speed, voltage, reverse |
| `g` | IMU: acceleration (about +1.00 g on z lying flat), gyro, temperature |
| `o` | Both eye OLEDs (0x3C left, 0x3D right): a border and one eye each, flashing every second |
| `l` | The nine BH1750s: rear (I2C0, 0x23) and each wing's UI DI UO DO on the four wing buses |
| `t` | Touch sensor on GP9: prints each touch and release |
| `w`, `n` | Wing servos (GP12 right, GP13 left): sweep flat, up 30, down 30, flat; or hold both flat. Needs the battery on for the 5 V |
| `i`, `a`, `x`, `p` | I2C scans (I2C0, I2C1 and the four wing buses) and a per-pin probe for finding wiring faults |

Tested on the bench (v1): the IMU, OLED, the three v1 light sensors and the touch wiring answered. The v2 wing buses
and second screen have not been on the bench.

## Not tested yet

It compiles with no warnings. See "Needs testing on hardware" in the v2 section: none of v2 has run on the satellite.
