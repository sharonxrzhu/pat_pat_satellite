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
has run on hardware.** Host tests: `zsh test/run.sh` (11306 checks in `test_logic`, 22 in `test_compass`, all
passing). Firmware: `zsh build.sh` (no warnings); `zsh test/build_switches.sh` builds each feature switch both ways
(no warnings).

### v2 pins (Pico 2 W)

| GPIO | What | Bus / notes |
| --- | --- | --- |
| GP0 / GP1 | I2C0 SDA / SCL, 400 kHz | MPU-6050 0x68, rear BH1750 0x23, **left eye OLED 0x3C**, **right eye OLED 0x3D**, bottom compass (GY-271: 0x0D, 0x1E or 0x2C) |
| GP2, GP3, GP4 | SimpleFOC Mini IN1, IN2, IN3 | PWM |
| GP5 | SimpleFOC EN | |
| GP6 | SimpleFOC nFT | low = driver fault |
| GP7 | free | (the eight-sensor draft's right outer SCL) |
| GP8 | Status LED (D2) | |
| GP9 | Touch pad (TTP223) OUT | |
| GP10 / GP11 | I2C1 SDA / SCL, 400 kHz (core 1) | wheel AS5600 0x36 only (v1's front "ear" BH1750s are gone) |
| GP12 / GP13 | Wing servos, right / left | 50 Hz |
| GP14 | Buzzer | |
| GP15 | MPU-6050 INT | wired, unused (the gyro is polled) |
| **GP16 / GP17** | **Left wing bus: SDA / SCL** | software I2C, 100 kHz: upper 0x23, lower 0x5C |
| **GP18 / GP19** | **Right wing bus: SDA / SCL** | software I2C, 100 kHz: upper 0x23, lower 0x5C |
| GP20, GP21, GP22 | free | (the eight-sensor draft's outer pairs) |
| GP26 | Battery divider (100k / 22k), ADC0 | `VBAT_SENSE 1`: read again |
| GP27 / GP28 | Right / left wing cells, ADC1 / ADC2 | **4 AM-5412 a wing, 2S2P** (two series strings of two, in parallel) across **22 Ω**, through a 10k guard; `SOLAR_SENSE 1` |

Free GPIO: **GP7, GP20, GP21, GP22**. Pull-ups on the two wing buses: the GY-302 boards' own. If the edges look slow
on a scope (or `test i2c` warns a wing bus was held low), add 4.7k from SDA and SCL to 3V3 on that bus.

### What changed from v1

| | v1 (`ninas-branch`) | v2 |
| --- | --- | --- |
| Battery | 2S, not measured (`VBAT_SENSE 0`) | **3S** (`BATTERY_CELLS 3`, cutoff 9.9 V), divider back on GP26 (`VBAT_SENSE 1`): the motor, `point` and the moving tests need a pack over 5 V |
| Sun sensing | Two front "ear" BH1750s on I2C1 + rear | **Four BH1750s, two at each wing tip** (upper/lower tilted ±20° about the hinge, both canted 15° outward), one software I2C bus per wing, + the rear one. Each wing's tilt from its own pair; **yaw from the left wing against the right**, a two-head cosine sun sensor |
| Wings | Two AM-5412 in series on 47 Ω; hill-climb on panel power (off: `SOLAR_SENSE 0`) | **Four AM-5412 a wing, 2S2P, on 22 Ω** (same volts, about twice the power). Each wing **aims on its own two sensors** (tilt error from upper vs lower); falls back to the power hill-climb when one of them is down. `SOLAR_SENSE 1` |
| Bottom compass | Off (`BODY_COMPASS 0`) | **On**: body angle in `status`, telemetry and the Health page; `cal` checks the gyro against it |
| Screen | One SSD1306 | **Two, one eye each** (0x3C left, 0x3D right). Both faces are split across them (`src/screens.c`) |
| Battery face | Tiredness score | A **virtual battery** the wings charge (`vbatt`), gauge top right of the right eye; tired face when it runs low |
| Calibration | `GYRO_SIGN`, `GYRO_SCALE`, `WHEEL_SIGN` hard-coded | **`cal`** measures them (and the gyro bias, the compass fit, the four wing light sensors' gains) and **saves them in flash**; "CAL NEEDED" blinks on the left eye until it has run |
| System ID | none | **`id inertia`**, **`id drag`** measure the body's inertia and the stand's bearing drag |
| Body inertia | 1.24e-3 kg m² (Studio) | **5.40e-3 kg m²** (v2 CAD, ~1047 g turning; check with `id inertia`) |
| Self-tests | | `test phases` (steps the field round one turn: finds a dead motor phase), wing bus and four light checks, both screens |

Feature switches (each `#ifndef` in `config.h`, so `cmake -DPP_DEFINES="VBAT_SENSE=0"` overrides them; all build both
ways): `VBAT_SENSE 1`, `SOLAR_SENSE 1`, `BODY_COMPASS 1`, `REMOTE_ENABLE 0`.

### New and changed commands

| Command | Does |
| --- | --- |
| `cal` | Battery on, body free on the stand. Gyro bias (2 s still), compass check, the lights (and their gains, if the light looks even), motor line-up, a wheel pulse to 300 rpm and back: the gyro's sign and scale against the compass, the wheel's sign against the body's turn. Saves to flash. Prints a table and `TEST` lines |
| `cal still` | The checks that move nothing (runs by itself at the first power-on with nothing saved; does not save) |
| `cal gains` | Equalise the four wing sensors: lay a sheet of paper over each wing tip (even light), then run it. Saved. The yaw compares the two wings, so this matters: a wing reading 5 % high is about 4° of yaw |
| `cal show`, `cal save`, `cal forget` | Show what is in use; save now; erase the record (back to `config.h`, CAL NEEDED) |
| `id inertia` | A wheel step to 150 rpm and back; fits the body's inertia and the drag together from the momentum balance |
| `id drag` | A wheel step to 200 rpm, then the body's coast-down; fits constant + speed-proportional drag |
| `vbatt [pct]` | Show the virtual battery, or set its charge |
| `hud on\|off` | The battery gauge on the right eye |
| `test phases` | Steps the field round one electrical turn each way, watching the encoder: a dead phase shows as a stall |
| `status` | Now also: the four wing sensors (upper/lower per wing, `--` = not reading), the sun estimate (yaw, each wing's tilt), the virtual battery, the calibration, both screens |
| `set yaw_gain <g>` | Scales the yaw error (`WING_YAW_GAIN`, 1 = exact for a far light). Lower it if the body overshoots under a close bulb. Zero error does not depend on it |

### How the sun is found (`src/pointing.c`)

Each wing tip has two sensors, a two-head cosine sun sensor. In the wing's frame (f its face normal, e toward its
upper edge, o outward along the hinge toward its tip) the normals are `cos15 (cos20 f ± sin20 e) + sin15 o`: tilted
±20° about the hinge and both canted 15° outward. o is the hinge axis, so the light's sideways part y (+ left) is
the same in both wings' frames at any servo angle. With room light taken off (the dimmest of all five sensors), for
a cosine sensor, with S = U + D and V = U − D per wing, P the light's part square to the hinge and τ each wing's
tilt error:

    S_right = A·P·cos τr − B·y    S_left = A·P·cos τl + B·y    V = C·P·sin τ
    A = 2 cos15 cos20,  B = 2 sin15,  C = 2 cos15 sin20

P is the same for both wings, which gives y in closed form,
`y = (S_left − S_right − (V_right² − V_left²) / (tan²20 (S_left + S_right))) / 2B`; each wing's tilt error is
`atan2(V, (S ∓ B·y)·tan20)` (the cant's share taken out) and the yaw error `atan2(y, P)`. Exact for a cosine sensor
at any servo angles and any distance; with the light level and both wings on it, it is the textbook
`(S_left − S_right)/(S_left + S_right) = tan15·tan(yaw)/cos20`. With the light up high it reads the light's sideways
angle, a little under the heading error, which only slows the turn.

A bulb close up adds its own parallax (the nearer tip is closer and sees more): zero is still zero and the sign
right, but the error reads bigger (host model, bulb 600 mm from the axle: 10° reads about 33°). The closed loop
settles fine with that (faster turns); `WING_YAW_GAIN` / `set yaw_gain` scales it down if the real body overshoots.
`cal gains` go in first: the yaw compares the two wings (a wing reading 5 % high is about 4° of yaw).

### Assumptions and decisions (made without Nina)

Hardware and geometry:

- **Two sensors a wing, tilted ±20° about the hinge and both canted 15° outward** (2026-12-07, replacing the
  eight-sensor strips; the cant is in the CAD). The host model puts them 167.2 mm out from the axle (the CAD) and
  the bulb 600 mm away, and also checks a far light; the firmware needs neither distance.
- **The heads are built tilt-then-cant** (the formula above). A print that leans the other way round (tilt about
  the hinge, then turned outward) still steers right: the host test with that order reads yaw within 15 % + 1.5°
  and tilt within 3°.
- **A point bulb in the host model**; a bulb with a big reflector is a different light field: check the yaw zero
  under the real bulb.
- **Left wing = right wing turned 180° about the front axis; sensors are named by where they really are** (upper =
  toward that wing's upper edge). If both wings carry identical boards with the same address straps, the left
  wing's 0x23 sensor ends up physically *lower*: then set `WING_TILT_SIGN_LEFT -1`.
- **Signs not checked on hardware:** `SUN_SIGN` (a torch on the left must read + yaw error), `WING_TILT_SIGN_RIGHT`
  / `_LEFT` (a torch above a wing's face must read + tilt). `SUN_SIGN −1` means the wings' sensors are on the other
  wing's bus: each wing's readings come from the other bus.
- **Wing face normal points at the nose with the servo at 0, + = cells up.** Neither the yaw nor the tilts use the
  servo angle (P and y above are the same at any angle).
- **Solar: 4 AM-5412 a wing, 2S2P, across 22 Ω** (`WING_LOAD_OHMS 22`). Same volts as two cells in series on 47 Ω
  (about 2 V at most, under the ADC's 3.3 V), twice the current, about twice the power. The 22 Ω load sees up to
  2² / 22 = 0.18 W in full sun: use a ½ W resistor (a ¼ W one is close to its limit). `WING_DARK_UW` went from 5 to
  10 µW (room light makes twice the power too).
- **The rear BH1750 faces straight back**, level.
- BH1750s in low-resolution continuous mode, `WING_BH_MTREG 69` (saturates near 54 600 lux; assumed the bulb stays
  under it). One sensor on each wing's bus is read per 10 ms tick, so each of the four refreshes at 50 Hz.
- **Dropouts:** a wing aims on its own two sensors while both read; with one it tracks on panel power, and that one
  sensor still goes into the yaw (taking the light as square on its face, which the power tracking roughly keeps).
  `point` needs at least one sensor reading on each wing and stops if a wing has none for 0.2 s (no yaw then).
- **Field of view and blind spot:** with the wings flat the outward cant lets each wing see the bulb to
  90° + atan(tan15/cos20) ≈ 106° on its own side (a bit further with the wing tilted toward it). Out to about 100°
  the side is known and the body turns the right way (host tests); one wing dark while the other is lit saturates the
  error at ±90° toward the lit side. **Blind from about 106° to 180° on either side**: only the rear sensor sees it
  (behind), the error is 0 and the search turns anticlockwise, so a bulb behind on the right is found the long way
  round (host plant from −150°: 8.1 s seals out, 19.6 s sealed). The −90° starts pass again (3.0 s sealed, 2.7 s
  seals out).
- **Gains:** plain `cal` takes gains only within ±25 % (about a BH1750's own spread), because it cannot know the
  light is even; `cal gains` (paper over the wing tips) takes 0.5–2. Saved with the rest (record version 3: the
  gains went from 8 to 4 floats, so a version-2 record from the eight-sensor build is ignored and `cal` is asked for
  again). Plain `cal` under a bulb that is not square on would bake a yaw offset into the gains if it is within
  ±25 %: run `cal gains` under paper.
- **Divider tapped after the power switch**: switched off reads as "no battery".
- **Body inertia 5.40e-3 kg m² from the CAD** (body 1047 g). The test plant uses it too; its bearing drag is still v1's Studio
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
- **Portrait (2026-12-07):** both screens stand on end, each header pointing in toward the other eye.
  `screens_portrait()` shows the 64 columns round each split eye and stretches it 2x tall (Nina's 36 x 40 eye shows
  36 x 80); `screens_to_native()` turns that into the module's own bytes, and `to_module()` in screens.c is the one
  place the mounting lives. Both eyes upside down: `SCREEN_ROT_FLIP 1` in config.h. Only one: that module is in the
  other way round. A glance moves the eye 10 px now (was 16), so a full glance, even startled, stays on the screen
  (host-tested for every mood). Two-colour (yellow strip) modules would put the strip down the inner edge of each
  eye: use single-colour ones. Xinrong's face is cut to the same 64 columns; untested, its widest glances may clip.
- **I2C0 time:** each tick sends at most 128 bytes of *changed* columns over both screens (the same wire time one
  full page took before); a new frame is drawn every 80 ms once the last one is out, else at most every 250 ms. Idle
  eyes cost about 58 bytes a frame (portrait; 34 before), so it stays at 12 frames a second except for a few
  frames round a blink or glance.
- **The battery gauge sits top right of the right eye; "CAL NEEDED" blinks top left of the left eye** (both drawn on
  the portrait canvas, the right way up).

Virtual battery and the rest:

- **Virtual battery 7.2 J with a 2 mW load** (`VBATT_*`), not a real 0.1 Wh: at the wings' tens of mW at most a
  real size would take hours to move. Kept at 7.2 J with the 2S2P wings: it fills about twice as fast as before
  (about 2 minutes at 60 mW instead of 4 at 30); tune it under the real bulb. Starts at 50 %. Tired face under 10 % until charged back to 25 %; the remote's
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
   the gauge and CAL NEEDED; **both eyes the right way up and tall** (both upside down: `SCREEN_ROT_FLIP 1`); Xinrong's face split (`face xinrong`); the frame rate with both screens (watch a blink).
3. **The two wing buses** (`test i2c`, bench `i` / `l`): all four sensors at the right addresses, edges fast enough
   with only the GY-302 pull-ups (add 4.7k if not), no read errors through the hinge wiring.
4. **The light signs:** torch out on the left / right (`SUN_SIGN`), above/below each wing (`WING_TILT_SIGN_*`).
5. **The yaw under the real bulb:** square on to it reads near 0 (after `cal gains`); turned 20° each way reads
   ± (bigger than 20° with the bulb close: fine unless the body overshoots, then lower `yaw_gain`). If the zero is
   off by more than a couple of degrees, the light is not a point bulb, the gains are off, or the cant differs
   between the wings.
6. **Solar 2S2P:** each wing under 3.3 V on GP27/GP28 in full light (`test adc`), both strings giving current
   (cover one cell: the power should drop by about half, not to zero), the 22 Ω load not hot.
7. **`cal gains`** under paper, then `cal`: the pulse turns the body enough, the signs it finds match the v1
   measurements (`GYRO_SIGN −1`, `GYRO_SCALE 1.0764`, `WHEEL_SIGN −1`), the record survives a power cycle.
8. **GY-271 compass** on the stand: field strength, `calbody`, steady angle at rest.
9. **Pointing and wing aim** together under the bulb; then with one wing sensor unplugged (it should carry on).
10. **`id inertia` and `id drag`**: compare J with the CAD's 5.40e-3, and put the measured drag into the host plant.
11. **Virtual battery tuning:** charge and drain rates under the real bulb.
12. **Wi-Fi flashing** (`flash_usb_first.sh` once, then `flash_wifi.py`), now with the calibration sector.
13. `test phases`, the bench program's new wing-bus and two-screen tests, the software I2C timing on GP16-19.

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

v2 adds `src/swi2c.c` (bit-banged I2C), `src/winglight.c` (the four wing sensors), `src/screens.c` (the two eye
screens), `src/vbatt.c` + `src/hud.c` (virtual battery and its gauge), `src/calib.c` + `src/calstore.c` (`cal`, `id`
and the flash record) and `src/ident.c` (the system-ID maths), and reworks `src/pointing.c` (the sun estimate) and
`src/wings.c` (aiming on the wing sensors). The team's earlier changes are marked `[combined]`:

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
| `l` | The five BH1750s: rear (I2C0, 0x23) and each wing's upper and lower on its own wing bus |
| `t` | Touch sensor on GP9: prints each touch and release |
| `w`, `n` | Wing servos (GP12 right, GP13 left): sweep flat, up 30, down 30, flat; or hold both flat. Needs the battery on for the 5 V |
| `i`, `a`, `x`, `p` | I2C scans (I2C0, I2C1 and the two wing buses) and a per-pin probe for finding wiring faults |

Tested on the bench (v1): the IMU, OLED, the three v1 light sensors and the touch wiring answered. The v2 wing buses
and second screen have not been on the bench.

## Not tested yet

It compiles with no warnings. See "Needs testing on hardware" in the v2 section: none of v2 has run on the satellite.
