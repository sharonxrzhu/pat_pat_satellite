# Combined satellite firmware

One firmware for the real satellite: **Nina's hardware and firmware**, plus **Ashee's X15 remote receiver** and **Xinrong's face and touch reactions**.

| Part | From | Where |
| --- | --- | --- |
| Reaction wheel (FOC motor, AS5600), MPU-6050, 3 × BH1750, sun pointing, solar wings and battery on the Pico ADC, buzzer, LED, self-tests, Wi-Fi/BLE ground-station link | Nina, [ninaa26/pat-pat-satellite](https://github.com/ninaa26/pat-pat-satellite) at `cab699b`, brought up to date on `ninas-branch` | `src/` (see "Changes to Nina's files") |
| X15 remote receiver: UDP 5000 commands, ownership, 300 ms stop timeout, dance, ACK + telemetry on 5001 | Ashee | `ours/remote_link.c`, `../satellite/control.c`, `../common/protocol.c` |
| Stick → wheel speed (Nina's rate-loop maths, driven by the stick instead of the sun) | Ashee, from Nina's `pointing.c` | `ours/drive.c` |
| Face, touch reactions, arm gestures | Xinrong, from `emotion.c` | `ours/face.c` |

Nina's original README is in [`README_nina.md`](README_nina.md): her pins, serial commands, bring-up order and self-tests all still apply.

## `ninas-branch` (2026-12-07)

Nina's latest firmware merged in under the team's changes (every `[combined]` edit kept), plus fixes from a full
code review. Not run on hardware yet.

**Hardware choices for the final build** (`src/config.h`):

- **ADS1115 back in (2026-12-08):** `WING_ADC_ADS1115 1`. The ADS1115 (0x48, ADDR to GND) on I2C0 reads the
  wings: A1 right, A3 left, each across its 47 Ω load through a 10k guard, 16 bits with the range picked per wing
  (0.256 V full scale in dim light up to 4.096 V). A0 is wired to the battery divider row but is only read with
  `VBAT_SENSE 1`. Set `WING_ADC_ADS1115 0` to go back to the Pico ADC (GP27 right, GP28 left).
- **Solar reading on:** `SOLAR_SENSE 1`. `status`, telemetry and the Health page show each wing's mV and µW;
  `wings on` (or `point`) tracks. `solar off` stops it until the next reset. Self-test `test adc` checks the
  ADS1115 answers and reads both wings; `test i2c` looks for it at 0x48.
- **12 V motor supply (2026-12-08):** `MOTOR_SUPPLY_V 12`. A Pololu U3V9F12 step-up sits between the 2S pack and
  the SimpleFOC, because the DRV8313 wants 8 V or more and its lockout can be anywhere from 6.3 to 8 V. The PWM is
  scaled to a fixed 12 V. The step-up gives only about 5 W from a nearly flat pack, so the wheel loop keeps the motor
  under `MOTOR_SUPPLY_MAX_W` (4 W), and it never brakes by generating (`MOTOR_SUPPLY_NO_REGEN`): the step-up can't
  take that energy back, so the wheel coasts down on bearing drag instead. Host tests: every pointing case still
  settles (sealed bearings, sun behind: 25 s). Set `MOTOR_SUPPLY_V 0` if the SimpleFOC goes back straight onto
  the pack. The step-up keeps running down to 2.6 V in, so nothing stops it from running the pack flat: watch the
  pack voltage, or fit the 100k divider resistor and set `VBAT_SENSE 1` (the ADS1115 reads it on A0).
- **INA219 battery monitor (2026-12-08):** `VBAT_SENSE 1`, `VBAT_INA219 1`. An INA219 (0x40 on I2C0) sits in the
  pack's + lead after the fuse and switch, before the split to the step-up and the buck. It reads the pack voltage
  and the whole satellite's current at 10 Hz (`status`, telemetry `vbat`/`ibat`, HEALTH `ina`). With a reading the
  low-battery cutoff (6.6 V on 2S) stops the motor, the motor refuses to start on USB alone, and losing the reading
  while running stops it too: this is what keeps the step-up from running the pack flat. `INA219_SHUNT_OHMS` assumes
  the usual 0.1 ohm shunt (±3.2 A). `test adc` checks the voltage and that the current isn't backwards.
  `VBAT_INA219 0` reads the 100k/22k divider on ADS1115 A0 instead.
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

### No battery divider (for now)

The 100k/22k divider into the ADS1115's A0 is left off for now, so `VBAT_SENSE` is `0` in `src/config.h`:

- The firmware doesn't read the battery, and lets the wheel, `point`, the remote and the self-tests run without a reading. Watch the pack voltage on the DROK display, and charge the 2S LiPo at about 6.6–6.8 V.
- The tired face comes from use instead of a low battery. Each pat and each second the wheel runs adds to a tiredness score (`TIRED_*` and `REST_*` in `config.h`). At 80% it shows the tired face, and after about 5 s of no pats with the wheel off, it rests back to normal. `status` shows the score.

To put the divider back: fit it, then set `VBAT_SENSE` to `1`. No pins change either way.

## Face

Xinrong's face is shown by default. `face nina` switches to Nina's eyes, and `face xinrong` switches back. In AUTO the face follows Nina's pointing:

| Pointing | Face |
| --- | --- |
| Searching | Scans around |
| Turning toward the light | Looks toward it |
| Locked on | Happy squint |
| Dark | Sleepy |

A motor fault shows the confused face, and a low battery shows tired eyes.

## Changes to Nina's files

Every change is marked `[combined]`:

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
| `o` | OLED: draws a border and two eyes, flashing every second |
| `l` | The three BH1750s: rear (I2C0, 0x23), front-right (I2C1, 0x23), front-left (I2C1, 0x5C) |
| `t` | Touch sensor on GP9: prints each touch and release |
| `w`, `n` | Wing servos (GP12 right, GP13 left): sweep flat, up 30, down 30, flat; or hold both flat. Needs the battery on for the 5 V |
| `i`, `a`, `x`, `p` | I2C scans and a per-pin probe for finding wiring faults |

Tested on the bench: the IMU, OLED, all three light sensors and the touch wiring answer.

## Not tested yet

It compiles with no warnings. Nothing combined has run on hardware yet, and neither had Nina's firmware.
