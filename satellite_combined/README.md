# Combined satellite firmware

One firmware for the real satellite: **Nina's hardware and firmware**, plus **Ashee's X15 remote receiver** and **Xinrong's face and touch reactions**.

| Part | From | Where |
| --- | --- | --- |
| Reaction wheel (FOC motor, AS5600), MPU-6050, 3 × BH1750, sun pointing, solar wings + ADS1115, battery, buzzer, LED, self-tests, Wi-Fi/BLE ground-station link | Nina, [ninaa26/pat-pat-satellite](https://github.com/ninaa26/pat-pat-satellite) at `cab699b` | `src/` (copied as-is, see "Changes to Nina's files") |
| X15 remote receiver: UDP 5000 commands, ownership, 300 ms stop timeout, dance, ACK + telemetry on 5001 | Ashee | `ours/remote_link.c`, `../satellite/control.c`, `../common/protocol.c` |
| Stick → wheel speed (Nina's rate-loop maths, driven by the stick instead of the sun) | Ashee, from Nina's `pointing.c` | `ours/drive.c` |
| Face, touch reactions, arm gestures | Xinrong, from `emotion.c` | `ours/face.c` |

Nina's original README is in [`README_nina.md`](README_nina.md): her pins, serial commands, bring-up order and self-tests all still apply.

## What changes on the hardware

Nothing on Nina's perfboard moves. One thing is added:

- **Touch sensor (TTP223)**: VCC to 3V3, GND to GND, **OUT to GP9** (Pico pin 12). GP15 is Nina's gyro INT wire, so the touch sensor moved off it.

Xinrong's two arm servos are **not** used. Her gestures play on Nina's two wing servos instead: a pat makes both wings flap up, and turns and dances bank the wings.

## The remote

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
  - a `MODE_REMOTE` run mode that drives the wheel from `ours/drive.c`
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
| `1` | Motor only, open-loop. `+`/`-` speed (up to 1200 rpm), `v`/`c` voltage (up to 7 V) |
| `2` … `6` | Combination test, one more part each level: OLED + touch, + light sensors, + IMU, + wing servos, + motor. Watch the I2C error counts |
| `m` | Move the satellite: the wheel ramps up, holds, reverses, holds, stops (about 15 s) and the IMU's gyro measures how far the body turned. Hang it from a thread or put it on its stand first |
| `i`, `a`, `x`, `p` | I2C scans and a per-pin probe for finding wiring faults |

Tested on the bench: the IMU, OLED, all three light sensors and the touch wiring answer, and the motor spins open-loop.

`bench_max` is the same firmware, but it starts the motor on its own and ramps it to full speed, with no keys needed.

## Not tested yet

It compiles with no warnings. Nothing combined has run on hardware yet, and neither had Nina's firmware.
