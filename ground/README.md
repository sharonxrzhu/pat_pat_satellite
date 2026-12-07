# Ground station

Runs on the Mac. Talks to the satellite over Wi-Fi, Bluetooth or the USB cable, shows it live in a browser page,
runs the self-tests, and sends new firmware over Wi-Fi. Uses the Python that ships with macOS. Made for the
v2 `satellite_combined` firmware (branch `v2`): 3S pack read through the divider (`VBAT_SENSE 1`), solar reading on
(`SOLAR_SENSE 1`), bottom compass on (`BODY_COMPASS 1`), X15 remote off (`REMOTE_ENABLE 0`), four wing light
sensors (two at each wing tip), 2S2P solar wings on 22 Ω, two eye screens, a virtual battery the wings charge, and `cal`.
Builds with the switches the other way still work: the cards and parts for what is switched off go grey.

## Over Wi-Fi

1. Power the satellite. Its Pico makes a Wi-Fi network: **PatPat-Sat**, password `patpatsat`.
2. Join that network from the Mac (the Mac loses the internet while on it).
3. Run:

```bash
/usr/bin/python3 ground/station.py
```

The page opens at http://127.0.0.1:8765. It finds the satellite by its beacon, or tries 192.168.4.1, and
reconnects by itself after 5 s of silence.

| Option | Does |
| --- | --- |
| `--host 192.168.1.50` | Connect to this address instead of searching (when the satellite joined your home Wi-Fi) |
| `--ble` | Over Bluetooth instead of Wi-Fi |
| `--usb` | Over the USB cable instead of Wi-Fi |
| `--cli` | No page: type satellite commands in the terminal |
| `--hz 20` | Telemetry rate (default 10, or 5 over Bluetooth) |
| `--port 8766` | Page port on the Mac (default 8765) |
| `--no-browser` | Don't open the page |

If macOS asks whether Python may accept incoming connections, allow it: that is how the beacon gets in.

## Over Bluetooth (the Mac keeps its own Wi-Fi)

Once: `/usr/bin/python3 -m pip install --user --only-binary=:all: bleak`. Then `station.py --ble` with the
satellite within about 10 m. The first time, allow Terminal to use Bluetooth. The satellite shows up as **PatPat**.

## The pages

Three tabs in the menu bar.

### Dashboard

- **Live:** sun error, wheel speed, gyro, light (each wing's sensors averaged, and the rear), the four wing sensors
  (upper/lower per wing; says so when a wing has none left and there is no yaw), each wing's tilt error, wing power and angles, the battery
  (volts), the virtual battery (%, mW in and out), whether `cal` is still owed, the body angle from the bottom
  compass, charts of the last 60 s. The two eye screens show side by side (*Show the screen*). With
  `VBAT_SENSE 0` the battery card shows the tiredness score instead; the body calibration buttons only show when
  `BODY_COMPASS` is 1.
- **Commands:** point, stop, wheel rpm, wings, each wing's angle, beep, calibrate gyro, *Calibrate (cal)* (the wheel
  pulses: battery on, body free; saved in flash), *Check still* (`cal still`), *Measure inertia* (`id inertia`),
  *Measure drag* (`id drag`), clear fault, *Read the solar panels* (`solar on`/`off`), the face (Xinrong's or
  Nina's), and the mood.
- **Send the latest build over Wi-Fi:** stops the motor, then sends `satellite_combined/build/satellite.bin` with
  `tools/flash_wifi.py` (run `satellite_combined/build.sh` first). The output shows in the console.
- **Checks:** *Check everything* runs every self-test that doesn't move anything; *Wings* and *Wheel* ask first.
- **Console:** every line the satellite prints, and a box for any command (`help` lists them).

### Controller (`#controller`)

Turns the body by hand, with the reaction wheel. Switch **Controller mode** on, pick **Left** (anticlockwise seen
from above), **Hold still** or **Right** (clockwise), and set the speed (1–30 °/s). It shows the rate asked, the
rate the gyro measures, the wheel speed, and a 30 s chart of both rates.

- The page sends `turn <deg/s>` (+ anticlockwise) twice a second. If it stops arriving for 1.5 s (page closed,
  Wi-Fi lost) the satellite holds still, unloads the wheel and turns the motor off.
- **Hold still** keeps the motor on and holds the body against bumps.
- **STOP** sends `stop` (motor off, the wheel coasts) and switches controller mode off. Leaving the tab switches it
  off too.
- Keys: ← → direction, ↑ ↓ speed, space hold still, Esc stop.
- Refusals (gyro not answering, a fault) show under the STOP button.

### Health (`#health`)

One window per part, judged every second from the satellite's `HEALTH` line, its telemetry and the last self-test
results. **Red** is broken, **yellow** works but needs a look, **green** is working, **grey** is switched off in this
build or has no numbers. Each window lists what is being read, what is wrong in plain words, and what to do about
it; *What this watches for* lists every check. The tab shows how many parts are red.

| Part | Judged by |
| --- | --- |
| Ground link | Telemetry age, Wi-Fi signal (−70 / −80 dBm), bytes dropped, radio failed |
| Pico 2 W | Last restart cause (brown-out, watchdog, power-on), restarts while running, motor core tick rate (5 kHz), late ticks |
| I2C0, I2C1 buses | Real bus speed (400 kHz), bus held low at start-up, every chip on a bus failing at once |
| Wing buses ×2 (software I2C) | Each wing's bus (right GP18/19, left GP16/17): held low at start-up (slow pull-ups), neither sensor answering |
| Gyro (MPU-6050) | Not answering, frozen readings (asleep after a supply dip, auto re-woken), saturation, bias (spec ±20 °/s), noise and drift at rest, read errors |
| Wing light sensors (BH1750 ×2 a wing) | Upper and lower: reading or dropped out (one gone: the wing tracks on power; both gone: no yaw, pointing stops), saturated, read errors, its `cal` gain (far from 1: dirt or a shadow; the yaw compares the wings, so gains matter), upper and lower identical (address clash), tilt error |
| Rear light (BH1750) | Not answering, saturated, 0 while the others see light, stuck, read errors |
| Wheel encoder (AS5600) | Not answering, magnet missing / too weak / too strong (STATUS MD, ML, MH, re-read every second), AGC (best near 64 of 128 at 3.3 V), magnitude, angle jitter with the wheel still, frozen angle while driven, read error rate, pole pairs measured |
| Motor driver (SimpleFOC Mini) | nFT low (under-voltage lockout ~6.3 V, over-current, heat), EN left on |
| Wheel motor (2204) | Every motor fault with its likely causes, not keeping up with the asked speed, near 2000 rpm |
| Battery (3S) | Volts and volts a cell, on USB only, under the cutoff (9.9 V). With `VBAT_SENSE 0`: tiredness, and a low pack inferred from the driver's lockout, a brown-out restart, or a rotor that would not move |
| Solar panels (4 cells a wing, 2S2P, 22 Ω) | Clipped at 3.3 V, nothing in bright light, one panel far below the other; grey with the reading off |
| Eye screens ×2 (SSD1306) | Left 0x3C and right 0x3D each answered at start-up (0x3D: the address resistor moved), failed or cut-off writes per second |
| Bottom compass (GY-271) | Answering, chip, calibrated, maxed out (magnet too close), only Earth's field (stand magnet missing) |
| Calibration and system ID | Saved in flash or not (CAL NEEDED), signs and gyro scale against config.h, measured inertia and drag, the last `cal`/`id` checks |
| Virtual battery | Charge, power in and out, empty (tired face) |
| Servos, LED, buzzer | What the satellite can tell (pulses on), and what to watch for by eye |
| Touch pad (TTP223) | Stuck on for 10 s (touched at power-up, or the toggle jumper) |

The common failure modes behind these checks come from the parts' datasheets and forum reports: MPU-6050 sleep after
brown-out and clone IDs, BH1750 saturation and address pins, AS5600 STATUS/AGC and magnet gap (0.5–3 mm, diametric),
DRV8313 lockout and nFAULT, MG90S stall current, the RP2350 reset reasons, and I2C bus lock-up.

## Logs

Each session writes to `ground/logs/` (git ignores it):

| File | What |
| --- | --- |
| `session-*.log` | Everything sent and received, with times (the controller's repeats left out) |
| `telemetry-*.csv` | One row per telemetry line, for plots in the report |
| `health-*.jsonl` | Every `HEALTH` line, once a second, for looking back at what went wrong |
| `tests-*.md` | One table per test run |

## Without the satellite

`fake_sat.py` pretends to be this build over Wi-Fi, with made-up numbers: a bulb 15° up and 600 mm away sweeping round, the four
wing sensors (canted 15° outward, so the wing on the light's side reads more: that is the yaw) seeing it by a
cosine from each wing tip, the 2S2P cells, the virtual battery, the compass, `cal`, `cal gains`, `id inertia`, `id drag`
with made-up results. Its screens are drawn by the firmware's own `eyes.c`, split and stood portrait by `screens.c` and with
`hud.c`'s gauge: run `satellite_combined/test/run.sh` once (with zsh) to build them for the Mac.

```bash
/usr/bin/python3 ground/fake_sat.py
```

```bash
/usr/bin/python3 ground/station.py --host 127.0.0.1
```

To see the Health page go red without breaking anything, type in the console `fake break <part>` (and
`fake fix <part>` or `fake fix all`). Parts: gyro, frozen, saturate, rear, left, right (that wing's lower
sensor: it tracks on power, the yaw carries on), compass, enc, magnet, weak, nomagnet, nft, i2c1, slowbus, oled (left eye),
oled2 (right eye), oledbus, brownout, late, wifi, touch.

## Protocol

Lines of text, both ways, the same as the USB serial port. Over Wi-Fi: TCP port 4242, one client at a time. Over
Bluetooth LE: the Nordic UART service, advertising as "PatPat".

- `TEL {json}`: telemetry, after `tele on <hz>`. Keys: `t` (ms), `mode` (idle, point, wheel, turn), `point`,
  `motor`, `fault`, `sun` (°), `gyro` (rad/s), `wheel` and `cmd` (rpm). All three are + = anticlockwise seen from above, `volts`, `lux` [left wing mean, right
  wing mean, rear], `wlux` [right upper, right lower, left upper, left lower], `tilt` [right, left] (°, + = light
  above the cells), `tilt_ok`, `yaw_ok` [right, left] (that wing's light went into the yaw: at least one sensor), `view` (0 dark, 1 behind, 2 ahead),
  `wing_uw`, `wing_mv`, `wing_deg`, `wing_state` [right, left], `vbat` (`null`: not measured), `body`, `body_cal`,
  `body_g`, `body_sat`, `calbody`, `low_battery`, `seen` {part: 0|1; `left`/`right`: both of that wing's sensors
  reading}, `loop_us`, `late`, `mood`, `turn` (°/s asked), `solar`, `compass`, `vbat_sense`, `tired` (%),
  `is_tired`, `remote`, `face`, `vbatt` (%), `vb_in_mw`, `vb_load_mw`, `vb_charging`, `vb_low`, `cal_needed`.
- `HEALTH {json}`: once a second with telemetry on. `up` (s), `reset`, `i2c_hz` [bus 0, bus 1], `i2c_clear`,
  `gyro` {ok, raw, same, err, reinit, bias}, `rear` {ok, raw, err},
  `wing_light` {ok, seen, raw, err, reinit, gain: 4 each in `wlux`'s order; bus_clear [right, left]},
  `enc` {jit, raw, err, status, agc, mag, pp, pp_want}, `drv` {nft, en, fault_rpm}, `core1` {ticks, worst, late},
  `servo`, `wing_clip`, `oled` (both screens), `oleds` [left, right], `oled_err`, `touch`, `pats`,
  `wifi` {mode, rssi, client, dropped}, `ble`, `ota`, `cal` {saved, needed, have, last, gyro_sign, gyro_scale,
  wheel_sign, defaults, j_body, drag_mnm}, `compass` {on, ok, chip, cal, deg, gauss, sat}.
- `TEST BEGIN <which>`, then `TEST <name> <PASS|FAIL|WARN|LOOK|SKIP> <detail>` per check, then
  `TEST END pass=N fail=N warn=N look=N`.
- `EYES <base64>`: the two eye screens as you see them, 2048 bytes (left, then right), after `screen on <hz>`. Each
  stands portrait: 64 wide x 128 tall, page format (pixel x, y is bit y % 8 of byte x + (y / 8) * 64). (v1: one
  1024-byte 128 x 64 frame; the page draws either.)
- Beacon: `PATPAT <ip> 4242 free|busy` on UDP port 4243, once a second.

## Flashing new firmware over Wi-Fi

From the page (*Send the latest build over Wi-Fi*), or:

```bash
/usr/bin/python3 tools/flash_wifi.py --stop
```

Sends `satellite_combined/build/satellite.bin` on port 4244, waits for it to come back, and says whether it kept
the new build. The Pico needs `satellite_combined/flash_usb_first.sh` once over USB first.
