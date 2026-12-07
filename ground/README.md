# Ground station

Runs on the Mac. Talks to the satellite over Wi-Fi, Bluetooth or the USB cable, shows it live in a browser page,
runs the self-tests, and sends new firmware over Wi-Fi. Uses the Python that ships with macOS. Made for the
`satellite_combined` firmware on `ninas-branch`: X15 remote off (`REMOTE_ENABLE 0`), no battery divider
(`VBAT_SENSE 0`), solar reading off (`SOLAR_SENSE 0`), bottom compass off (`BODY_COMPASS 0`).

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

- **Live:** sun error, wheel speed, gyro, the three light sensors, wing power and angles, charts of the last 60 s.
  The battery card says *Not measured* (no divider) and shows the tiredness score instead; the body card says the
  compass is switched off. The body calibration buttons only show when `BODY_COMPASS` is 1.
- **Commands:** point, stop, wheel rpm, wings, each wing's angle, beep, calibrate gyro, clear fault, *Read the solar
  panels* (`solar on`/`off`), the face (Xinrong's or Nina's), and the mood.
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
| Gyro (MPU-6050) | Not answering, frozen readings (asleep after a supply dip, auto re-woken), saturation, bias (spec ±20 °/s), noise and drift at rest, read errors |
| Light sensors (BH1750 ×3) | Not answering (ADDR pin), saturated at 54 612 lux, 0 while the others see light, identical to another sensor (address clash), stuck, read errors |
| Wheel encoder (AS5600) | Not answering, magnet missing / too weak / too strong (STATUS MD, ML, MH, re-read every second), AGC (best near 64 of 128 at 3.3 V), magnitude, angle jitter with the wheel still, frozen angle while driven, read error rate, pole pairs measured |
| Motor driver (SimpleFOC Mini) | nFT low (under-voltage lockout ~6.3 V, over-current, heat), EN left on |
| Wheel motor (2204) | Every motor fault with its likely causes, not keeping up with the asked speed, near 2000 rpm |
| Battery | Not measured in this build: shows tiredness, and flags a low pack from the driver's lockout, a brown-out restart, or a rotor that would not move |
| Solar panels | Off in this build; when on: clipped at 3.3 V, nothing in bright light, one panel far below the other |
| Screen (SSD1306) | Answered at start-up, failed or cut-off writes per second (they leave stray dots and lines) |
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

`fake_sat.py` pretends to be this build over Wi-Fi, with made-up numbers. Its screen is drawn by the firmware's own
`eyes.c`: run `satellite_combined/test/run.sh` once (with zsh) to build it for the Mac.

```bash
/usr/bin/python3 ground/fake_sat.py
```

```bash
/usr/bin/python3 ground/station.py --host 127.0.0.1
```

To see the Health page go red without breaking anything, type in the console `fake break <part>` (and
`fake fix <part>` or `fake fix all`). Parts: gyro, frozen, saturate, rear, left, right, enc, magnet, weak,
nomagnet, nft, i2c1, slowbus, oled, oledbus, brownout, late, wifi, touch.

## Protocol

Lines of text, both ways, the same as the USB serial port. Over Wi-Fi: TCP port 4242, one client at a time. Over
Bluetooth LE: the Nordic UART service, advertising as "PatPat".

- `TEL {json}`: telemetry, after `tele on <hz>`. Keys: `t` (ms), `mode` (idle, point, wheel, turn), `point`,
  `motor`, `fault`, `sun` (°), `gyro` (rad/s), `wheel` and `cmd` (rpm). All three are + = anticlockwise seen from above, `volts`, `lux` [front left, front right,
  rear], `wing_uw`, `wing_mv`, `wing_deg`, `wing_state` [right, left], `vbat` (`null`: not measured), `body`,
  `body_cal`, `body_g`, `body_sat`, `calbody`, `low_battery`, `seen` {part: 0|1}, `loop_us`, `late`, `mood`,
  `turn` (°/s asked), `solar`, `compass`, `vbat_sense`, `tired` (%), `is_tired`, `remote`, `face`.
- `HEALTH {json}`: once a second with telemetry on. `up` (s), `reset`, `i2c_hz` [bus 0, bus 1], `i2c_clear`,
  `gyro` {ok, raw, same, err, reinit, bias}, `rear` {ok, raw, err}, `front_err` [left, right],
  `enc` {jit, raw, err, status, agc, mag, pp, pp_want}, `drv` {nft, en, fault_rpm}, `core1` {ticks, worst, late},
  `servo`, `wing_clip`, `oled`, `oled_err`, `touch`, `pats`, `wifi` {mode, rssi, client, dropped}, `ble`, `ota`.
- `TEST BEGIN <which>`, then `TEST <name> <PASS|FAIL|WARN|LOOK|SKIP> <detail>` per check, then
  `TEST END pass=N fail=N warn=N look=N`.
- `EYES <base64>`: the OLED's 1024-byte frame, after `screen on <hz>`.
- Beacon: `PATPAT <ip> 4242 free|busy` on UDP port 4243, once a second.

## Flashing new firmware over Wi-Fi

From the page (*Send the latest build over Wi-Fi*), or:

```bash
/usr/bin/python3 tools/flash_wifi.py --stop
```

Sends `satellite_combined/build/satellite.bin` on port 4244, waits for it to come back, and says whether it kept
the new build. The Pico needs `satellite_combined/flash_usb_first.sh` once over USB first.
