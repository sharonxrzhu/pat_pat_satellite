# pat_pat_satellite
Final project for ECE4760: Nina (rotating base, motors, light sensing), Xinrong (satellite
CAD, OLED face, touch sensor, servos), Ashee (Wi-Fi remote, link protocol, receiver).

## `xbox-controller` branch
The handheld joystick is replaced by a **Bluetooth game controller** (EasySMX X15, Xbox layout).
The controller pairs with the remote Pico, and the remote Pico relays commands over Wi-Fi
exactly as before. Satellite, face, protocol and safety logic are unchanged.

```
X15 controller --Bluetooth--> remote Pico 2 W --Wi-Fi UDP--> satellite Pico 2 W (+ face)
```

Report website: https://github.com/ashee-b-bansaal/pat-pat-satellite-report.git

| Controller | Command |
|---|---|
| Left stick left / right (or LT / RT) | turn, speed proportional |
| **B** | STOP |
| **Y** | AUTO |
| **A** | DANCE |
| D-pad left / right | short nudge |
| View (two squares) | 1000-packet loss/latency bench test |

Feedback: the controller buzzes once when it connects, ticks when a command is ACKed, and
rumbles when someone pats the satellite. Remote LEDs: green = satellite answering (blinks on a
pat). Red solid = no Wi-Fi link, red slow blink = no controller, red flash = STOP in flight.

**Get Bluepad32 first** (the Bluetooth controller library; not stored in this repo):
```sh
git clone https://github.com/ricardoquesada/bluepad32.git external/bluepad32
git -C external/bluepad32 checkout d49ff7afb30ea29317d913b1fdea4434515cfe6e
```
Without it, the satellite and `emotion_standalone` still build and the remote is skipped with
a warning. `external/` is git-ignored.

**First pairing:** flash `patpat_remote`, put the X15 in **Bluetooth** pairing mode (see its
manual; the 2.4 GHz dongle mode won't work), and watch the remote's serial for
`Bluetooth: '...' ready`. After that it reconnects by itself when you switch it on.

## `integrated` branch (base of this one)
Xinrong's face code merged with Ashee's Wi-Fi remote and satellite receiver. One build
makes three programs:

| Program | What it is |
|---|---|
| `patpat_satellite` | Wi-Fi access point + command receiver on core 0, Xinrong's face/touch/servos on core 1 (`satellite/face.c`) |
| `patpat_remote` | Bluetooth controller -> Wi-Fi bridge (needs Bluepad32, see above) |
| `emotion_standalone` | Xinrong's original `emotion.c`, unchanged, no Wi-Fi |

Xinrong's pins are unchanged: OLED SDA GP4 / SCL GP5, touch GP15, servos GP16/GP17.
Changes made to her code inside `face.c`:
- no onboard-LED heartbeat, because that LED goes through the Wi-Fi chip and caused packet loss
- no `panic()`: OLED errors retry once a second
- I²C writes time out
- the face and arms follow the remote

The servos need their own 5 V supply with a shared ground.

---


Two Pico 2 W boards (RP2350, build target `pico2_w`). The satellite board is a Wi-Fi access point (`PatPat-Satellite`, 192.168.4.1).
The remote Pico W joins it and sends 16-byte UDP commands to port 5000. The satellite answers
every command with an 18-byte ACK/telemetry packet on port 5001.

```
common/    protocol.h/.c (wire format, CRC), config.h (SSID, ports, timings), lwipopts.h,
           pt_cornell_rp2040_v1_4.h (course protothreads)
remote/    main.c: controller -> commands, LEDs, Wi-Fi station, retries, loss/latency stats
           gamepad.c/.h: Bluepad32 glue (controller snapshot, rumble); bt/: BTstack config
satellite/ main.c: Wi-Fi AP + DHCP, UDP receive -> queue -> 10 ms control thread
           control.c/.h: ownership, sequence checks, modes, timeouts, dance (pure logic)
           face.c/.h: Xinrong's OLED face + touch + arm servos, runs on core 1
           motion.h: interface Nina implements; motion_mock.c drives 2 LEDs until then
           patpat_state.h: thread-safe snapshot the face reads
tools/     test_host.c: 33 laptop unit tests; pp_send.py: laptop sender / gesture bridge
```

## Build in VS Code (Raspberry Pi Pico extension)
Open the repo folder itself (File → Open Folder…), not `satellite/` or `remote/`: one
project builds both boards. The extension recognises it from the header in CMakeLists.txt.
Click **Compile** in the bottom status bar → `build/patpat_satellite.uf2` and `build/patpat_remote.uf2`.

## Build from the terminal (same result)
```sh
cd patpat
export PICO_SDK_PATH=~/.pico-sdk/sdk/2.3.1 PICO_TOOLCHAIN_PATH=~/.pico-sdk/toolchain/15_2_Rel1
export PATH=~/.pico-sdk/toolchain/15_2_Rel1/bin:~/.pico-sdk/ninja/v1.13.2:$PATH
cmake -S . -B build -G Ninja -Dpicotool_DIR=$HOME/.pico-sdk/picotool/2.3.1/picotool
ninja -C build          # -> build/patpat_satellite.uf2, build/patpat_remote.uf2
```
Flash: hold BOOTSEL, plug in USB, drag the .uf2 onto the RPI-RP2 drive. Label your boards
"SAT" and "REMOTE" so you never flash the wrong one.

Serial monitor: `ls /dev/tty.usbmodem*` then `screen /dev/tty.usbmodemXXXX 115200`
(quit with Ctrl-A then K), or use the VS Code serial monitor.

## Unit tests on the laptop
```sh
cc -std=c11 -Wall -Icommon -Isatellite tools/test_host.c common/protocol.c satellite/control.c -o /tmp/pp_test && /tmp/pp_test
```

## Bring-up order
1. Flash the satellite only. Serial shows `AP 'PatPat-Satellite' up`, the onboard LED is on,
   and your laptop can see the network.
2. Laptop joins it (password in common/config.h). Run `python3 tools/pp_send.py`, type `d`:
   the satellite prints `DANCE ... -> OK` and the GP10/GP11 LEDs pulse. Type `s` to stop.
3. `python3 tools/pp_send.py --bench`: 1000 packets, prints loss and RTT stats.
4. Wire the remote's two LEDs (GP14 green, GP15 red), flash it, pair the controller.
   Green LED = satellite answering. Controls in the table at the top.
   If up/down are swapped set `INVERT_Y 0`; if left/right are swapped set `INVERT_X 1`.
5. Pull the remote's USB mid-turn: the satellite prints `mode -> IDLE` within ~300 ms.
6. Press View on the controller: 1000-packet bench test, results in the `stats:` line on
   the remote's serial. Compare with the joystick version's numbers (Bluetooth and Wi-Fi
   share one radio chip).

## Integration
- **Nina:** implement `motion_init / motion_update / motion_fault` (see satellite/motion.h), then
  swap `motion_mock.c` for your file in CMakeLists.txt. Rate unit is centi-deg/s, + = clockwise.
- **Xinrong (merged):** `satellite/face.c` is emotion.c split into `face_init()` + `face_step()` and run
  on core 1. Pins unchanged: OLED SDA GP4 / SCL GP5, touch GP15, servos GP16/GP17.
  Changes: no onboard-LED heartbeat (it upsets Wi-Fi), no `panic()` (OLED errors retry each second),
  I2C writes time out. With no touch, the face follows the remote: looks in the turn direction,
  happy in DANCE (plus an arm wave), fast scanning in AUTO, sleepy with no remote, confused in SAFE.
  The arms lean with the turn rate (up to `ARM_LEAN_DEGREES` = 25) and sway through the dance.
  A pat sets telemetry flag `PP_FLAG_PATTED`, which makes the remote's green LED blink.
  The status line shows `oled=1 pats=N`. Servos need their own 5 V supply with a shared ground.
- Things to settle with the team: max rate (`PP_MAX_RATE_CDPS`), whether AUTO survives a lost
  remote (`PP_AUTO_SURVIVES_LINK_LOSS`), and the dance steps in control.c.
