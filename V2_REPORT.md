# Pat Pat v2: what changed, what's assumed, what to check

2026-12-07. Everything here is on branch `v2`. None of it has been printed, assembled or run on hardware yet. The
firmware passes its host tests and builds; the CAD passes a clash check and slices without supports.

- Studio assembly: **ece / v2** (https://dorm-pi.tail603a2c.ts.net:10001/projects/ece/v2), "All checks pass".
- CAD: `cad/v2/sat_v2.py` (every printed part), `cad/v2/build_studio.py` (the Studio assembly),
  `cad/v2/build_3mf.py` (the print project). STEP and STL in `cad/v2/step`, `cad/v2/stl`.
- Print project: `cad/v2/print/pat-pat-v2.3mf` (Bambu Studio, P1P, 6 plates).
- Firmware: `satellite_combined/` is now the only satellite firmware. Its README has the pins, the commands and an
  11-step first power-up list. `V2.md` explains how the three old codebases were merged.

---

## 1. Your v1 list, and what v2 does about each item

| v1 problem or wish | v2 |
|---|---|
| Drawer too tight | 0.5 mm clearance per side in the grooves, lead-in chamfers on the drawer floors, a front stop. |
| "Dowel" too tight | Taken to mean the axle. It is now 7.7 mm (v1's 7.9 jammed in the 8 mm bore). The stand socket is 8.4. |
| Stringy prints | Settings in the 3MF, see section 5. **Dry the filament first**: no setting fixes wet PLA. |
| Supports hard to remove | No part needs supports. Every part lies on a flat face and its pockets open upward. The slicer's leftover warnings are explained in section 5. |
| Nut slots too small and full of support | Nut slots are 6.0 x 3.0 mm (an M3 nut is 5.5 x 2.4), open toward the inside, and print without support. |
| Wires from the breadboards stick up | The top drawer has 45 mm free over the boards under the servos and 59 mm elsewhere. |
| 2 half breadboards side by side | Top drawer. Board 1 (left): Pico plus its signal parts. Board 2 (right): power and the noisy parts. |
| More room in the bottom drawer | Power drawer has 43 mm free height. |
| Buck converter mount centred | The buck sits in a corner-only rim at the middle, with 20 mm free at each terminal block. |
| Top drawer stays in, top lifts off | The top is three parts: a top ring that stays screwed to the frame, a motor cross that sits in it, and the cap. Take out 4 M3 x 8 through the holes in the cap's top and the cross lifts off with the cap, wheel, motor and top AS5600. The ring stays, so the frame stays square and stiff, and the drawer is open from above. The front panel comes off the front on its own 4 screws, cross on or off. |
| Screws and inserts make sense | Every fastener was checked for length and what it bites into (section 6). There are no heat-set inserts: M3 goes into captive nuts, M2 self-tappers go into printed pilots. |
| Polished look | Section 2. |
| Bottom GY-271 reads the body angle | `BODY_COMPASS 1`, with a `cal` routine that fits the magnet's offset. |
| Solar panels wired and read, virtual battery | `SOLAR_SENSE 1`: the cells are read on GP27/GP28. The virtual battery is charged by the wings and drawn as a gauge on the right eye. |
| More solar panels, light sensors that control pointing, mounted with their own holes | 4 AM-5412 cells per wing in a 2 x 2 grid (2S2P). 2 BH1750 per wing, flush in a strip at the wing tip, each held by 2 x M2 self-tappers through its own two holes. |
| Battery voltage divider back | 100k/22k on GP26 (`VBAT_SENSE 1`, `BATTERY_CELLS 3`). |
| Motor supply voltage | 3S pack: the SimpleFOC gets 11.1 V nominal (v1's 2S was too weak, see section 4). |
| Schottky on VSYS | 1N5817 in series into VSYS (drawn as a 1N4001 in Studio, which has no 1N5817 model). |
| Merge the three codebases | Done: `satellite_combined`. |
| Switched-off features made real | REMOTE_ENABLE, SOLAR_SENSE, BODY_COMPASS and VBAT_SENSE all build both ways (`test/build_switches.sh`, 9 variants, 0 warnings). REMOTE stays off by default. |
| Calibration on first boot | `cal`: gyro sign, gyro scale, wheel sign and wing sensor gains, saved in flash. "CAL NEEDED" blinks until it has run. |
| 5 failing host tests | Fixed: 8768 checks and 22 compass checks, 0 failed. The cause was the 2S motor supply, not the model. |
| Test the untested code on hardware | **Not done: this needs you and the satellite.** It is the first item in section 7. |
| Measure body inertia and bearing drag | The commands are written (`id inertia`, `id drag`). They still need to be run on the real satellite. |

## 2. The design

**Size.** A 1U CubeSat at 1.5x scale: a 150 mm cube on v1's stand and bearing stack. The base ring keeps v1's bearing
heights, so the 608s, the GY-271 carrier and the axle magnet all carry over.

**Frame and skins.** The structure is a frame: the base, two side frames and a top ring, screwed together at the
corners with M3 into captive nuts. The ring is a 12.5 mm square border with 25 mm corner gussets, screwed to the four
rails and to both servo bars, so the frame is a closed box with the motor cross off. Each side frame has 4 M3 along its bottom edge (2 at the corners, 2 in the bottom bar) and 4 along its top edge
(2 at the corners, 2 in the servo bar), so every edge is clamped at both ends and twice in between. Each side frame is a 10.5 mm deep frame over the whole side, solid except for two
windows with 12 mm rounded corners (like a real 1U side frame): 16.5 mm of material along the front and back edges,
the two drawer grooves and a 26 mm servo bar between the windows, and full-depth material in every corner. The front
rails stay whole (12.5 mm) and stand 1.5 mm proud of the front panel. Its outer face is one plane, so each frame
prints flat with nothing bridging.

The side, front and bottom panels are skins that screw onto the frame with M2 countersunk self-tappers. They carry no
load, so any of them comes off without loosening the frame. Each side skin covers the whole side, flush with the base
and the top ring, with a shallow line where a 1U's rail edges would be. Every skin screw has at least 1.5 mm of solid
plastic all round its thread (checked in the CAD); the front panel's go into bosses on the front rails' inner faces.

**Parts** (17 printed designs, 18 prints):

- base ring, with the bearing cartridge underneath
- two side frames (corner rails, cross bars, drawer grooves and servo seat in one print)
- two side skins and a bottom skin (2 mm, cosmetic)
- top ring (stays on: the frame's top edge)
- motor cross (lifts off): an X of 14 mm spokes and a solid 62 mm hub with the motor seat and the top AS5600 recess; the
  spoke ends sit on the ring's gussets
- top cap, separate as in v1: corner posts, vented walls round the wheel so you can see it spin, and a lid open over
  the wheel; 4 x M3 x 20 hold it to the cross, and 4 holes in its lid reach the cross's screws
- **AS5600 carrier**: the top encoder board screws onto its own printed carrier once, on the bench. The carrier then
  goes in and out of the top on 2 x M3 x 10 socket screws into nuts that slide into the hub from the recess. A spigot
  centres the chip under the magnet and the posts keep the old 1.8 mm gap, so the reading doesn't change. The header plugs
  hang down through a window in it.
- front panel (the front skin, 3.5 mm, carrying the eyes) and black eye mask. Each OLED drops into a closed rim on the
  panel's back: 2.4 mm walls, 4.5 mm deep, with a stepped root where they meet the panel. The inner wall (the header
  side) no longer has a notch; the plugs clear it by about 0.45 mm.
- power drawer and top drawer
- two wings (2 x 2 solar arrays)
- axle, stand

**Face.**

- **Two OLEDs, one eye each, standing portrait** (tall eyes): left at 0x3C, right at 0x3D. Each is turned a quarter turn
  with its header pointing in, toward the other eye, and sits in its own rim on the back of the panel, under one black eye
  mask (63 x 37 mm). The eyes sit 6 mm lower than before so the mask clears the switch nut.
- The toggle switch on top is the antenna.
- Xinrong's touch pad sits 1.2 mm under an engraved tummy ring.

**Wings: 2 x 2 solar arrays.**

- Each wing holds four AM-5412 cells in a 2 x 2 grid, like a small satellite's deployable panel. Each cell drops into its
  own pocket from the back, face first against a 1.5 mm lip, and a few dots of glue hold it.
- The grid reaches as far out as v1's two cells did, so the wing only grew in height: 100 x 111 mm, with the hinge in the
  middle. That keeps the inertia added by the wings small.
- Wiring is 2S2P: cells 1 and 2 (the upper row) in series, 3 and 4 (the lower row) in series, and the two strings in
  parallel. The voltage stays about 2 V at most, safe for the Pico ADC, and the current doubles, so the load is now
  22 Ω (was 47 Ω). Swap the two load resistors on board 2.

**Wing sun sensors.**

- No add-on heads. Each wing ends in a 22 mm strip with two BH1750s behind round windows, set into the same flat face as
  the cells.
- The upper and lower boards are tilted 20° apart about the hinge, so each wing can tell whether the light is above or
  below it and aim its own tilt.
- Both boards on each wing are also canted 15° outward, away from the body. The hinge doesn't change that cant, so a
  light to the right always reads brighter on the right wing, whatever the servos are doing and however far away the
  light is. Comparing the two wings gives yaw, like the two-head cosine sun sensors on small satellites.
- The boards go in from the back with their headers removed and leads soldered on. Each is held by 2 x M2 x 5
  self-tappers through its own holes.
- The windows widen outward for a wide field of view. There is at least 1.1 mm of plastic over every board corner and 2.4 mm of wall beside each pocket.

**Rear sun sensor.** On the top drawer's rear plate, on two bosses at its own holes, on I2C0 at 0x23.

**Body mass and inertia** (CAD estimate): about 1112 g turning, J = 5.68e-3 kg m² about the axle. v1's simulator used
1.24e-3. The wheel is 1.71e-4, so the body is about 31 times the wheel and turns slowly. `config.h` still has the earlier 5.40e-3 (see
open issue 17); replace it with the `id inertia` measurement.

## 3. Electrical

- **Pack**: Ovonic 3S 1300 mAh, through the 5 A blade fuse and XT60 to the buck (5 V) and straight to the SimpleFOC.
- **VSYS**: buck 5 V → 1N5817 → VSYS. The diode stops USB back-feeding the buck when you plug in to flash.
- **Divider**: 100k (in the power drawer) and 22k (on board 2) into GP26. Assumed to be after the power switch, so it
  reads "no battery" when switched off.
- **Servo rail**: 1000 µF across board 2's servo rail.
- **I2C0** (rails on board 2): both OLEDs, the rear BH1750 and the MPU-6050. **I2C1**: only the wheel's AS5600.
- **Wing buses**, software I2C, one per wing. On each bus the upper board has ADDR to GND (0x23) and the lower board
  ADDR to VCC (0x5C).

  | Bus | SDA | SCL |
  |---|---|---|
  | left wing | GP16 | GP17 |
  | right wing | GP18 | GP19 |

- **Wing harness**: 4 leads for the sensors (3V3, GND, SDA, SCL) plus the 2 cell leads, run along the back of the wing
  into the hole under the servo.
- **Wing loads**: 22 Ω across each wing's cells (was 47 Ω), read through the 10k guard on GP27 (right) and GP28 (left).
- **The front "ear" sun sensors are gone.**
- **Spare GPIO**: GP7, GP20, GP21, GP22.

## 4. Firmware

- **Pointing**: a two-head cosine sun sensor. Yaw comes from the left wing's light against the right wing's (each
  wing's two sensors summed), which works at any servo angle and any light distance. Each wing aims its own tilt from
  its upper/lower pair. `point` needs at least one sensor reading on each wing; a wing that loses a sensor tracks its
  tilt on panel power instead. `set yaw_gain` tunes the yaw gain live (default 1.0): a close bulb makes errors read
  larger than they are (about 3x at 600 mm in the model), so lower it if the body overshoots.
- **`cal`** (saved in flash at 0x3FC000; `flash_usb_first.sh` wipes it):
  - finds gyro sign and scale, and wheel sign, with a 300 rpm pulse
  - evens out the 4 wing sensor gains within ±25% (the saved record is now version 3, so an old one is ignored)
  - `cal gains`, with paper over each strip, allows 0.5 to 2x
- **`id inertia`, `id drag`**: system identification from wheel pulses. Put the results into `config.h` and the test plant.
- **Screens**:
  - The face is split one eye per screen, and each eye is stretched to a tall 36 x 80 px eye on its portrait screen
    (glances cut from 16 to 10 px so nothing clips at the 64 px width). Each picture is turned to suit how its module is
    mounted; if both eyes show upside down, set `SCREEN_ROT_FLIP 1` in `config.h`. If only one is, that module is in the
    wrong way round.
  - Only the columns that changed are sent: about 12 frames a second for normal eye movement, at least 4 when the whole
    face changes. The frame rate dips briefly around blinks and glances, since a portrait eye touches more columns.
  - The battery gauge is top right of the right eye, CAL NEEDED top of the left one. The ground station draws both tall
    screens.
  - Use single-colour OLEDs: on a two-colour module the yellow strip would run down the inner edge of each eye.
- **Why the 5 tests failed**: with sealed bearings, the wheel has to slow to 800 rpm about 25° before reaching the
  light. On 2S the motor took 27.6 s against a 25 s limit. On 3S, a light at 90° to the side is reached in about 3 s in the model.
- **Ground station**: Dashboard and Health pages show the 4 wing sensors (a broken bus goes red), the virtual battery,
  the compass and the `cal` state. `fake_sat.py` acts like v2, so the station can be tried without the satellite.

## 5. Printing

The 10 plates in `cad/v2/print/pat-pat-v2.3mf`, sliced headless in Bambu Studio:

| Plate | Colour | Parts | Time | PLA |
|---|---|---|---|---|
| 1 | grey | base ring | 2.0 h | 67 g |
| 2 | grey | both side frames | 3.9 h | 125 g |
| 3 | grey | motor cross (upside down) | 1.0 h | 30 g |
| 4 | grey | both drawers | 3.4 h | 128 g |
| 5 | white | front panel, 2 wings, axle (5 mm brim) | 2.8 h | 84 g |
| 6 | black | eye mask (0.12 mm, ironed), stand, AS5600 carrier | 1.7 h | 50 g |
| 7 | grey | both side skins | 2.0 h | 76 g |
| 8 | grey | bottom skin | 1.0 h | 40 g |
| 9 | grey | top cap (lid down) | 2.9 h | 83 g |
| 10 | grey | top ring | 0.9 h | 29 g |
|   |   | **total** | **21.5 h** | **711 g** |

Changes against stringing, all already set in the file:

- **Dry the PLA first**: 55 °C for 6 h, or under a box on the P1P bed at 65 °C. This matters more than any setting.
- Nozzle 210 °C (was 220); the first layer stays at 220.
- Retraction 1.0 mm with a 2 mm wipe.
- Z hop 0.2 mm (was 0.4).
- Travel avoids crossing walls, so any strings stay inside the part.
- No supports anywhere, so there's nothing to pull off.

**One slicer warning you can ignore.** Bambu flags "floating regions" on the top drawer. I checked it layer by layer:
nothing starts in mid-air. The bridges it means are there on purpose (the cross no longer gets a warning):

- the 36 mm round ceiling of the AS5600 recess (it has 0.2 mm sacrificial skins over its holes; poke those through with
  the motor screws or a 3 mm drill)
- the finger grip and sensor window in the drawer's rear plate

Print with supports **off**.

## 6. Fasteners

| Where | What | Into |
|---|---|---|
| Base to frames | 4 x M3 x 25 countersunk at the corners (up from under the base) | captive nuts in the corner rails, 2 mm past the nut |
| Base to bottom bars | 4 x M3 x 12 countersunk, 2 a side at z ±30, under the bottom skin | captive nuts slid into each side frame's bottom bar from its outer face (the side skin hides them) |
| Top ring to frames | 4 x M3 x 20 **socket head** at the corners (Studio draws countersunk; buy socket head) | captive nuts in the corner rails (they slide in from the rail's inner face, inside the servo bar) |
| Top ring to servo bars | 4 x M3 x 12 socket head | captive nuts slid into the servo bars from inside |
| Motor cross to ring | 4 x M3 x 8 socket head, reached through the cap's lid | captive nuts in the ring's corner gussets |
| Cap to cross | 4 x M3 x 20 socket head, in counterbores in the cap's lid | captive nuts in the cross's spokes |
| Drawers | 4 x M3 x 10 countersunk through the rear-plate tabs | captive nuts behind the rear rails, 2.5 mm past |
| Servos | 4 x M2 x 8 | printed pilots in the servo bars |
| Side skins | 16 x M2 x 6 countersunk self-tapping, 8 a side | pilots in the rails and bars |
| Bottom skin | 4 x M2 x 6 countersunk self-tapping | pilots in the base's arms |
| Front panel | 4 x M2 x 8 countersunk self-tapping | bosses on the front rails' inner faces |
| Motor | 4 x M2 x 5 up through the hub (heads in counterbores in the recess) | motor |
| AS5600s | 4 + 2 x M2 x 6 self-tapping: the top board onto its carrier's posts, the bottom one as v1 | printed pilots |
| AS5600 carrier | 2 x M3 x 10 socket head, up through its ears (tip ends flush with the hub top, 10 mm under the wheel) | captive nuts slid into the hub from the recess |
| SimpleFOC, MPU-6050 | 6 x M2 x 6 self-tapping | posts on the top drawer floor |
| Wing sensors | 8 x M2 x 5 self-tapping (M2 x 6 is fine) | bosses at each board's own holes |

The eye OLEDs need no screws: they drop into rims on the panel's back with a dot of hot glue, and the switch nut clamps
the panel. The skin screws go into plastic, which is fine for taking a skin off now and then; don't overtighten, and if
a pilot wears out, step that screw up to M2.5.

**Shopping list compared with v1**: 3S 1300 pack (and a 3S-capable charger), 1N5817, a 1000 µF 16 V cap, a 22k and a
100k resistor, a second 0.96 in SSD1306 OLED, 4 more AM-5412 cells (8 on the wings), two 22 Ω resistors, 3 more GY-302 boards (4 on the wings and 1 at the rear), 8 M3 x 20 socket
heads, 4 M3 x 12 and 4 M3 x 8 socket heads (top ring and cross), 4 M3 x 12 countersunk (base to bottom bars), 2 M3 x 10 socket heads (encoder carrier), M2 x 5 self-tappers, 20 M2 x 6 and 4 M2 x 8 countersunk
self-tappers (skins and front panel).

## 7. Open issues, ranked

**Do before trusting anything.**

1. **Nothing has run on hardware.** Follow the 11-step first power-up list in `satellite_combined/README.md`, in order:
   3S pack and divider first (check GP26 with a meter before connecting the Pico), then the 0x3D screen, each wing bus,
   the light signs, `cal gains`, `cal`, the compass, pointing with a pair unplugged, `id`, the virtual battery, Wi-Fi
   flashing, `test phases`.
2. **Wi-Fi flashing and the GY-271 code were never tested on the satellite.** Keep a USB cable reachable until Wi-Fi
   flashing has worked once.
3. **The 3S pack is a real step up in energy.** Keep the 5 A fuse. Charge it only on a proper balance charger, never
   from the satellite. Check the buck's input rating is above 12.6 V (the DROK 5 A is fine to 32 V).
4. **The second OLED needs its address resistor moved** to 0x3D, on the back of the board. If both screens show the same
   eye, that's the reason.

**Assumptions to check when the parts arrive.**

5. **Hole positions**:
   - MPU-6050 and SimpleFOC post positions are taken from v1 (the MPU's holes are assumed to be on the edge away from
     its header).
   - GY-302 holes are taken from its Studio model (±4.5 mm, 6.78 mm from the middle, away from the header).

   Test-fit one sensor in a wing before printing both wings.
6. **GY-302 pull-ups.** The two wing buses rely on each board's own pull-ups. If a bus is flaky, add 4.7k from SDA and
   from SCL to 3V3.
7. **Which wing is "upper".** The left wing is the right one turned over, so its frame-upper boards are physically
   lower. If the left wing tilts the wrong way, flip its sign in `config.h` (see the README). `SUN_SIGN` covers the yaw
   direction.
8. **BH1750 gains differ by up to ±20% from board to board**, and yaw now comes from comparing the two wings: one wing
   reading 5% high gives about 4° of yaw error. Run `cal gains` with paper over each strip before `point`.
   The 22 Ω loads should be ½ W parts (a wing can put 0.18 W into one).
9. **Other assumptions**:
   - AM-5412 cell mass (5 g each) and current: the 22 Ω load assumes the two strings give no more than about 2 V
     together in full sun. Check with a meter under the lamp: it must stay under 3.3 V on GP27/GP28
   - the 1000 µF can's height (must fit under the servos on board 2)
   - OLED glass offset (taken from v1's fit print)

**Things that might cause trouble later.**

10. **Lead slack for the motor cross.** The motor and AS5600 leads need about 250 mm of slack, or a plug at the board,
    or the cross can't come off far enough to work on. Same for the servo and wing harnesses if you want to take a side frame off.
11. **Body inertia is about 4x v1's guess**, so pointing is slower: about 8 s to the light in the model. The `cal`
    gyro-scale check only just passes in the model (the body turns 15° on the pulse). On hardware it may keep the old
    scale and print a warning; that's safe, just less accurate.
12. **The bearing drag in the test model is still v1's number.** After `id drag`, put the real values in and rerun the
    tests.
13. **Only four spare GPIO** (GP7, GP20-22).
14. **Blind spot past about 106° to the side.** No wing sensor sees the bulb there, so the search turns anticlockwise by
    default (a bulb behind on the right takes about 20 s with the seals in). Start demos with the light roughly in front.
15. **Two OLEDs on I2C0** share bandwidth with the IMU and the rear sensor. Only changed columns are sent, so it fits,
    but if the IMU loop ever runs late, the screens are the first thing to slow down.
16. **The virtual battery** (7.2 J, 2 mW load) is tuned so it visibly moves under a desk lamp. It is not a model of a
    real battery.
17. **The "motor R 10 ohm" test is on a knife edge.** That case (four times the motor's resistance) only just settles in
    40 s. Raising the firmware's `BODY_INERTIA` from 5.40e-3 to the frame's CAD value tips it into a slow limit cycle
    (5.48e-3 and 5.76e-3 both failed it while the frame changed). With `config.h` at 5.40e-3 and the test model
    at the CAD's 5.68e-3 it passes, so the controller copes with a heavier body than it thinks it has, but not with
    being told the true value. The real
    motor is nowhere near 10 Ω, but this shows the pointing loop has little margin when the motor runs out of voltage.
    Measure J with `id inertia` before trusting either number.
18. **Fixed in this round: the base had lost its bearing cartridge.** Rounding the cube's edges trimmed off everything
    below the cube, so the earlier print file's base was a bare plate with no 608 seats. It has the cartridge again (plate
    1 went from 60 to 66 g). If you printed a base before today, print it again.
19. **Still open from the request**: the physical `id inertia` and `id drag` measurements, and the hardware tests in
    item 1.

## 8. Assembly order

1. Print and test-fit one drawer in one side frame first: it should slide with no force.
2. Press nuts into the side frames (base, bottom-bar, top-ring and drawer nuts) and screw the frames to the base (4 x
   M3 x 25 at the corners, 4 x M3 x 12 into the bottom bars) with the bearing
   stack and GY-271 in place, as in v1. Press the 4 cross nuts into the ring's gussets and screw the ring on (4 x M3 x 20
   at the corners, 4 x M3 x 12 into the servo bars). The frame is now a closed box. Each side frame is held by 8 M3: 4 to the base and 4 to the ring.
3. Fit the servos into the servo bars (flush, 2 x M2 x 8 each), the wings onto the horns, the cells into their pockets, the
   wing sensors into their strips, and run the harnesses.
4. Build the power drawer (pack, buck, fuse, XT60, 100k) and slide it in; one M3 x 10 each side.
5. Build the top drawer (two boards as in Studio, SimpleFOC, MPU) and slide it in.
6. Screw the front panel on (4 x M2 x 8) with both OLEDs, the switch and the touch pad. Leave the side and bottom skins
   off until everything works, then screw them on (8 x M2 x 6 each side, 4 underneath).
7. Screw the top AS5600 onto its carrier (4 x M2 x 6), plug its leads, slide the 2 carrier nuts into the hub from the
   recess and screw the carrier up under the hub (2 x M3 x 10). Slide the 4 cap nuts into the spokes. Put the motor on the
   cross, then the wheel. Lower the cross into the ring with the leads dressed and fit the 4 M3 x 8, then put the cap on
   (4 x M3 x 20). To get back in, take the 4 M3 x 8 out through the cap's lid and lift cross and cap off together.
8. USB-flash once, then follow the README's power-up list.

## 9. Where the decisions came from

- **You chose**:
  - 1U at 1.5x (150 mm cube)
  - a 3S pack
  - no front "ears"
  - two OLEDs, one eye each
  - four solar cells per wing, still two light sensors per wing, flush
- **I decided, after you left the rest to me**:
  - the top split into a ring that stays on, a motor cross that lifts off, and a separate cap (you asked for a spoked
    top frame, a v1-style cap, easy wiring access, and a frame that stays strong with the top off)
  - drawers that slide out the back
  - the frame-and-skins layout (you asked for a robust frame with screw-on panels): rails, drawer grooves and servo bar, 2 mm
    skins on M2 countersunk self-tappers; side frames as pocketed plates with rounded window corners (your reference
    picture), no braces
  - the 2 x 2 cell grid wired 2S2P, and the sensor strip at the wing tip, at ±20° and 15° outward
  - the bus layout
  - the print settings
  - everything in section 7
