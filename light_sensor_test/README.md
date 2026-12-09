# Light sensor test

A small test firmware for the Pico 2 W, separate from `satellite_combined`. The wheel stays off. It checks the two
front light sensors and the MPU-6050 gyro by hand.

- The Pico's own LED stays **on while looking** and goes **off when the flashlight is straight ahead**, within
  ±5° between the two front BH1750s. Turn the satellite by hand and the LED goes out as the light crosses the middle.
- At power-up the gyro is calibrated, and only while the satellite is held still. Then the room light is read, so
  keep the flashlight **off** for the first few seconds.
- USB serial prints the left/right lux, the light's angle off centre, the gyro rate and the heading the gyro
  has added up, five times a second.

## Wiring (same as the satellite)

| Part | Pico |
| --- | --- |
| MPU-6050 | I2C0: SDA GP0 (pin 1), SCL GP1 (pin 2), 3V3, GND; AD0 to GND (0x68) |
| Right front BH1750 | I2C1: SDA GP10 (pin 14), SCL GP11 (pin 15), 3V3, GND; ADDR to GND (0x23) |
| Left front BH1750 | same I2C1 wires; ADDR to 3V3 (0x5C) |
| LED | the Pico 2 W's own LED, nothing to wire |

## Commands (USB serial, 115200)

| Command | Does |
| --- | --- |
| `cal` | Recalibrate the gyro (keep the satellite still) |
| `room` | Read the room light again (flashlight off) |
| `zero` | Set the heading back to 0 |
| `width <deg>` | How close to centre counts as found (default 5) |
| `bright <lux>` | How far above room light the flashlight must be (default 20) |

## Build and flash

```bash
cmake -S light_sensor_test -B build-light && cmake --build build-light
```

Then hold BOOTSEL, plug in the Pico, and copy `build-light/lightled.uf2` onto the RP2350 drive. On a Mac whose
newest SDK breaks the host tools, set `SDKROOT` to an older `MacOSX26*.sdk` first, as `test/run.sh` does.
