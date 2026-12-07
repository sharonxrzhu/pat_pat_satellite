#!/usr/bin/env python3
"""A pretend satellite, for trying the ground station without the hardware.

    python3 ground/fake_sat.py                 # serves on 127.0.0.1:4242 and sends the beacon
    python3 ground/station.py --host 127.0.0.1

It speaks the same lines as the firmware: TEL telemetry, TEST results, and short replies to the commands. The numbers
are made up (a slow sun sweep, a wheel that follows its command); nothing here checks real parts.

The screen (`screen on`, `mood`) is drawn by the firmware's own eyes.c (Nina's eyes), built for the Mac by
satellite_combined/test/run.sh as satellite_combined/build-test/libeyes.dylib. Xinrong's face needs the Pico, so the
pretend satellite always shows Nina's eyes.

It behaves like the v2 build: a 3S pack read through the divider (VBAT_SENSE 1, about 11.6 V), the solar reading on
(SOLAR_SENSE 1), the bottom compass on (BODY_COMPASS 1), the four wing light sensors (two per wing tip,
upper and lower) with each wing's tilt and the sun estimate's view, the 2S2P wing cells on 22 ohm, two eye screens (EYES lines carry both), the virtual battery the wings charge, `cal` / `id` with made-up results, the X15
remote off, and `turn <deg/s>` from the Controller page (dropped after 1.5 s unless repeated, then the motor turns off
once the wheel has unloaded). The light is 15 deg above the wings' plane; `wings on` makes them aim at it.
"""
import base64
import ctypes
from pathlib import Path
import argparse
import json
import math
import random
import socket
import threading
import time

MOODS = ["idle", "search", "turn", "happy", "worried", "startled", "tired", "fault"]  # same order as eyes.h
EYES_LIB = Path(__file__).resolve().parent.parent / "satellite_combined" / "build-test" / "libeyes.dylib"


def load_eyes():
    try:
        lib = ctypes.CDLL(str(EYES_LIB))
    except OSError:
        print(f"no {EYES_LIB}: run satellite_combined/test/run.sh to build it; the screen stays blank", flush=True)
        return None
    lib.eyes_draw.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_float, ctypes.c_uint32]
    lib.eyes_draw.restype = None
    try:  # v2: the two portrait eye screens, and the gauge, as the firmware does them
        lib.screens_face_to_portraits.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p]
        lib.screens_face_to_portraits.restype = None
        lib.hud_battery.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int, ctypes.c_float, ctypes.c_bool, ctypes.c_uint32]
        lib.hud_battery.restype = None
    except AttributeError:
        print("libeyes.dylib is from before the portrait screens: rerun satellite_combined/test/run.sh", flush=True)
        return None
    return lib


TCP_PORT = 4242
BEACON_PORT = 4243

# (test group, check name, verdict, detail): the same names and wording the firmware's selftest.c prints
TESTS = [
    ("i2c", "i2c0.68", "PASS", "MPU-6050 answers at 0x68"),
    ("i2c", "i2c0.23", "PASS", "rear BH1750 (J6) answers at 0x23"),
    ("i2c", "i2c0.3c", "PASS", "left eye OLED answers at 0x3C"),
    ("i2c", "i2c0.3d", "PASS", "right eye OLED (address moved to 0x3D) answers at 0x3D"),
    ("i2c", "i2c0.compass", "PASS", "bottom compass (J18/J19) answers: QMC5883L at 0x0D"),
    ("i2c", "i2c.wing_right", "PASS", "right wing, GP18 SDA / GP19 SCL: both BH1750s answer (0x23 upper, 0x5C lower)"),
    ("i2c", "i2c.wing_left", "PASS", "left wing, GP16 SDA / GP17 SCL: both BH1750s answer (0x23 upper, 0x5C lower)"),
    ("imu", "imu.id", "PASS", "WHO_AM_I 0x68, a real MPU-6050"),
    ("imu", "imu.int", "PASS", "INT on GP15 follows the gyro's data-ready"),
    ("imu", "imu.gyro", "PASS", "held still: drift 0.04 deg/s, noise 0.031 deg/s"),
    ("adc", "adc", "PASS", "Pico ADC: battery GP26, wings GP27 and GP28"),
    ("adc", "adc.battery", "PASS", "11.62 V (3 cells, 3.87 V each)"),
    ("adc", "adc.wing_right", "PASS", "GP27 2.95 mV, 396 uW, range 0.256 V; shine a light on it and run again: should rise"),
    ("adc", "adc.wing_left", "PASS", "GP28 2.84 mV, 367 uW, range 0.256 V; shine a light on it and run again: should rise"),
    ("light", "light.rear", "PASS", "212 lux"),
    *[("light", f"light.{w}_{k}", "PASS", f"{k} {lux} lux (gain 1.000); cover it and run again: should drop")
      for w in ("right", "left") for (k, lux) in (("upper", 352), ("lower", 298))],
    ("enc", "enc.wheel", "PASS", "magnet good: agc 128 of 255, magnitude 1980"),
    ("enc", "enc.body", "PASS", "magnet good: 1.42 gauss, calibrated"),
    ("driver", "driver", "PASS", "nFT high: no fault reported (also reads high with the pack unplugged: check the DROK display)"),
    ("driver", "driver.motor_core", "PASS", "motor loop worst 41 us of 200, 0 late"),
    ("wifi", "wifi", "PASS", "ground station connected over Wi-Fi"),
    ("wifi", "bluetooth", "PASS", "advertising as \"PatPat\", no ground station on it"),
    ("oled", "oled.left", "LOOK", "left eye's screen (0x3C) should have gone all white, then a fine checkerboard"),
    ("oled", "oled.right", "LOOK", "right eye's screen (0x3D) should have gone all white, then a fine checkerboard"),
    ("led", "led", "LOOK", "status LED (D2, GP8) should have blinked 3 times"),
    ("buzzer", "buzzer", "LOOK", "3 short beeps (GP14). Silent but beeping between? Flip BUZZER_ON in config.h"),
]
MOVING = {
    "servos": [("servo.right", "LOOK", "right wing: flat, cells up 30 deg, down 30 deg, flat. Wrong way? flip WING_RIGHT_SIGN"),
               ("servo.left", "LOOK", "left wing: flat, cells up 30 deg, down 30 deg, flat. Wrong way? flip WING_LEFT_SIGN")],
    "wheel": [("wheel.align", "PASS", "7 pole pairs, direction 1"),
              ("wheel.spin", "PASS", "asked 300 rpm, got 296 rpm at 1.4 V; loop worst 44 us")],
    "phases": [("phases.fwd", "PASS", "the rotor followed the field round, 7 pole pairs"),
               ("phases.back", "PASS", "the rotor followed the field back, 7 pole pairs")],
}
# `cal` and `id`: the same check names calib.c prints, made-up numbers
CAL_STILL = [("cal.gyro_bias", "PASS", "bias -1.270 deg/s, noise 0.031 deg/s, held still 2 s"),
             ("cal.compass", "PASS", "QMC5883L, 1.42 gauss, body at 12.3 deg, steady to 0.08 deg"),
             ("cal.lights", "PASS", "wings R 352 298 L 340 296 lux (upper lower), rear 212; cells R 312 L 298 mV"),
             ("cal.wing_gains", "PASS", "R 0.98 1.03 L 1.01 0.99 (upper lower), at 322 lux")]
CAL_MOVE = [("cal.align", "PASS", "7 pole pairs, direction 1"),
            ("cal.gyro_sign", "PASS", "GYRO_SIGN -1 (was -1): gyro -48.7 deg raw, compass 52.4 deg"),
            ("cal.gyro_scale", "PASS", "GYRO_SCALE 1.0764 (was 1.0764)"),
            ("cal.wheel_sign", "PASS", "WHEEL_SIGN -1 (was -1): encoder -152 rpm, body turned +52.4 deg"),
            ("cal.save", "PASS", "saved to flash at 0x3FC000: gyro bias, gyro sign, gyro scale, wheel sign, compass fit, wing sensor gains")]
ID_TESTS = {"inertia": [("id.inertia.up", "PASS", "J_body 5.24e-03 kg m^2 (drag fitted with it 3.92 mN m; ignoring drag 6.61e-03), 65 samples"),
                        ("id.inertia.down", "PASS", "J_body 5.15e-03 kg m^2 (drag fitted with it 3.95 mN m; ignoring drag 6.48e-03), 63 samples")],
            "drag": [("id.drag.up", "PASS", "drag 4.08 mN m + 0.79 mN m per rad/s, from 48 deg/s, fit r2 0.97, 212 samples"),
                     ("id.drag.down", "PASS", "drag 3.95 mN m + 0.83 mN m per rad/s, from 46 deg/s, fit r2 0.96, 198 samples")]}
VB_CAPACITY_J, VB_LOAD_W = 7.2, 0.002   # config.h VBATT_CAPACITY_J, VBATT_LOAD_W
SUN_EL = 15.0                            # deg, the pretend light above the wings' plane
HEAD_TILT, HEAD_CANT = 20.0, 15.0        # config.h: each wing's sensors tilted up/down about the hinge, canted outward
SPAN_MM, BULB_MM = 167.2, 600.0          # the sensors' distance from the axle (CAD), and the pretend bulb's
LOAD_OHMS = 22.0                         # config.h WING_LOAD_OHMS: each wing's 2S2P cells across it


def sensor_normal(wing, s, angle):
    """pointing.h's sensor normal in the body frame (x nose, y left, z up): wing 0 right, 1 left; s 0 upper, 1 lower"""
    a, c, t = math.radians(HEAD_TILT) * (-1 if s else 1), math.radians(HEAD_CANT), math.radians(angle)
    nf, ne, no = math.cos(c) * math.cos(a), math.cos(c) * math.sin(a), math.sin(c) * (1 if wing else -1)
    return (math.cos(t) * nf - math.sin(t) * ne, no, math.sin(t) * nf + math.cos(t) * ne)


class Sat:
    def __init__(self):
        self.t0 = time.time()
        self.mode = "idle"
        self.point = "search"
        self.target = 0.0
        self.wheel = 0.0
        self.tele_ms = 0
        self.wings = [0.0, 0.0]
        self.lock = threading.Lock()
        self.sun = 0.0
        self.mood_override = None
        self.screen_ms = 0
        self.frame = bytes(2048)  # the two portrait eye screens, left then right
        self.body_cal = 0
        self.calbody_until = 0.0
        self.solar = True       # SOLAR_SENSE 1
        self.wings_follow = False
        self.vb_j = VB_CAPACITY_J * 0.5   # VBATT_START_PCT 50
        self.vb_low = False
        self.vb_in = 0.0
        self.last_tele = time.time()
        self.cal_saved = False
        self.cal_last = "none"
        self.j_body = 0.0
        self.drag_nm = 0.0
        self.body_deg = 12.3
        self.face = "xinrong"
        self.turn_rate = 0.0   # deg/s asked, + anticlockwise
        self.turn_at = 0.0     # when `turn` last came
        self.gyro = 0.0        # deg/s, + anticlockwise
        self.idle_since = None
        self.tired = 0.0
        self.broken = set()   # `fake break <part>`: lets the Health page's red states be tried without hardware
        self.enc_raw = 0
        self.errs = {"gyro": 0, "rear": 0, "left": 0, "right": 0, "enc": 0}
        self.eyes = load_eyes()
        threading.Thread(target=self.draw_loop, daemon=True).start()

    def mood(self):
        if self.mood_override:
            return self.mood_override
        if abs(self.wheel) > 1500:
            return "startled"
        if self.tired >= 80 or self.vb_low:
            return "tired"
        if self.mode == "idle":
            return "idle"
        if self.mode == "point" and self.point == "locked":
            return "happy"
        return "turn"

    def draw_loop(self):
        """12 frames a second, like the satellite, so the easing looks the same"""
        buf = ctypes.create_string_buffer(1024)
        left, right = ctypes.create_string_buffer(1024), ctypes.create_string_buffer(1024)
        while True:
            if self.eyes:
                self.eyes.eyes_draw(buf, MOODS.index(self.mood()), self.sun / 45.8, self.ms() & 0xFFFFFFFF)
                self.eyes.screens_face_to_portraits(buf, left, right)  # 64 x 128 each, as the viewer sees them
                self.eyes.hud_battery(right, 64, 128, 100 * self.vb_j / VB_CAPACITY_J, self.vb_in > VB_LOAD_W, self.ms() & 0xFFFFFFFF)
                self.frame = left.raw + right.raw
            time.sleep(0.08)

    def ms(self):
        return int((time.time() - self.t0) * 1000)

    def tele(self):
        s = time.time() - self.t0
        if self.mode == "point":
            sun = 40 * math.exp(-((s - self.point_t) / 6)) * math.cos(s)
            self.point = "locked" if abs(sun) < 2 else "turn"
            self.target = -sun * 20
        else:
            sun = 90 * math.sin(s / 10)
        if self.mode == "turn":
            fresh = time.time() - self.turn_at < 1.5
            want = self.turn_rate if fresh else 0.0
            self.gyro += (want - self.gyro) * 0.25
            self.target = -self.gyro * 60  # the wheel spins the other way, about 60x faster (inertia ratio)
            if not fresh and abs(self.gyro) < 1:  # `turn 0` kept coming: holding still, motor stays on
                self.idle_since = self.idle_since or time.time()
                if time.time() - self.idle_since > 2:
                    self.mode, self.target, self.gyro, self.idle_since = "idle", 0.0, 0.0, None
                    self.out_async("turn: nothing asked, wheel unloaded, motor off")
            else:
                self.idle_since = None
        else:
            self.gyro *= 0.8
        self.tired = min(100.0, self.tired + 0.1) if self.mode != "idle" else max(0.0, self.tired - 0.2)
        self.sun = sun
        self.wheel += (self.target - self.wheel) * 0.15
        r = lambda a: a + random.uniform(-a * 0.03, a * 0.03)
        self.body_deg = (self.body_deg + self.gyro * 0.1) % 360
        # the wing sensors: two a wing (upper, lower), canted outward, cosine response to a point bulb SUN_EL up and
        # BULB_MM away seen from each wing tip, plus room light. The wing on the light's side reads more: the yaw.
        # `fake break right` / `left` takes that wing's lower sensor away: it then tracks on power, the yaw carries on
        el, az = math.radians(SUN_EL), math.radians(sun)
        light = (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))
        wlux, tilt, uw, tilt_ok = [], [], [], []
        for w in (0, 1):                                    # right then left; + sun = light on the left
            if self.wings_follow:
                self.wings[w] += (SUN_EL - self.wings[w]) * 0.2
            v = (light[0] * BULB_MM, light[1] * BULB_MM - (SPAN_MM if w else -SPAN_MM), light[2] * BULB_MM)
            d = math.sqrt(sum(c * c for c in v))
            u, near = [c / d for c in v], (BULB_MM / d) ** 2
            broken = ("right", "left")[w] in self.broken
            for k in range(2):
                n = sensor_normal(w, k, self.wings[w])
                wlux.append(0 if k and broken else round(r(30 + 450 * near * max(0.0, sum(a * b for a, b in zip(n, u))))))
            t = math.radians(self.wings[w])
            tilt.append(round(math.degrees(math.atan2(-math.sin(t) * light[0] + math.cos(t) * light[2],
                                                      math.cos(t) * light[0] + math.sin(t) * light[2])), 1))
            tilt_ok.append(int(not broken))
            face = max(0.0, math.cos(t) * light[0] + math.sin(t) * light[2])
            uw.append(round(r(20 + 800 * face), 1) if self.solar else 0)   # 2S2P: twice v2's first two cells
        view = 2 if abs(sun) < 90 else 1
        now = time.time()
        dt, self.last_tele = min(1.0, now - self.last_tele), now
        self.vb_in = sum(uw) * 1e-6
        self.vb_j = max(0.0, min(VB_CAPACITY_J, self.vb_j + (self.vb_in - VB_LOAD_W) * dt))
        pct = 100 * self.vb_j / VB_CAPACITY_J
        self.vb_low = pct < 10 or (self.vb_low and pct < 25)       # VBATT_TIRED_PCT, VBATT_RESTED_PCT
        state = "limp" if not self.wings_follow and self.wings == [0.0, 0.0] else "aiming" if self.wings_follow else "holding"
        return {"t": self.ms(), "mode": self.mode, "point": self.point,
                "motor": "fault" if self.fault() != "none" else "running" if self.mode != "idle" else "off", "fault": self.fault(),
                "sun": round(sun, 2), "gyro": round(math.radians(self.gyro) + random.gauss(0, 0.002), 4),
                "wheel": round(self.wheel),
                "cmd": round(self.target), "volts": 3.1 if self.mode != "idle" else 0,
                "lux": [round(sum(wlux[2:]) / 2), round(sum(wlux[:2]) / 2), round(r(80))],
                "wlux": wlux, "tilt": tilt, "tilt_ok": tilt_ok, "yaw_ok": [1, 1], "view": view,
                "wing_uw": uw, "wing_mv": [round(math.sqrt(u * 1e-6 * LOAD_OHMS) * 1e3, 2) for u in uw],
                "wing_deg": [round(w, 1) for w in self.wings], "wing_state": [state, state], "vbat": 11.62,
                "body": round(self.body_deg, 1), "body_cal": 1, "body_g": 1.42, "body_sat": 0,
                "calbody": int(time.time() < self.calbody_until),
                "low_battery": 0, "seen": {**{k: int(k not in self.broken) for k in ("gyro", "rear", "adc")},
                                       "left": int("left" not in self.broken), "right": int("right" not in self.broken), "oled": int(not {"oled", "oled2"} & self.broken), "body": 1},
                "loop_us": 410, "late": 0, "mood": self.mood(),
                "turn": round(self.turn_rate if self.mode == "turn" and time.time() - self.turn_at < 1.5 else 0, 1),
                "solar": int(self.solar), "compass": 1, "vbat_sense": 1, "tired": round(self.tired),
                "is_tired": int(self.tired >= 80 or self.vb_low), "remote": 0, "face": self.face,
                "vbatt": round(pct, 1), "vb_in_mw": round(self.vb_in * 1e3, 2), "vb_load_mw": VB_LOAD_W * 1e3,
                "vb_charging": int(self.vb_in > VB_LOAD_W), "vb_low": int(self.vb_low), "cal_needed": int(not self.cal_saved)}

    def fault(self):
        b = self.broken
        return "no encoder" if b & {"enc", "i2c1"} else "no magnet" if "nomagnet" in b else \
            "driver" if "nft" in b and self.mode != "idle" else "none"

    def health(self):
        """the firmware's HEALTH line, with `fake break <part>` faults mixed in"""
        b = self.broken
        for k, part in (("gyro", "gyro"), ("rear", "rear"), ("left", "left"), ("right", "right"), ("enc", "enc")):
            if part in b or "i2c1" in b and k == "enc":
                self.errs[k] += 100 if k in ("gyro", "rear") else 2500
        wing_ok = [1, int("right" not in b), 1, int("left" not in b)]   # right upper, lower, left upper, lower
        if "enc" not in b and "i2c1" not in b:
            self.enc_raw = (self.enc_raw + int(self.wheel / 60 * 4096) + random.randint(-2, 2)) % 4096
        raw = round(self.gyro * 131 + random.gauss(0, 6))
        return {"up": self.ms() // 1000, "reset": "brown-out" if "brownout" in b else "power-on",
                "i2c_hz": [100000 if "slowbus" in b else 400000, 400000], "i2c_clear": [1, 0 if "i2c1" in b else 1],
                "gyro": {"ok": int("gyro" not in b), "raw": 32767 if "saturate" in b else 0 if "gyro" in b else raw,
                         "same": 400 if "frozen" in b else 0, "err": self.errs["gyro"], "reinit": 4 if "frozen" in b else 0,
                         "bias": -1.27},
                "rear": {"ok": int("rear" not in b), "raw": 65535 if "saturate" in b else 96, "err": self.errs["rear"]},
                "wing_light": {"ok": wing_ok, "seen": [1] * 4, "raw": [0 if not o else 400 for o in wing_ok],
                               "err": [0, self.errs["right"], 0, self.errs["left"]],
                               "reinit": [0, self.errs["right"] // 25, 0, self.errs["left"] // 25],
                               "gain": [0.98, 1.03, 1.01, 0.99] if self.cal_saved else [1.0] * 4,
                               "bus_clear": [1, 1]},
                "enc": {"jit": (-1 if self.mode != "idle" else 41 if "weak" in b else 3), "raw": self.enc_raw,
                        "err": self.errs["enc"],
                        "status": 0x28 if "magnet" in b else 0x30 if "weak" in b else 0 if "nomagnet" in b else 0x20,
                        "agc": 3 if "magnet" in b else 124 if "weak" in b else 61,
                        "mag": 3900 if "magnet" in b else 420 if "weak" in b else 1820, "pp": 7, "pp_want": 7},
                "drv": {"nft": 0 if "nft" in b else 1, "en": int(self.mode != "idle"), "fault_rpm": 0},
                "core1": {"ticks": self.ms() * 5, "worst": 260 if "late" in b else 140, "late": 900 if "late" in b else 0},
                "servo": [1, 1], "wing_clip": [0, 0], "oled": int(not {"oled", "oled2"} & b),
                "oleds": [int("oled" not in b), int("oled2" not in b)], "oled_err": self.ms() // 10 if "oledbus" in b else 0, "touch": int("touch" in b),
                "pats": 3, "wifi": {"mode": "own network", "rssi": 0, "client": 1, "dropped": 4096 if "wifi" in b else 0},
                "ble": 0, "ota": 0,
                "cal": {"saved": int(self.cal_saved), "needed": int(not self.cal_saved), "have": 15 if self.cal_saved else 1,
                        "last": self.cal_last, "gyro_sign": -1, "gyro_scale": 1.0764, "wheel_sign": -1,
                        "defaults": [-1, 1.0764, -1], "j_body": self.j_body, "drag_mnm": round(self.drag_nm, 2)},
                "compass": {"on": 1, "ok": int("compass" not in b), "chip": "QMC5883L", "cal": 1,
                            "deg": round(self.body_deg, 1), "gauss": 1.42, "sat": 0}}

    def out_async(self, text):
        if getattr(self, "out", None):
            self.out(text)

    def command(self, line, out):
        self.out = out
        w = line.split()
        if not w:
            return
        c = w[0]
        if c == "tele":
            hz = int(w[2]) if len(w) > 2 else 10
            self.tele_ms = 1000 // max(1, min(50, hz)) if len(w) > 1 and w[1] == "on" else 0
        elif c == "status":
            out(f"mode {self.mode}, motor {'running' if self.mode != 'idle' else 'off'}, battery 11.62 V (3 cells)")
            out(f"virtual battery {100 * self.vb_j / VB_CAPACITY_J:.0f}% ({self.vb_j:.2f} of {VB_CAPACITY_J:.2f} J), "
                f"wings {self.vb_in * 1e3:.1f} mW in, {VB_LOAD_W * 1e3:.1f} mW load")
            out("calibration: " + ("saved in flash" if self.cal_saved else "nothing saved, config.h values, CAL NEEDED")
                + "; GYRO_SIGN -1, GYRO_SCALE 1.0764, WHEEL_SIGN -1 (`cal show`)")
            out("wifi: access point PatPat-Sat, 192.168.4.1, ground station connected (fake)")
        elif c == "turn" and len(w) > 1 and w[1] == "off":
            if self.mode == "turn":
                self.mode, self.target = "idle", 0
                out("turn: off, motor off")
        elif c == "turn" and len(w) > 1:
            try:
                rate = max(-34.0, min(34.0, float(w[1])))
            except ValueError:
                rate = 0.0
            if self.mode != "turn":  # `turn 0` too: hold still actively
                self.mode = "turn"
            if self.mode == "turn" and rate != self.turn_rate:
                out(f"turn: {abs(rate):.1f} deg/s " + ("anticlockwise" if rate > 0 else "clockwise" if rate < 0 else "(holding still)"))
            self.turn_rate, self.turn_at = rate, time.time()
        elif c == "solar" and len(w) > 1:
            self.solar = w[1] == "on"
            out(f"solar reading {'on' if self.solar else 'off'} (GP27 right, GP28 left)")
        elif c == "face":
            self.face = "nina" if len(w) > 1 and w[1] == "nina" else "xinrong"
            out("face: " + ("Nina's eyes" if self.face == "nina" else "Xinrong's face"))
        elif c == "calbody":
            if len(w) > 1 and w[1] == "zero":
                self.body_deg = 0.0
                out("body angle is 0 here now")
            elif self.mode != "idle":
                out("refused: stop first, then turn the body by hand")
            else:
                self.calbody_until = time.time() + 8
                out("calbody: turn the body slowly by hand, one full turn and a bit, on the stand. It stops by itself "
                    "(or `calbody done`, `calbody stop`)")
        elif c == "bodycal":
            out("BODYCAL none" if len(w) == 1 else "bodycal: taken (fake)")
        elif c == "vbatt":
            if len(w) > 1:
                try:
                    self.vb_j = VB_CAPACITY_J * max(0.0, min(100.0, float(w[1]))) / 100
                except ValueError:
                    pass
            out(f"virtual battery {100 * self.vb_j / VB_CAPACITY_J:.0f}%, wings {self.vb_in * 1e3:.1f} mW in, {VB_LOAD_W * 1e3:.1f} mW load")
        elif c == "hud":
            out("battery gauge on the screen " + ("off" if len(w) > 1 and w[1] == "off" else "on"))
        elif c == "wings" and len(w) > 1:
            self.wings_follow = w[1] == "on"
            if not self.wings_follow:
                self.wings = [0.0, 0.0]
            out("wings: aiming on the wing light sensors" if self.wings_follow else "wings limp")
        elif c == "cal":
            self.run_cal(w[1] if len(w) > 1 else "", out)
        elif c == "id":
            self.run_id(w[1] if len(w) > 1 else "", out)
        elif c == "ota":
            out("ota: port 4244, ready")
        elif c == "stop":
            self.mode, self.target = "idle", 0
            out("motor off, wheel coasting")
        elif c == "point":
            self.mode, self.point_t = "point", time.time() - self.t0
            out("pointing at the sun")
        elif c == "wheel" and len(w) > 1:
            self.mode, self.target = "wheel", max(-2000.0, min(2000.0, float(w[1])))
        elif c == "wing" and len(w) > 2:
            side = 1 if w[1].startswith("l") else 0
            self.wings[side] = max(-85.0, min(85.0, float(w[2])))
            out(f"{'left' if side else 'right'} wing held at {self.wings[side]:.0f} deg")
        elif c == "mood":
            self.mood_override = w[1] if len(w) > 1 and w[1] in MOODS else None
            out(f"eyes: {self.mood_override or 'mood follows what the satellite does'}")
        elif c == "screen":
            hz = int(w[2]) if len(w) > 2 else 4
            self.screen_ms = 1000 // max(1, min(12, hz)) if len(w) > 1 and w[1] == "on" else 0
        elif c == "fake" and len(w) > 2 and w[1] in ("break", "fix"):
            parts = {"gyro", "frozen", "rear", "left", "right", "compass", "enc", "magnet", "nft", "i2c1", "oled", "oled2", "brownout", "weak", "nomagnet", "oledbus",
                     "late", "wifi", "touch", "saturate", "slowbus"}
            if w[2] == "all" and w[1] == "fix":
                self.broken.clear()
            elif w[2] in parts:
                (self.broken.add if w[1] == "break" else self.broken.discard)(w[2])
            out(f"fake: broken now {sorted(self.broken) or 'nothing'} (parts: {' '.join(sorted(parts))})")
        elif c == "ping":
            out(f"pong {self.ms()}")
        elif c == "test":
            self.run_test(w[1] if len(w) > 1 else "", out)
        else:
            out(f"(fake satellite) ok: {line}")

    def run_test(self, which, out):
        if not which:
            out("tests: all (nothing moves), i2c, imu, adc, light, enc, driver, wifi, oled, led, buzzer; "
                "moving: servos, wheel, phases (steps the field round one turn)")
            return
        out(f"TEST BEGIN {which}")
        counts = {"PASS": 0, "FAIL": 0, "WARN": 0, "LOOK": 0, "SKIP": 0}
        picked = [t[1:] for t in TESTS if which in ("all", t[0])] + MOVING.get(which, [])
        for name, verdict, detail in picked:
            time.sleep(0.1)
            out(f"TEST {name} {verdict} {detail}")
            counts[verdict] += 1
        if not picked:
            out(f"TEST UNKNOWN {which}")
        out("TEST END pass={PASS} fail={FAIL} warn={WARN} look={LOOK}".format(**counts))

    def run_checks(self, name, picked, title, out, extra=()):
        """`cal` and `id` print like a test (TEST BEGIN ... END) and then a table, as calib.c does"""
        out(f"TEST BEGIN {name}")
        counts = {"PASS": 0, "FAIL": 0, "WARN": 0, "LOOK": 0, "SKIP": 0}
        for check, verdict, detail in picked:
            time.sleep(0.3)
            out(f"TEST {check} {verdict} {detail}")
            counts[verdict] += 1
        out(title)
        for check, verdict, detail in picked:
            out(f"  {check:<17} {verdict:<5} {detail}")
        for line in extra:
            out(line)
        out("TEST END pass={PASS} fail={FAIL} warn={WARN} look={LOOK}".format(**counts))
        return counts

    def run_cal(self, arg, out):
        if arg == "show":
            out(f"cal: {'record in flash' if self.cal_saved else 'nothing saved'}, last run this power-on: {self.cal_last}")
            out("  in use: GYRO_SIGN -1, GYRO_SCALE 1.0764, WHEEL_SIGN -1   (config.h defaults -1, 1.0764, -1)")
            return
        if arg == "forget":
            self.cal_saved = False
            out("cal: record erased, back to config.h's values. CAL NEEDED")
            return
        if arg == "gains":
            self.run_checks("cal_gains", CAL_STILL[-2:] + CAL_MOVE[-1:], "CAL RESULTS (wing sensor gains)", out)
            self.cal_saved = True
            return
        if arg not in ("", "still", "save"):
            out("cal: `cal` (the wheel moves: battery on, body free), `cal still`, `cal gains` (paper over each wing "
                "tip: equalises the four sensors), `cal show`, `cal save`, `cal forget`")
            return
        if self.mode != "idle":
            self.run_checks("cal", [("cal", "FAIL", "refused: `stop` first")], "CAL RESULTS", out)
            self.cal_last = "FAIL"
            return
        if arg == "save":
            self.run_checks("cal_save", CAL_MOVE[-1:], "CAL RESULTS", out)
            self.cal_saved = True
            return
        picked = CAL_STILL + ([("cal.wheel", "SKIP", "cal still: the wheel was not moved. `cal` runs the pulse (the body turns)")]
                              if arg == "still" else CAL_MOVE)
        if arg == "":
            self.mode = "cal"
            self.body_deg += 52.4
        c = self.run_checks("cal_still" if arg == "still" else "cal", picked,
                            "CAL RESULTS (still checks only)" if arg == "still" else "CAL RESULTS", out,
                            ["  in use: GYRO_SIGN -1, GYRO_SCALE 1.0764, WHEEL_SIGN -1   (config.h defaults -1, 1.0764, -1)"])
        self.mode = "idle"
        self.cal_last = "FAIL" if c["FAIL"] else "WARN" if c["WARN"] else "PASS"
        if arg == "":
            self.cal_saved = True

    def run_id(self, arg, out):
        if arg not in ID_TESTS:
            out("id: `id inertia` (a wheel step: body inertia), `id drag` (a spin and coast-down: the stand's drag). "
                "Battery on, body free, `cal` first")
            return
        if self.mode != "idle":
            self.run_checks(f"id_{arg}", [(f"id.{arg}", "FAIL", "refused: `stop` first")], f"ID {arg.upper()} RESULTS", out)
            return
        picked = ([] if self.cal_saved else
                  [("id.signs", "WARN", "`cal` has not been run: using config.h's signs; a wrong sign spoils the answer")]) + ID_TESTS[arg]
        if arg == "inertia":
            self.j_body = 5.195e-3
            extra = ["ID inertia: J_body 5.2e-03 kg m^2, config.h has 5.40e-03. Suggest: #define BODY_INERTIA 5.2e-3f"]
        else:
            self.drag_nm = 4.0e-3
            extra = ["ID drag: stand bearing 4.02 mN m constant + 0.81 mN m per rad/s, with J_body 5.40e-03 kg m^2 (config.h)."]
        self.mode = "id"
        self.run_checks(f"id_{arg}", picked, f"ID {arg.upper()} RESULTS", out, extra)
        self.mode = "idle"

def serve_client(conn, sat):
    lock = threading.Lock()
    alive = [True]

    def out(text):
        with lock:
            try:
                conn.sendall((text + "\r\n").encode())
            except OSError:
                alive[0] = False

    def tele_loop():
        last_health = 0.0
        while alive[0]:
            if sat.tele_ms:
                out("TEL " + json.dumps(sat.tele(), separators=(",", ":")))
                if time.time() - last_health >= 1:
                    last_health = time.time()
                    out("HEALTH " + json.dumps(sat.health(), separators=(",", ":")))
                time.sleep(sat.tele_ms / 1000)
            else:
                time.sleep(0.1)

    def screen_loop():
        while alive[0]:
            if sat.screen_ms:
                out("EYES " + base64.b64encode(sat.frame).decode())
                time.sleep(sat.screen_ms / 1000)
            else:
                time.sleep(0.1)

    out("Pat Pat (fake satellite): ground station connected. Type help.")
    threading.Thread(target=tele_loop, daemon=True).start()
    threading.Thread(target=screen_loop, daemon=True).start()
    buf = b""
    try:
        while alive[0]:
            data = conn.recv(1024)
            if not data:
                break
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                threading.Thread(target=sat.command, args=(line, out), daemon=True).start()
    except OSError:
        pass
    alive[0] = False
    conn.close()


def beacon(ip, port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    while True:
        msg = f"PATPAT {ip} {port} free".encode()
        for dest in ("255.255.255.255", "127.0.0.1"):
            try:
                s.sendto(msg, (dest, BEACON_PORT))
            except OSError:
                pass
        time.sleep(1)


def main():
    ap = argparse.ArgumentParser(description="pretend Pat Pat satellite")
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=TCP_PORT)
    args = ap.parse_args()
    sat = Sat()
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.bind, args.port))
    srv.listen(1)
    threading.Thread(target=beacon, args=(args.bind, args.port), daemon=True).start()
    print(f"fake satellite on {args.bind}:{args.port}, beacon on UDP {BEACON_PORT}. Ctrl-C quits.", flush=True)
    try:
        while True:
            conn, addr = srv.accept()
            print(f"ground station connected from {addr[0]}", flush=True)
            threading.Thread(target=serve_client, args=(conn, sat), daemon=True).start()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
