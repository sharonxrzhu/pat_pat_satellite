#!/usr/bin/env python3
"""A pretend satellite, for trying the ground station without the hardware.

    python3 ground/fake_sat.py                 # serves on 127.0.0.1:4242 and sends the beacon
    python3 ground/station.py --host 127.0.0.1

It speaks the same lines as the firmware: TEL telemetry, TEST results, and short replies to the commands. The numbers
are made up (a slow sun sweep, a wheel that follows its command); nothing here checks real parts.

The screen (`screen on`, `mood`) is drawn by the firmware's own eyes.c (Nina's eyes), built for the Mac by
satellite_combined/test/run.sh as satellite_combined/build-test/libeyes.dylib. Xinrong's face needs the Pico, so the
pretend satellite always shows Nina's eyes.

It behaves like the ninas-branch build: no battery reading (VBAT_SENSE 0), solar reading off until `solar on`,
bottom compass off, the X15 remote off, and `turn <deg/s>` from the Controller page (dropped after 1.5 s unless
repeated, then the motor turns off once the wheel has unloaded).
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
    return lib


TCP_PORT = 4242
BEACON_PORT = 4243

# (test group, check name, verdict, detail): the same names and wording the firmware's selftest.c prints
TESTS = [
    ("i2c", "i2c0.68", "PASS", "MPU-6050 answers at 0x68"),
    ("i2c", "i2c0.23", "PASS", "rear BH1750 (J6) answers at 0x23"),
    ("i2c", "i2c0.3c", "PASS", "OLED (J5) answers at 0x3C"),
    ("i2c", "i2c0.40", "PASS", "INA219 battery monitor answers at 0x40"),
    ("i2c", "i2c0.compass", "SKIP", "bottom compass off (BODY_COMPASS 0)"),
    ("imu", "imu.id", "PASS", "WHO_AM_I 0x68, a real MPU-6050"),
    ("imu", "imu.int", "PASS", "INT on GP15 follows the gyro's data-ready"),
    ("imu", "imu.gyro", "PASS", "held still: drift 0.04 deg/s, noise 0.031 deg/s"),
    ("adc", "adc", "PASS", "Pico ADC: wings GP27 and GP28 (GP26 unused)"),
    ("adc", "adc.battery", "PASS", "7.82 V (2 cells, 3.91 V each), INA219"),
    ("adc", "adc.current", "PASS", "0.181 A out of the pack, motor off"),
    ("adc", "adc.wing_right", "PASS", "GP27 312.00 mV, 2071 uW, range 3.300 V; shine a light on it and run again: should rise"),
    ("adc", "adc.wing_left", "PASS", "GP28 298.00 mV, 1889 uW, range 3.300 V; shine a light on it and run again: should rise"),
    ("light", "light.rear", "PASS", "212 lux"),
    ("light", "light.front_right", "PASS", "355 lux"),
    ("light", "light.front_left", "PASS", "340 lux"),
    ("enc", "enc.wheel", "SKIP", "N20 wheel runs without an encoder (WHEEL_N20 1)"),
    ("enc", "enc.body", "SKIP", "bottom compass off (BODY_COMPASS 0)"),
    ("driver", "driver", "PASS", "nFT high: no fault reported (also reads high with the pack unplugged: check the DROK display)"),
    ("driver", "driver.motor_core", "PASS", "motor loop worst 41 us of 200, 0 late"),
    ("wifi", "wifi", "PASS", "ground station connected over Wi-Fi"),
    ("wifi", "bluetooth", "PASS", "advertising as \"PatPat\", no ground station on it"),
    ("oled", "oled", "LOOK", "the screen should have gone all white, then a fine checkerboard"),
    ("led", "led", "LOOK", "status LED (D2, GP8) should have blinked 3 times"),
    ("buzzer", "buzzer", "LOOK", "3 short beeps (GP14). Silent but beeping between? Flip BUZZER_ON in config.h"),
]
MOVING = {
    "servos": [("servo.right", "LOOK", "right wing: flat, cells up 30 deg, down 30 deg, flat. Wrong way? flip WING_RIGHT_SIGN"),
               ("servo.left", "LOOK", "left wing: flat, cells up 30 deg, down 30 deg, flat. Wrong way? flip WING_LEFT_SIGN")],
    "wheel": [("wheel.align", "SKIP", "N20 brushed motor: nothing to align"),
              ("wheel.spin", "WARN", "drove 300 rpm open loop at 3.1 V for 1.5 s: no encoder, so look that it turned")],
}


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
        self.frame = bytes(1024)
        self.body_cal = 0
        self.calbody_until = 0.0
        self.solar = True  # SOLAR_SENSE 1: the ADS1115 reads the wings from power-up
        self.face = "xinrong"
        self.turn_rate = 0.0   # deg/s asked, + anticlockwise
        self.turn_at = 0.0     # when `turn` last came
        self.gyro = 0.0        # deg/s, + anticlockwise
        self.yaw = 0.0  # deg, the gyro added up, like the firmware's TEL "yaw"
        self.idle_since = None
        self.tired = 0.0
        self.broken = set()   # `fake break <part>`: lets the Health page's red states be tried without hardware
        self.enc_raw = 0
        self.errs = {"gyro": 0, "rear": 0, "left": 0, "right": 0, "enc": 0}
        self.parts_off = set()  # `part <name> off` from the Health page
        self.eyes = load_eyes()
        threading.Thread(target=self.draw_loop, daemon=True).start()

    def mood(self):
        if self.mood_override:
            return self.mood_override
        if abs(self.wheel) > 1500:
            return "startled"
        if self.tired >= 80:
            return "tired"
        if self.mode == "idle":
            return "idle"
        if self.mode == "point" and self.point == "locked":
            return "happy"
        return "turn"

    def draw_loop(self):
        """12 frames a second, like the satellite, so the easing looks the same"""
        buf = ctypes.create_string_buffer(1024)
        while True:
            if self.eyes:
                self.eyes.eyes_draw(buf, MOODS.index(self.mood()), self.sun / 45.8, self.ms() & 0xFFFFFFFF)
                self.frame = buf.raw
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
        self.yaw += self.gyro * 0.1  # telemetry steps are about 0.1 s apart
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
        return {"t": self.ms(), "mode": self.mode, "point": self.point,
                "motor": "fault" if self.fault() != "none" else "running" if self.mode != "idle" else "off", "fault": self.fault(),
                "sun": round(sun, 2), "gyro": round(math.radians(self.gyro) + random.gauss(0, 0.002), 4),
                "wheel": round(self.wheel),
                "cmd": round(self.target), "volts": 3.1 if self.mode != "idle" else 0,
                "lux": [round(r(300 + 200 * math.cos(math.radians(sun - 30)))), round(r(300 + 200 * math.cos(math.radians(sun + 30)))), round(r(80))],
                "wing_uw": [round(r(400), 1), round(r(380), 1)] if self.solar and "adc" not in self.broken else [0, 0],
                "wing_mv": [312.0, 298.0] if self.solar and "adc" not in self.broken else [0, 0],
                "wing_deg": self.wings[:], "wing_state": ["holding", "holding"],
                "touch": int(self.ms() % 9000 < 700), "servo_us": [round(1500 + 10 * self.wings[0]), round(1500 - 10 * self.wings[1])],
                "acc": [round(random.gauss(0.01, 0.004), 3), round(random.gauss(-0.02, 0.004), 3), round(random.gauss(1.0, 0.004), 3)],
                "gxy": [round(random.gauss(0.3, 0.05), 2), round(random.gauss(-0.4, 0.05), 2)], "imu_c": 27.4, "yaw": round(self.yaw, 2),
                "vbat": None if "ina" in self.broken else round(7.82 + random.gauss(0, 0.01), 2),
                "ibat": None if "ina" in self.broken else round((0.62 if self.mode != "idle" else 0.18) + random.gauss(0, 0.01), 3),
                "body": 0.0, "body_cal": 0, "body_g": 0, "body_sat": 0, "calbody": 0,
                "low_battery": 0, "seen": {**{k: int(k not in self.broken and not (k in ("left", "right") and "i2c1" in self.broken))
                                       for k in ("gyro", "rear", "left", "right", "adc", "oled")}, "body": 0},
                "loop_us": 410, "late": 0, "mood": self.mood(),
                "turn": round(self.turn_rate if self.mode == "turn" and time.time() - self.turn_at < 1.5 else 0, 1),
                "solar": int(self.solar), "compass": 0, "vbat_sense": 1, "tired": round(self.tired),
                "is_tired": int(self.tired >= 80), "remote": 0, "face": self.face}

    def fault(self):
        b = self.broken
        return "no encoder" if b & {"enc", "i2c1"} else "no magnet" if "nomagnet" in b else \
            "driver" if "nft" in b and self.mode != "idle" else "none"

    def health(self):
        """the firmware's HEALTH line, with `fake break <part>` faults mixed in"""
        b = self.broken
        for k, part in (("gyro", "gyro"), ("rear", "rear"), ("left", "left"), ("right", "right"), ("enc", "enc")):
            if part in b or "i2c1" in b and k in ("left", "right", "enc"):
                self.errs[k] += 100 if k in ("gyro", "rear") else 2500
        if "enc" not in b and "i2c1" not in b:
            self.enc_raw = (self.enc_raw + int(self.wheel / 60 * 4096) + random.randint(-2, 2)) % 4096
        raw = round(self.gyro * 131 + random.gauss(0, 6))
        return {"up": self.ms() // 1000, "reset": "brown-out" if "brownout" in b else "power-on",
                "i2c_hz": [100000 if "slowbus" in b else 400000, 400000], "i2c_clear": [1, 0 if "i2c1" in b else 1],
                "gyro": {"ok": int("gyro" not in b), "raw": 32767 if "saturate" in b else 0 if "gyro" in b else raw,
                         "same": 400 if "frozen" in b else 0, "err": self.errs["gyro"], "reinit": 4 if "frozen" in b else 0,
                         "bias": -1.27},
                "rear": {"ok": int("rear" not in b), "raw": 65535 if "saturate" in b else 96, "err": self.errs["rear"]},
                "front_err": [self.errs["left"], self.errs["right"]],
                "enc": {"jit": (-1 if self.mode != "idle" else 41 if "weak" in b else 3), "raw": self.enc_raw,
                        "err": self.errs["enc"],
                        "status": 0x28 if "magnet" in b else 0x30 if "weak" in b else 0 if "nomagnet" in b else 0x20,
                        "agc": 3 if "magnet" in b else 124 if "weak" in b else 61,
                        "mag": 3900 if "magnet" in b else 420 if "weak" in b else 1820, "pp": 7, "pp_want": 7},
                "drv": {"nft": 0 if "nft" in b else 1, "en": int(self.mode != "idle"), "fault_rpm": 0},
                "core1": {"ticks": self.ms() * 5, "worst": 260 if "late" in b else 140, "late": 900 if "late" in b else 0},
                "servo": [1, 1], "wing_clip": [0, 0], "oled": int("oled" not in b), "oled_err": self.ms() // 10 if "oledbus" in b else 0,
                "adc": int("adc" not in b), "adc_err": self.ms() // 10 if "adc" in b else 0, "adc_kind": "pico",
                "ina": {"ok": int("ina" not in b), "err": self.ms() // 100 if "ina" in b else 0}, "touch": int("touch" in b),
                "pats": 3, "wifi": {"mode": "own network", "rssi": 0, "client": 1, "dropped": 4096 if "wifi" in b else 0},
                "ble": 0, "ota": 0, "wheel": "n20", "wheel_max": 700,
                "cal": {"gain": [1.0, 1.0, 1.0], "gyro_scale": 1.0764, "turncal": 0, "turn_deg": 0.0,
                        "servo": [[1500.0, 10.0, 1], [1500.0, 10.0, -1]]},
                "off": sorted(self.parts_off)}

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
            out(f"mode {self.mode}, motor {'running' if self.mode != 'idle' else 'off'}, battery not read (no divider, VBAT_SENSE 0), tiredness {self.tired:.0f}%")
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
        elif c in ("calbody", "bodycal"):
            out(f"{c}: bottom compass is off (BODY_COMPASS 0 in config.h)")
        elif c == "part" and len(w) > 2 and w[2] in ("on", "off"):
            (self.parts_off.discard if w[2] == "on" else self.parts_off.add)(w[1])
            out(f"part {w[1]} {w[2]}")
        elif c == "ota":
            out("ota: port 4244, ready")
        elif c == "stop":
            self.mode, self.target = "idle", 0
            out("motor off, wheel coasting")
        elif c == "point":
            self.mode, self.point_t = "point", time.time() - self.t0
            out("pointing at the sun")
        elif c == "wheel" and len(w) > 1:
            self.mode, self.target = "wheel", max(-700.0, min(700.0, float(w[1])))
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
            parts = {"gyro", "frozen", "rear", "left", "right", "enc", "magnet", "nft", "i2c1", "oled", "brownout", "weak", "nomagnet", "oledbus",
                     "late", "wifi", "touch", "saturate", "slowbus", "adc", "ina"}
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
            out("tests: all (nothing moves), i2c, imu, adc, light, enc, driver, wifi, oled, led, buzzer; moving: servos, wheel")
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
