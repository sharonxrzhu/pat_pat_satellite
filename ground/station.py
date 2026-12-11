#!/usr/bin/env python3
"""Pat Pat ground station: talks to the satellite over Wi-Fi (or the USB cable) and shows it in a browser page.

    python3 ground/station.py              # finds the satellite on the network and opens the page
    python3 ground/station.py --host 192.168.4.1
    python3 ground/station.py --usb        # over the USB cable instead
    python3 ground/station.py --ble        # over Bluetooth: the Mac keeps its own Wi-Fi (needs bleak, see README)
    python3 ground/station.py --cli        # no page: a plain console in the terminal

Only the Python that comes with macOS is needed (3.9+, standard library), plus bleak for --ble.
AI-written, see ../satellite_combined/README.md. Two pages: the dashboard at /, and the Controller at /#controller
(turn the body at a set speed and direction).

The satellite speaks lines of text, the same as its USB serial port. Lines starting "TEL " carry telemetry as JSON,
lines starting "TEST " are self-test results. Everything else is printed as it comes. Each session is saved in
ground/logs: the whole conversation, telemetry as CSV, and a test report per test run.
"""
import argparse
import glob
import json
import os
import queue
import re
import select
import socket
import subprocess
import sys
import termios
import threading
import time
import tty
import webbrowser
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

TCP_PORT = 4242
BLE_NAME = "PatPat"
NUS_SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"  # Nordic UART service
NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"       # the station writes commands here
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"       # the satellite's output arrives here as notifications
BEACON_PORT = 4243
OWN_NETWORK_IP = "192.168.4.1"  # where the satellite sits on its own "PatPat-Sat" network
HERE = Path(__file__).resolve().parent
FLASH_TOOL = HERE.parent / "tools" / "flash_wifi.py"
SILENT_S = 5.0  # with telemetry on, this long without a byte means the link died quietly: reconnect
LOGS = HERE / "logs"
SUNCAL_N = 41  # entries in the satellite's light angle table (pointing.h)
CAL_FILE = HERE / "calibration.json"  # Calibration tab: light gains, gyro scale; sent back with `set` on connect
CAL_NAMES = ("gain_left", "gain_right", "gain_rear", "gyro_scale", "servo_r_center", "servo_l_center",
             "servo_r_scale", "servo_l_scale", "servo_r_sign", "servo_l_sign")
PARTS_FILE = HERE / "parts.json"  # Health page on/off switches, resent with `part <name> on|off` on connect
BODY_CAL_FILE = HERE / "body_cal.txt"  # the bottom compass's last calibration, sent back to the satellite on connect

TELE_COLUMNS = ["t", "mode", "point", "motor", "fault", "sun", "gyro", "wheel", "cmd", "volts", "lux_left",
                "lux_right", "lux_rear", "wing_uw_r", "wing_uw_l", "wing_mv_r", "wing_mv_l", "wing_deg_r",
                "wing_deg_l", "vbat", "body", "loop_us", "late", "mood", "body_cal", "body_g", "turn", "tired",
           "touch", "servo_us_r", "servo_us_l", "acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "imu_c",
                "aim", "sun_rate", "yaw", "suncal", "station_time", "heading", "target"]


def stamp():
    return datetime.now().strftime("%Y%m%d-%H%M%S")


# --- finding the satellite -----------------------------------------------------------------------------

def listen_for_beacon(timeout):
    """The satellite says "PATPAT <ip> <port> free|busy" on UDP 4243 once a second."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    s.bind(("", BEACON_PORT))
    s.settimeout(0.5)
    end = time.time() + timeout
    try:
        while time.time() < end:
            try:
                data, addr = s.recvfrom(256)
            except socket.timeout:
                continue
            parts = data.decode(errors="replace").split()
            if len(parts) >= 3 and parts[0] == "PATPAT":
                return parts[1] if parts[1] != "0.0.0.0" else addr[0], int(parts[2])
    finally:
        s.close()
    return None


def find_satellite(timeout=4.0):
    found = listen_for_beacon(timeout)
    if found:
        return found
    # No beacon heard: maybe the Mac is on the satellite's own network and the firewall ate the broadcast
    try:
        socket.create_connection((OWN_NETWORK_IP, TCP_PORT), timeout=1.5).close()
        return OWN_NETWORK_IP, TCP_PORT
    except OSError:
        return None


# --- the two ways to reach it ------------------------------------------------------------------------

class TcpPort:
    def __init__(self, host, port):
        self.host = host
        self.name = f"Wi-Fi {host}:{port}"
        self.sock = socket.create_connection((host, port), timeout=5)
        self.sock.settimeout(None)

    def read(self, timeout):
        """Bytes from the satellite, b"" if nothing came within timeout."""
        self.sock.settimeout(timeout)
        try:
            data = self.sock.recv(4096)
        except socket.timeout:
            return b""
        if not data:
            raise ConnectionError("satellite closed the connection")
        return data

    def write(self, data):
        self.sock.sendall(data)

    def close(self):
        self.sock.close()


class UsbPort:
    """The Pico's USB serial port, as a plain file in raw mode (the baud rate doesn't matter over USB)."""

    def __init__(self, path=None):
        path = path or next(iter(sorted(glob.glob("/dev/cu.usbmodem*"))), None)
        if not path:
            raise ConnectionError("no /dev/cu.usbmodem* found: is the Pico plugged in?")
        self.name = f"USB {path}"
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        attrs = termios.tcgetattr(self.fd)
        attrs[2] |= termios.CLOCAL | termios.CREAD
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)

    def read(self, timeout):
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return b""
        try:
            data = os.read(self.fd, 4096)
        except BlockingIOError:
            return b""
        if not data:
            raise ConnectionError("USB port closed")
        return data

    def write(self, data):
        os.write(self.fd, data)

    def close(self):
        os.close(self.fd)


class BlePort:
    """Bluetooth LE: the Nordic UART service the satellite advertises as "PatPat". bleak runs its own asyncio loop
    in a background thread; notifications land in a queue that read() takes from."""

    def __init__(self, name=BLE_NAME, scan_s=10):
        try:
            import asyncio
            from bleak import BleakClient, BleakScanner
        except ImportError:
            raise ConnectionError("Bluetooth needs bleak: /usr/bin/python3 -m pip install --user --only-binary=:all: bleak")
        self.asyncio, self.BleakClient, self.BleakScanner = asyncio, BleakClient, BleakScanner
        self.incoming = queue.Queue()
        self.gone = threading.Event()
        self.loop = asyncio.new_event_loop()
        threading.Thread(target=self.loop.run_forever, daemon=True).start()
        try:
            self.run(self.connect(name, scan_s), scan_s + 20)
        except Exception:
            self.loop.call_soon_threadsafe(self.loop.stop)
            raise

    def run(self, coro, timeout):
        return self.asyncio.run_coroutine_threadsafe(coro, self.loop).result(timeout)

    async def connect(self, name, scan_s):
        def match(dev, adv):
            # by name only: other boards nearby can carry the same Nordic UART service (2026-12-10 the station
            # latched onto "1EFBA2524C1114" twice and heard nothing)
            return (adv.local_name or dev.name) == name
        dev = await self.BleakScanner.find_device_by_filter(match, timeout=scan_s)
        if not dev:
            raise ConnectionError(f'no "{name}" heard over Bluetooth: is the satellite on, and Bluetooth on for '
                                  "this Mac (and allowed for Terminal in Privacy & Security)?")
        self.client = self.BleakClient(dev, disconnected_callback=lambda _: self.gone.set())
        await self.client.connect()
        await self.client.start_notify(NUS_TX, lambda _, data: self.incoming.put(bytes(data)))
        rx = self.client.services.get_characteristic(NUS_RX)
        self.chunk = max(20, rx.max_write_without_response_size if rx else 20)
        self.name = f"Bluetooth {dev.name or name}"

    async def send(self, data):
        for i in range(0, len(data), self.chunk):
            await self.client.write_gatt_char(NUS_RX, data[i:i + self.chunk], response=False)

    def read(self, timeout):
        try:
            return self.incoming.get(timeout=timeout)
        except queue.Empty:
            if self.gone.is_set():
                raise ConnectionError("Bluetooth connection lost")
            return b""

    def write(self, data):
        if self.gone.is_set():
            raise ConnectionError("Bluetooth connection lost")
        self.run(self.send(data), 5)

    def close(self):
        try:
            self.run(self.client.disconnect(), 5)
        except Exception:
            pass
        self.loop.call_soon_threadsafe(self.loop.stop)


# --- the link: reads lines, keeps state, writes logs ---------------------------------------------------

class Link:
    def __init__(self, args):
        self.args = args
        self.port = None
        link = "ble" if args.ble else "usb" if args.usb is not None else "wifi"
        self.state = {"connected": False, "via": "", "link": link, "tele": None, "tests": [], "test_summary": None,
                      "eyes": None, "health": None}
        self.listeners = []
        self.lock = threading.Lock()
        LOGS.mkdir(exist_ok=True)
        s = stamp()
        self.log = open(LOGS / f"session-{s}.log", "a", buffering=1)
        self.csv = open(LOGS / f"telemetry-{s}.csv", "a", buffering=1)
        self.csv.write(",".join(TELE_COLUMNS) + "\n")
        self.health = open(LOGS / f"health-{s}.jsonl", "a", buffering=1)  # one HEALTH line a second, as JSON
        self.test_lines = []
        threading.Thread(target=self.run, daemon=True).start()

    # listeners: one queue per open page
    def subscribe(self):
        q = queue.Queue(maxsize=2000)
        with self.lock:
            self.listeners.append(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.listeners:
                self.listeners.remove(q)

    def emit(self, kind, data):
        msg = {"kind": kind, "data": data}
        with self.lock:
            for q in self.listeners:
                try:
                    q.put_nowait(msg)
                except queue.Full:
                    pass
        if self.args.cli and kind in ("line", "info"):
            print(data if kind == "line" else f"[station] {data}", flush=True)

    def info(self, text):
        self.log.write(f"{datetime.now().isoformat(timespec='seconds')} # {text}\n")
        self.emit("info", text)

    def send(self, cmd, quiet=False):
        """quiet: the Controller page's twice-a-second `turn` repeats, kept out of the console and the log"""
        cmd = cmd.strip()
        if not cmd:
            return False
        if not quiet:
            self.log.write(f"{datetime.now().isoformat(timespec='seconds')} > {cmd}\n")
        if not self.port:
            self.info("not connected, command not sent: " + cmd)
            return False
        try:
            self.port.write((cmd + "\n").encode())
            if not quiet:
                self.emit("sent", cmd)
            return True
        except Exception as e:
            self.info(f"send failed: {e}")
            return False

    def connect(self):
        a = self.args
        if a.usb is not None:
            return UsbPort(a.usb or None)
        if a.ble:
            self.info("looking for the satellite over Bluetooth...")
            return BlePort()
        host, port = a.host, a.sat_port
        if not host:
            self.info("looking for the satellite (UDP beacon on port 4243)...")
            found = find_satellite()
            if not found:
                raise ConnectionError("not found. Join the \"PatPat-Sat\" Wi-Fi (password patpatsat), or the same "
                                      "network as the satellite, or use --host / --usb")
            host, port = found
        return TcpPort(host, port)

    def run(self):
        while True:
            try:
                self.port = self.connect()
            except Exception as e:  # bleak raises its own kinds too
                self.info(f"connect: {e}; trying again in 3 s")
                time.sleep(3)
                continue
            self.state.update(connected=True, via=self.port.name)
            self.emit("status", {"connected": True, "via": self.port.name})
            self.info(f"connected over {self.port.name}")
            self.send(f"tele on {self.args.hz or (5 if self.args.ble else 10)}")
            self.send_body_cal()
            self.send_cal()
            self.send_parts()
            self.send("status")
            buf = b""
            last_rx = time.time()
            try:
                last_ping = 0.0
                while True:
                    if self.args.ble and time.time() - last_ping > 2:
                        # a blank line every 2 s: the satellite hangs up after 10 s without one, so a Mac that
                        # went away never leaves it "connected" and silent
                        last_ping = time.time()
                        self.port.write(b"\n")
                    chunk = self.port.read(1.0)
                    if chunk:
                        last_rx = time.time()
                    elif time.time() - last_rx > SILENT_S:
                        # telemetry comes 5-10 times a second: a satellite that rebooted or walked out of range
                        # sends nothing and the socket never says so
                        raise ConnectionError(f"nothing heard for {SILENT_S:.0f} s")
                    buf += chunk
                    while b"\n" in buf:
                        raw, buf = buf.split(b"\n", 1)
                        self.handle(raw.decode(errors="replace").rstrip("\r"))
            except Exception as e:
                self.info(f"link lost: {e}")
            try:
                self.port.close()
            except OSError:
                pass
            self.port = None
            self.state.update(connected=False, via="")
            self.emit("status", {"connected": False, "via": ""})
            time.sleep(2)

    def handle(self, line):
        if line.startswith("EYES "):  # the OLED's frame, base64: shown on the page, not logged
            self.state["eyes"] = line[5:].strip()
            self.emit("eyes", self.state["eyes"])
            return
        if line.startswith("HEALTH "):  # once a second: what the Health page judges each part by
            try:
                h = json.loads(line[7:])
            except ValueError:
                return
            self.state["health"] = h
            self.emit("health", h)
            self.health.write(json.dumps({"at": datetime.now().isoformat(timespec="seconds"), **h}) + "\n")
            return
        if line.startswith("TEL "):
            try:
                t = json.loads(line[4:])
            except ValueError:
                return
            self.state["tele"] = t
            self.emit("tele", t)
            row = [t.get("t"), t.get("mode"), t.get("point"), t.get("motor"), t.get("fault"), t.get("sun"),
                   t.get("gyro"), t.get("wheel"), t.get("cmd"), t.get("volts"), *t.get("lux", [None] * 3),
                   *t.get("wing_uw", [None] * 2), *t.get("wing_mv", [None] * 2), *t.get("wing_deg", [None] * 2),
                   t.get("vbat"), t.get("body"), t.get("loop_us"), t.get("late"), t.get("mood"), t.get("body_cal"),
                   t.get("body_g"), t.get("turn"), t.get("tired"), t.get("touch"), *t.get("servo_us", [None] * 2),
                   *t.get("acc", [None] * 3), *t.get("gxy", [None] * 2), t.get("imu_c"),
                   t.get("aim"), t.get("sun_rate"), t.get("yaw"), t.get("suncal"), f"{time.time():.2f}",
                   t.get("heading"), t.get("target")]
            self.csv.write(",".join("" if v is None else str(v) for v in row) + "\n")
            return
        self.log.write(f"{datetime.now().isoformat(timespec='seconds')} < {line}\n")
        if line.startswith("BODYCAL v1 "):
            self.save_body_cal(line)
        m = re.fullmatch(r"part (\w+) (on|off)", line.strip())
        if m:
            self.save_part(m.group(1), m.group(2) == "on")
        if line.startswith("TEST "):
            self.handle_test(line)
        self.emit("line", line)

    def handle_test(self, line):
        parts = line.split(" ", 3)
        if len(parts) < 3:
            return
        if parts[1] == "BEGIN":
            self.test_lines = []
            self.state["tests"] = []
            self.emit("test_begin", parts[2])
        elif parts[1] == "END":
            summary = dict(kv.split("=", 1) for kv in line.split()[2:] if "=" in kv)
            self.state["test_summary"] = summary
            self.emit("test_end", summary)
            self.save_report(summary)
        elif parts[1] == "UNKNOWN":
            self.info(f"the satellite doesn't know the test {parts[2]}")
        else:
            r = {"name": parts[1], "verdict": parts[2], "detail": parts[3] if len(parts) > 3 else ""}
            self.state["tests"].append(r)
            self.test_lines.append(r)
            self.emit("test", r)

    def send_cal(self):
        """The satellite forgets its light gains and gyro scale at power-off: send the saved ones each time we connect."""
        try:
            cal = json.loads(CAL_FILE.read_text())
        except (OSError, ValueError):
            return
        for name in CAL_NAMES:
            if isinstance(cal.get(name), (int, float)):
                self.send(f"set {name} {cal[name]:.5f}", quiet=True)
        self.send_suncal(cal.get("light_model"))

    def send_suncal(self, model):
        """The flashlight calibration's angle table (Calibration tab), so the satellite steers on real degrees."""
        t = model.get("table") if isinstance(model, dict) else None
        try:
            room, low, ang = [float(v) for v in t["room"]], float(t["min"]), [float(a) for a in t["ang"]]
        except (TypeError, KeyError, ValueError):
            return False
        if len(room) != 2 or len(ang) != SUNCAL_N or any(b < a for a, b in zip(ang, ang[1:])):
            self.info("light calibration table is the wrong shape: not sent")
            return False
        self.send(f"suncal room {room[0]:.0f} {room[1]:.0f} {low:.0f}", quiet=True)
        for i in range(0, SUNCAL_N, 10):  # the satellite reads lines of up to 127 characters
            time.sleep(0.05)  # spaced out: the connect burst used to overrun the satellite's receive buffer
            self.send(f"suncal t {i} " + " ".join(f"{a:.1f}" for a in ang[i:i + 10]), quiet=True)
        self.send("suncal on", quiet=True)
        return True

    def save_cal(self, values):
        """From the Calibration tab: keep these, and set them on the satellite now."""
        try:
            cal = json.loads(CAL_FILE.read_text())
        except (OSError, ValueError):
            cal = {}
        changed = {k: float(v) for k, v in values.items() if k in CAL_NAMES and isinstance(v, (int, float))}
        # the light-direction model (Calibration tab) lives only here: the page works the angle out
        model = values.get("light_model")
        if isinstance(model, dict) and len(json.dumps(model)) < 20000:
            cal["light_model"] = model
            cal["saved"] = datetime.now().isoformat(timespec="seconds")
            CAL_FILE.write_text(json.dumps(cal, indent=2) + "\n")
            self.info(f"light-direction model saved to {CAL_FILE.relative_to(HERE.parent)}")
            if self.send_suncal(model):
                self.info("light angle table sent: the satellite now steers on the calibrated angle")
            if not changed:
                return True
        if not changed:
            return False
        for k, v in changed.items():
            self.send(f"set {k} {v:.5f}")
        if self.port and "127.0.0.1" in self.port.name:  # the pretend satellite: its numbers would mislead the real one
            self.info("calibration from the pretend satellite: set, not saved")
            return True
        cal.update(changed)
        cal["saved"] = datetime.now().isoformat(timespec="seconds")
        CAL_FILE.write_text(json.dumps(cal, indent=2) + "\n")
        self.info(f"calibration saved to {CAL_FILE.relative_to(HERE.parent)} ({', '.join(f'{k} {v:.4g}' for k, v in changed.items())}); "
                  "it is sent back on each connect")
        return True

    def send_parts(self):
        """Parts switched off on the Health page stay off: the satellite turns everything on at power-on."""
        try:
            parts = json.loads(PARTS_FILE.read_text())
        except (OSError, ValueError):
            return
        for name, on in parts.items():
            if re.fullmatch(r"\w+", name) and isinstance(on, bool):
                self.send(f"part {name} {'on' if on else 'off'}", quiet=True)

    def save_part(self, name, on):
        if self.port and "127.0.0.1" in self.port.name:  # the pretend satellite
            return
        try:
            parts = json.loads(PARTS_FILE.read_text())
        except (OSError, ValueError):
            parts = {}
        if parts.get(name) == on:
            return
        parts[name] = on
        PARTS_FILE.write_text(json.dumps(parts, indent=2) + "\n")

    def send_body_cal(self):
        """The satellite forgets its compass calibration at power-off, so give it the last one each time we connect."""
        try:
            line = BODY_CAL_FILE.read_text().strip()
        except OSError:
            return
        if line.startswith("BODYCAL v1 "):
            self.send("bodycal " + line[len("BODYCAL v1 "):])

    def save_body_cal(self, line):
        if self.port and "127.0.0.1" in self.port.name:  # the pretend satellite: its numbers would mislead the real one
            self.info("body angle calibration from the pretend satellite, not saved")
            return
        try:
            if BODY_CAL_FILE.exists() and BODY_CAL_FILE.read_text().strip() == line.strip():
                return
            BODY_CAL_FILE.write_text(line.strip() + "\n")
            self.info(f"body angle calibration saved to {BODY_CAL_FILE.relative_to(HERE.parent)}; it is sent back on each connect")
        except OSError as e:
            self.info(f"could not save the body angle calibration: {e}")

    def flash(self):
        """Send the latest build over Wi-Fi (tools/flash_wifi.py), with its output in the console."""
        if getattr(self, "flashing", False):
            return False, "already flashing"
        host = getattr(self.port, "host", None)
        if not host:
            return False, "flashing goes over Wi-Fi: connect the station over Wi-Fi first"
        self.send("turn off")
        self.send("stop")

        def run():
            self.flashing = True
            self.info("flashing the latest build over Wi-Fi...")
            try:
                p = subprocess.Popen([sys.executable, str(FLASH_TOOL), "--host", host, "--no-check"],
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
                for line in p.stdout:
                    line = line.rstrip()
                    if "%" in line and "bytes" in line:
                        continue  # the progress counter: too many lines for the console
                    self.info("flash: " + line)
                code = p.wait()
                self.info("flash: sent; the satellite reboots and the station reconnects. Type `ota` to see it was kept"
                          if code == 0 else f"flash: failed (exit {code}), the satellite keeps its old firmware")
            finally:
                self.flashing = False
        threading.Thread(target=run, daemon=True).start()
        return True, "started"

    def save_report(self, summary):
        path = LOGS / f"tests-{stamp()}.md"
        with open(path, "w") as f:
            f.write(f"# Pat Pat self-test, {datetime.now():%Y-%m-%d %H:%M}\n\nOver {self.state['via']}. "
                    f"Pass {summary.get('pass', '?')}, fail {summary.get('fail', '?')}, "
                    f"warn {summary.get('warn', '?')}, look {summary.get('look', '?')}.\n\n"
                    "| Check | Result | What it saw |\n| --- | --- | --- |\n")
            for r in self.test_lines:
                f.write(f"| {r['name']} | {r['verdict']} | {r['detail'].replace('|', '/')} |\n")
        self.info(f"test report saved: {path.relative_to(HERE.parent)}")


# --- the page -----------------------------------------------------------------------------------------

def make_handler(link):

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def send_body(self, body, ctype, code=200):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html", "/controller", "/health", "/calibration"):
                # read each time, so a changed page shows on reload without restarting the station
                self.send_body((HERE / "web" / "index.html").read_bytes(), "text/html; charset=utf-8")
            elif self.path == "/cal":
                try:
                    body = CAL_FILE.read_bytes()
                except OSError:
                    body = b"{}"
                self.send_body(body, "application/json")
            elif self.path == "/state":
                self.send_body(json.dumps(link.state).encode(), "application/json")
            elif self.path == "/events":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                q = link.subscribe()
                try:
                    self.wfile.write(b"data: " + json.dumps({"kind": "state", "data": link.state}).encode() + b"\n\n")
                    self.wfile.flush()
                    while True:
                        try:
                            msg = q.get(timeout=15)
                            self.wfile.write(b"data: " + json.dumps(msg).encode() + b"\n\n")
                        except queue.Empty:
                            self.wfile.write(b": keep-alive\n\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    link.unsubscribe(q)
            else:
                self.send_body(b"not here", "text/plain", 404)

        def do_POST(self):
            # Only this page may send commands: a web page elsewhere could otherwise POST here (no-cors) and spin
            # the wheel. Browsers always send Origin on a cross-site POST, and can't send JSON without asking first.
            origin = self.headers.get("Origin")
            if origin not in (None, f"http://127.0.0.1:{self.server.server_port}", f"http://localhost:{self.server.server_port}") \
                    or not (self.headers.get("Content-Type") or "").startswith("application/json"):
                self.send_body(b"refused", "text/plain", 403)
                return
            if self.path == "/flash":
                ok, why = link.flash()
                self.send_body(json.dumps({"started": ok, "why": why}).encode(), "application/json")
                return
            if self.path not in ("/cmd", "/cal"):
                self.send_body(b"not here", "text/plain", 404)
                return
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                body = {}
            if self.path == "/cal":
                ok = isinstance(body, dict) and link.save_cal(body)
                self.send_body(json.dumps({"saved": ok}).encode(), "application/json")
                return
            ok = link.send(str(body.get("cmd", ""))[:120], quiet=bool(body.get("quiet")))
            self.send_body(json.dumps({"sent": ok}).encode(), "application/json")

    return Handler


def main():
    ap = argparse.ArgumentParser(description="Pat Pat ground station")
    ap.add_argument("--host", help="satellite address; default: find it by its beacon")
    ap.add_argument("--sat-port", type=int, default=TCP_PORT, help="satellite TCP port (default 4242)")
    ap.add_argument("--usb", nargs="?", const="", default=None, help="use the USB cable (optionally the tty path)")
    ap.add_argument("--ble", action="store_true", help="use Bluetooth: the Mac keeps its own Wi-Fi")
    ap.add_argument("--port", type=int, default=8765, help="page port on this Mac (default 8765)")
    ap.add_argument("--hz", type=int, help="telemetry rate to ask for (default 10, or 5 over Bluetooth)")
    ap.add_argument("--cli", action="store_true", help="terminal console only, no page")
    ap.add_argument("--no-browser", action="store_true", help="don't open the page")
    args = ap.parse_args()

    link = Link(args)
    if args.cli:
        print("Pat Pat ground station console. Type satellite commands (`help`, `test all`, `status`); "
              "Ctrl-C quits.", flush=True)
        try:
            for line in sys.stdin:
                link.send(line)
        except KeyboardInterrupt:
            pass
        if link.port:
            try:
                link.port.close()
            except Exception:
                pass
        return

    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(link))
    url = f"http://127.0.0.1:{args.port}/"
    print(f"Pat Pat ground station: {url}  (Ctrl-C quits; logs in {LOGS})", flush=True)
    if not args.no_browser:
        threading.Timer(0.5, webbrowser.open, (url,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        # Let go of the Bluetooth link: macOS otherwise holds it for a minute or two after we exit, and the
        # satellite doesn't advertise while it thinks it is connected, so the next start can't find it
        port = link.port
        if port:
            try:
                port.close()
            except Exception:
                pass


if __name__ == "__main__":
    main()
