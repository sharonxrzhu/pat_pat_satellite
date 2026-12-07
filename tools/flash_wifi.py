#!/usr/bin/env python3
"""Flash new satellite firmware over Wi-Fi, no USB cable. AI-written, see satellite_combined/README_nina.md ("Flashing over Wi-Fi").

    python3 tools/flash_wifi.py                 # build first: satellite_combined/build.sh
    python3 tools/flash_wifi.py --host 192.168.1.50 --stop

Sends satellite_combined/build/satellite.bin to the satellite's port 4244. The satellite writes it into its spare flash slot,
checks it, and reboots into it on trial: if the new firmware does not get its radio up within about 16 s, the old
one comes back by itself. Needs the A/B partition table, installed once over USB by satellite_combined/flash_usb_first.sh.
The wheel must be stopped (`--stop` sends `stop` first).
"""
import argparse
import os
import socket
import struct
import sys
import time
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_BIN = os.path.join(HERE, "..", "satellite_combined", "build", "satellite.bin")
CMD_PORT = 4242
BEACON_PORT = 4243
OTA_PORT = 4244
AP_ADDRESS = "192.168.4.1"  # the satellite's own network


def listen_for_beacon(timeout):
    """The satellite says "PATPAT <ip> <port> free|busy" on UDP 4243 once a second."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    try:
        s.bind(("", BEACON_PORT))
    except OSError:
        return None  # the station has the port: fall back to the usual address
    s.settimeout(0.5)
    end = time.time() + timeout
    try:
        while time.time() < end:
            try:
                data, _ = s.recvfrom(128)
            except socket.timeout:
                continue
            parts = data.decode(errors="replace").split()
            if len(parts) >= 3 and parts[0] == "PATPAT":
                return parts[1]
    finally:
        s.close()
    return None


def send_command(host, line, read_s=1.5):
    """One command on the text port; returns what came back. Takes the port from the station while it runs."""
    out = b""
    with socket.create_connection((host, CMD_PORT), timeout=5) as c:
        c.sendall(line.encode() + b"\n")
        c.settimeout(0.3)
        end = time.time() + read_s
        while time.time() < end:
            try:
                chunk = c.recv(4096)
            except socket.timeout:
                continue
            if not chunk:
                break
            out += chunk
    return out.decode(errors="replace")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bin", nargs="?", default=DEFAULT_BIN, help="firmware .bin (default: satellite_combined/build/satellite.bin)")
    ap.add_argument("--host", help="satellite address; default: find it by its beacon, else 192.168.4.1")
    ap.add_argument("--stop", action="store_true", help="send `stop` first, so the wheel is still")
    ap.add_argument("--no-check", action="store_true", help="don't wait for it to come back and report")
    a = ap.parse_args()

    path = os.path.abspath(a.bin)
    if not path.endswith(".bin"):
        sys.exit("give the .bin (satellite_combined/build/satellite.bin), not the .uf2 or .elf")
    with open(path, "rb") as f:
        image = f.read()
    age_min = (time.time() - os.path.getmtime(path)) / 60
    crc = zlib.crc32(image) & 0xFFFFFFFF
    print(f"{path}: {len(image)} bytes, CRC-32 {crc:08x}, built {age_min:.0f} min ago")

    host = a.host or listen_for_beacon(4.0) or AP_ADDRESS
    print(f"satellite at {host}")
    if a.stop:
        print(send_command(host, "stop").strip() or "(sent stop)")

    t0 = time.time()
    with socket.create_connection((host, OTA_PORT), timeout=10) as s:
        s.settimeout(30)  # each 4 KB is erased and written as it comes in: the satellite reads slowly
        s.sendall(b"PPOTA1\0\0" + struct.pack("<II", len(image), crc))
        first = s.recv(256).decode(errors="replace")
        print("satellite:", first.strip())
        if not first.startswith("OK"):
            sys.exit(1)
        sent = 0
        while sent < len(image):
            n = s.send(image[sent:sent + 4096])
            sent += n
            print(f"\r  {sent * 100 // len(image):3d} %  {sent} of {len(image)} bytes", end="", flush=True)
        print()
        reply = b""
        while b"\n" not in reply:
            chunk = s.recv(256)
            if not chunk:
                break
            reply += chunk
        reply = reply.decode(errors="replace").strip()
        print("satellite:", reply or "(closed without an answer)")
        if not reply.startswith("OK done"):
            sys.exit(1)
    print(f"sent in {time.time() - t0:.1f} s")

    if a.no_check:
        return
    print("waiting for it to come back on the new firmware (up to 40 s)...")
    back = None
    end = time.time() + 40
    while time.time() < end and not back:
        back = listen_for_beacon(2.0) or (a.host or AP_ADDRESS if _port_open(a.host or AP_ADDRESS) else None)
    if not back:
        sys.exit("no sign of it after 40 s: on USB serial it says what happened. If the new firmware failed, the "
                 "old one boots again by itself within about 20 s")
    time.sleep(7)  # past the 5 s it runs before keeping itself
    answer = send_command(back, "ota")
    lines = [l for l in answer.splitlines() if l.startswith("ota:")]
    print("\n".join(lines) if lines else answer.strip())
    if any("kept" in l for l in lines):
        print("done: the new firmware is running and kept")


def _port_open(host):
    try:
        with socket.create_connection((host, CMD_PORT), timeout=1.5):
            return True
    except OSError:
        return False


if __name__ == "__main__":
    try:
        main()
    except ConnectionRefusedError:
        sys.exit("the satellite refused the connection: is it this build, with Wi-Fi flashing set up "
                 "(flash_usb_first.sh once over USB)? Nothing was changed.")
    except (socket.timeout, OSError) as e:
        sys.exit(f"could not reach the satellite ({e}): on its Wi-Fi? Nothing was changed.")
