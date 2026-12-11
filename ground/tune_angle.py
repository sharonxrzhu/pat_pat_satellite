#!/usr/bin/env python3
"""Angle-mode bench tester: set gains over Bluetooth, run a fixed step sequence, score it, log it.

The station must be running (ground/station.py). Everything goes over Bluetooth through it; nothing is flashed.
Unplug USB first: the cable's drag changes the results.

  python3 ground/tune_angle.py                         # current settings, the standard sequence
  python3 ground/tune_angle.py kick=700 max_rate=0.3   # set these first (lost on restart)
  python3 ground/tune_angle.py --seq 20 -20 45 --hold 8 --repeat 2
  python3 ground/tune_angle.py --history               # every run so far, best first

Per step: where it ended, how far off, the furthest it went past the target, seconds until it stayed within
5 deg, the wheel speed at the end, and whether the safety stop fired. Per run: a score (rms of the end errors,
plus 10 for each step that ended more than 5 deg off or tripped the safety stop) - lower is better.
Each run is appended to ground/logs/tune_angle.csv.
"""
import argparse
import csv
import json
import math
import os
import sys
import time
import urllib.request

STATION = "http://127.0.0.1:8765"
HERE = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(HERE, "logs", "tune_angle.csv")
SEQ = [20, -20, 45, -45, 90, 0]
GOOD = 5.0  # deg
SETTINGS = ["kick", "kp_angle", "kp_rate", "ki_rate", "max_rate", "lock_enter", "lock_leave", "unload_at", "bleed"]


def cmd(c):
    req = urllib.request.Request(STATION + "/cmd", json.dumps({"cmd": c}).encode(), {"Content-Type": "application/json"})
    urllib.request.urlopen(req, timeout=3).read()


def state():
    return json.load(urllib.request.urlopen(STATION + "/state", timeout=3))


def wrap(a):
    return (a + 540.0) % 360.0 - 180.0


def session_log():
    logs = [os.path.join(HERE, "logs", f) for f in os.listdir(os.path.join(HERE, "logs")) if f.startswith("session-")]
    return max(logs, key=os.path.getmtime)


def read_settings():
    """Ask the satellite for each setting and read the answers from the station's session log."""
    path = session_log()
    start = os.path.getsize(path)
    for name in SETTINGS:
        cmd("set " + name)
        time.sleep(0.25)
    time.sleep(1.0)
    with open(path, errors="replace") as f:
        f.seek(start)
        text = f.read()
    got = {}
    for line in text.splitlines():
        for name in SETTINGS:
            tag = f"< {name} = "
            if tag in line:
                got[name] = float(line.split(tag)[1].split()[0])
    return got


def run_step(target, hold):
    cmd(f"angle {target:g}")
    t0 = time.time()
    while state()["tele"]["mode"] != "angle" and time.time() - t0 < 2.0:  # telemetry comes 5 times a second
        time.sleep(0.05)
    start = wrap(target - state()["tele"]["heading"])
    sign = 1.0 if start >= 0 else -1.0
    over, settle, last_out, trail = 0.0, None, 0.0, []
    tripped = False
    while time.time() - t0 < hold:
        time.sleep(0.2)
        t = state()["tele"]
        err = wrap(target - t["heading"])
        over = max(over, -sign * err)
        if abs(err) > GOOD:
            last_out = time.time() - t0
        trail.append(t["heading"])
        if t["mode"] != "angle":
            tripped = True
            break
    t = state()["tele"]
    end_err = wrap(target - t["heading"])
    settle = last_out if not tripped and abs(end_err) <= GOOD else None
    return {"target": target, "end": t["heading"], "off": end_err, "over": over, "settle": settle,
            "wheel": t["wheel"], "tripped": tripped, "trail": trail}


def score(steps):
    errs = [s["off"] for s in steps if not s["tripped"]]
    rms = math.sqrt(sum(e * e for e in errs) / len(errs)) if errs else 99.0
    bad = sum(1 for s in steps if s["tripped"] or abs(s["off"]) > GOOD)
    return rms + 10.0 * bad, rms, bad


def history():
    if not os.path.exists(LOG):
        print("no runs yet")
        return
    rows = list(csv.DictReader(open(LOG)))
    rows.sort(key=lambda r: float(r["score"]))
    for r in rows:
        print(f"{r['time']}  score {float(r['score']):6.1f}  rms {float(r['rms']):5.1f}  bad {r['bad']}  "
              f"{r['settings']}  ends {r['ends']}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("set", nargs="*", help="name=value settings to send first")
    ap.add_argument("--seq", nargs="+", type=float, default=SEQ, help="targets, degrees from the zero")
    ap.add_argument("--hold", type=float, default=10.0, help="seconds per step")
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--no-cal", action="store_true", help="skip the gyro calibration")
    ap.add_argument("--note", default="")
    ap.add_argument("--history", action="store_true")
    a = ap.parse_args()
    if a.history:
        return history()

    s = state()
    if not s.get("connected") or not s.get("tele"):
        sys.exit("the satellite isn't connected to the station")
    for kv in a.set:
        name, value = kv.split("=")
        cmd(f"set {name} {value}")
        time.sleep(0.25)
    settings = read_settings()
    print("settings: " + "  ".join(f"{k} {v:g}" for k, v in settings.items()))

    if not a.no_cal:
        print("calibrating the gyro: keep it still")
        cmd("calgyro")
        time.sleep(3)
    try:
        for rep in range(a.repeat):
            cmd("angle zero")
            time.sleep(1)
            steps = []
            print(f"\nrun {rep + 1}: target    end     off   past  settled  wheel")
            for target in a.seq:
                st = run_step(target, a.hold)
                steps.append(st)
                settled = f"{st['settle']:5.1f} s" if st["settle"] is not None else "  never"
                flag = "  SAFETY STOP" if st["tripped"] else ""
                print(f"        {target:+6.0f}  {st['end']:+6.1f}  {st['off']:+6.1f}  {st['over']:5.1f}  {settled}  "
                      f"{st['wheel']:+5.0f}{flag}")
                if st["tripped"]:
                    break
            total, rms, bad = score(steps)
            print(f"score {total:.1f} (rms {rms:.1f} deg, {bad} bad of {len(steps)})")
            new = not os.path.exists(LOG)
            with open(LOG, "a", newline="") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(["time", "score", "rms", "bad", "steps", "settings", "ends", "note"])
                w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), f"{total:.2f}", f"{rms:.2f}", bad, len(steps),
                            " ".join(f"{k}={v:g}" for k, v in settings.items()),
                            " ".join(f"{st['off']:+.1f}" + ("!" if st["tripped"] else "") for st in steps), a.note])
    finally:
        cmd("stop")


if __name__ == "__main__":
    main()
