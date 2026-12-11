#!/usr/bin/env python3
"""How well did it point? Reads the station's telemetry CSV and reports each stretch in point or angle mode.

Angle mode (`angle <deg>`, Controller tab): every new target is a step, and the error is target - heading.

Bench step test (stage 3 of the pointing work): satellite on its bearing, flashlight off to one side, `point`,
hold the flashlight still until it settles, then move it to a new place and hold again. Every time the light jumps
counts as a step. For each step:

  start     how far off the light was when it jumped, degrees (the satellite's own tracked angle)
  settle    seconds until it stayed within 5 degrees
  overshoot degrees it went past the light the other way
  held      mean and spread of the error once settled (the last 2 s of the step), degrees
  wheel     peak wheel speed, rpm, and how often it had to unload

Run: python3 ground/step_report.py [telemetry-....csv]   (default: the newest in ground/logs)
"""
import csv
import glob
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
JUMP = 15.0     # deg: the tracked angle moving this much between rows is a new step
SETTLED = 5.0   # deg


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def load(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            if r.get("t") == "t":  # the header again: the station reconnected
                continue
            row = {"t": num(r.get("t")) / 1000, "mode": r.get("mode"), "point": r.get("point"),
                   "aim": num(r.get("aim")), "sun": num(r.get("sun")), "gyro": num(r.get("gyro")) * 57.2958,
                   "wheel": num(r.get("wheel")), "sun_rate": num(r.get("sun_rate")), "target": num(r.get("target"))}
            if row["mode"] == "angle":  # off by: target - heading, the short way round
                row["aim"] = (row["target"] - num(r.get("heading")) + 540) % 360 - 180
            rows.append(row)
    return rows


def stretches(rows):
    """Runs of rows in point mode with time going forwards."""
    run = []
    for r in rows:
        if r["mode"] in ("point", "angle") and (not run or (r["t"] > run[-1]["t"] and r["mode"] == run[-1]["mode"])):
            run.append(r)
        else:
            if len(run) > 5:
                yield run
            run = [r] if r["mode"] in ("point", "angle") else []
    if len(run) > 5:
        yield run


def steps(run):
    """Split a stretch where the light jumped. A step starts with the sun seen (not searching)."""
    seen = [r for r in run if (r["point"] != "search" or r["mode"] == "angle") and not math.isnan(r["aim"])]
    if not seen:
        return
    cur = [seen[0]]
    for a, b in zip(seen, seen[1:]):
        new_target = b["mode"] == "angle" and b["target"] != a["target"]
        if new_target or (b["mode"] == "point" and abs(b["aim"] - a["aim"]) > JUMP) or b["t"] - a["t"] > 2:
            yield cur
            cur = []
        cur.append(b)
    yield cur


def report(step):
    t0, a0 = step[0]["t"], step[0]["aim"]
    dur = step[-1]["t"] - t0
    out = [r for r in step if abs(r["aim"]) > SETTLED]
    settle = (out[-1]["t"] - t0) if out else 0.0
    sign = 1 if a0 >= 0 else -1
    over = max([0.0] + [-sign * r["aim"] for r in step])
    tail = [r["aim"] for r in step if r["t"] > step[-1]["t"] - 2]
    mean = sum(tail) / len(tail)
    spread = math.sqrt(sum((x - mean) ** 2 for x in tail) / len(tail))
    peak = max(abs(r["wheel"]) for r in step if not math.isnan(r["wheel"]))
    unloads = sum(1 for a, b in zip(step, step[1:]) if b["point"] == "unloading" and a["point"] != "unloading")
    locked = sum(1 for r in step if r["point"] == "locked") / len(step)
    done = settle < dur - 1.0
    return (f"{a0:+7.1f}  {(f'{settle:5.1f} s' if done else 'never  '):>8}  {over:6.1f}  {mean:+6.2f} ±{spread:4.2f}"
            f"  {peak:5.0f} rpm  {unloads:2d}  {100 * locked:3.0f} %  {dur:5.1f} s")


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else max(glob.glob(os.path.join(HERE, "logs", "telemetry-*.csv")), key=os.path.getmtime)
    rows = load(path)
    print(os.path.relpath(path))
    n = 0
    for run in stretches(rows):
        print(f"\n{run[0]['mode']} mode from t = {run[0]['t']:.1f} s, {run[-1]['t'] - run[0]['t']:.0f} s")
        print("  start  settled  overshoot  held (last 2 s)   wheel peak  unloads  locked  length")
        for st in steps(run):
            if len(st) >= 5:
                print("  " + report(st))
                n += 1
    if not n:
        print("no point-mode steps with the light seen in this log yet")


if __name__ == "__main__":
    main()
