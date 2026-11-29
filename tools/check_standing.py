#!/usr/bin/env python3
"""S4 feasibility check (Nov 28): did the two 'talking' people stay put, and where did the robot pass?

Usage: python3 tools/check_standing.py runs/holo/B1/S4/1/1
Prints, per person: how far they ever got from where they started and how far they walked in total;
then, at the moment the robot crosses the pair's x, whether it went between them or round one side.
Go/no-go for the conversation scenario: both people within about 0.3 m of their start until the
robot is near, and the robot able to pass on at least one side.
"""
import csv
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

run = Path(sys.argv[1])
tracks = defaultdict(list)
with open(run / "trajectory.csv", newline="") as f:
    for r in csv.DictReader(f):
        tracks[r["entity"]].append((float(r["t"]), float(r["x"]), float(r["y"])))
tracks = {k: np.array(v) for k, v in tracks.items()}
robot = tracks.pop("robot")

print("person   start (x, y)      max drift from start   total walked")
for name, tr in sorted(tracks.items()):
    d = np.hypot(tr[:, 1] - tr[0, 1], tr[:, 2] - tr[0, 2])
    walked = np.sum(np.hypot(np.diff(tr[:, 1]), np.diff(tr[:, 2])))
    print(f"{name:8s} ({tr[0, 1]:5.2f}, {tr[0, 2]:5.2f})    {d.max():5.2f} m (at t={tr[d.argmax(), 0]:5.1f} s)    {walked:5.2f} m")

pair_x = float(np.mean([tr[0, 1] for tr in tracks.values()]))
i = int(np.argmax(robot[:, 1] >= pair_x))
if robot[i, 1] < pair_x:
    print("robot never reached the pair")
    sys.exit()
t = robot[i, 0]
ys = sorted(float(tr[np.argmin(np.abs(tr[:, 0] - t)), 2]) for tr in tracks.values())
ry = robot[i, 2]
where = "BETWEEN them" if ys[0] < ry < ys[-1] else ("round the LEFT side" if ry > ys[-1] else "round the RIGHT side")
gaps = ", ".join(f"{abs(ry - y):.2f} m" for y in ys)
print(f"robot crosses x={pair_x:.1f} at t={t:.1f} s, y={ry:+.2f}: {where} (people at y={ys[0]:+.2f}, {ys[-1]:+.2f}; robot to each: {gaps})")
