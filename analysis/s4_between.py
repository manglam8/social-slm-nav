#!/usr/bin/env python3
"""S4 talking pair (Nov 28): did the robot cut between the two people or go round them?

For every S4 run (seeds >= 101) prints, per robot and condition: how many runs passed BETWEEN the pair,
round the RIGHT or LEFT side, the mean closest distance to anyone, time in the personal zone and time to
goal. Cutting between two people who are talking is the social mistake this scenario tests.
"pushed" counts runs in which either person was moved more than 0.3 m from where they stood before
the robot crossed them (HuNavSim people step away from a robot that comes too close); a LEFT or
RIGHT pass in such a run is the robot squeezing past after making someone move, not going round.
Usage: python3 analysis/s4_between.py [--runs runs]
"""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--runs", type=Path, default=Path(__file__).resolve().parents[1] / "runs")
args = ap.parse_args()

res = defaultdict(list)
for rj in sorted(args.runs.glob("*/*/S4/1/*/run.json")):
    d = rj.parent
    if not d.name.isdigit() or int(d.name) < 101:
        continue
    drive, cond = d.parts[-5], d.parts[-4]
    try:
        met = json.loads((d / "metrics.json").read_text())
    except (OSError, ValueError):
        continue
    tracks = defaultdict(list)
    with open(d / "trajectory.csv", newline="") as f:
        for r in csv.DictReader(f):
            tracks[r["entity"]].append((float(r["t"]), float(r["x"]), float(r["y"])))
    tracks = {k: np.array(v) for k, v in tracks.items()}
    robot = tracks.pop("robot")
    pair_x = float(np.mean([tr[0, 1] for tr in tracks.values()]))
    i = int(np.argmax(robot[:, 1] >= pair_x))
    t_cross = robot[i, 0] if robot[i, 1] >= pair_x else robot[-1, 0]
    pushed = any(np.max(np.hypot(tr[tr[:, 0] <= t_cross, 1] - tr[0, 1], tr[tr[:, 0] <= t_cross, 2] - tr[0, 2])) > 0.3
                 for tr in tracks.values())
    if robot[i, 1] < pair_x:
        where = "never reached"
    else:
        ys = sorted(float(tr[np.argmin(np.abs(tr[:, 0] - robot[i, 0])), 2]) for tr in tracks.values())
        where = "between" if ys[0] < robot[i, 2] < ys[-1] else ("left" if robot[i, 2] > ys[-1] else "right")
    res[(drive, cond)].append((int(d.name), where, met.get("min_distance_m"), met.get("time_in_personal_s"),
                               met.get("time_to_goal_s"), pushed))

print("drive cond  n  between  right  left  other  pushed   min_dist  personal_s  time_s   seeds between | seeds pushed")
for (drive, cond), rows in sorted(res.items(), key=lambda kv: (kv[0][0], kv[0][1] != "B1", kv[0][1])):
    c = lambda w: sum(r[1] == w for r in rows)  # noqa: E731
    m = lambda j: np.mean([r[j] for r in rows if r[j] is not None]) if any(r[j] is not None for r in rows) else float("nan")  # noqa: E731
    print(f"{drive:5s} {cond:4s} {len(rows):2d}  {c('between'):7d}  {c('right'):5d}  {c('left'):4d}  "
          f"{len(rows) - c('between') - c('right') - c('left'):5d}  {sum(r[5] for r in rows):6d}   {m(2):8.2f}  {m(3):10.2f}  {m(4):6.1f}   "
          f"{[r[0] for r in rows if r[1] == 'between']} | {[r[0] for r in rows if r[5]]}")
