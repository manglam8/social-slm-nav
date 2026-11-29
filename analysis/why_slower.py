#!/usr/bin/env python3
"""Why are the SLM conditions slower than B1? (Nov 26, for the presentation and report)

Reads the existing run folders; needs no new runs. Two candidate causes are measured:

  0. Start delay (added after the first results). B1 gets its goal at once; A0 moves only after
     its first decision (first tick at 2 s), A1 after its second (it skips the first tick to
     measure the robot's speed). Trip time is counted from the logger's first sample, so this
     waiting time is part of time_to_goal.
  1. Lane changes. Each LEFT/RIGHT that moves the robot to the other lane makes it travel
     sideways (and a differential-drive robot turn), which costs time.
  2. Re-sent goals. The decision node sends Nav2 a new goal every decision (every 2 s), even
     when the lane does not change. If Nav2 slows down each time it gets a new goal, the robot
     loses time without changing lanes at all.

Per run (from trajectory.csv and decisions.jsonl):
  people_lag_s     how long the people had been walking when logging began (from their seeded start in
                   scenario.yaml and their speed in the first logged second); differs between runs of the
                   same seed, so paired runs meet the people at different points (Nov 29)
  start_s          time from the first logged sample until the robot has moved 5 cm
  moving_s         time_to_goal_s - start_s
  lateral_m        sideways distance travelled, sum of |dy| (0.02 m dead band against jitter)
  slow_s           time moving slower than 0.15 m/s after the robot first starts
  path_m           path length
  n_dec            decisions sent to Nav2
  lane_changes     decisions that moved the target lane (LEFT = +0.8 m, RIGHT = -0.8 m,
                   STRAIGHT keeps the current lane; none within 1.5 m of the goal, as in a0_node)
Per decision: robot speed in the 1 s after it minus the 1 s before it, split into decisions that
changed lane and decisions that kept it. A clear drop for "kept lane" points to cause 2.
Last: across seeds, does the extra time over B1 (same seed) grow with the number of lane changes?
(Spearman correlation per drive x scenario x condition.)

Usage: python3 analysis/why_slower.py [--runs runs] [--out analysis/out/why_slower.csv]
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.stats import spearmanr

HERE = Path(__file__).resolve().parent
OFFSET_M, LOOKAHEAD_M, FINAL_APPROACH_M, GOAL_X = 0.8, 3.0, 1.5, 18.0
SLOW_MPS, DEADBAND_M, WINDOW_S = 0.15, 0.02, 1.0


def robot_track(path: Path) -> np.ndarray:
    """(T, 3) array of t, x, y for the robot."""
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            if r["entity"] == "robot":
                rows.append((float(r["t"]), float(r["x"]), float(r["y"])))
    return np.array(sorted(rows))


def decisions(path: Path) -> list[dict]:
    if not path.exists():
        return []
    out = []
    for line in path.read_text().splitlines():
        try:
            d = json.loads(line)
        except ValueError:
            continue
        if d.get("decision") in ("LEFT", "RIGHT", "STRAIGHT"):
            out.append(d)
    return out


def speed_at(tr: np.ndarray, t0: float, t1: float) -> float:
    """Mean speed between t0 and t1 from the positions (nan if fewer than two samples)."""
    m = (tr[:, 0] >= t0) & (tr[:, 0] <= t1)
    seg = tr[m]
    if len(seg) < 2 or seg[-1, 0] <= seg[0, 0]:
        return math.nan
    return float(np.sum(np.hypot(np.diff(seg[:, 1]), np.diff(seg[:, 2]))) / (seg[-1, 0] - seg[0, 0]))


def people_lag(run: Path) -> float:
    """Seconds the people had been walking at the first logged sample (median over walking people)."""
    try:
        import yaml
        p = yaml.safe_load((run / "scenario.yaml").read_text())["hunav_loader"]["ros__parameters"]
        init = {a: (float(p[a]["init_pose"]["x"]), float(p[a]["init_pose"]["y"])) for a in p["agents"]}
    except Exception:  # noqa: BLE001
        return math.nan
    tr = defaultdict(list)
    with open(run / "trajectory.csv", newline="") as f:
        for r in csv.DictReader(f):
            if r["entity"] in init:
                tr[r["entity"]].append((float(r["t"]), float(r["x"]), float(r["y"])))
    lags = []
    for a, rows in tr.items():
        rows.sort()
        first = [q for q in rows if q[0] <= rows[0][0] + 1.0]
        if len(first) >= 2 and first[-1][0] > first[0][0]:
            v = math.hypot(first[-1][1] - first[0][1], first[-1][2] - first[0][2]) / (first[-1][0] - first[0][0])
            if v > 0.05:
                lags.append(math.hypot(first[0][1] - init[a][0], first[0][2] - init[a][1]) / v)
    return statistics.median(lags) if lags else math.nan


def run_measures(tr: np.ndarray, decs: list[dict]) -> tuple[dict, list[tuple[bool, float]]]:
    dt = np.diff(tr[:, 0])
    step = np.hypot(np.diff(tr[:, 1]), np.diff(tr[:, 2]))
    v = np.divide(step, dt, out=np.zeros_like(step), where=dt > 0)
    started = np.argmax(v > SLOW_MPS) if np.any(v > SLOW_MPS) else len(v)
    dy = np.abs(np.diff(tr[:, 2]))
    moved = np.hypot(tr[:, 1] - tr[0, 1], tr[:, 2] - tr[0, 2]) > 0.05
    start_s = float(tr[np.argmax(moved), 0] - tr[0, 0]) if moved.any() else math.nan
    m = {"start_s": start_s, "lateral_m": float(np.sum(dy[dy > DEADBAND_M])) if len(dy) else 0.0,
         "slow_s": float(np.sum(dt[started:][v[started:] < SLOW_MPS])),
         "path_m": float(np.sum(step)), "n_dec": len(decs)}
    lane, changes, dips = 0.0, 0, []  # the robot starts on the centre line
    for d in decs:
        t = float(d["t"])
        i = int(np.clip(np.searchsorted(tr[:, 0], t), 0, len(tr) - 1))
        x = tr[i, 1]
        allowed = GOAL_X - min(x + LOOKAHEAD_M, GOAL_X) >= FINAL_APPROACH_M
        new = lane
        if allowed and d["decision"] == "LEFT":
            new = OFFSET_M
        elif allowed and d["decision"] == "RIGHT":
            new = -OFFSET_M
        changed = abs(new - lane) > 1e-6
        changes += changed
        lane = new
        dips.append((changed, speed_at(tr, t, t + WINDOW_S) - speed_at(tr, t - WINDOW_S, t)))
    m["lane_changes"] = changes
    return m, dips


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=Path, default=HERE.parent / "runs")
    ap.add_argument("--min-seed", type=int, default=101)
    ap.add_argument("--out", type=Path, default=HERE / "out" / "why_slower.csv")
    args = ap.parse_args()

    rows, dips = [], defaultdict(list)
    for rj in sorted(args.runs.glob("*/*/*/*/*/run.json")):
        d = rj.parent
        drive, cond, scen, _phase, seed = d.relative_to(args.runs).parts
        if not seed.isdigit() or int(seed) < args.min_seed or not (d / "trajectory.csv").exists():
            continue
        try:
            run = json.loads(rj.read_text())
            met = json.loads((d / "metrics.json").read_text())
        except (ValueError, OSError):
            continue
        if run.get("outcome") == "crash":
            continue
        tr = robot_track(d / "trajectory.csv")
        if len(tr) < 3:
            continue
        m, dd = run_measures(tr, decisions(d / "decisions.jsonl"))
        ttg = met.get("time_to_goal_s")
        rows.append({"drive": drive, "condition": cond, "scenario": scen, "seed": int(seed),
                     "time_to_goal_s": ttg, "people_lag_s": people_lag(d), **m,
                     "moving_s": ttg - m["start_s"] if ttg is not None else None})
        dips[(drive, scen, cond)].extend(dd)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    with open(args.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    groups = defaultdict(list)
    for r in rows:
        groups[(r["drive"], r["scenario"], r["condition"])].append(r)
    mean = lambda xs: statistics.fmean(xs) if xs else math.nan  # noqa: E731

    print("Per run, mean of the seeds")
    print("drive scen cond  n   time_s  lag_s  start_s  moving_s  lane_chg  decisions  lateral_m  slow_s  path_m")
    for k in sorted(groups, key=lambda k: (k[0], k[1], k[2] != "B1", k[2])):
        g = groups[k]
        tt = [r["time_to_goal_s"] for r in g if r["time_to_goal_s"] is not None]
        mv = [r["moving_s"] for r in g if r["moving_s"] is not None]
        lg = [r["people_lag_s"] for r in g if not math.isnan(r["people_lag_s"])]
        print(f"{k[0]:5s} {k[1]:4s} {k[2]:4s} {len(g):2d}  {mean(tt):6.1f}  {mean(lg):5.1f}  {mean([r['start_s'] for r in g]):7.1f}"
              f"  {mean(mv):8.1f}  {mean([r['lane_changes'] for r in g]):8.1f}"
              f"  {mean([r['n_dec'] for r in g]):9.1f}  {mean([r['lateral_m'] for r in g]):9.2f}"
              f"  {mean([r['slow_s'] for r in g]):6.1f}  {mean([r['path_m'] for r in g]):6.2f}")

    print("\nSpeed change in the 1 s after a decision (m/s): lane changed | lane kept")
    for k in sorted(dips):
        ch = [v for c, v in dips[k] if c and not math.isnan(v)]
        kp = [v for c, v in dips[k] if not c and not math.isnan(v)]
        if ch or kp:
            print(f"  {k[0]:5s} {k[1]:4s} {k[2]:4s}  changed {mean(ch):+.3f} (n={len(ch)})  |  kept {mean(kp):+.3f} (n={len(kp)})")

    print("\nExtra time over B1 (same seed), split into start delay and moving time (mean of seed pairs, s)")
    b1r = {(r["drive"], r["scenario"], r["seed"]): r for r in rows if r["condition"] == "B1"}
    for k in sorted(groups):
        if k[2] == "B1":
            continue
        ps = [(r, b1r.get((k[0], k[1], r["seed"]))) for r in groups[k]]
        ps = [(a, b) for a, b in ps if b and a["moving_s"] is not None and b["moving_s"] is not None]
        if ps:
            tot = mean([a["time_to_goal_s"] - b["time_to_goal_s"] for a, b in ps])
            st = mean([a["start_s"] - b["start_s"] for a, b in ps])
            print(f"  {k[0]:5s} {k[1]:4s} {k[2]:4s}  total {tot:+.1f} = start {st:+.1f} + moving {tot - st:+.1f}  (n={len(ps)})")

    print("\nExtra time over B1 (same seed) vs lane changes, Spearman across seeds")
    b1 = {(r["drive"], r["scenario"], r["seed"]): r["time_to_goal_s"] for r in rows if r["condition"] == "B1"}
    for k in sorted(groups):
        if k[2] == "B1":
            continue
        pairs = [(r["lane_changes"], r["time_to_goal_s"] - b1[(k[0], k[1], r["seed"])]) for r in groups[k]
                 if r["time_to_goal_s"] is not None and b1.get((k[0], k[1], r["seed"])) is not None]
        if len(pairs) >= 5 and len({p[0] for p in pairs}) > 1:
            rho, p = spearmanr([a for a, _ in pairs], [b for _, b in pairs])
            print(f"  {k[0]:5s} {k[1]:4s} {k[2]:4s}  rho={rho:+.2f}  p={p:.3f}  n={len(pairs)}")
        else:
            print(f"  {k[0]:5s} {k[1]:4s} {k[2]:4s}  not enough spread in lane changes")
    print(f"\nper-run table -> {args.out}")


if __name__ == "__main__":
    main()
