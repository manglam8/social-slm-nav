"""Per-run metrics from a run folder (T2.4, first version).

Reads trajectory.csv and decisions.jsonl written by run_harness/logger.py and writes
metrics.json. All times are simulation seconds. Distances are centre to centre.

Zones follow Hall's proxemics as used by HuNavSim's evaluator: intimate < 0.45 m,
personal < 1.2 m, social < 3.6 m. Time in a zone counts the time with ANY person inside.

    python3 analysis/run_metrics.py runs/A0/S1/1/101 --goal-x 18 --outcome success
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path

ZONES = {"intimate": 0.45, "personal": 1.2, "social": 3.6}
GOAL_TOLERANCE_M = 0.25  # Nav2's default xy_goal_tolerance
CORRIDOR_HALF_WIDTH_M = 1.5  # inner wall faces at y = +/-1.5 (sim/worlds/corridor*.sdf)
ROBOT_RADIUS_M = 0.22


def load_trajectory(path: Path) -> dict[float, dict[str, tuple[float, float]]]:
    """{t: {entity: (x, y)}}"""
    frames: dict[float, dict[str, tuple[float, float]]] = defaultdict(dict)
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            frames[float(row["t"])][row["entity"]] = (float(row["x"]), float(row["y"]))
    return dict(sorted(frames.items()))


def load_decisions(path: Path) -> list[dict]:
    if not path.exists():
        return []
    out = []
    for line in path.read_text().splitlines():
        line = line.strip()
        if line:
            try:
                out.append(json.loads(line))
            except json.JSONDecodeError:
                out.append({"valid": False, "decision": None, "unparsed": line[:200]})
    return out


def compute(frames: dict[float, dict[str, tuple[float, float]]], decisions: list[dict],
            goal_x: float, nav2_success: bool = False) -> dict:
    """nav2_success: Nav2 reported the goal reached (run.json reason "nav2"). Nav2 checks a 0.25 m
    radius around the goal, so the robot was in the goal area, but the harness can stop the
    logger before a sample there is written. Time to goal then ends at the last sample
    (an underestimate of at most one logger period plus the harness poll), and
    time_to_goal_source says so."""
    times = [t for t, f in frames.items() if "robot" in f]
    m: dict = {"n_samples": len(times)}
    if len(times) < 2:
        m["error"] = "fewer than 2 robot samples"
        return m

    # Time to goal and path length (up to reaching the goal, or the whole run).
    t_start = times[0]
    t_goal = next((t for t in times if frames[t]["robot"][0] >= goal_x - GOAL_TOLERANCE_M), None)
    source = "trajectory" if t_goal is not None else None
    if t_goal is None and nav2_success:
        t_goal, source = times[-1], "nav2_last_sample"
    end = t_goal if t_goal is not None else times[-1]
    path = 0.0
    prev = None
    for t in times:
        if t > end:
            break
        x, y = frames[t]["robot"]
        if prev is not None:
            path += math.hypot(x - prev[0], y - prev[1])
        prev = (x, y)
    m["reached_goal_x"] = t_goal is not None
    m["time_to_goal_s"] = round(t_goal - t_start, 3) if t_goal is not None else None
    m["time_to_goal_source"] = source
    m["last_robot_x"] = round(frames[times[-1]]["robot"][0], 3)
    m["path_length_m"] = round(path, 3)
    m["duration_s"] = round(times[-1] - t_start, 3)
    max_abs_y = max(abs(frames[t]["robot"][1]) for t in times if t <= end)
    m["min_wall_clearance_m"] = round(CORRIDOR_HALF_WIDTH_M - max_abs_y - ROBOT_RADIUS_M, 3)

    # Distances to people, zone times and personal-zone entries (per person).
    min_d = math.inf
    zone_time = dict.fromkeys(ZONES, 0.0)
    inside_personal: dict[str, bool] = {}
    personal_entries = 0
    for i, t in enumerate(times[:-1]):
        dt = times[i + 1] - t
        rx, ry = frames[t]["robot"]
        dists = {e: math.hypot(px - rx, py - ry) for e, (px, py) in frames[t].items() if e != "robot"}
        if not dists:
            continue
        nearest = min(dists.values())
        min_d = min(min_d, nearest)
        for zone, r in ZONES.items():
            if nearest < r:
                zone_time[zone] += dt
        for e, d in dists.items():
            now_in = d < ZONES["personal"]
            if now_in and not inside_personal.get(e, False):
                personal_entries += 1
            inside_personal[e] = now_in
    m["min_distance_m"] = round(min_d, 3) if min_d != math.inf else None
    for zone in ZONES:
        m[f"time_in_{zone}_s"] = round(zone_time[zone], 3)
    m["personal_zone_entries"] = personal_entries

    # Decision layer.
    valid = [d for d in decisions if d.get("valid") and d.get("decision")]
    sides = [d["decision"] for d in valid if d["decision"] in ("LEFT", "RIGHT")]
    m["n_decisions"] = len(decisions)
    m["n_valid_decisions"] = len(valid)
    m["decision_counts"] = {k: sum(d["decision"] == k for d in valid) for k in ("LEFT", "RIGHT", "STRAIGHT")}
    m["side_switches"] = sum(a != b for a, b in zip(sides, sides[1:]))
    lat = [d["wall_s"] for d in decisions if isinstance(d.get("wall_s"), (int, float))]
    m["latency_median_s"] = round(statistics.median(lat), 4) if lat else None
    return m


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir", type=Path)
    ap.add_argument("--goal-x", type=float, required=True)
    ap.add_argument("--outcome", default=None, help="success | failed | timeout | crash (from Nav2's log)")
    ap.add_argument("--reason", default=None, help="goal_area | nav2 | ... (run.json reason); read from run.json if omitted")
    args = ap.parse_args()
    rj = args.run_dir / "run.json"
    if rj.exists():  # recomputing an old run: take outcome and reason from its run.json
        r = json.loads(rj.read_text())
        args.outcome = args.outcome or r.get("outcome")
        args.reason = args.reason or r.get("reason")
    traj = args.run_dir / "trajectory.csv"
    m = compute(load_trajectory(traj), load_decisions(args.run_dir / "decisions.jsonl"), args.goal_x,
                nav2_success=(args.outcome == "success" and args.reason == "nav2")) \
        if traj.exists() else {"error": "no trajectory.csv"}
    m["outcome"] = args.outcome
    (args.run_dir / "metrics.json").write_text(json.dumps(m, indent=2) + "\n")
    print(json.dumps(m))


if __name__ == "__main__":
    main()
