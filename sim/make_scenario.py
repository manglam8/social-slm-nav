#!/usr/bin/env python3
"""Seeded scenario files (T2.1, first version).

Copies sim/scenarios/corridor_<s1|s2|s3>.yaml and jitters each pedestrian's start and speed:
  start x  +/- 0.5 m,   start y  +/- 0.15 m,   max_vel  x [0.9, 1.1]
Everything else (goals, behaviour, robot start) is unchanged. The same scenario and seed
always give a byte-identical file; seed 0 returns the base file's values unchanged.
Jitter ranges are starting values (DECISIONS.md, T2.1).

    python3 sim/make_scenario.py S1 101 > /tmp/corridor_run.yaml
"""
from __future__ import annotations

import argparse
import random
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
JITTER_X, JITTER_Y, SPEED_RANGE = 0.5, 0.15, (0.9, 1.1)


def make(scenario: str, seed: int) -> dict:
    s = scenario.lower()
    if s not in ("s1", "s2", "s3", "s4"):
        raise ValueError("scenario must be S1, S2, S3 or S4")
    data = yaml.safe_load((HERE / "scenarios" / f"corridor_{s}.yaml").read_text())
    if seed == 0:
        return data
    rng = random.Random(f"{s}-{seed}")
    params = data["hunav_loader"]["ros__parameters"]
    for name in params["agents"]:
        agent = params[name]
        pose = agent["init_pose"]
        pose["x"] = round(pose["x"] + rng.uniform(-JITTER_X, JITTER_X), 3)
        pose["y"] = round(pose["y"] + rng.uniform(-JITTER_Y, JITTER_Y), 3)
        agent["max_vel"] = round(agent["max_vel"] * rng.uniform(*SPEED_RANGE), 3)
    return data


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("scenario")
    ap.add_argument("seed", type=int)
    args = ap.parse_args()
    sys.stdout.write(yaml.safe_dump(make(args.scenario, args.seed), sort_keys=False))


if __name__ == "__main__":
    main()
