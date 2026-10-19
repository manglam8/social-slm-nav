#!/usr/bin/env python3
"""Seeded scenario parameters (T2.1).

Writes the per-seed parameters that the HuNavSim agent file is built from. The final
conversion into HuNavSim's agent YAML format is TODO (member_1, after T1.4 shows the
exact format of the Fortress wrapper's example agent file).

Ranges below are starting values; log the ones you use in DECISIONS.md.
Seed ranges: tuning 1-10, final 101-120 (never overlap).
"""
from __future__ import annotations

import argparse
import random
from pathlib import Path

import yaml

# HuNavSim behaviour names from its README; threatening excluded (see DECISIONS.md).
BEHAVIOURS = ["regular", "impassive", "surprised", "scared", "curious"]

STARTING_VALUES = {
    "S1": {"n": (1, 3), "speed": (0.4, 0.9), "start_ahead_m": (3.0, 8.0)},   # same direction
    "S2": {"n": (1, 3), "speed": (0.8, 1.3), "start_ahead_m": (12.0, 20.0)},  # opposite direction
}


def generate(scenario: str, seed: int, lateral_jitter_m: float = 0.5) -> dict:
    cfg = STARTING_VALUES[scenario]
    rng = random.Random(f"{scenario}-{seed}")  # same seed -> identical output
    n = rng.randint(*cfg["n"])
    agents = []
    for i in range(n):
        agents.append({
            "id": i,
            "behaviour": rng.choice(BEHAVIOURS),
            "speed_mps": round(rng.uniform(*cfg["speed"]), 3),
            "start_ahead_m": round(rng.uniform(*cfg["start_ahead_m"]), 3),
            "start_lateral_m": round(rng.uniform(-lateral_jitter_m, lateral_jitter_m), 3),
            "direction": "same" if scenario == "S1" else "opposite",
        })
    return {"scenario": scenario, "seed": seed, "agents": agents}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", choices=["S1", "S2"], required=True)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    params = generate(args.scenario, args.seed)
    text = yaml.safe_dump(params, sort_keys=False)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text)
    else:
        print(text)


if __name__ == "__main__":
    main()
