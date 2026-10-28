#!/usr/bin/env python3
"""Latency and validity benchmark for candidate SLMs (T1.8).

Sends the same N one-line prompts (mixed S1/S2) to each model through Ollama,
with temperature 0 and the A0 JSON schema, and writes:
  runs/latency/<label>.csv          one row per call
  runs/latency/<label>_summary.csv  median / p90 latency and valid rate per model

Example:
  python3 tools/bench_latency.py --models qwen2.5:0.5b llama3.2:1b llama3.2:3b --n 100 --label gpu
For CPU-only numbers, restart the Ollama server with the GPU hidden (see Ollama docs)
and rerun with --label cpu.
"""
from __future__ import annotations

import argparse
import csv
import random
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "decision_node"))

from decision_node.ollama_client import A0_SCHEMA, ask  # noqa: E402
from decision_node.prompts import Person, a0_prompt  # noqa: E402


def fixed_prompts(n: int, seed: int = 0) -> list[str]:
    """Deterministic prompts: half same-direction (S1), half opposite-direction (S2)."""
    rng = random.Random(seed)
    out = []
    for i in range(n):
        s2 = i % 2 == 1
        x = rng.uniform(2.0, 9.0)
        y = rng.uniform(-1.0, 1.0)
        vx = -rng.uniform(0.8, 1.4) if s2 else rng.uniform(0.3, 0.9)
        out.append(a0_prompt(Person(i, x, y, vx, 0.0)))
    return out


def pct(values: list[float], q: float) -> float:
    s = sorted(values)
    k = (len(s) - 1) * q
    lo, hi = int(k), min(int(k) + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--models", nargs="+", required=True)
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--label", default="gpu")
    ap.add_argument("--url", default="http://localhost:11434")
    ap.add_argument("--warmup", type=int, default=3, help="untimed calls per model to load it")
    args = ap.parse_args()

    prompts = fixed_prompts(args.n)
    out_dir = ROOT / "runs" / "latency"
    out_dir.mkdir(parents=True, exist_ok=True)
    rows, summary = [], []
    for model in args.models:
        for p in prompts[: args.warmup]:
            ask(model, p, A0_SCHEMA, url=args.url)
        lat, valid = [], 0
        for i, p in enumerate(prompts):
            r = ask(model, p, A0_SCHEMA, url=args.url)
            rows.append({
                "label": args.label, "model": model, "i": i, "prompt_chars": len(p),
                "prompt_tokens": r.prompt_eval_count, "output_tokens": r.eval_count,
                "total_duration_s": r.total_duration_s, "wall_s": round(r.wall_s, 4),
                "valid": r.valid, "decision": (r.parsed or {}).get("decision") if r.valid else "",
                "raw": r.raw, "error": r.error or "",
                "metadata_error": r.metadata_error or "",
            })
            lat.append(r.wall_s)
            valid += r.valid
        summary.append({
            "label": args.label, "model": model, "n": len(prompts),
            "median_s": round(statistics.median(lat), 4), "p90_s": round(pct(lat, 0.9), 4),
            "valid_rate": round(valid / len(prompts), 3),
        })
        print(summary[-1])

    with open(out_dir / f"{args.label}.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    with open(out_dir / f"{args.label}_summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
        w.writeheader()
        w.writerows(summary)


if __name__ == "__main__":
    main()
