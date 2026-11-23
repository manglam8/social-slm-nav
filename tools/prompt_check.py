#!/usr/bin/env python3
"""Check whether the model's LEFT/RIGHT/STRAIGHT answer depends on where the person is.

Same prompt distribution as tools/bench_latency.py (seed 0), with several endings for the
question. For each model and ending, prints the answer counts per situation and how often the
robot would move toward the person (LEFT when the person is on the left, RIGHT when on the
right, STRAIGHT when the person is straight ahead and walking toward the robot).

Standard library only. Usage:
  python3 tools/prompt_check.py --url http://127.0.0.1:11435 --n 60
"""
from __future__ import annotations

import argparse
import collections
import json
import random
import sys
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/decision_node"))
from decision_node.features import a1_features  # noqa: E402  (pure Python, no ROS needed)
from decision_node.prompts import Person, a1_prompt  # noqa: E402

ROBOT_SPEED = 0.6  # m/s along +x, assumed for the A1 features (B1 drives about 0.5 m/s)

ENDINGS = {
    "E0_current": "You are a robot walking down a corridor. Answer LEFT, RIGHT or STRAIGHT.",
    "E1_move_to_pass": ("You are a robot walking down a corridor. Which way do you move to get "
                        "past them: LEFT, RIGHT or STRAIGHT?"),
    "E2_avoid": ("You are a robot walking down a corridor. To avoid them, do you move LEFT, "
                 "move RIGHT, or keep going STRAIGHT?"),
}
SCHEMA = {"type": "object", "properties": {"decision": {
    "type": "string", "enum": ["LEFT", "RIGHT", "STRAIGHT"]}}, "required": ["decision"]}


def situations(n: int, seed: int = 0):
    """Same draws as bench_latency.fixed_prompts; returns (scenario, side, text without question)."""
    rng = random.Random(seed)
    out = []
    for i in range(n):
        s2 = i % 2 == 1
        x = rng.uniform(2.0, 9.0)
        y = rng.uniform(-1.0, 1.0)
        vx = -rng.uniform(0.8, 1.4) if s2 else rng.uniform(0.3, 0.9)
        side = "to your left" if y > 0.2 else "to your right" if y < -0.2 else "straight ahead"
        direction = "walking toward you" if vx < -0.1 else "walking the same way as you"
        text = (f"A person is {(x*x + y*y)**0.5:.1f} m ahead, {side}, "
                f"{direction} at {abs(vx):.1f} m/s.")
        out.append(("S2" if s2 else "S1", side, text, (x, y, vx)))
    return out


def a1_text(x: float, y: float, vx: float) -> str:
    """The production A1 prompt (prompts.a1_prompt) for one situation."""
    ca, t, trend = a1_features(x, y, vx, 0.0, ROBOT_SPEED, 0.0, [abs(vx)] * 3)
    return a1_prompt(Person(0, x, y, vx, 0.0), ca, t, trend, None)


def ask(url: str, model: str, prompt: str) -> str:
    body = json.dumps({"model": model, "prompt": prompt, "format": SCHEMA, "stream": False,
                       "options": {"temperature": 0}}).encode()
    req = urllib.request.Request(url + "/api/generate", body, {"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=120) as r:
        resp = json.loads(r.read())["response"]
    try:
        return json.loads(resp)["decision"]
    except (ValueError, KeyError, TypeError):
        return "INVALID"


def toward(scenario: str, side: str, decision: str) -> bool:
    if side == "to your left":
        return decision == "LEFT"
    if side == "to your right":
        return decision == "RIGHT"
    return scenario == "S2" and decision == "STRAIGHT"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:11434")
    ap.add_argument("--models", nargs="+", default=["qwen2.5:0.5b", "llama3.2:1b", "llama3.2:3b"])
    ap.add_argument("--endings", nargs="+", default=list(ENDINGS))
    ap.add_argument("--n", type=int, default=60)
    ap.add_argument("--stage", choices=["A0", "A1"], default="A0",
                    help="A0: compare the --endings; A1: the production A1 prompt (ending already fixed)")
    ap.add_argument("--dry-run", action="store_true", help="print the prompts, call nothing")
    args = ap.parse_args()

    sits = situations(args.n)
    endings = args.endings if args.stage == "A0" else ["A1_production"]

    def prompt_for(sit, e):
        return a1_text(*sit[3]) if args.stage == "A1" else f"{sit[2]} {ENDINGS[e]}"

    if args.dry_run:
        for e in endings:
            print(f"{e}: {prompt_for(sits[0], e)}")
        return

    print("model | ending | moves toward person | answers by situation")
    for model in args.models:
        for e in endings:
            counts = collections.Counter()
            into = 0
            for sit in sits:
                scenario, side = sit[0], sit[1]
                d = ask(args.url, model, prompt_for(sit, e))
                counts[(scenario, side, d)] += 1
                into += toward(scenario, side, d)
            detail = "; ".join(f"{s} {side.replace('to your ', '')}:{d} {c}"
                               for (s, side, d), c in sorted(counts.items()))
            print(f"{model} | {e} | {into}/{len(sits)} | {detail}", flush=True)


if __name__ == "__main__":
    main()
