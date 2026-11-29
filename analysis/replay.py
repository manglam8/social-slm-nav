#!/usr/bin/env python3
"""Side-by-side replay of two runs from their logs (Nov 28, for the presentation vote and demo).

Draws a black-and-white top view of the corridor, to scale, from each run's trajectory.csv: the
robot (filled dot, with its trail), the people (open circles) and the goal line. Both runs are
synchronised on the PEOPLE's clock: time since the people started walking (Nov 29). The logger starts
a few simulated seconds after the people do, and that gap differs between runs (Nav2 and the
condition take different times to come up), so aligning on the first logged sample would show the
two robots meeting the people at different moments. The gap is estimated from how far each person
has walked from their seeded start (scenario.yaml) by the first sample; before that sample the robot
is drawn at its start and the people between their start and first logged position.

Blind mode (default): the two panels are "Robot X" and "Robot Y"; which run is which is chosen by
--seed-order and printed to the terminal only, never drawn. --reveal names the conditions and
shows the SLM's latest decision (LEFT / RIGHT / STRAIGHT) under its panel.

Usage (from the repo root, on the VM that holds runs/):
  python3 analysis/replay.py runs/holo/B1/S2/1/104 runs/holo/A0/S2/1/104 --out videos/s2_104_blind.mp4
  python3 analysis/replay.py runs/holo/B1/S2/1/104 runs/holo/A0/S2/1/104 --reveal --out videos/s2_104_reveal.mp4
Writes .mp4 with the system ffmpeg, or with the one bundled in imageio-ffmpeg
(pip install --user imageio-ffmpeg) when there is none; a .gif name needs neither (Pillow).
The blind panel order is also written next to the video, as <name>.key.txt.
"""
from __future__ import annotations

import argparse
import csv
import json
import bisect
import random
import shutil
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import animation  # noqa: E402

LENGTH, HALF_W, GOAL_X, ROBOT_R, PERSON_R = 20.0, 1.5, 18.0, 0.22, 0.35


def starts(run: Path) -> dict:
    """Seeded start position of each person, from the run's scenario.yaml ({} if unreadable)."""
    try:
        import yaml
        p = yaml.safe_load((run / "scenario.yaml").read_text())["hunav_loader"]["ros__parameters"]
        return {a: (float(p[a]["init_pose"]["x"]), float(p[a]["init_pose"]["y"])) for a in p["agents"]}
    except Exception:  # noqa: BLE001 - replay still works, just without the alignment
        return {}


def load(run: Path):
    frames = defaultdict(dict)
    with open(run / "trajectory.csv", newline="") as f:
        for r in csv.DictReader(f):
            frames[float(r["t"])][r["entity"]] = (float(r["x"]), float(r["y"]))
    times = sorted(frames)
    t0 = times[0]
    init = starts(run)
    lags = []  # seconds the people had been walking at the first sample, one estimate per walking person
    for a, (ix, iy) in init.items():
        tr = [(t, frames[t][a]) for t in times if a in frames[t] and t <= t0 + 1.0]
        if len(tr) >= 2 and tr[-1][0] > tr[0][0]:
            v = ((tr[-1][1][0] - tr[0][1][0]) ** 2 + (tr[-1][1][1] - tr[0][1][1]) ** 2) ** 0.5 / (tr[-1][0] - tr[0][0])
            d = ((tr[0][1][0] - ix) ** 2 + (tr[0][1][1] - iy) ** 2) ** 0.5
            if v > 0.05:
                lags.append(d / v)
    lag = sorted(lags)[len(lags) // 2] if lags else 0.0
    decs = []
    p = run / "decisions.jsonl"
    if p.exists():
        for line in p.read_text().splitlines():
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d.get("decision"):
                decs.append((float(d["t"]) - t0 + lag, d["decision"]))
    return [(t - t0 + lag, frames[t]) for t in times], decs, lag, init


def condition(run: Path) -> str:
    try:
        return json.loads((run / "run.json").read_text()).get("condition", run.parts[-5])
    except (OSError, ValueError):
        return run.parts[-5]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("run_a", type=Path)
    ap.add_argument("run_b", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--reveal", action="store_true", help="name the conditions and show SLM decisions")
    ap.add_argument("--seed-order", type=int, default=None,
                    help="random seed for which run is Robot X (default: random each time)")
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed, 1 = real time")
    args = ap.parse_args()

    runs = [args.run_a, args.run_b]
    if not args.reveal:
        random.Random(args.seed_order).shuffle(runs)
    names = [condition(r) for r in runs]
    titles = (["Robot X", "Robot Y"] if not args.reveal
              else [f"{n} ({'Nav2 only' if n == 'B1' else 'small language model + Nav2'})" for n in names])
    order = "panel order: " + ", ".join(f"{t} = {n} ({r})" for t, n, r in zip(["Robot X", "Robot Y"], names, runs))
    print(order)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.with_suffix(".key.txt").write_text(order + "\n")
    if args.out.suffix == ".mp4" and shutil.which("ffmpeg") is None:
        try:
            import imageio_ffmpeg
            matplotlib.rcParams["animation.ffmpeg_path"] = imageio_ffmpeg.get_ffmpeg_exe()
        except ImportError:
            raise SystemExit("no ffmpeg: run  pip install --user imageio-ffmpeg  or use a .gif output name")

    data = [load(r) for r in runs]
    for r, d in zip(runs, data):
        print(f"  {r}: logger started {d[2]:.1f} s after the people started walking")
    dt = 0.1
    n_frames = int(max(d[0][-1][0] for d in data) / dt) + 1

    fig, axes = plt.subplots(2, 1, figsize=(12, 4.6))
    fig.patch.set_facecolor("white")
    artists = []
    for ax, title in zip(axes, titles):
        ax.set_xlim(-0.2, LENGTH + 0.2)
        ax.set_ylim(-HALF_W - 0.3, HALF_W + 0.3)
        ax.set_aspect("equal")
        ax.axis("off")
        ax.plot([0, LENGTH], [HALF_W, HALF_W], color="black", lw=3)
        ax.plot([0, LENGTH], [-HALF_W, -HALF_W], color="black", lw=3)
        ax.plot([GOAL_X, GOAL_X], [-HALF_W, HALF_W], color="0.4", lw=1, ls="--")
        ax.text(GOAL_X + 0.1, HALF_W + 0.12, "goal", fontsize=9, color="0.3")
        ax.set_title(title, loc="left", fontsize=12, fontweight="bold")
        trail, = ax.plot([], [], color="0.6", lw=1.5)
        robot = plt.Circle((0, 0), ROBOT_R, color="black")
        ax.add_patch(robot)
        people = []
        dec = ax.text(0.0, -HALF_W - 0.25, "", fontsize=10, va="top")
        artists.append((trail, robot, people, dec, ax))
    clock = fig.text(0.99, 0.01, "", ha="right", fontsize=10, color="0.3")

    def draw(i):
        out = []
        tau = i * dt
        for (trail, robot, people, dec, ax), (frames, decs, lag, init) in zip(artists, data):
            ts = [f[0] for f in frames]
            k = max(0, bisect.bisect_right(ts, tau) - 1)
            t, pos = frames[k]
            if tau < frames[0][0] and init:  # before the first sample: people between start and first sample
                w = tau / frames[0][0] if frames[0][0] > 0 else 1.0
                pos = {**pos, **{a: (ix + (pos[a][0] - ix) * w, iy + (pos[a][1] - iy) * w)
                                 for a, (ix, iy) in init.items() if a in pos}}
            path = [f[1]["robot"] for f in frames[:k + 1] if "robot" in f[1]]
            if path:
                trail.set_data([p[0] for p in path], [p[1] for p in path])
                robot.center = path[-1]
            others = [v for e, v in sorted(pos.items()) if e != "robot"]
            while len(people) < len(others):
                c = plt.Circle((0, 0), PERSON_R, fill=False, ec="black", lw=1.5)
                ax.add_patch(c)
                people.append(c)
            for c, (x, y) in zip(people, others):
                c.center = (x, y)
            if args.reveal and decs:
                last = [d for td, d in decs if td <= tau]
                dec.set_text(f"latest decision: {last[-1]}" if last else "")
            out += [trail, robot, dec, *people]
        clock.set_text(f"{i * dt:4.1f} s since the people started walking")
        return out + [clock]

    fps = max(1, round(args.speed / dt))  # 10 frames per simulated second
    anim = animation.FuncAnimation(fig, draw, frames=n_frames, interval=1000 / fps, blit=False)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    writer = (animation.FFMpegWriter(fps=fps, bitrate=2400) if args.out.suffix == ".mp4"
              else animation.PillowWriter(fps=fps))
    anim.save(args.out, writer=writer, dpi=120)
    print(f"wrote {args.out} ({n_frames} frames at {fps} fps)")


if __name__ == "__main__":
    main()
