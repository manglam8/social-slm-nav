"""One command from run folders to tables and figures (T3.6).

    python3 analysis/report.py                      # all drives found under runs/
    python3 analysis/report.py --drive holo --out analysis/out/holo

Reads runs/<drive>/<condition>/<scenario>/<phase>/<seed>/{run.json, metrics.json, trajectory.csv}
and writes into --out (default analysis/out):

  runs_table.csv      one row per run (crashes listed, never analysed)
  encounters.csv      one row per robot-person encounter (passing side, clearance, speed change)
  summary.csv         per drive x scenario x condition: n, success rate, mean and SD of each metric
  comparisons.csv     paired by seed: every condition against B1, and holo against diff, per scenario
  fig_*.png           black-and-white figures

Only final seeds (>= --min-seed, default 101) are analysed; tuning seeds 1-10 never are
(evaluation protocol). Encounter settings are logged in DECISIONS.md (T2.6, Nov 22).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "human_ref"))
import stats  # noqa: E402
from encounters import check_encounter  # noqa: E402

REJECTED = defaultdict(lambda: defaultdict(int))  # (drive, scenario, condition) -> reason -> count

# Encounter rule: human_ref/encounters.find_encounter, shared with ETH/UCY (DECISIONS.md, T2.5).

METRICS = ["time_to_goal_s", "path_length_m", "min_distance_m", "time_in_intimate_s",
           "time_in_personal_s", "time_in_social_s", "personal_zone_entries", "min_wall_clearance_m",
           "enc_clearance_mean_m", "enc_passed_right_share"]
DECISION_FIELDS = ["n_decisions", "n_valid_decisions", "side_switches", "latency_median_s",
                   "dec_LEFT", "dec_RIGHT", "dec_STRAIGHT"]


# ---------------------------------------------------------------- loading

def find_runs(root: Path):
    for run_json in sorted(root.glob("*/*/*/*/*/run.json")):
        d = run_json.parent
        drive, cond, scen, phase, seed = d.relative_to(root).parts
        if not seed.isdigit():  # e.g. "1.crash1" folders kept by run_batch
            continue
        yield d, drive, cond, scen, int(phase), int(seed)


def load_tracks(path: Path) -> dict[str, np.ndarray]:
    """{entity: array (T, 3) of t, x, y}"""
    rows = defaultdict(list)
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            rows[r["entity"]].append((float(r["t"]), float(r["x"]), float(r["y"])))
    return {e: np.array(v) for e, v in rows.items()}


def robot_encounters(tracks: dict[str, np.ndarray], goal_x: float, key=None) -> list[dict]:
    """Robot as ego, each person as other: the SAME rule as for ETH/UCY pedestrians
    (encounters.find_encounter: an actual pass, window fully observed, nobody else within
    THIRD_RADIUS_M). goal_x is kept for the call signature; the whole logged track is used."""
    if "robot" not in tracks:
        return []
    robot = tracks["robot"]
    people = {n: t for n, t in tracks.items() if n != "robot"}
    out = []
    for name, person in people.items():
        common, ri, pi = np.intersect1d(robot[:, 0], person[:, 0], return_indices=True)
        if len(common) < 5:
            continue
        ego, other = robot[ri], person[pi]
        d = np.linalg.norm(ego[:, 1:3] - other[:, 1:3], axis=1)
        k = int(np.argmin(d))
        third = [t[np.argmin(np.abs(t[:, 0] - ego[k, 0])), 1:3] for n, t in people.items() if n != name]
        reason, m = check_encounter(ego, other, np.array(third).reshape(-1, 2))
        if m is None:
            if key is not None:
                REJECTED[key][reason] += 1
            continue
        out.append({"person": name, "kind": m.kind, "passed_right": m.passed_right,
                    "clearance_m": m.clearance_m, "speed_change": m.speed_change, "window_angle_deg": m.window_angle_deg,
                    "closest_m": float(d[k]), "t_closest": float(ego[k, 0])})
    return out


def build(root: Path, min_seed: int, drives: list[str] | None):
    runs, encounters = [], []
    for d, drive, cond, scen, phase, seed in find_runs(root):
        if seed < min_seed or (drives and drive not in drives):
            continue
        try:
            rj = json.loads((d / "run.json").read_text())
        except ValueError:  # empty or cut-off run.json (run interrupted while writing it): skip and say so
            print(f"  skipped {d}: unreadable run.json (rerun it)", file=sys.stderr)
            continue
        row = {"drive": drive, "condition": cond, "scenario": scen, "phase": phase, "seed": seed,
               "outcome": rj.get("outcome"), "reason": rj.get("reason"), "wall_s": rj.get("wall_s"),
               "git": rj.get("git"), "folder": str(d.relative_to(REPO)) if d.is_relative_to(REPO) else str(d)}
        if row["outcome"] != "crash" and (d / "metrics.json").exists():
            m = json.loads((d / "metrics.json").read_text())
            for k in METRICS[:8] + DECISION_FIELDS[:4]:
                row[k] = m.get(k)
            for side in ("LEFT", "RIGHT", "STRAIGHT"):
                row[f"dec_{side}"] = (m.get("decision_counts") or {}).get(side)
            goal_x = (rj.get("goal") or [18.0])[0]
            enc = robot_encounters(load_tracks(d / "trajectory.csv"), goal_x, (drive, scen, cond)) if (d / "trajectory.csv").exists() else []
            for e in enc:
                encounters.append({**{k: row[k] for k in ("drive", "condition", "scenario", "phase", "seed")}, **e})
            row["n_encounters"] = len(enc)
            row["enc_clearance_mean_m"] = statistics.mean(e["clearance_m"] for e in enc) if enc else None
            row["enc_passed_right_share"] = statistics.mean(e["passed_right"] for e in enc) if enc else None
        runs.append(row)
    return runs, encounters


# ---------------------------------------------------------------- summaries

def analysed(runs):
    return [r for r in runs if r["outcome"] != "crash"]


def summarise(runs):
    groups = defaultdict(list)
    for r in analysed(runs):
        groups[(r["drive"], r["scenario"], r["condition"])].append(r)
    out = []
    for (drive, scen, cond), rs in sorted(groups.items()):
        row = {"drive": drive, "scenario": scen, "condition": cond, "n_runs": len(rs),
               "success_rate": round(sum(r["outcome"] == "success" for r in rs) / len(rs), 3)}
        for k in METRICS + ["latency_median_s", "side_switches"]:
            v = [r[k] for r in rs if isinstance(r.get(k), (int, float))]
            row[f"{k}_n"] = len(v)
            row[f"{k}_mean"] = round(statistics.mean(v), 4) if v else None
            row[f"{k}_sd"] = round(statistics.stdev(v), 4) if len(v) > 1 else None
        out.append(row)
    return out


def paired(runs, key_a, key_b, group_keys, metric):
    """Pairs (a, b) by seed within each group. key_* = dict of field -> value selecting each side."""
    by = defaultdict(dict)
    for r in analysed(runs):
        v = r.get(metric)
        if not isinstance(v, (int, float)) or (isinstance(v, float) and math.isnan(v)):
            continue
        g = tuple(r[k] for k in group_keys)
        for side, sel in (("a", key_a), ("b", key_b)):
            if all(r[k] == val for k, val in sel.items()):
                by[g].setdefault(r["seed"], {})[side] = v
    return {g: [(s["a"], s["b"]) for _, s in sorted(seeds.items()) if "a" in s and "b" in s]
            for g, seeds in by.items()}


def compare(runs):
    """Every condition vs B1 (same drive, scenario), and holo vs diff (same condition, scenario)."""
    rows = []
    conds = sorted({r["condition"] for r in runs} - {"B1"})
    tests = [({"condition": c}, {"condition": "B1"}, ("drive", "scenario"), f"{c} - B1") for c in conds]
    # H2 ladder: each SLM stage against the one before it (A1 - A0, A2 - A1, ...).
    stages = sorted(c for c in conds if c.startswith("A") and not c.endswith("S"))
    tests += [({"condition": b}, {"condition": a}, ("drive", "scenario"), f"{b} - {a}") for a, b in zip(stages, stages[1:])]
    # Start-goal variants (Nov 28): A0S - A0, A1S - A1 (same decisions, robot sent off at once).
    tests += [({"condition": c}, {"condition": c[:-1]}, ("drive", "scenario"), f"{c} - {c[:-1]}")
              for c in conds if c.endswith("S") and c[:-1] in conds]
    if {"holo", "diff"} <= {r["drive"] for r in runs}:
        tests += [({"drive": "holo", "condition": c}, {"drive": "diff", "condition": c}, ("scenario",),
                   f"holo - diff ({c})") for c in sorted({r["condition"] for r in runs})]
    for sel_a, sel_b, group_keys, label in tests:
        for metric in METRICS:
            for g, pairs in sorted(paired(runs, sel_a, sel_b, group_keys, metric).items()):
                if len(pairs) < 2:
                    continue
                a, b = zip(*pairs)
                mean, lo, hi = stats.paired_bootstrap_ci(a, b)
                rows.append({"comparison": label, **dict(zip(group_keys, g)), "metric": metric,
                             "n_pairs": len(pairs), "mean_a": round(float(np.mean(a)), 4),
                             "mean_b": round(float(np.mean(b)), 4), "mean_diff": round(mean, 4),
                             "ci95_low": round(lo, 4), "ci95_high": round(hi, 4),
                             "wilcoxon_p": round(stats.wilcoxon_paired(a, b), 5)})
    # Holm correction within each comparison label, across metrics and groups.
    for label in {r["comparison"] for r in rows}:
        sub = [r for r in rows if r["comparison"] == label]
        for r, rej in zip(sub, stats.holm([r["wilcoxon_p"] for r in sub])):
            r["holm_reject_0.05"] = rej
    return rows


# ---------------------------------------------------------------- figures (black and white)

def figures(runs, encounters, out: Path) -> list[str]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
    made = []
    good = analysed(runs)
    drives = sorted({r["drive"] for r in good})
    scens = sorted({r["scenario"] for r in good})
    conds = sorted({r["condition"] for r in good}, key=lambda c: (c != "B1", c))
    hatches = ["", "///", "...", "xxx", "\\\\\\"]

    for metric, label in [("min_distance_m", "Minimum distance to a person (m)"),
                          ("time_in_personal_s", "Time with someone within 1.2 m (s)"),
                          ("time_to_goal_s", "Time to goal (simulation s)"),
                          ("enc_clearance_mean_m", "Sideways clearance when passing (m)"),
                          ("min_wall_clearance_m", "Closest approach to a wall (m)")]:
        fig, axes = plt.subplots(1, len(drives), figsize=(4.2 * len(drives), 3.4), squeeze=False, sharey=True)
        for ax, drive in zip(axes[0], drives):
            data, pos, ticks, tick_pos = [], [], [], []
            for i, scen in enumerate(scens):
                for j, cond in enumerate(conds):
                    v = [r[metric] for r in good if r["drive"] == drive and r["scenario"] == scen
                         and r["condition"] == cond and isinstance(r.get(metric), (int, float))]
                    data.append(v if v else [np.nan])
                    pos.append(i * (len(conds) + 1) + j)
                tick_pos.append(i * (len(conds) + 1) + (len(conds) - 1) / 2)
                ticks.append(scen)
            bp = ax.boxplot(data, positions=pos, widths=0.7, patch_artist=True,
                            medianprops={"color": "black"}, flierprops={"marker": "o", "markersize": 3,
                                                                         "markerfacecolor": "white"})
            for k, box in enumerate(bp["boxes"]):
                box.set(facecolor="white", edgecolor="black", hatch=hatches[k % len(conds) % len(hatches)])
            ax.set_xticks(tick_pos)
            ax.set_xticklabels(ticks)
            ax.set_title(f"{drive} robot")
            if ax is axes[0][0]:
                ax.set_ylabel(label)
        handles = [plt.Rectangle((0, 0), 1, 1, facecolor="white", edgecolor="black", hatch=hatches[j % len(hatches)])
                   for j in range(len(conds))]
        fig.legend(handles, conds, loc="upper right", frameon=False, ncol=len(conds))
        fig.tight_layout(rect=(0, 0, 1, 0.9))
        name = f"fig_{metric}.png"
        fig.savefig(out / name, dpi=200)
        plt.close(fig)
        made.append(name)

    # Passing side: share of encounters passed on the robot's right, per condition.
    if encounters:
        fig, axes = plt.subplots(1, len(drives), figsize=(4.2 * len(drives), 3.2), squeeze=False, sharey=True)
        for ax, drive in zip(axes[0], drives):
            x = 0
            for scen in scens:
                for j, cond in enumerate(conds):
                    e = [r for r in encounters if r["drive"] == drive and r["scenario"] == scen and r["condition"] == cond]
                    share = np.mean([r["passed_right"] for r in e]) if e else np.nan
                    ax.bar(x, share, color="white", edgecolor="black", hatch=hatches[j % len(hatches)])
                    ax.text(x, (0 if np.isnan(share) else share) + 0.02, f"n={len(e)}", ha="center", fontsize=7)
                    x += 1
                x += 1
            ax.set_xticks([i * (len(conds) + 1) + (len(conds) - 1) / 2 for i in range(len(scens))])
            ax.set_xticklabels(scens)
            ax.set_ylim(0, 1.1)
            ax.axhline(0.5, color="black", linewidth=0.6, linestyle=":")
            ax.set_title(f"{drive} robot")
            if ax is axes[0][0]:
                ax.set_ylabel("Share of encounters: robot kept\nright of the person (person on its left)")
        fig.legend([plt.Rectangle((0, 0), 1, 1, facecolor="white", edgecolor="black", hatch=hatches[j % len(hatches)])
                    for j in range(len(conds))], conds, loc="upper right", frameon=False, ncol=len(conds))
        fig.tight_layout(rect=(0, 0, 1, 0.9))
        fig.savefig(out / "fig_passing_side.png", dpi=200)
        plt.close(fig)
        made.append("fig_passing_side.png")

    # Robot paths, top-down, one panel per drive x scenario.
    styles = ["-", "--", ":", "-."]
    fig, axes = plt.subplots(len(drives), len(scens), figsize=(5.2 * len(scens), 1.35 * len(drives) + 0.9),
                             squeeze=False, sharex=True, sharey=True)
    for i, drive in enumerate(drives):
        for k, scen in enumerate(scens):
            ax = axes[i][k]
            for y in (-1.5, 1.5):
                ax.axhline(y, color="black", linewidth=2)
            for j, cond in enumerate(conds):
                first = True
                for r in good:
                    if (r["drive"], r["scenario"], r["condition"]) != (drive, scen, cond):
                        continue
                    t = load_tracks(REPO / r["folder"] / "trajectory.csv").get("robot")
                    if t is None:
                        continue
                    ax.plot(t[:, 1], t[:, 2], styles[j % len(styles)], color="black", linewidth=0.7,
                            alpha=0.6, label=cond if first else None)
                    first = False
            ax.set_title(f"{drive}, {scen}", fontsize=9)
            ax.set_ylim(-1.7, 1.7)
            ax.set_aspect("equal")
            if i == len(drives) - 1:
                ax.set_xlabel("x along the corridor (m)")
            if k == 0:
                ax.set_ylabel("y (m)")
    axes[0][-1].legend(loc="upper right", fontsize=7, frameon=False)
    fig.tight_layout()
    fig.savefig(out / "fig_paths.png", dpi=200)
    plt.close(fig)
    made.append("fig_paths.png")
    return made


# ---------------------------------------------------------------- main

def write_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        path.write_text("")
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=Path, default=REPO / "runs")
    ap.add_argument("--out", type=Path, default=HERE / "out")
    ap.add_argument("--drive", nargs="*", default=None, help="holo and/or diff (default: all)")
    ap.add_argument("--min-seed", type=int, default=101, help="analyse only final seeds")
    ap.add_argument("--no-figures", action="store_true")
    ap.add_argument("--human", type=Path, default=REPO / "human_ref" / "derived" / "encounters_human.csv")
    args = ap.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)

    runs, encounters = build(args.runs, args.min_seed, args.drive)
    if not runs:
        print(f"no runs with seed >= {args.min_seed} under {args.runs}")
        return 1
    write_csv(args.out / "runs_table.csv", runs)
    write_csv(args.out / "encounters.csv", encounters)
    summary = summarise(runs)
    write_csv(args.out / "summary.csv", summary)
    comps = compare(runs)
    write_csv(args.out / "comparisons.csv", comps)
    figs = [] if args.no_figures else figures(runs, encounters, args.out)
    h1_rows = []
    if args.human.exists() and encounters:
        import h1
        human = h1.load_human(args.human)
        h1_rows = h1.compare(encounters, human)
        write_csv(args.out / "h1.csv", h1_rows)
        if not args.no_figures:
            figs.append(h1.figure(encounters, human, args.out))
    elif not args.human.exists():
        print(f"(no human reference: {args.human} missing; run python3 human_ref/human_encounters.py)")

    crashes = [r for r in runs if r["outcome"] == "crash"]
    print(f"{len(runs)} runs ({len(crashes)} crashes, not analysed), {len(encounters)} encounters -> {args.out}")
    for s in summary:
        print(f"  {s['drive']:4s} {s['scenario']} {s['condition']:3s} n={s['n_runs']:2d} success={s['success_rate']:.2f}"
              f"  min_dist={s['min_distance_m_mean']}  personal_s={s['time_in_personal_s_mean']}"
              f"  goal_s={s['time_to_goal_s_mean']}  wall={s['min_wall_clearance_m_mean']}")
    for c in comps:
        if c["metric"] in ("min_distance_m", "time_to_goal_s", "enc_clearance_mean_m"):
            where = " ".join(str(c.get(k)) for k in ("drive", "scenario") if c.get(k))
            print(f"  {c['comparison']:18s} {where:8s} {c['metric']:22s} diff={c['mean_diff']:+.3f}"
                  f" [{c['ci95_low']:+.3f}, {c['ci95_high']:+.3f}] p={c['wilcoxon_p']:.3f} n={c['n_pairs']}")
    for key, reasons in sorted(REJECTED.items()):
        print(f"  not counted as encounters {' '.join(key)}: " + ", ".join(f"{r} {n}" for r, n in sorted(reasons.items())))
    for h in h1_rows:
        if h["human_ref"] in ("all", "all_window_consistent"):
            tag = "" if h["human_ref"] == "all" else " [window-consistent only]"
            print(f"  H1{tag} {h['drive']:4s} {h['scenario']} {h['condition']:3s} n={h['n_robot_enc']}/{h['n_human_enc']} kept right {h['robot_kept_right']} vs humans "
                  f"{h['human_kept_right']} | side gap {h['side_gap']:+.3f} {h['side_gap_ci']} | W clearance "
                  f"{h['w_clearance']:.3f} {h['w_clearance_ci']}"
                  + (f" | vs B1: |side gap| {h['side_gap_vs_B1']:+.3f} {h['side_gap_vs_B1_ci']}, W clearance "
                     f"{h['w_clearance_vs_B1']:+.3f} {h['w_clearance_vs_B1_ci']}" if "side_gap_vs_B1" in h else ""))
    if figs:
        print("  figures:", ", ".join(figs))
    return 0


if __name__ == "__main__":
    sys.exit(main())
