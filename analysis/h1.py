"""H1: how close is each robot condition to real pedestrians (ETH/UCY)? (T2.5, T2.6, T3.6)

Called by analysis/report.py when human_ref/derived/encounters_human.csv exists
(python3 human_ref/human_encounters.py). S1 is compared with human same-direction
encounters (overtaking), S2 with head-on ones.

Distances to humans, per drive x scenario x condition (evaluation protocol, section 12):
  side_gap      robot share of encounters where it kept right of the person, minus the human share
  w_clearance   Wasserstein distance between robot and human sideways clearance
  w_speed       Wasserstein distance between robot and human speed change across the window
95% intervals: bootstrap that resamples robot runs (seeds) and human encounters. Each condition
is also compared with B1 on the same resamples (paired by seed): a negative difference in
|side_gap|, w_clearance or w_speed means closer to humans than B1.

Caveat for every number: humans walked at about 1.2-1.5 m/s, the robot at most 0.8 m/s, so speed
change and clearance are not on exactly the same footing.
"""
from __future__ import annotations

import csv
from collections import defaultdict
from pathlib import Path

import sys

import numpy as np
from scipy.stats import wasserstein_distance

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "human_ref"))
from encounters import window_consistent  # noqa: E402  (same module report.py uses)

KIND = {"S1": "same", "S2": "opposite"}
REFERENCES = {"all": None, "zurich": {"eth", "hotel"}, "nicosia": {"zara01", "zara02", "univ"},
              # Sensitivity (Nov 24, after the second hand check): all scenes, but only encounters,
              # human AND robot, whose +/- 2 s window also looks same / opposite (window_consistent).
              "all_window_consistent": None}
N_BOOT = 2000


def load_human(path: Path) -> list[dict]:
    with open(path, newline="") as f:
        return [{**r, "passed_right": r["passed_right"] == "True", "clearance_m": float(r["clearance_m"]),
                 "speed_change": float(r["speed_change"]),
                 "window_angle_deg": float(r.get("window_angle_deg") or "nan")} for r in csv.DictReader(f)]


def _keep(e: dict, ref: str) -> bool:
    return ref != "all_window_consistent" or window_consistent(e["kind"], float(e.get("window_angle_deg", float("nan"))))


def _dist(robot_rows, human_rows):
    if not robot_rows or not human_rows:
        return np.nan, np.nan, np.nan
    side = np.mean([r["passed_right"] for r in robot_rows]) - np.mean([h["passed_right"] for h in human_rows])
    wc = wasserstein_distance([r["clearance_m"] for r in robot_rows], [h["clearance_m"] for h in human_rows])
    ws = wasserstein_distance([r["speed_change"] for r in robot_rows], [h["speed_change"] for h in human_rows])
    return side, wc, ws


def compare(robot_enc: list[dict], human: list[dict], seed: int = 0) -> list[dict]:
    rng = np.random.default_rng(seed)
    out = []
    groups = defaultdict(lambda: defaultdict(list))  # (drive, scen) -> cond -> seed -> rows
    for e in robot_enc:
        if e["scenario"] in KIND and e["kind"] == KIND[e["scenario"]]:
            groups[(e["drive"], e["scenario"])][e["condition"]].append(e)
    for (drive, scen), by_cond in sorted(groups.items()):
        seeds = sorted({int(e["seed"]) for rows in by_cond.values() for e in rows})
        for ref, scenes in REFERENCES.items():
            per_seed = {c: {s: [e for e in rows if int(e["seed"]) == s and _keep(e, ref)] for s in seeds}
                        for c, rows in by_cond.items()}
            hum = [h for h in human if h["kind"] == KIND[scen] and (scenes is None or h["scene"] in scenes)
                   and _keep(h, ref)]
            if not hum:
                continue
            boot = defaultdict(list)
            for _ in range(N_BOOT):
                s_idx = rng.integers(0, len(seeds), len(seeds))
                h_res = [hum[i] for i in rng.integers(0, len(hum), len(hum))]
                for c in per_seed:
                    rows = [e for i in s_idx for e in per_seed[c][seeds[i]]]
                    boot[c].append(_dist(rows, h_res))
            for c in sorted(per_seed, key=lambda c: (c != "B1", c)):
                rows = [e for s in seeds for e in per_seed[c][s]]
                point = _dist(rows, hum)
                b = np.array(boot[c])
                rec = {"drive": drive, "scenario": scen, "human_ref": ref, "condition": c,
                       "n_robot_enc": len(rows), "n_human_enc": len(hum),
                       "robot_kept_right": round(float(np.mean([e["passed_right"] for e in rows])), 3) if rows else None,
                       "human_kept_right": round(float(np.mean([h["passed_right"] for h in hum])), 3)}
                for j, name in enumerate(["side_gap", "w_clearance", "w_speed"]):
                    lo, hi = np.nanpercentile(b[:, j], [2.5, 97.5])
                    rec[name] = round(float(point[j]), 4)
                    rec[f"{name}_ci"] = f"[{lo:+.3f}, {hi:+.3f}]"
                if c != "B1" and "B1" in boot:
                    bb = np.array(boot["B1"])
                    for j, name in enumerate(["side_gap", "w_clearance", "w_speed"]):
                        diff = (np.abs(b[:, j]) - np.abs(bb[:, j])) if name == "side_gap" else (b[:, j] - bb[:, j])
                        lo, hi = np.nanpercentile(diff, [2.5, 97.5])
                        pb = _dist([e for s in seeds for e in per_seed["B1"][s]], hum)[j]
                        pd = abs(point[j]) - abs(pb) if name == "side_gap" else point[j] - pb
                        rec[f"{name}_vs_B1"] = round(float(pd), 4)
                        rec[f"{name}_vs_B1_ci"] = f"[{lo:+.3f}, {hi:+.3f}]"
                out.append(rec)
    return out


def figure(robot_enc: list[dict], human: list[dict], out: Path) -> str:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    drives = sorted({e["drive"] for e in robot_enc})
    conds = sorted({e["condition"] for e in robot_enc}, key=lambda c: (c != "B1", c))
    fig, axes = plt.subplots(2, 2, figsize=(9, 6.5), squeeze=False)
    for col, scen in enumerate(("S1", "S2")):
        kind = KIND[scen]
        hum = [h for h in human if h["kind"] == kind]
        labels = ["Humans"] + [f"{c}\n{d}" for d in drives for c in conds]
        groups = [hum] + [[e for e in robot_enc if e["drive"] == d and e["condition"] == c and e["scenario"] == scen
                           and e["kind"] == kind] for d in drives for c in conds]
        ax = axes[0][col]
        bp = ax.boxplot([[g["clearance_m"] for g in grp] or [np.nan] for grp in groups], widths=0.6,
                        patch_artist=True, medianprops={"color": "black"},
                        flierprops={"marker": "o", "markersize": 2, "markerfacecolor": "white"})
        for k, box in enumerate(bp["boxes"]):
            box.set(facecolor="lightgrey" if k == 0 else "white", edgecolor="black")
        ax.set_xticks(range(1, len(labels) + 1))
        ax.set_xticklabels(labels, fontsize=7)
        ax.set_title(f"{scen} vs human {'overtaking' if kind == 'same' else 'head-on'} encounters", fontsize=9)
        if col == 0:
            ax.set_ylabel("Sideways clearance (m)")
        ax = axes[1][col]
        shares = [np.mean([g["passed_right"] for g in grp]) if grp else np.nan for grp in groups]
        ax.bar(range(1, len(labels) + 1), shares, color=["lightgrey"] + ["white"] * (len(labels) - 1), edgecolor="black")
        for k, grp in enumerate(groups):
            ax.text(k + 1, (0 if np.isnan(shares[k]) else shares[k]) + 0.02, f"n={len(grp)}", ha="center", fontsize=7)
        ax.axhline(shares[0], color="black", linestyle=":", linewidth=0.8)
        ax.set_ylim(0, 1.1)
        ax.set_xticks(range(1, len(labels) + 1))
        ax.set_xticklabels(labels, fontsize=7)
        if col == 0:
            ax.set_ylabel("Kept right of the other")
    fig.tight_layout()
    name = "fig_h1_vs_humans.png"
    fig.savefig(out / name, dpi=200)
    plt.close(fig)
    return name
