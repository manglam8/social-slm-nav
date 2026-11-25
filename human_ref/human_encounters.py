"""T2.5: encounters between real pedestrians in ETH/UCY, measured exactly like the robot's.

    python3 human_ref/human_encounters.py            # needs human_ref/derived/ethucy.csv (T1.11)

Writes human_ref/derived/encounters_human.csv and prints counts and summaries per scene.

Handedness (checked Nov 22, DECISIONS.md T2.5): passing side needs a right-handed world frame.
Projecting the tracks back onto each scene's reference image with its homography, and the sign of
d(world)/d(pixel), show that ETH and Hotel are right-handed but Zara01, Zara02 and Univ
(students03) are mirrored. Their y is negated here before anything is measured; distances
and speeds are unaffected.
"""
from __future__ import annotations

import argparse
import csv
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from encounters import find_encounter  # noqa: E402

MIRRORED = {"zara01", "zara02", "univ"}
TRAFFIC_SIDE = {"eth": "right (Zurich)", "hotel": "right (Zurich)",
                "zara01": "left (Nicosia)", "zara02": "left (Nicosia)", "univ": "left (Nicosia)"}


def load(path: Path) -> dict[str, dict[int, np.ndarray]]:
    rows = defaultdict(lambda: defaultdict(list))
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            s = r["scene"]
            y = -float(r["y"]) if s in MIRRORED else float(r["y"])
            rows[s][int(r["person"])].append((float(r["t"]), float(r["x"]), y))
    return {s: {p: np.array(sorted(v)) for p, v in ppl.items()} for s, ppl in rows.items()}


def scene_encounters(scene: str, people: dict[int, np.ndarray]) -> list[dict]:
    times = defaultdict(dict)  # t -> {person: (x, y)} for the third-person filter
    for p, tr in people.items():
        for t, x, y in tr:
            times[round(t, 3)][p] = (x, y)
    out = []
    ids = sorted(people)
    for i, a in enumerate(ids):
        ta = people[a]
        for b in ids[i + 1:]:
            tb = people[b]
            if ta[-1, 0] < tb[0, 0] or tb[-1, 0] < ta[0, 0]:
                continue
            common, ia, ib = np.intersect1d(np.round(ta[:, 0], 3), np.round(tb[:, 0], 3), return_indices=True)
            if len(common) < 5:
                continue
            A, B = ta[ia], tb[ib]
            for ego_id, ego, oth_id, oth in ((a, A, b, B), (b, B, a, A)):
                k = int(np.argmin(np.linalg.norm(ego[:, 1:3] - oth[:, 1:3], axis=1)))
                third = np.array([xy for p, xy in times[round(ego[k, 0], 3)].items() if p not in (a, b)])
                m = find_encounter(ego, oth, third.reshape(-1, 2))
                if m is None:
                    continue
                if m.kind == "opposite" and ego_id != a:
                    continue  # head-on: count each pair once (both see the same side)
                out.append({"scene": scene, "ego": ego_id, "other": oth_id, "kind": m.kind,
                            "passed_right": m.passed_right, "clearance_m": round(m.clearance_m, 4),
                            "speed_change": round(m.speed_change, 4), "t_closest": float(ego[k, 0]),
                            "window_angle_deg": round(m.window_angle_deg, 2)})
    return out


def handcheck(rows: list[dict], tracks: dict, out_dir: Path, n: int = 30, seed: int = 0) -> list[str]:
    """One sheet per kind with n random encounters: ego solid, other dashed, dots = closest
    approach, title = what the code measured. Check each by eye; count the wrong ones."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rng = np.random.default_rng(seed)
    made = []
    for kind in ("same", "opposite"):
        pool = [r for r in rows if r["kind"] == kind]
        pick = [pool[i] for i in rng.choice(len(pool), min(n, len(pool)), replace=False)]
        fig, axes = plt.subplots(5, 6, figsize=(15, 13))
        for ax, r in zip(axes.flat, pick):
            t0 = r["t_closest"]
            other_tr = tracks[r["scene"]][r["other"]]
            ego_tr = tracks[r["scene"]][r["ego"]]
            lo, hi = max(ego_tr[0, 0], other_tr[0, 0]), min(ego_tr[-1, 0], other_tr[-1, 0])
            for pid, style in ((r["ego"], "-"), (r["other"], "--")):
                tr = tracks[r["scene"]][pid]
                full = tr[(tr[:, 0] >= lo) & (tr[:, 0] <= hi)]  # whole overlap, which the pass test uses (grey)
                ax.plot(full[:, 1], full[:, 2], style, color="0.7", linewidth=0.8)
                w = tr[(tr[:, 0] >= t0 - 2.0) & (tr[:, 0] <= t0 + 2.0)]
                ax.plot(w[:, 1], w[:, 2], style, color="black")
                ax.annotate("", xy=w[-1, 1:3], xytext=w[-2, 1:3], arrowprops={"arrowstyle": "->"})
                c = tr[np.argmin(np.abs(tr[:, 0] - t0))]
                ax.plot(c[1], c[2], "o", color="black", markersize=3)
            ax.set_aspect("equal", adjustable="datalim")
            ax.set_title(f"{r['scene']} {r['ego']}->{r['other']}: "
                         f"{'kept right' if r['passed_right'] else 'kept left'}, {r['clearance_m']:.2f} m", fontsize=7)
            ax.tick_params(labelsize=6)
        for ax in list(axes.flat)[len(pick):]:
            ax.axis("off")
        fig.suptitle(f"Hand check, {kind} direction: solid = ego, dashed = other, arrows = direction, "
                     f"dots = closest approach, grey = whole time both are visible. Is the title right?", fontsize=10)
        fig.tight_layout()
        name = f"handcheck_{kind}.png"
        fig.savefig(out_dir / name, dpi=110)
        plt.close(fig)
        made.append(name)
    return made


def summarise(rows: list[dict]) -> list[str]:
    lines = []
    for scene in ["eth", "hotel", "zara01", "zara02", "univ", "ALL"]:
        for kind in ("same", "opposite"):
            r = [x for x in rows if x["kind"] == kind and (scene == "ALL" or x["scene"] == scene)]
            if not r:
                continue
            right = np.mean([x["passed_right"] for x in r])
            cl = np.median([x["clearance_m"] for x in r])
            sc = np.median([x["speed_change"] for x in r])
            lines.append(f"{scene:7s} {kind:8s} n={len(r):4d}  kept right of the other: {right:.2f}  "
                         f"median clearance {cl:.2f} m  median speed change {sc:+.2f} m/s"
                         + (f"   traffic keeps {TRAFFIC_SIDE[scene]}" if scene in TRAFFIC_SIDE else ""))
    return lines


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tracks", type=Path, default=HERE / "derived" / "ethucy.csv")
    ap.add_argument("--out", type=Path, default=HERE / "derived" / "encounters_human.csv")
    ap.add_argument("--handcheck", action="store_true", help="also draw 30 random encounters per kind to check by eye")
    a = ap.parse_args(argv)
    if not a.tracks.exists():
        print(f"missing {a.tracks}: run python3 human_ref/load_ethucy.py first")
        return 1
    rows = []
    tracks = load(a.tracks)
    for scene, people in tracks.items():
        rows += scene_encounters(scene, people)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with open(a.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} encounters -> {a.out}")
    print("\n".join(summarise(rows)))
    if a.handcheck:
        print("hand-check sheets:", ", ".join(handcheck(rows, tracks, a.out.parent)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
