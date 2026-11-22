"""T1.11: load ETH, Hotel, Zara01, Zara02 and Univ (students03) into one table.

Source files are the OpenTraj obsmat.txt files, which are already in metres.
Each row is: frame, person, x, z, y, vx, vz, vy (z and vz are unused, always 0).
Annotations are every 0.4 s. ETH steps 6 video frames per annotation,
the others step 10, so time comes from frame / fps per scene.

Output: <out>/ethucy.csv with columns scene, person, t, x, y
        <out>/tracks_<scene>.png, one per scene
"""
import argparse
from pathlib import Path

import numpy as np
import pandas as pd

# scene name -> (path under OpenTraj/datasets, video fps)
# fps: Hotel 25 (seq_hotel/info.txt), UCY 25 (UCY/README.md),
# ETH 15 (0.4 s per annotation in seq_eth/info.txt, 6 frames per annotation in obsmat)
SCENES = {
    "eth": ("ETH/seq_eth/obsmat.txt", 15.0),
    "hotel": ("ETH/seq_hotel/obsmat.txt", 25.0),
    "zara01": ("UCY/zara01/obsmat.txt", 25.0),
    "zara02": ("UCY/zara02/obsmat.txt", 25.0),
    "univ": ("UCY/students03/obsmat.txt", 25.0),
}
OBSMAT_COLS = ["frame", "person", "x", "z", "y", "vx", "vz", "vy"]
ANNOT_DT = 0.4  # seconds between annotations, from the dataset info files


def read_obsmat(path):
    d = pd.read_csv(path, sep=r"\s+", header=None)
    d = d.iloc[:, :8]
    d.columns = OBSMAT_COLS
    d["frame"] = d["frame"].round().astype(int)
    d["person"] = d["person"].round().astype(int)
    return d.sort_values(["person", "frame"]).reset_index(drop=True)


def check_dt(d, fps):
    """Return the time step implied by the velocity columns (should be ANNOT_DT)."""
    g = d.groupby("person")
    step = g["frame"].diff() / fps
    disp = np.hypot(g["x"].diff(), g["y"].diff())
    speed = np.hypot(d["vx"], d["vy"])
    ok = (speed > 0.3) & np.isclose(step, ANNOT_DT)
    return float(np.median(disp[ok] / speed[ok]))


def load_scene(raw_root, scene):
    rel, fps = SCENES[scene]
    d = read_obsmat(Path(raw_root) / rel)
    if (d["z"] != 0).any():
        raise ValueError(f"{scene}: z column is not all zero, check the file layout")
    dt = check_dt(d, fps)
    if abs(dt - ANNOT_DT) > 0.02:
        raise ValueError(f"{scene}: velocity implies dt={dt:.3f} s, expected {ANNOT_DT}")
    d["t"] = (d["frame"] - d["frame"].min()) / fps
    d["scene"] = scene
    return d[["scene", "person", "t", "x", "y"]]


def load_all(raw_root, scenes=None):
    scenes = scenes or list(SCENES)
    return pd.concat([load_scene(raw_root, s) for s in scenes], ignore_index=True)


def summary(df):
    rows = []
    for scene, d in df.groupby("scene", sort=False):
        g = d.groupby("person")
        dt = g["t"].diff()
        speed = np.hypot(g["x"].diff(), g["y"].diff()) / dt
        rows.append({
            "scene": scene,
            "people": d["person"].nunique(),
            "rows": len(d),
            "duration_s": round(d["t"].max(), 1),
            "gaps": int((dt.round(3) > ANNOT_DT).sum()),
            "x_range_m": f"{d.x.min():.1f} to {d.x.max():.1f}",
            "y_range_m": f"{d.y.min():.1f} to {d.y.max():.1f}",
            "median_speed_mps": round(float(speed[speed > 0.1].median()), 2),
        })
    return pd.DataFrame(rows)


def plot_tracks(df, out_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    for scene, d in df.groupby("scene", sort=False):
        fig, ax = plt.subplots(figsize=(6, 6))
        for _, p in d.groupby("person"):
            ax.plot(p["x"], p["y"], color="black", linewidth=0.4, alpha=0.5)
            ax.plot(p["x"].iloc[0], p["y"].iloc[0], "o", color="black", markersize=1.5)
        ax.set_aspect("equal")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_title(f"{scene}: {d.person.nunique()} people (dot = start)")
        fig.tight_layout()
        fig.savefig(Path(out_dir) / f"tracks_{scene}.png", dpi=150)
        plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default="human_ref/raw/OpenTraj/datasets")
    ap.add_argument("--out", default="human_ref/derived")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    df = load_all(a.raw)
    df.to_csv(out / "ethucy.csv", index=False)
    plot_tracks(df, out)
    print(summary(df).to_string(index=False))
    print(f"wrote {out / 'ethucy.csv'} ({len(df)} rows) and {df.scene.nunique()} plots")


if __name__ == "__main__":
    main()
