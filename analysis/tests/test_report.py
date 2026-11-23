import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import report  # noqa: E402
import run_metrics  # noqa: E402


def make_run(root, drive, cond, scen, seed, side, outcome="success"):
    """Robot drives x 1 -> 18 at y = 0; one person walks toward it at y = side (S2) or ahead (S1)."""
    d = root / drive / cond / scen / "1" / str(seed)
    d.mkdir(parents=True)
    rows = ["t,entity,x,y,vx,vy,yaw"]
    for i in range(0, 341):
        t = i * 0.1
        rx = 1 + 0.5 * t
        px = 15 - 0.5 * t if scen == "S2" else 6 + 0.2 * t
        rows.append(f"{t:.3f},robot,{rx:.4f},0.0,0.5,0,0")
        rows.append(f"{t:.3f},agent1,{px:.4f},{side + 0.001 * (seed - 100):.4f},0,0,")
    (d / "trajectory.csv").write_text("\n".join(rows) + "\n")
    (d / "run.json").write_text(json.dumps({"outcome": outcome, "reason": "goal_area", "wall_s": 100,
                                            "goal": [18.0, 0.0], "git": "test"}))
    if outcome != "crash":
        m = run_metrics.compute(run_metrics.load_trajectory(d / "trajectory.csv"), [], 18.0)
        m["outcome"] = outcome
        (d / "metrics.json").write_text(json.dumps(m))


def test_end_to_end(tmp_path):
    runs = tmp_path / "runs"
    for drive in ("holo", "diff"):
        for scen in ("S1", "S2"):
            for seed in (101, 102, 103):
                make_run(runs, drive, "B1", scen, seed, side=0.8)   # person on the robot's left
                make_run(runs, drive, "A0", scen, seed, side=-1.2)  # person on the robot's right, wider
    make_run(runs, "holo", "B1", "S1", 1, side=0.8)                  # tuning seed: must be ignored
    make_run(runs, "holo", "A0", "S1", 104, side=0.8, outcome="crash")
    out = tmp_path / "out"
    human = tmp_path / "encounters_human.csv"
    rows = ["scene,ego,other,kind,passed_right,clearance_m,speed_change,t_closest"]
    for i in range(40):
        rows.append(f"eth,{i},{i+100},{'same' if i % 2 else 'opposite'},{i % 3 == 0},{0.8 + 0.02 * i},0.0,1.0")
    human.write_text("\n".join(rows) + "\n")
    assert report.main(["--runs", str(runs), "--out", str(out), "--human", str(human)]) == 0
    h1rows = list(csv.DictReader(open(out / "h1.csv")))
    assert {r["condition"] for r in h1rows} == {"B1", "A0"}
    assert all(r["side_gap_vs_B1_ci"].startswith("[") for r in h1rows if r["condition"] == "A0")
    assert (out / "fig_h1_vs_humans.png").stat().st_size > 1000

    table = list(csv.DictReader(open(out / "runs_table.csv")))
    assert len(table) == 25 and all(int(r["seed"]) >= 101 for r in table)
    assert sum(r["outcome"] == "crash" for r in table) == 1

    enc = list(csv.DictReader(open(out / "encounters.csv")))
    b1 = [e for e in enc if e["condition"] == "B1"]
    a0 = [e for e in enc if e["condition"] == "A0"]
    assert all(e["passed_right"] == "True" for e in b1)   # person on the left -> robot passed on its right
    assert all(e["passed_right"] == "False" for e in a0)
    assert all(e["kind"] == "opposite" for e in enc if e["scenario"] == "S2")

    comps = list(csv.DictReader(open(out / "comparisons.csv")))
    md = [c for c in comps if c["comparison"] == "A0 - B1" and c["metric"] == "min_distance_m"]
    assert len(md) == 4 and all(int(c["n_pairs"]) == 3 for c in md)   # 2 drives x 2 scenarios, crash excluded
    assert all(float(c["mean_diff"]) > 0 for c in md)                   # A0's person is further away
    assert any(c["comparison"].startswith("holo - diff") for c in comps)

    for name in ("fig_min_distance_m.png", "fig_passing_side.png", "fig_paths.png"):
        assert (out / name).stat().st_size > 1000
