import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import run_metrics as rm  # noqa: E402


def frames_straight(person_y: float, n: int = 101):
    """Robot drives x 1 -> 19 at y 0 over 10 s; a standing person at (10, person_y)."""
    out = {}
    for i in range(n):
        t = i * 0.1
        out[round(t, 3)] = {"robot": (1 + 18 * i / (n - 1), 0.0), "agent1": (10.0, person_y)}
    return out


def test_min_distance_and_goal():
    m = rm.compute(frames_straight(1.0), [], goal_x=18.0)
    assert m["reached_goal_x"]
    assert math.isclose(m["min_distance_m"], 1.0, abs_tol=0.01)
    assert m["time_in_intimate_s"] == 0.0
    assert m["time_in_personal_s"] > 0.0
    assert m["personal_zone_entries"] == 1
    # Path from x 1 to the first sample at or past 17.75.
    assert 16.7 < m["path_length_m"] < 17.0


def test_wide_pass_has_no_personal_time():
    m = rm.compute(frames_straight(2.0), [], goal_x=18.0)
    assert m["time_in_personal_s"] == 0.0 and m["personal_zone_entries"] == 0
    assert m["time_in_social_s"] > 0.0


def test_close_pass_counts_more_than_wide():
    close = rm.compute(frames_straight(0.3), [], goal_x=18.0)
    wide = rm.compute(frames_straight(1.0), [], goal_x=18.0)
    assert close["time_in_intimate_s"] > wide["time_in_intimate_s"]
    assert close["min_distance_m"] < wide["min_distance_m"]


def test_not_reaching_goal():
    m = rm.compute(frames_straight(1.0), [], goal_x=25.0)
    assert not m["reached_goal_x"] and m["time_to_goal_s"] is None


def test_decision_stats(tmp_path):
    lines = [{"valid": True, "decision": d, "wall_s": w}
             for d, w in [("RIGHT", .25), ("RIGHT", .26), ("LEFT", .24), ("STRAIGHT", .25), ("RIGHT", .3)]]
    lines.append({"valid": False, "decision": None, "wall_s": .5})
    p = tmp_path / "decisions.jsonl"
    p.write_text("\n".join(json.dumps(x) for x in lines) + "\nnot json\n")
    dec = rm.load_decisions(p)
    m = rm.compute(frames_straight(1.0), dec, goal_x=18.0)
    assert m["n_decisions"] == 7 and m["n_valid_decisions"] == 5
    assert m["decision_counts"] == {"LEFT": 1, "RIGHT": 3, "STRAIGHT": 1}
    assert m["side_switches"] == 2  # RIGHT -> LEFT -> RIGHT (STRAIGHT ignored)
    assert m["latency_median_s"] == 0.255


def test_csv_round_trip(tmp_path):
    p = tmp_path / "trajectory.csv"
    p.write_text("t,entity,x,y,vx,vy,yaw\n0.0,robot,1,0,0,0,0\n0.0,agent1,5,1,0,0,\n"
                 "0.1,robot,1.1,0,1,0,0\n0.1,agent1,5,1,0,0,\n")
    f = rm.load_trajectory(p)
    assert f[0.1]["robot"] == (1.1, 0.0) and f[0.0]["agent1"] == (5.0, 1.0)


def test_wall_clearance():
    f = frames_straight(1.0)
    assert math.isclose(rm.compute(f, [], goal_x=18.0)["min_wall_clearance_m"], 1.28, abs_tol=1e-6)
    f[0.5]["robot"] = (f[0.5]["robot"][0], -1.2)
    assert math.isclose(rm.compute(f, [], goal_x=18.0)["min_wall_clearance_m"], 0.08, abs_tol=1e-6)
