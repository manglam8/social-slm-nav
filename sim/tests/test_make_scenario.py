import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import make_scenario as ms  # noqa: E402


def dump(s, seed):
    return yaml.safe_dump(ms.make(s, seed), sort_keys=False)


def agents(data):
    p = data["hunav_loader"]["ros__parameters"]
    return [p[a] for a in p["agents"]]


def test_same_seed_identical_and_different_seeds_differ():
    assert dump("S1", 101) == dump("S1", 101)
    assert dump("S1", 101) != dump("S1", 102)
    assert dump("S1", 101) != dump("S2", 101)


def test_seed_zero_is_base_file():
    base = yaml.safe_load((ms.HERE / "scenarios" / "corridor_s2.yaml").read_text())
    assert ms.make("S2", 0) == base


def test_jitter_within_ranges_and_inside_corridor():
    for s in ("S1", "S2", "S3"):
        base = agents(ms.make(s, 0))
        for seed in range(1, 121):
            for b, a in zip(base, agents(ms.make(s, seed))):
                assert abs(a["init_pose"]["x"] - b["init_pose"]["x"]) <= ms.JITTER_X + 1e-9
                assert abs(a["init_pose"]["y"] - b["init_pose"]["y"]) <= ms.JITTER_Y + 1e-9
                assert abs(a["init_pose"]["y"]) < 1.5 - a["radius"]  # walls at +/-1.5
                assert 0.9 * b["max_vel"] - 1e-3 <= a["max_vel"] <= 1.1 * b["max_vel"] + 1e-3
                assert a["goals"] == b["goals"]
