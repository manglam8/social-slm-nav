import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from encounters import find_encounter  # noqa: E402


def track(x0, vx, y, n=81, dt=0.1):
    t = np.arange(n) * dt
    return np.c_[t, x0 + vx * t, np.full(n, y)]


def test_head_on_pass_kept_right():
    ego = track(0.0, 1.0, 0.0)            # walks +x
    other = track(8.0, -1.0, 0.8)         # comes toward ego, on ego's left (+y)
    m = find_encounter(ego, other)
    assert m is not None and m.kind == "opposite"
    assert m.passed_right                 # other on ego's left => ego kept right
    assert abs(m.clearance_m - 0.8) < 1e-6


def test_overtaking_on_the_left():
    ego = track(0.0, 1.0, 0.0)
    other = track(2.0, 0.5, -0.7)         # slower, ahead, on ego's right
    m = find_encounter(ego, other)
    assert m is not None and m.kind == "same" and not m.passed_right


def test_walking_together_is_not_an_encounter():
    assert find_encounter(track(0.0, 1.0, 0.0), track(0.5, 1.0, 0.6)) is None


def test_too_far_apart():
    assert find_encounter(track(0.0, 1.0, 0.0), track(8.0, -1.0, 3.5)) is None


def test_third_person_close_drops_it():
    ego, other = track(0.0, 1.0, 0.0), track(8.0, -1.0, 0.8)
    assert find_encounter(ego, other, np.array([[4.0, -1.0]])) is None   # 1.0 m from ego at closest
    assert find_encounter(ego, other, np.array([[4.0, -2.0]])) is not None


def test_window_must_be_observed():
    ego, other = track(0.0, 1.0, 0.0, n=45), track(4.0, -1.0, 0.8, n=45)  # closest at 2.0 s, track ends 4.4 s
    assert find_encounter(ego[:30], other[:30]) is None                 # ends 2.9 s: window cut


def test_standing_other_is_not_an_encounter():
    ego = track(0.0, 1.0, 0.0)
    assert find_encounter(ego, track(4.0, 0.0, 0.8)) is None        # standing person
    assert find_encounter(ego, track(2.0, 0.2, 0.8)) is not None    # slow walker (like S1's 0.25 m/s)


def test_sidestep_at_closest_approach_keeps_the_travel_direction():
    # Holonomic robot overtaking at 0.5 m/s, sliding sideways for 0.4 s right at closest approach.
    # 12 s, so the walker ends more than PASS_MARGIN_M behind (Nov 25).
    t = np.arange(121) * 0.1
    x = 0.5 * t
    y = np.where((t > 5.8) & (t < 6.2), (t - 5.8) * 1.5, np.where(t >= 6.2, 0.6, 0.0))
    x = np.where((t > 5.8) & (t < 6.2), 2.9, np.where(t >= 6.2, x - 0.2, x))
    ego = np.c_[t, x, y]
    other = track(1.5, 0.25, 1.6, n=121)   # slower walker ahead, on the robot's left
    m = find_encounter(ego, other)
    assert m is not None and m.kind == "same" and m.passed_right


def test_walking_together_is_not_a_pass():
    """Nov 25 hand checks: group partners whose relative position drifts by < 1 m are not a pass."""
    ego = track(0.0, 1.0, 0.0)
    other = np.c_[ego[:, 0], ego[:, 1] + np.linspace(0.3, -0.3, len(ego)), np.full(len(ego), 0.6)]
    assert find_encounter(ego, other) is None
