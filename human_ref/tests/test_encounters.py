import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from encounters import classify, measure  # noqa: E402


def _track(x0, y0, vx, vy, t=np.linspace(0, 6, 61)):
    return np.column_stack([t, x0 + vx * t, y0 + vy * t])


def test_opposite_pass_on_right():
    # Ego walks +x along y=0; other walks -x along y=+0.6 (on ego's left), so ego passes on its right.
    ego = _track(0, 0, 1.0, 0)
    other = _track(6, 0.6, -1.0, 0)
    assert classify(ego, other, same_deg=30, opposite_deg=150) == "opposite"
    m = measure(ego, other, "opposite", half_window_s=1.5)
    assert m.passed_right and abs(m.clearance_m - 0.6) < 1e-6 and abs(m.speed_change) < 1e-9


def test_same_direction_overtake_on_left():
    ego = _track(0, 0, 1.2, 0)
    other = _track(2, -0.5, 0.6, 0)   # slower person on ego's right -> ego overtakes on its left
    assert classify(ego, other, 30, 150) == "same"
    assert not measure(ego, other, "same", 1.5).passed_right
