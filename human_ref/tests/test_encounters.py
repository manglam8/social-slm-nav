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


def test_window_angle_and_consistency():
    """Sensitivity check (Nov 24): the +/- 2 s window angle is recorded and judged separately."""
    import math
    from encounters import find_encounter, window_consistent
    t = np.arange(0, 20.01, 0.4)
    ego = np.c_[t, 0.0 + 1.0 * t, np.zeros_like(t)]
    # other walks the same way, slower, 0.6 m to the side: a parallel overtake
    other = np.c_[t, 5.0 + 0.4 * t, np.full_like(t, 0.6)]
    m = find_encounter(ego, other)
    assert m is not None and m.kind == "same"
    assert m.window_angle_deg < 5 and window_consistent("same", m.window_angle_deg)
    assert not window_consistent("same", 60.0) and not window_consistent("opposite", 120.0)
    assert window_consistent("opposite", 170.0) and not window_consistent("same", math.nan)
