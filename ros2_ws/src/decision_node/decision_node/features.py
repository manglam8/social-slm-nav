"""Computed features for A1 (T2.3). Constant-velocity extrapolation, robot frame."""
from __future__ import annotations

import math
from typing import Sequence


def closest_approach(px: float, py: float, rvx: float, rvy: float) -> tuple[float, float]:
    """Closest distance and time to it for a relative position (px, py) moving at (rvx, rvy).

    Relative velocity = person velocity minus robot velocity. If they are moving apart,
    the closest approach is now (t = 0).
    """
    v2 = rvx * rvx + rvy * rvy
    if v2 < 1e-9:
        return math.hypot(px, py), 0.0
    t = -(px * rvx + py * rvy) / v2
    if t < 0:
        return math.hypot(px, py), 0.0
    return math.hypot(px + rvx * t, py + rvy * t), t


def speed_trend(speeds: Sequence[float], tol: float = 0.1) -> str:
    """'speeding up', 'slowing down' or 'steady' from a short history of speeds."""
    if len(speeds) < 2:
        return "steady"
    delta = speeds[-1] - speeds[0]
    if delta > tol:
        return "speeding up"
    if delta < -tol:
        return "slowing down"
    return "steady"
