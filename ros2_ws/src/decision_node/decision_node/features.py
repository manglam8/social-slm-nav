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


A1_HORIZON_S = 10.0  # predictions are cut off here (DECISIONS.md, T2.3)


def a1_features(px: float, py: float, pvx: float, pvy: float,
                robot_vx: float, robot_vy: float, speeds: Sequence[float],
                horizon_s: float = A1_HORIZON_S) -> tuple[float, float, str]:
    """A1 inputs for one person, all in the robot frame (x forward, y left).

    (px, py) person position; (pvx, pvy) person velocity; (robot_vx, robot_vy) robot velocity;
    speeds: the person's recent speeds, oldest first. Returns (closest approach m, time to it s,
    speed trend), assuming both keep their current velocity, within horizon_s: when the two
    move at almost the same speed the unlimited answer would be minutes away, which says
    nothing useful about the next few seconds.
    """
    rvx, rvy = pvx - robot_vx, pvy - robot_vy
    ca, tca = closest_approach(px, py, rvx, rvy)
    if tca > horizon_s:
        tca = horizon_s
        ca = math.hypot(px + rvx * horizon_s, py + rvy * horizon_s)
    return ca, tca, speed_trend(speeds)
