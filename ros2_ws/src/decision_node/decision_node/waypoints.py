"""Map LEFT / RIGHT / STRAIGHT to a waypoint (T1.9).

Look-ahead and sideways offset are starting values; log the ones you use in DECISIONS.md.
"""
from __future__ import annotations

import math


def decision_to_waypoint(decision: str, x: float, y: float, yaw: float,
                         lookahead_m: float, offset_m: float,
                         lane_y: float | None = None) -> tuple[float, float, float]:
    """Return (x, y, yaw) in the map frame.

    LEFT and RIGHT shift sideways by offset_m; STRAIGHT keeps the current lateral position
    (or returns to lane_y if given). yaw is kept, assuming a straight corridor.
    """
    side = {"LEFT": 1.0, "RIGHT": -1.0, "STRAIGHT": 0.0}[decision]
    fx, fy = math.cos(yaw), math.sin(yaw)
    lx, ly = -fy, fx  # left unit vector
    wx = x + fx * lookahead_m + lx * side * offset_m
    wy = y + fy * lookahead_m + ly * side * offset_m
    if decision == "STRAIGHT" and lane_y is not None:
        wy = lane_y + fy * lookahead_m
    return wx, wy, yaw
