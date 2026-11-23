"""Map LEFT / RIGHT / STRAIGHT to a waypoint (T1.9).

Look-ahead and lane offset are starting values; log the ones you use in DECISIONS.md.
"""
from __future__ import annotations


def decision_to_waypoint(decision: str, x: float, y: float, yaw: float,
                         lookahead_m: float, offset_m: float,
                         lane_y: float | None = None,
                         x_max: float | None = None) -> tuple[float, float, float]:
    """Return (x, y, yaw) in the map frame, in corridor coordinates.

    The corridor runs along +x with its centreline at y = 0. The waypoint is lookahead_m
    further along the corridor (capped at x_max, normally the goal), in a fixed lane:
    LEFT -> y = +offset_m, RIGHT -> y = -offset_m, STRAIGHT -> the current y (or lane_y).
    The robot's heading is deliberately ignored (yaw is kept only for the call signature):
    a waypoint placed along a turned heading can land inside a wall. On Nov 22 that gave
    waypoints such as (4.29, -2.07) with the walls at y = +/-1.5, and Nav2 could not plan.
    Returned yaw is 0 (facing along the corridor).
    """
    side = {"LEFT": 1.0, "RIGHT": -1.0, "STRAIGHT": 0.0}[decision]
    wx = x + lookahead_m
    if x_max is not None:
        wx = min(wx, x_max)
    if side:
        wy = side * offset_m
    else:
        wy = lane_y if lane_y is not None else y
    return wx, wy, 0.0


def lane_change_allowed(wx: float, goal_x: float, final_approach_m: float) -> bool:
    """False when the waypoint is too close to the goal for the robot to return to the goal's
    y afterwards. A differential-drive robot cannot slide sideways: on Nov 22 (A0 S1 seed 1) a
    late RIGHT waypoint at (18, -0.8) left the robot beside the goal, and Nav2 took about 160 s
    of wall time to settle on (18, 0)."""
    return goal_x - wx >= final_approach_m
