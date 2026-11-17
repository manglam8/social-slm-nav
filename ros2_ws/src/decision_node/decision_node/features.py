"""Pure-Python A1 features (T2.3), using explicit shared-frame states."""
from __future__ import annotations

import math
from dataclasses import dataclass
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


@dataclass(frozen=True)
class RobotState:
    """Position (m), absolute velocity (m/s), optional CCW heading (radians).

    All components use one shared, fixed Cartesian frame, e.g. map.
    Heading zero faces +x; positive heading rotates toward +y.
    """

    x: float
    y: float
    vx: float
    vy: float
    heading: float | None = None


@dataclass(frozen=True)
class PedestrianState:
    """Position (m) and absolute velocity (m/s) in the robot state's fixed frame.

    Do not pass A0's robot-relative ``Person`` coordinates as map coordinates.
    """

    x: float
    y: float
    vx: float
    vy: float


@dataclass(frozen=True)
class A1Features:
    """Single-pedestrian features; relative vectors retain the input frame.

    Motion describes radial separation, so tangential motion can be stationary.
    Side is left/right/center within a lateral deadband, or None without heading.
    Group flow requires crowd observations and is always unavailable here.
    """

    distance_m: float
    relative_velocity_mps: tuple[float, float]
    time_to_closest_s: float
    closest_separation_m: float
    radial_velocity_mps: float
    motion: str
    side: str | None
    prediction_horizon_s: float
    group_flow: None = None


def assemble_a1_features(
    robot: RobotState,
    pedestrian: PedestrianState,
    *,
    prediction_horizon_s: float = 10.0,
    motion_tolerance_mps: float = 0.1,
    side_deadband_m: float = 0.2,
) -> A1Features:
    """Predict constant-velocity closest approach over [0, horizon] seconds.

    Inputs must be simultaneous observations in the same fixed Cartesian frame;
    velocities are absolute, not already relative. No frame conversion, tracking,
    acceleration, robot turning, or ROS dependencies are assumed. Horizon and
    tolerances must be finite and nonnegative (zero horizon means now).

    Radial velocity below -tolerance means approaching, above +tolerance means
    receding; equality is stationary. At coincident positions radial motion is
    undefined and reported stationary; closest approach is now. Distances use
    point centers, without robot/person radii. Side uses signed lateral position
    relative to heading; deadband boundaries are center (including behind).

    Nonfinite inputs and unrepresentable relative vectors/distances raise
    ValueError instead of producing misleading features. Normalizing the CPA
    calculation avoids squared-speed overflow and preserves very slow motion.
    A moving-apart or zero-relative-speed encounter has closest approach now.
    Missing heading yields side=None; group_flow=None signals insufficient data.
    """
    values = (robot.x, robot.y, robot.vx, robot.vy,
              pedestrian.x, pedestrian.y, pedestrian.vx, pedestrian.vy,
              prediction_horizon_s, motion_tolerance_mps, side_deadband_m)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("A1 states and parameters must be finite")
    if robot.heading is not None and not math.isfinite(robot.heading):
        raise ValueError("heading must be finite or None")
    if min(prediction_horizon_s, motion_tolerance_mps, side_deadband_m) < 0:
        raise ValueError("horizon and tolerances must be nonnegative")

    px, py = pedestrian.x - robot.x, pedestrian.y - robot.y
    vx, vy = pedestrian.vx - robot.vx, pedestrian.vy - robot.vy
    distance, speed = math.hypot(px, py), math.hypot(vx, vy)
    if not all(math.isfinite(v) for v in (px, py, vx, vy, distance, speed)):
        raise ValueError("relative state exceeds floating-point range")

    time, closest, radial = 0.0, distance, 0.0
    if distance > 0 and speed > 0:
        ux, uy = px / distance, py / distance
        wx, wy = vx / speed, vy / speed
        radial = max(-1.0, min(1.0, ux * wx + uy * wy)) * speed
        # Unit vectors keep the existing helper away from overflow/underflow.
        _, unit_time = closest_approach(ux, uy, wx, wy)
        if unit_time > 0:
            time = min(prediction_horizon_s, unit_time * (distance / speed))
            # At bounded CPA, travel cannot exceed the original separation.
            travel = min(distance, speed * time)
            fraction = travel / distance
            closest = distance * min(1.0, math.hypot(ux + wx * fraction,
                                                    uy + wy * fraction))

    motion = ("approaching" if radial < -motion_tolerance_mps else
              "receding" if radial > motion_tolerance_mps else "stationary")
    side = None
    if robot.heading is not None:
        lateral = -math.sin(robot.heading) * px + math.cos(robot.heading) * py
        side = ("left" if lateral > side_deadband_m else
                "right" if lateral < -side_deadband_m else "center")
    return A1Features(distance, (vx, vy), time, closest, radial, motion, side,
                      prediction_horizon_s)
