"""Prompt builders for stages A0 to A3.

Code, not the model, turns simulator ground truth into text (proposal section 4).
Distances in metres, speeds in m/s. Person uses robot frame: x forward, y left.
Assembled A1 features retain their documented shared frame; side uses heading.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

from decision_node.features import A1Features


@dataclass
class Person:
    pid: int
    x: float   # metres ahead of the robot (robot frame)
    y: float   # metres to the robot's left (negative = right)
    vx: float  # m/s in the robot frame
    vy: float


def _side(y: float, deadband: float = 0.2) -> str:
    if y > deadband:
        return "to your left"
    if y < -deadband:
        return "to your right"
    return "straight ahead"


def _direction(vx: float) -> str:
    if vx < -0.1:
        return "walking toward you"
    if vx > 0.1:
        return "walking the same way as you"
    return "standing still"


def nearest(people: Sequence[Person], radius_m: float) -> Optional[Person]:
    """Nearest person ahead of the robot within the perception radius."""
    ahead = [p for p in people if p.x > 0 and (p.x ** 2 + p.y ** 2) ** 0.5 <= radius_m]
    return min(ahead, key=lambda p: p.x ** 2 + p.y ** 2, default=None)


def a0_prompt(p: Person) -> str:
    """A0: one line about the current moment, one-word answer."""
    dist = (p.x ** 2 + p.y ** 2) ** 0.5
    speed = (p.vx ** 2 + p.vy ** 2) ** 0.5
    return (
        f"A person is {dist:.1f} m ahead, {_side(p.y)}, {_direction(p.vx)} at {speed:.1f} m/s. "
        "You are a robot walking down a corridor. Answer LEFT, RIGHT or STRAIGHT."
    )


def _a1_number(value: float) -> str:
    """One decimal place using Python rounding, suppressing negative zero."""
    if not math.isfinite(value):
        raise ValueError("A1 prompt numbers must be finite")
    text = f"{value:.1f}"
    return "0.0" if text == "-0.0" else text


def format_a1_features(features: A1Features, flow_side: Optional[str] = None) -> str:
    """Describe assembled features without assuming a robot-frame velocity vector.

    Side is relative to robot heading; center means near the heading centerline,
    not necessarily ahead. Stationary means approximately constant separation,
    not a person standing still. Predictions assume constant velocities within
    the supplied horizon and do not assert collision. Flow is caller-supplied
    observed left/right information; this function never estimates crowd flow.
    Missing heading, flow, and speed history are explicitly unavailable.
    """
    motion = {
        "approaching": "approaching the robot",
        "receding": "receding from the robot",
        "stationary": "approximately constant separation from the robot",
    }
    sides = {"left": "to the robot's left", "right": "to the robot's right",
             "center": "near the robot's heading centerline", None: "unavailable"}
    if features.motion not in motion or features.side not in sides:
        raise ValueError("unsupported A1 motion or side")
    if flow_side is not None:
        flow_side = flow_side.lower()
        if flow_side not in ("left", "right"):
            raise ValueError("flow_side must be left, right, or None")
    nonnegative = (features.distance_m, features.closest_separation_m,
                   features.time_to_closest_s, features.prediction_horizon_s)
    if any(value < 0 for value in nonnegative):
        raise ValueError("A1 distances and times must be nonnegative")
    if features.time_to_closest_s > features.prediction_horizon_s:
        raise ValueError("closest approach time exceeds prediction horizon")
    distance, closest, time, horizon = map(_a1_number, nonnegative)
    radial = _a1_number(features.radial_velocity_mps)
    flow = ("unavailable" if flow_side is None else
            f"people mostly keep to the {flow_side}")
    return (
        f"A person is {distance} m from the robot. Pedestrian side: {sides[features.side]}. "
        f"Relative motion: {motion[features.motion]} (radial velocity {radial} m/s; "
        "negative means closing). "
        f"Assuming constant velocities over the next {horizon} s, predicted closest "
        f"separation is {closest} m in {time} s. "
        f"Speed trend: unavailable. Group flow: {flow}."
    )


def a1_prompt(p: Optional[Person] = None, closest_approach_m: Optional[float] = None,
              time_to_closest_s: Optional[float] = None,
              speed_trend: Optional[str] = None, flow_side: Optional[str] = None,
              *, features: Optional[A1Features] = None) -> str:
    """Build A1 text via ``features=`` or the original five positional arguments.

    The legacy path retains its output for existing callers. In the features
    path, features are authoritative; an optional Person is unused. Legacy CPA
    and speed-trend arguments cannot be combined with features. Flow side is
    optional observed information, not an inferred steering instruction.
    """
    if features is not None:
        if any(value is not None for value in
               (closest_approach_m, time_to_closest_s, speed_trend)):
            raise ValueError("do not combine features with legacy feature arguments")
        line = format_a1_features(features, flow_side)
        return line + " You are a robot walking down a corridor. Answer LEFT, RIGHT or STRAIGHT."
    if p is None or closest_approach_m is None or time_to_closest_s is None or speed_trend is None:
        raise TypeError("provide features or the legacy Person, CPA, time, and speed trend")
    line = a0_prompt(p).rsplit(" You are", 1)[0]
    extra = (f" If nobody changes course you pass {closest_approach_m:.1f} m apart "
             f"in {time_to_closest_s:.1f} s. Their speed is {speed_trend}.")
    if flow_side:
        extra += f" People here mostly keep to the {flow_side.lower()}."
    return line + extra + " You are a robot walking down a corridor. Answer LEFT, RIGHT or STRAIGHT."


def a2_prompt(a1_text: str, history_story: str, previous: Optional[str]) -> str:
    """A2: A1 plus recent motion history and the previous decision (T3.1)."""
    prev = f" Your previous decision was {previous}." if previous else ""
    head = a1_text.rsplit(" You are", 1)[0]
    return f"{head} {history_story}{prev} You are a robot walking down a corridor. Answer LEFT, RIGHT or STRAIGHT."


def a3_prompt(a2_text: str) -> str:
    """A3: same content, but ask for a time-limited plan with drop conditions (T3.2)."""
    head = a2_text.rsplit(" You are", 1)[0]
    return (
        f"{head} You are a robot walking down a corridor. Reply with a decision (LEFT, RIGHT or "
        "STRAIGHT), how many seconds it should hold (hold_s), and drop_if conditions chosen only "
        "from: target_crosses_centerline, gap_below_threshold, target_stops, new_pedestrian_in_path."
    )
