"""Prompt builders for stages A0 to A3.

Code, not the model, turns simulator ground truth into text (proposal section 4).
Distances in metres, speeds in m/s, robot frame: x forward, y left.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence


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
        "You are a robot walking down a corridor. Which way do you move to get past them: LEFT, RIGHT or STRAIGHT?"
    )


def a1_prompt(p: Person, closest_approach_m: float, time_to_closest_s: float,
              speed_trend: str, flow_side: Optional[str], horizon_s: float = 10.0) -> str:
    """A1: A0 plus computed features (T2.3)."""
    line = a0_prompt(p).rsplit(" You are", 1)[0]
    if time_to_closest_s <= 0.0:  # moving apart: the closest point is now
        extra = (f" If nobody changes course you move apart; you are {closest_approach_m:.1f} m apart now. "
                 f"Their speed is {speed_trend}.")
    elif time_to_closest_s >= horizon_s:  # prediction cut off at the horizon (features.a1_features)
        extra = (f" If nobody changes course you are still {closest_approach_m:.1f} m apart "
                 f"in {time_to_closest_s:.1f} s. Their speed is {speed_trend}.")
    else:
        extra = (f" If nobody changes course you pass {closest_approach_m:.1f} m apart "
                 f"in {time_to_closest_s:.1f} s. Their speed is {speed_trend}.")
    if flow_side:
        extra += f" People here mostly keep to the {flow_side.lower()}."
    return line + extra + " You are a robot walking down a corridor. Which way do you move to get past them: LEFT, RIGHT or STRAIGHT?"


def a2_prompt(a1_text: str, history_story: str, previous: Optional[str]) -> str:
    """A2: A1 plus recent motion history and the previous decision (T3.1)."""
    prev = f" Your previous decision was {previous}." if previous else ""
    head = a1_text.rsplit(" You are", 1)[0]
    return f"{head} {history_story}{prev} You are a robot walking down a corridor. Which way do you move to get past them: LEFT, RIGHT or STRAIGHT?"


def a3_prompt(a2_text: str) -> str:
    """A3: same content, but ask for a time-limited plan with drop conditions (T3.2)."""
    head = a2_text.rsplit(" You are", 1)[0]
    return (
        f"{head} You are a robot walking down a corridor. Reply with which way you move to get past them (LEFT, "
        "RIGHT or STRAIGHT), how many seconds it should hold (hold_s), and drop_if conditions chosen only "
        "from: target_crosses_centerline, gap_below_threshold, target_stops, new_pedestrian_in_path."
    )
