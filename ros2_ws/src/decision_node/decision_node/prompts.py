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


def standing_pair(people: Sequence[Person], target: Person, max_gap_m: float = 2.0,
                  still_mps: float = 0.15) -> Optional[Person]:
    """A0T (Nov 28): another person standing still within max_gap_m of a target who is also standing
    still, i.e. two people stopped together, most likely talking. None when there is no such pair."""
    def speed(p: Person) -> float:
        return (p.vx ** 2 + p.vy ** 2) ** 0.5
    if speed(target) >= still_mps:
        return None
    near = [p for p in people if p.pid != target.pid and speed(p) < still_mps
            and ((p.x - target.x) ** 2 + (p.y - target.y) ** 2) ** 0.5 <= max_gap_m]
    return min(near, key=lambda p: (p.x - target.x) ** 2 + (p.y - target.y) ** 2, default=None)


def free_space(left_y: float, right_y: float, half_width_m: float, person_r_m: float = 0.35):
    """Free width (m) between the pair, past the person on the robot's right (to the wall) and past
    the one on its left, from their world y in a straight corridor running along +x."""
    between = max(0.0, (left_y - right_y) - 2 * person_r_m)
    right = max(0.0, (right_y - person_r_m) + half_width_m)
    left = max(0.0, half_width_m - (left_y + person_r_m))
    return between, right, left


def a0t_prompt(a: Person, b: Person, space=None, robot_width_m: float = 0.44) -> str:
    """A0T: A0 when two people stand together; the pair is described as people talking.
    space = free_space(...) adds where there is room (Nov 28: without it the model chose LEFT
    towards a wall it could not know about, and Nav2 then cut between the pair)."""
    mx, my = (a.x + b.x) / 2, (a.y + b.y) / 2
    gap = ((a.x - b.x) ** 2 + (a.y - b.y) ** 2) ** 0.5
    left, right = (a, b) if a.y >= b.y else (b, a)
    return (
        f"Two people are standing still {(mx ** 2 + my ** 2) ** 0.5:.1f} m ahead, {gap:.1f} m apart, "
        f"talking to each other: one {_side(left.y)}, the other {_side(right.y)}. "
        + (f"Free space: about {space[0]:.1f} m between them, {space[1]:.1f} m past the one on your right, "
           f"{space[2]:.1f} m past the one on your left. You are {robot_width_m:.2f} m wide. " if space else "")
        + "You are a robot walking down a corridor. Which way do you move to get past them: LEFT, RIGHT or STRAIGHT?"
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
