"""Prompt builders for stages A0 to A3.

Code, not the model, turns simulator ground truth into text (proposal section 4).
Distances in metres, speeds in m/s. Person uses robot frame: x forward, y left.
Assembled A1 features retain their documented shared frame; side uses heading.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

from decision_node.a2_history import HistoryInputError, PedestrianObservation, absolute_speed_trend
from decision_node.features import A1Features


_A1_SPEED_PLACEHOLDER = "Speed trend: unavailable."
_A2_HISTORY_UNAVAILABLE = "Absolute pedestrian speed history: unavailable."
_DECISION_INSTRUCTION = " You are a robot walking down a corridor. Answer LEFT, RIGHT or STRAIGHT."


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
        f"{_A1_SPEED_PLACEHOLDER} Group flow: {flow}."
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


def format_a2_history(
    observations: tuple[PedestrianObservation, ...] | None,
    *,
    scene_stamp_ns: int | None,
    min_span_ns: int,
    tolerance_mps: float = 0.1,
) -> str:
    """Render a fresh store snapshot for the selected scene, or report unavailable.

    The caller obtains the snapshot from the history store after expiry checks.
    A detached tuple carries no wall deadline or publisher/run provenance.
    Elapsed simulation seconds retain nanosecond precision. Absolute map-frame
    speeds use one decimal in m/s, and classification uses unrounded speeds.
    """
    if observations is None or type(scene_stamp_ns) is not int or scene_stamp_ns <= 0:
        return _A2_HISTORY_UNAVAILABLE
    try:
        trend = absolute_speed_trend(observations, min_span_ns=min_span_ns,
                                     tolerance_mps=tolerance_mps)
        if trend is None or observations[-1].stamp_ns != scene_stamp_ns:
            return _A2_HISTORY_UNAVAILABLE
        if any(type(value) not in (int, float) or not math.isfinite(value)
               for person in observations for value in (person.x, person.y)):
            return _A2_HISTORY_UNAVAILABLE
    except (HistoryInputError, OverflowError):
        return _A2_HISTORY_UNAVAILABLE

    first, last = observations[0], observations[-1]
    seconds, nanos = divmod(last.stamp_ns - first.stamp_ns, 1_000_000_000)
    fraction = f"{nanos:09d}".rstrip("0") or "0"
    start_speed = math.hypot(first.vx, first.vy)
    end_speed = math.hypot(last.vx, last.vy)
    change = {
        "speeding up": "increased",
        "slowing down": "decreased",
        "steady": "stayed approximately steady",
    }[trend]
    return (f"Absolute pedestrian speed history: over {seconds}.{fraction} s, speed {change} "
            f"({_a1_number(start_speed)} m/s initially, {_a1_number(end_speed)} m/s most recently).")


def a2_prompt(
    a1_text: str | None = None,
    history_story: str | None = None,
    previous: Optional[str] = None,
    *,
    features: A1Features | None = None,
    flow_side: str | None = None,
    history: tuple[PedestrianObservation, ...] | None = None,
    scene_stamp_ns: int | None = None,
    min_span_ns: int = 100_000_000,
    tolerance_mps: float = 0.1,
) -> str:
    """Build A2 from structured features and history, or trusted legacy text.

    The structured path renders one history statement and has no previous
    decision. Legacy positional arguments remain available to existing callers.
    """
    if features is not None:
        if any(value is not None for value in (a1_text, history_story, previous)):
            raise ValueError("structured A2 requires features and optional history")
        story = format_a2_history(history, scene_stamp_ns=scene_stamp_ns,
                                  min_span_ns=min_span_ns, tolerance_mps=tolerance_mps)
        head = format_a1_features(features, flow_side)
        return head.replace(_A1_SPEED_PLACEHOLDER, story, 1) + _DECISION_INSTRUCTION

    if a1_text is None or history_story is None:
        raise TypeError("provide features or trusted A1 text and history text")
    if any(value is not None for value in (flow_side, history, scene_stamp_ns)):
        raise ValueError("structured A2 inputs require features")
    prev = f" Your previous decision was {previous}." if previous else ""
    head = a1_text.rsplit(" You are", 1)[0]
    if _A1_SPEED_PLACEHOLDER in head and history_story:
        head = head.replace(_A1_SPEED_PLACEHOLDER, history_story, 1)
    else:
        head = f"{head} {history_story}"
    return head + prev + _DECISION_INSTRUCTION


def a3_prompt(a2_text: str) -> str:
    """A3: same content, but ask for a time-limited plan with drop conditions (T3.2)."""
    head = a2_text.rsplit(" You are", 1)[0]
    return (
        f"{head} You are a robot walking down a corridor. Reply with a decision (LEFT, RIGHT or "
        "STRAIGHT), how many seconds it should hold (hold_s), and drop_if conditions chosen only "
        "from: target_crosses_centerline, gap_below_threshold, target_stops, new_pedestrian_in_path."
    )
