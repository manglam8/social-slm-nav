"""Encounter measures shared by ETH/UCY pedestrians and simulated robot runs (T2.5, T2.6).

The SAME functions must be used for humans and for the robot, so the comparison is like
for like. Thresholds are placeholders: set them in DECISIONS.md before looking at results.

Track format: numpy array of shape (T, 3) with columns t [s], x [m], y [m].
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class EncounterMeasures:
    kind: str                 # "same" or "opposite"
    passed_right: bool        # ego passed the other person on the ego's right-hand side
    clearance_m: float        # sideways distance at closest approach
    speed_change: float       # ego speed at end of window minus at start [m/s]
    window_angle_deg: float = float("nan")  # angle between ego and other directions over the +/- window only
                                             # (sensitivity check, not part of the rule; hand check reason 3)


def _velocity(track: np.ndarray) -> np.ndarray:
    dt = np.diff(track[:, 0])
    v = np.diff(track[:, 1:3], axis=0) / dt[:, None]
    return np.vstack([v, v[-1:]])


def _net_direction(track: np.ndarray) -> np.ndarray:
    """Direction of travel = net displacement over the track (unit vector, or zeros).

    Used instead of the instantaneous velocity: a holonomic robot changing lane, or a jittery
    human track, can momentarily move sideways, which says nothing about where it is going
    (Nov 23: robot encounters rejected as "neither same nor opposite")."""
    d = track[-1, 1:3] - track[0, 1:3]
    n = np.linalg.norm(d)
    return d / n if n > 1e-9 else np.zeros(2)


def classify(ego: np.ndarray, other: np.ndarray, same_deg: float, opposite_deg: float) -> str | None:
    """Label a pair from the angle between their directions of travel; None if neither."""
    ve, vo = _net_direction(ego), _net_direction(other)
    cos = np.dot(ve, vo) / (np.linalg.norm(ve) * np.linalg.norm(vo) + 1e-9)
    ang = np.degrees(np.arccos(np.clip(cos, -1, 1)))
    if ang <= same_deg:
        return "same"
    if ang >= opposite_deg:
        return "opposite"
    return None


def measure(ego: np.ndarray, other: np.ndarray, kind: str, half_window_s: float) -> EncounterMeasures:
    """Measures over the short window around closest approach (the professor's rule).

    ego and other must be sampled at the same timestamps.
    """
    d = np.linalg.norm(ego[:, 1:3] - other[:, 1:3], axis=1)
    k = int(np.argmin(d))
    t0 = ego[k, 0]
    win = (ego[:, 0] >= t0 - half_window_s) & (ego[:, 0] <= t0 + half_window_s)
    ve = _velocity(ego)
    heading = _net_direction(ego[win])  # direction of travel over the window, not the sideways moment
    rel = other[k, 1:3] - ego[k, 1:3]
    # cross product z: positive = other is on ego's left => ego passed on its right
    cross = heading[0] * rel[1] - heading[1] * rel[0]
    clearance = abs(cross)
    speeds = np.linalg.norm(ve[win], axis=1)
    vo = _net_direction(other[win])
    w_ang = float(np.degrees(np.arccos(np.clip(np.dot(heading, vo), -1, 1)))) if vo.any() and heading.any() else float("nan")
    return EncounterMeasures(kind, bool(cross > 0), float(clearance), float(speeds[-1] - speeds[0]), w_ang)


def window_consistent(kind: str, window_angle_deg: float) -> bool:
    """Sensitivity check (Nov 24): does the +/- 2 s window agree with the label from the whole
    overlap? The hand-check panels show only the window, and a second checker marked most
    wrong panels as "wrong type" (crossing or not parallel there). Not part of the encounter
    rule; reported next to it."""
    if window_angle_deg != window_angle_deg:  # NaN
        return False
    return window_angle_deg <= SAME_DEG if kind == "same" else window_angle_deg >= OPPOSITE_DEG


# ---------------------------------------------------------------- encounter extraction (T2.5, T2.6)
# One rule for humans and robot (DECISIONS.md, T2.5, Nov 22). Starting values, set before any
# human result was looked at.
ENCOUNTER_RADIUS_M = 3.0   # the two come at least this close
HALF_WINDOW_S = 2.0        # measures over +/- this around closest approach
SAME_DEG, OPPOSITE_DEG = 45.0, 135.0
MIN_EGO_SPEED = 0.3        # m/s net over the window; standing people do not "pass"
MIN_OTHER_SPEED = 0.15     # m/s net over the window; passing someone who stands still is not an overtaking or head-on encounter
                           # (hand check, Nov 23: 14 of 30 same-direction samples had a standing other).
                           # Below the simulated walkers' 0.225-0.275 m/s (S1), above standing noise.
THIRD_RADIUS_M = 1.5       # drop the encounter if anyone else is this close to ego at closest approach
PASS_MARGIN_M = 1.0        # a pass: the other starts at least this far in front of ego and ends at least this
                           # far behind (along ego's overall direction). Nov 25, after two hand checks: with a
                           # 0 m margin, 15 of 30 same-direction panels were people walking together whose
                           # relative position drifted by 0.1-1.1 m; real passes in the sample drift 2.7 m or more.


def check_encounter(ego: np.ndarray, other: np.ndarray, third_xy: np.ndarray | None = None):
    """Return (None, EncounterMeasures) if ego passes other, else (reason, None).

    ego, other: (T, 3) arrays (t, x, y) on the SAME timestamps. third_xy: (N, 2) positions of
    everyone else at the time of closest approach (optional; computed by the caller).
    "Passes" means the other goes from in front of ego to behind it (along ego's heading at
    closest approach) within the window: overtaking, or meeting someone head-on. Pairs that
    walk together, or never get past each other, are not encounters.
    """
    if len(ego) < 3:
        return "short track", None
    d = np.linalg.norm(ego[:, 1:3] - other[:, 1:3], axis=1)
    k = int(np.argmin(d))
    if d[k] > ENCOUNTER_RADIUS_M:
        return "farther than ENCOUNTER_RADIUS_M", None
    t0 = ego[k, 0]
    if ego[0, 0] > t0 - HALF_WINDOW_S + 1e-6 or ego[-1, 0] < t0 + HALF_WINDOW_S - 1e-6:
        return "window not fully observed", None  # window not fully observed
    win = (ego[:, 0] >= t0 - HALF_WINDOW_S - 1e-6) & (ego[:, 0] <= t0 + HALF_WINDOW_S + 1e-6)
    ew, ow = ego[win], other[win]
    if np.linalg.norm(ew[-1, 1:3] - ew[0, 1:3]) / max(ew[-1, 0] - ew[0, 0], 1e-9) < MIN_EGO_SPEED:
        return "ego net speed below MIN_EGO_SPEED", None  # same net-displacement test for ego
    if np.linalg.norm(ow[-1, 1:3] - ow[0, 1:3]) / max(ow[-1, 0] - ow[0, 0], 1e-9) < MIN_OTHER_SPEED:
        return "other net speed below MIN_OTHER_SPEED", None  # net displacement over the window: jittery standing tracks have noisy instant speeds
    # A pass: over the whole time both are observed, the other starts in front of ego and ends
    # behind it, along ego's overall direction of travel. Judged over the whole overlap, not
    # the +/- 2 s window, so a slow overtake (robot alongside a 0.25 m/s walker) still counts.
    heading = _net_direction(ego)
    lon = (other[:, 1:3] - ego[:, 1:3]) @ heading
    if not (lon[0] >= PASS_MARGIN_M and lon[-1] <= -PASS_MARGIN_M):
        return "no pass over the overlap (PASS_MARGIN_M)", None
    if third_xy is not None and len(third_xy):
        if np.min(np.linalg.norm(third_xy - ego[k, 1:3], axis=1)) < THIRD_RADIUS_M:
            return "third person within THIRD_RADIUS_M", None
    kind = classify(ego, other, SAME_DEG, OPPOSITE_DEG)  # overall directions over the overlap
    if kind is None:
        return "neither same nor opposite direction", None
    return None, measure(ego, other, kind, HALF_WINDOW_S)


def find_encounter(ego: np.ndarray, other: np.ndarray, third_xy: np.ndarray | None = None):
    """EncounterMeasures if ego passes other (rules in check_encounter), else None."""
    return check_encounter(ego, other, third_xy)[1]
