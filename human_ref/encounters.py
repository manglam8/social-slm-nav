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


def _velocity(track: np.ndarray) -> np.ndarray:
    dt = np.diff(track[:, 0])
    v = np.diff(track[:, 1:3], axis=0) / dt[:, None]
    return np.vstack([v, v[-1:]])


def classify(ego: np.ndarray, other: np.ndarray, same_deg: float, opposite_deg: float) -> str | None:
    """Label a pair from the angle between their mean headings; None if neither."""
    ve, vo = _velocity(ego).mean(axis=0), _velocity(other).mean(axis=0)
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
    heading = ve[k] / (np.linalg.norm(ve[k]) + 1e-9)
    rel = other[k, 1:3] - ego[k, 1:3]
    # cross product z: positive = other is on ego's left => ego passed on its right
    cross = heading[0] * rel[1] - heading[1] * rel[0]
    clearance = abs(cross)
    speeds = np.linalg.norm(ve[win], axis=1)
    return EncounterMeasures(kind, bool(cross > 0), float(clearance), float(speeds[-1] - speeds[0]))


# ---------------------------------------------------------------- encounter extraction (T2.5, T2.6)
# One rule for humans and robot (DECISIONS.md, T2.5, Nov 22). Starting values, set before any
# human result was looked at.
ENCOUNTER_RADIUS_M = 3.0   # the two come at least this close
HALF_WINDOW_S = 2.0        # measures over +/- this around closest approach
SAME_DEG, OPPOSITE_DEG = 45.0, 135.0
MIN_EGO_SPEED = 0.3        # m/s at closest approach; standing people do not "pass"
THIRD_RADIUS_M = 1.5       # drop the encounter if anyone else is this close to ego at closest approach


def find_encounter(ego: np.ndarray, other: np.ndarray, third_xy: np.ndarray | None = None):
    """Return EncounterMeasures if ego passes other, else None.

    ego, other: (T, 3) arrays (t, x, y) on the SAME timestamps. third_xy: (N, 2) positions of
    everyone else at the time of closest approach (optional; computed by the caller).
    "Passes" means the other goes from in front of ego to behind it (along ego's heading at
    closest approach) within the window: overtaking, or meeting someone head-on. Pairs that
    walk together, or never get past each other, are not encounters.
    """
    if len(ego) < 3:
        return None
    d = np.linalg.norm(ego[:, 1:3] - other[:, 1:3], axis=1)
    k = int(np.argmin(d))
    if d[k] > ENCOUNTER_RADIUS_M:
        return None
    t0 = ego[k, 0]
    if ego[0, 0] > t0 - HALF_WINDOW_S + 1e-6 or ego[-1, 0] < t0 + HALF_WINDOW_S - 1e-6:
        return None  # window not fully observed
    win = (ego[:, 0] >= t0 - HALF_WINDOW_S - 1e-6) & (ego[:, 0] <= t0 + HALF_WINDOW_S + 1e-6)
    ve = _velocity(ego)
    if np.linalg.norm(ve[k]) < MIN_EGO_SPEED:
        return None
    heading = ve[k] / np.linalg.norm(ve[k])
    lon = (other[win, 1:3] - ego[win, 1:3]) @ heading
    if not (lon[0] > 0 > lon[-1]):
        return None
    if third_xy is not None and len(third_xy):
        if np.min(np.linalg.norm(third_xy - ego[k, 1:3], axis=1)) < THIRD_RADIUS_M:
            return None
    kind = classify(ego[win], other[win], SAME_DEG, OPPOSITE_DEG)
    if kind is None:
        return None
    return measure(ego, other, kind, HALF_WINDOW_S)
