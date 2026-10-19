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
