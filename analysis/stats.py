"""Statistics used in docs/evaluation_protocol.md (T3.6).

All comparisons are paired by seed. Keep this module free of plotting so tests stay fast.
"""
from __future__ import annotations

from typing import Sequence

import numpy as np
from scipy import stats


def paired_bootstrap_ci(a: Sequence[float], b: Sequence[float], n_boot: int = 10000,
                        alpha: float = 0.05, seed: int = 0) -> tuple[float, float, float]:
    """Mean of (a - b) over paired seeds, with a percentile bootstrap interval."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    if a.shape != b.shape:
        raise ValueError("paired samples must have the same length")
    d = a - b
    rng = np.random.default_rng(seed)
    idx = rng.integers(0, len(d), size=(n_boot, len(d)))
    boots = d[idx].mean(axis=1)
    lo, hi = np.percentile(boots, [100 * alpha / 2, 100 * (1 - alpha / 2)])
    return float(d.mean()), float(lo), float(hi)


def wilcoxon_paired(a: Sequence[float], b: Sequence[float]) -> float:
    """Two-sided Wilcoxon signed-rank p-value for paired samples (seed by seed)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    if np.allclose(a, b):
        return 1.0
    return float(stats.wilcoxon(a, b).pvalue)


def holm(pvalues: Sequence[float], alpha: float = 0.05) -> list[bool]:
    """Holm step-down correction; returns which hypotheses are rejected."""
    p = np.asarray(pvalues, float)
    order = np.argsort(p)
    reject = np.zeros(len(p), bool)
    for rank, i in enumerate(order):
        if p[i] <= alpha / (len(p) - rank):
            reject[i] = True
        else:
            break
    return reject.tolist()


def passing_side_rate_diff(robot_right: Sequence[bool], human_right: Sequence[bool]) -> float:
    """Absolute difference in the share of encounters passed on the right."""
    return abs(float(np.mean(robot_right)) - float(np.mean(human_right)))


def distribution_distance(robot: Sequence[float], human: Sequence[float]) -> float:
    """Wasserstein distance between robot and human values (clearance, speed change)."""
    return float(stats.wasserstein_distance(robot, human))
