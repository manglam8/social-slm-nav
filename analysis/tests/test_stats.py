import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from stats import (distribution_distance, holm, paired_bootstrap_ci,  # noqa: E402
                   passing_side_rate_diff, wilcoxon_paired)


def test_bootstrap_interval_contains_true_shift():
    a = [1.0 + 0.1 * i for i in range(20)]
    b = [x - 0.5 for x in a]
    mean, lo, hi = paired_bootstrap_ci(a, b)
    assert abs(mean - 0.5) < 1e-9 and lo <= 0.5 <= hi


def test_wilcoxon_identical_is_one():
    assert wilcoxon_paired([1, 2, 3], [1, 2, 3]) == 1.0


def test_holm():
    assert holm([0.001, 0.04, 0.03]) == [True, False, False]
    assert holm([0.001, 0.01, 0.02]) == [True, True, True]


def test_distances():
    assert passing_side_rate_diff([True, True, False, False], [True] * 4) == 0.5
    assert distribution_distance([0, 1], [0, 1]) == 0.0
