"""Sensor receipt freshness and phase-2 inference age, independent of ROS clocks.

Age spans the scene read through inference completion, including worker scheduling.
The interval is a diagnostic cadence threshold, not a navigation safety limit.
Phase 1 (and other phases) reports (None, False); no navigation action is implied.
"""

import math


def validate_input_age_limit(value: float) -> None:
    """Require a positive finite delivery threshold, not a safety limit."""
    if (type(value) not in (int, float) or value <= 0
            or not math.isfinite(value)):
        raise ValueError("max_input_age_s must be a positive finite number")


def input_freshness_reason(now: float, odom_received: float | None,
                           people_received: float | None,
                           max_age_s: float) -> str | None:
    """Classify monotonic receipt ages; missing differs from a received empty crowd.

    ROS header timestamps are deliberately not used. Recently delivered queued
    observations may still be old. Equality with the delivery limit is accepted.
    """
    for topic, received in (("/odom", odom_received), ("/people", people_received)):
        if received is None:
            return f"missing {topic}"
        if now - received > max_age_s:
            return f"stale {topic}"
    return None


def inference_diagnostics(phase: int, scene_started: float | None,
                          completed: float | None, interval_s: float
                          ) -> tuple[float | None, bool]:
    """Use monotonic timestamps supplied by the caller; equality is not outdated."""
    if phase != 2:
        return None, False
    if scene_started is None or completed is None:
        raise ValueError("Phase 2 requires scene and completion monotonic timestamps")
    age = completed - scene_started
    return age, age > interval_s


def validate_decision_age_limit(value: float) -> None:
    """Validate a dispatch policy limit, not a navigation safety bound."""
    if (type(value) not in (int, float) or value <= 0
            or not math.isfinite(value)):
        raise ValueError("max_decision_age_s must be a positive finite number")


def decision_expiry(phase: int, scene_started: float | None,
                    checked: float | None, max_age_s: float
                    ) -> tuple[float | None, bool]:
    """Phase-2 age at a dispatch boundary; only strictly greater ages expire.

    The original scene start must be retained across input updates. Phase 1 is
    exempt and reports no dispatch age, independently of inference diagnostics.
    """
    if phase != 2:
        return None, False
    if scene_started is None or checked is None:
        raise ValueError("Phase 2 requires scene and dispatch monotonic timestamps")
    age = checked - scene_started
    return age, age > max_age_s
