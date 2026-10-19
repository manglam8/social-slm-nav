"""Pause and resume the Gazebo Fortress world (phase 1, T1.7).

Uses the `ign service` CLI on the world's control service:
  ign service -s /world/<world>/control --reqtype ignition.msgs.WorldControl \
      --reptype ignition.msgs.Boolean --timeout 3000 --req 'pause: true'
Check the world name with `ign service -l | grep control`.
"""
from __future__ import annotations

import subprocess


def set_paused(world: str, paused: bool, timeout_ms: int = 3000) -> bool:
    """Return True if Gazebo acknowledged the request."""
    cmd = [
        "ign", "service", "-s", f"/world/{world}/control",
        "--reqtype", "ignition.msgs.WorldControl",
        "--reptype", "ignition.msgs.Boolean",
        "--timeout", str(timeout_ms),
        "--req", f"pause: {'true' if paused else 'false'}",
    ]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_ms / 1000 + 2)
    except (OSError, subprocess.TimeoutExpired):
        return False
    return out.returncode == 0 and "true" in out.stdout


class PausedWorld:
    """Context manager: pause on enter, resume on exit (even if the SLM call fails)."""

    def __init__(self, world: str, enabled: bool = True):
        self.world = world
        self.enabled = enabled
        self.ok = True

    def __enter__(self):
        if self.enabled:
            self.ok = set_paused(self.world, True)
        return self

    def __exit__(self, *exc):
        if self.enabled:
            set_paused(self.world, False)
        return False
