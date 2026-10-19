"""Minimal Ollama client used by the decision node and the latency benchmark.

Calls POST /api/generate with temperature 0 and a JSON schema in `format`
(Ollama "structured outputs"), and returns the parsed decision plus timing.
API reference: https://github.com/ollama/ollama/blob/main/docs/api.md
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass, field
from typing import Any, Optional

import requests

DEFAULT_URL = "http://localhost:11434"
DECISIONS = ("LEFT", "RIGHT", "STRAIGHT")

# A0 to A2: one field.
A0_SCHEMA: dict[str, Any] = {
    "type": "object",
    "properties": {"decision": {"type": "string", "enum": list(DECISIONS)}},
    "required": ["decision"],
}

# A3: time-limited plan with drop conditions from a fixed list (plan section 13).
DROP_IF = (
    "target_crosses_centerline",
    "gap_below_threshold",
    "target_stops",
    "new_pedestrian_in_path",
)
A3_SCHEMA: dict[str, Any] = {
    "type": "object",
    "properties": {
        "decision": {"type": "string", "enum": list(DECISIONS)},
        "hold_s": {"type": "number"},
        "drop_if": {"type": "array", "items": {"type": "string", "enum": list(DROP_IF)}},
    },
    "required": ["decision", "hold_s", "drop_if"],
}


@dataclass
class Reply:
    model: str
    prompt: str
    raw: str
    parsed: Optional[dict]
    valid: bool
    wall_s: float                      # measured on our side, includes HTTP
    total_duration_s: Optional[float]  # reported by Ollama (nanoseconds -> seconds)
    eval_count: Optional[int]          # output tokens reported by Ollama
    prompt_eval_count: Optional[int]   # prompt tokens reported by Ollama
    error: Optional[str] = None
    extra: dict = field(default_factory=dict)


def validate(parsed: Any, schema: dict) -> bool:
    """Check the reply against the small schemas above (no external dependency)."""
    if not isinstance(parsed, dict):
        return False
    for key in schema.get("required", []):
        if key not in parsed:
            return False
    if parsed.get("decision") not in DECISIONS:
        return False
    if schema is A3_SCHEMA:
        if not isinstance(parsed.get("hold_s"), (int, float)) or parsed["hold_s"] <= 0:
            return False
        drops = parsed.get("drop_if")
        if not isinstance(drops, list) or any(d not in DROP_IF for d in drops):
            return False
    return True


def ask(model: str, prompt: str, schema: dict = A0_SCHEMA, url: str = DEFAULT_URL,
        timeout_s: float = 30.0, options: Optional[dict] = None) -> Reply:
    """Send one prompt and return a Reply. Never raises on model or HTTP errors."""
    body = {
        "model": model,
        "prompt": prompt,
        "format": schema,
        "stream": False,
        "options": {"temperature": 0, **(options or {})},
    }
    t0 = time.perf_counter()
    try:
        r = requests.post(f"{url}/api/generate", json=body, timeout=timeout_s)
        wall = time.perf_counter() - t0
        r.raise_for_status()
        data = r.json()
    except Exception as exc:  # noqa: BLE001 - we log every failure as an invalid reply
        return Reply(model, prompt, "", None, False, time.perf_counter() - t0,
                     None, None, None, error=str(exc))

    raw = data.get("response", "")
    try:
        parsed = json.loads(raw)
    except json.JSONDecodeError:
        parsed = None
    td = data.get("total_duration")
    return Reply(
        model=model,
        prompt=prompt,
        raw=raw,
        parsed=parsed,
        valid=validate(parsed, schema),
        wall_s=wall,
        total_duration_s=td / 1e9 if td is not None else None,
        eval_count=data.get("eval_count"),
        prompt_eval_count=data.get("prompt_eval_count"),
    )
