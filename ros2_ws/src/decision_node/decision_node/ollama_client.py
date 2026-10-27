"""Minimal Ollama client used by the decision node and the latency benchmark.

Calls POST /api/generate with temperature 0 and a JSON schema in `format`
(Ollama "structured outputs"), and returns the parsed decision plus timing.
API reference: https://github.com/ollama/ollama/blob/main/docs/api.md
"""
from __future__ import annotations

import json
import math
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
    metadata_error: Optional[str] = None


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
    """Return a Reply, including diagnostics for HTTP or malformed-response failures."""
    body = {
        "model": model,
        "prompt": prompt,
        "format": schema,
        "stream": False,
        "options": {"temperature": 0, **(options or {})},
    }
    t0 = time.perf_counter()
    raw = ""

    def failed(error: str) -> Reply:
        return Reply(model, prompt, raw, None, False,
                     max(0.0, time.perf_counter() - t0),
                     None, None, None, error=error)

    try:
        r = requests.post(f"{url}/api/generate", json=body, timeout=timeout_s)
        raw = r.text
        r.raise_for_status()
    except requests.exceptions.RequestException as exc:
        return failed(f"HTTP request failed: {type(exc).__name__}: {exc}")

    try:
        data = r.json()
    except ValueError as exc:  # Response.json() uses ValueError across Requests versions.
        return failed(f"Malformed outer JSON: {exc}")

    if not isinstance(data, dict):
        return failed("Outer JSON must be an object")
    generated = data.get("response")
    if not isinstance(generated, str):
        return failed("response must be a string")
    raw = generated

    try:
        parsed = json.loads(raw)
    except ValueError as exc:  # Also covers JSON integers exceeding decoder limits.
        return failed(f"Malformed generated JSON: {exc}")
    if not validate(parsed, schema):
        return failed("Generated JSON does not match the decision schema")

    metadata = {}
    metadata_errors = []
    for key in ("total_duration", "eval_count", "prompt_eval_count"):
        if key not in data:
            continue
        value = data[key]
        numeric = type(value) in (int, float) if key == "total_duration" else type(value) is int
        if (not numeric or value < 0
                or (isinstance(value, float) and not math.isfinite(value))):
            metadata_errors.append(f"Invalid {key}: expected a finite nonnegative "
                                   + ("number" if key == "total_duration" else "integer"))
            continue
        metadata[key] = value

    td = metadata.get("total_duration")
    try:
        duration_s = td / 1e9 if td is not None else None
    except OverflowError:
        duration_s = None
        metadata_errors.append("Invalid total_duration: too large to convert to seconds")
    return Reply(
        model=model,
        prompt=prompt,
        raw=raw,
        parsed=parsed,
        valid=True,
        wall_s=max(0.0, time.perf_counter() - t0),
        total_duration_s=duration_s,
        eval_count=metadata.get("eval_count"),
        prompt_eval_count=metadata.get("prompt_eval_count"),
        metadata_error="; ".join(metadata_errors) or None,
    )
