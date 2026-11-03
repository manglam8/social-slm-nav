#!/usr/bin/env python3
"""T1.8 benchmark. See docs/latency_benchmark.md for the recording protocol."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import platform
import random
import re
import statistics
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from urllib.parse import urlsplit

import requests

ROOT = Path(__file__).resolve().parents[1]
PROTOCOL = "s1-s2-v1"
DECISIONS = ("LEFT", "RIGHT", "STRAIGHT")
SCHEMA = {"type": "object", "properties": {"decision": {
    "type": "string", "enum": list(DECISIONS)}}, "required": ["decision"]}
FIELDS = ["label", "machine", "execution", "model", "phase", "i", "scenario",
          "prompt", "prompt_chars", "prompt_eval_count", "total_duration", "eval_count",
          "wall_s", "raw", "valid", "decision", "error", "metadata_error"]


def fixed_prompts(n: int, seed: int = 0) -> list[str]:
    """Frozen original distribution and rendering; independent of production A0 code."""
    rng = random.Random(seed)
    out = []
    for i in range(n):
        s2 = i % 2 == 1
        x = rng.uniform(2.0, 9.0)
        y = rng.uniform(-1.0, 1.0)
        vx = -rng.uniform(0.8, 1.4) if s2 else rng.uniform(0.3, 0.9)
        side = "to your left" if y > 0.2 else "to your right" if y < -0.2 else "straight ahead"
        direction = "walking toward you" if vx < -0.1 else "walking the same way as you"
        out.append(
            f"A person is {(x*x + y*y)**0.5:.1f} m ahead, {side}, "
            f"{direction} at {(vx*vx)**0.5:.1f} m/s. "
            "You are a robot walking down a corridor. Answer LEFT, RIGHT or STRAIGHT.")
    return out


def prompt_archive(n: int, seed: int) -> dict:
    return {"protocol": PROTOCOL, "seed": seed, "prompts": [
        {"i": i, "scenario": "S2" if i % 2 else "S1", "prompt": p}
        for i, p in enumerate(fixed_prompts(n, seed))]}


def archive_bytes(archive: dict) -> bytes:
    return (json.dumps(archive, ensure_ascii=False, sort_keys=True, indent=2) + "\n").encode("utf-8")


def load_archive(path: Path, n: int, seed: int) -> dict:
    archive = json.loads(path.read_text(encoding="utf-8"))
    # v1 archives must match the frozen protocol, including order and exact text.
    if archive != prompt_archive(n, seed):
        raise ValueError("Prompt archive must match protocol, seed and --n exactly")
    return archive


def pct(values: list[float], q: float) -> float:
    s = sorted(values)
    k = (len(s) - 1) * q
    lo, hi = int(k), min(int(k) + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def ask(model: str, prompt: str, url: str, timeout: float) -> dict:
    """Benchmark-local transport: preserve metadata even when generated JSON is invalid."""
    result = dict(total_duration=None, eval_count=None, prompt_eval_count=None,
                  raw="", valid=False, decision="", error="", metadata_error="")
    start = time.perf_counter()
    try:
        response = requests.post(f"{url}/api/generate", json={
            "model": model, "prompt": prompt, "format": SCHEMA, "stream": False,
            "options": {"temperature": 0}}, timeout=timeout)
        result["raw"] = response.text
        response.raise_for_status()
        data = response.json()
        if not isinstance(data, dict):
            raise ValueError("Outer JSON must be an object")
        errors = []
        for key in ("total_duration", "eval_count", "prompt_eval_count"):
            value = data.get(key)
            if type(value) is int and value >= 0:
                result[key] = value
            else:
                errors.append(f"{key}: missing or not a nonnegative integer")
        result["metadata_error"] = "; ".join(errors)
        raw = data.get("response")
        if not isinstance(raw, str):
            raise ValueError("response must be a string")
        result["raw"] = raw
        if data.get("error"):
            raise ValueError(f"Ollama error: {data['error']}")
        if data.get("done") is not True:
            raise ValueError("Non-streaming response is not complete (done != true)")
        parsed = json.loads(raw)
        if not isinstance(parsed, dict) or parsed.get("decision") not in DECISIONS:
            raise ValueError("Generated JSON does not match decision schema")
        result.update(valid=True, decision=parsed["decision"])
    except (requests.RequestException, ValueError) as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        result["wall_s"] = time.perf_counter() - start
    return result


def successful(row: dict) -> bool:
    return str(row["valid"]).lower() == "true" and not row["error"] and not row["metadata_error"]


def summarize(csv_path: Path, models: list[str], expected_n: int) -> list[dict]:
    """Read persisted values, so summaries can be reproduced without in-memory timings."""
    with csv_path.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    out = []
    for model in models:
        calls = [r for r in rows if r["model"] == model and r["phase"] == "timed"]
        warmups = [r for r in rows if r["model"] == model and r["phase"] == "warmup"]
        good = [r for r in calls if successful(r)]
        entry = {"model": model, "expected_n": expected_n, "n": len(calls),
                 "valid_rate": sum(r["valid"] == "True" for r in calls) / len(calls) if calls else "",
                 "failure_count": len(calls) - len(good), "successful_n": len(good),
                 "warmup_failure_count": sum(not successful(r) for r in warmups)}
        for name, subset in (("all", calls), ("successful", good)):
            times = [float(r["wall_s"]) for r in subset]
            entry[f"{name}_median_s"] = statistics.median(times) if times else ""
            entry[f"{name}_p90_s"] = pct(times, .9) if times else ""
        out.append(entry)
    return out


def probe(url: str, endpoint: str, timeout: float) -> dict:
    try:
        r = requests.get(f"{url}{endpoint}", timeout=timeout)
        r.raise_for_status()
        return {"captured_utc": datetime.now(timezone.utc).isoformat(), "data": r.json()}
    except (requests.RequestException, ValueError) as exc:
        return {"error": f"{type(exc).__name__}: {exc}"}


def cpu_model() -> str:
    try:
        for line in Path("/proc/cpuinfo").read_text().splitlines():
            if line.startswith("model name"):
                return line.split(":", 1)[1].strip()
    except OSError:
        pass
    return platform.processor() or "unknown"


def write_json(path: Path, value: dict) -> None:
    # Atomic replacement keeps the previous manifest intact if interrupted mid-write.
    tmp = path.with_suffix(".tmp")
    with tmp.open("w", encoding="utf-8") as f:
        f.write(json.dumps(value, indent=2, sort_keys=True) + "\n")
        f.flush()
        os.fsync(f.fileno())
    tmp.replace(path)


def parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--models", nargs="+", required=True)
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--label", required=True)
    ap.add_argument("--machine", required=True, help="Label of the Ollama server machine")
    ap.add_argument("--execution", choices=("cpu", "gpu", "unknown"), required=True,
                    help="Requested backend; not proof of actual placement")
    ap.add_argument("--placement-evidence", default="", help="User-supplied evidence; archived as unverified")
    ap.add_argument("--server-os", default="unverified", help="Operator-reported server operating system")
    ap.add_argument("--server-cpu", default="unverified", help="Operator-reported server CPU model")
    ap.add_argument("--server-gpu", default="unverified", help="Operator-reported server GPU hardware")
    ap.add_argument("--url", default="http://localhost:11434")
    ap.add_argument("--warmup", type=int, default=3)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--timeout", type=float, default=30.0)
    ap.add_argument("--prompt-set", type=Path, help="Reuse a previously archived prompts.json")
    return ap


def run(args: argparse.Namespace, out_root: Path | None = None) -> Path:
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,79}", args.label):
        raise ValueError("Label must be 1-80 ASCII letters, digits, underscores or hyphens; start alphanumeric")
    if args.n <= 0 or args.warmup < 0:
        raise ValueError("--n must be positive and --warmup nonnegative")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        raise ValueError("--timeout must be finite and positive")
    if len(set(args.models)) != len(args.models):
        raise ValueError("Duplicate model names are not allowed")
    endpoint = urlsplit(args.url)
    if (endpoint.scheme not in ("http", "https") or not endpoint.hostname
            or endpoint.username is not None or endpoint.password is not None
            or endpoint.query or endpoint.fragment or endpoint.path not in ("", "/")):
        raise ValueError("--url must be an HTTP(S) server origin without credentials, query or fragment")
    args.url = args.url.rstrip("/")
    archive = load_archive(args.prompt_set, args.n, args.seed) if args.prompt_set else prompt_archive(args.n, args.seed)
    content = archive_bytes(archive)
    directory = (out_root or ROOT / "runs" / "latency") / args.label
    # Legacy flat outputs also reserve a label (including local-smoke).
    if any((directory.parent / f"{args.label}{suffix}").exists()
           for suffix in (".csv", "_summary.csv")):
        raise FileExistsError(f"Legacy output label already exists: {args.label}")
    directory.parent.mkdir(parents=True, exist_ok=True)
    directory.mkdir()  # Atomic reservation; never reuse or overwrite an existing run.
    (directory / "prompts.json").write_bytes(content)
    config = vars(args).copy()
    config["prompt_set"] = str(args.prompt_set) if args.prompt_set else None
    # Do not archive URL userinfo or query strings, which may contain credentials.
    config.pop("url")
    metadata = {"protocol": PROTOCOL, "started_utc": datetime.now(timezone.utc).isoformat(),
                "status": "running", "config": config,
                "prompt_sha256": hashlib.sha256(content).hexdigest(),
                "script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                "client_host": {"os": platform.platform(), "cpu": cpu_model(),
                                "python": platform.python_version(), "requests": requests.__version__},
                "server_hardware": {"source": "operator-reported; not independently verified",
                                    "os": args.server_os, "cpu": args.server_cpu, "gpu": args.server_gpu},
                "request": {"options": {"temperature": 0}, "schema": SCHEMA, "stream": False},
                "measurement": {"total_duration": "raw Ollama integer nanoseconds",
                                "wall_s": "client perf_counter seconds including HTTP and validation",
                                "success": "valid decision, no call error and all required metadata present",
                                "percentile": "linear interpolation at (n-1)*q"},
                "placement": {"status": "unverified", "requested": args.execution,
                              "user_evidence": args.placement_evidence,
                              "note": "API snapshots are evidence only; no automatic full-offload assertion"},
                "server_version": probe(args.url, "/api/version", args.timeout),
                "model_identifiers": probe(args.url, "/api/tags", args.timeout),
                "placement_observations": []}
    write_json(directory / "metadata.json", metadata)
    status = "failed"
    try:
        with (directory / "calls.csv").open("x", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=FIELDS)
            writer.writeheader()
            f.flush()
            os.fsync(f.fileno())
            for model in args.models:
                for phase, count in (("warmup", args.warmup), ("timed", args.n)):
                    for i in range(count):
                        item = archive["prompts"][i % args.n]
                        result = ask(model, item["prompt"], args.url, args.timeout)
                        row = {"label": args.label, "machine": args.machine,
                               "execution": args.execution, "model": model, "phase": phase,
                               "i": i, "scenario": item["scenario"], "prompt": item["prompt"],
                               "prompt_chars": len(item["prompt"]), **result}
                        writer.writerow(row)
                        f.flush()
                        os.fsync(f.fileno())
                        if phase == "warmup" and not successful(row):
                            print(f"WARNING: failed warmup {model} #{i}: "
                                  f"{result['error']} {result['metadata_error']}", file=sys.stderr)
                        if i == 0 or i == count - 1:
                            metadata["placement_observations"].append({
                                "model": model, "phase": phase, "after_call": i,
                                "snapshot": probe(args.url, "/api/ps", args.timeout)})
                            write_json(directory / "metadata.json", metadata)
        status = "completed"
    except KeyboardInterrupt:
        status = "interrupted"
        raise
    finally:
        metadata["status"] = status
        metadata["finished_utc"] = datetime.now(timezone.utc).isoformat()
        write_json(directory / "metadata.json", metadata)
        if (directory / "calls.csv").exists():
            summary = summarize(directory / "calls.csv", args.models, args.n)
            with (directory / "summary.csv").open("x", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=list(summary[0]))
                writer.writeheader()
                writer.writerows(summary)
    return directory


def main() -> None:
    ap = parser()
    args = ap.parse_args()
    try:
        directory = run(args)
    except (ValueError, FileExistsError) as exc:
        ap.exit(2, f"error: {exc}\n")
    except KeyboardInterrupt:
        ap.exit(130, "Interrupted: completed calls and partial summary preserved.\n")
    print(f"Recorded benchmark: {directory}")


if __name__ == "__main__":
    main()
