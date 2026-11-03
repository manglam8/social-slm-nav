"""Offline benchmark tests. No Ollama server or models are required."""
import csv
import hashlib
import importlib.util
import json
from pathlib import Path
from unittest.mock import Mock

import pytest
import requests

SPEC = importlib.util.spec_from_file_location("bench_latency", Path(__file__).parents[1] / "bench_latency.py")
b = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(b)


def response(raw='{"decision":"LEFT"}', **overrides):
    data = dict(response=raw, done=True, total_duration=123456789,
                eval_count=12, prompt_eval_count=75)
    data.update(overrides)
    r = Mock(text=json.dumps(data))
    r.json.return_value = data
    return r


@pytest.fixture
def offline(monkeypatch):
    post = Mock(return_value=response())
    monkeypatch.setattr(b.requests, "post", post)
    monkeypatch.setattr(b, "probe", lambda *a: {"data": {"version": "test", "models": []}})
    return post


def args(*extra):
    return b.parser().parse_args(["--models", "m1", "m2", "--label", "test-run",
                                 "--machine", "local-test", "--execution", "cpu", *extra])


def read_calls(directory):
    with (directory / "calls.csv").open(newline="") as f:
        return list(csv.DictReader(f))


def test_recording_and_summary(tmp_path, offline, monkeypatch):
    clock = iter([v for i in range(16) for v in (i * 2.0, i * 2.0 + .123456789)])
    monkeypatch.setattr(b.time, "perf_counter", lambda: next(clock))
    directory = b.run(args("--n", "5", "--warmup", "3"), tmp_path)
    rows = read_calls(directory)
    assert len(rows) == 16
    assert set(rows[0]) == set(b.FIELDS)
    assert sum(r["phase"] == "timed" for r in rows) == 10
    r = rows[0]
    assert r["total_duration"] == "123456789"  # nanoseconds, never converted/rounded
    assert r["eval_count"] == "12" and r["prompt_eval_count"] == "75"
    assert float(r["wall_s"]) == .123456789
    assert r["raw"] == '{"decision":"LEFT"}' and r["valid"] == "True"
    assert r["scenario"] == "S1" and int(r["prompt_chars"]) == len(r["prompt"])
    assert r["machine"] == "local-test" and r["execution"] == "cpu"
    assert [r["prompt"] for r in rows[:8]] == [r["prompt"] for r in rows[8:]]
    for call in offline.call_args_list:
        assert call.kwargs["json"]["options"] == {"temperature": 0}
        assert call.kwargs["json"]["format"]["properties"]["decision"]["enum"] == list(b.DECISIONS)
    metadata = json.loads((directory / "metadata.json").read_text())
    assert metadata["status"] == "completed"
    assert metadata["placement"]["status"] == "unverified"
    assert metadata["config"]["models"] == ["m1", "m2"]
    assert metadata["config"]["seed"] == 0
    assert metadata["config"]["warmup"] == 3
    assert metadata["client_host"]["os"] and metadata["client_host"]["cpu"]
    assert metadata["server_version"]["data"]["version"] == "test"
    assert metadata["prompt_sha256"] == hashlib.sha256((directory / "prompts.json").read_bytes()).hexdigest()
    with (directory / "summary.csv").open(newline="") as f:
        saved = list(csv.DictReader(f))
    computed = b.summarize(directory / "calls.csv", ["m1", "m2"], 5)
    assert saved == [{k: str(v) for k, v in row.items()} for row in computed]
    assert saved[0]["n"] == "5" and saved[0]["failure_count"] == "0"


def test_prompts_frozen(monkeypatch):
    prompts = b.fixed_prompts(100)
    assert prompts[:3] == [
        'A person is 7.9 m ahead, to your left, walking the same way as you at 0.6 m/s. You are a robot walking down a corridor. Answer LEFT, RIGHT or STRAIGHT.',
        'A person is 3.8 m ahead, straight ahead, walking toward you at 1.0 m/s. You are a robot walking down a corridor. Answer LEFT, RIGHT or STRAIGHT.',
        'A person is 7.5 m ahead, to your right, walking the same way as you at 0.6 m/s. You are a robot walking down a corridor. Answer LEFT, RIGHT or STRAIGHT.']
    assert sum("walking toward you" in p for p in prompts) == 50
    assert b.fixed_prompts(10) == prompts[:10]
    assert b.fixed_prompts(100, 1) != prompts
    # Independent original production renderer confirms no distribution/rendering change.
    import random
    monkeypatch.syspath_prepend(str(b.ROOT / "ros2_ws/src/decision_node"))
    from decision_node.prompts import Person, a0_prompt
    rng = random.Random(0)
    expected = []
    for i in range(100):
        x, y = rng.uniform(2, 9), rng.uniform(-1, 1)
        vx = -rng.uniform(.8, 1.4) if i % 2 else rng.uniform(.3, .9)
        expected.append(a0_prompt(Person(i, x, y, vx, 0)))
    assert prompts == expected


def test_archive_reuse(tmp_path, offline):
    one = b.run(args("--n", "10", "--warmup", "0"), tmp_path)
    two = b.run(args("--n", "10", "--warmup", "0", "--label", "second",
                     "--prompt-set", str(one / "prompts.json")), tmp_path)
    assert (one / "prompts.json").read_bytes() == (two / "prompts.json").read_bytes()
    with pytest.raises(ValueError, match="archive"):
        b.run(args("--n", "9", "--label", "bad", "--prompt-set", str(one / "prompts.json")), tmp_path)
    archive = json.loads((one / "prompts.json").read_text())
    archive["prompts"][0]["prompt"] += "changed"
    altered = tmp_path / "altered.json"
    altered.write_text(json.dumps(archive))
    with pytest.raises(ValueError, match="archive"):
        b.load_archive(altered, 10, 0)


@pytest.mark.parametrize("raw", ['not json', '{"decision":"BACK"}', '[]', '{"decision":1}', '{}'])
def test_invalid_generated_retains_metadata(raw, offline):
    offline.return_value = response(raw)
    result = b.ask("m", "p", "http://localhost", 1)
    assert not result["valid"] and result["error"]
    assert result["raw"] == raw
    assert result["total_duration"] == 123456789 and result["eval_count"] == 12


@pytest.mark.parametrize("changes", [dict(total_duration=-1), dict(eval_count=True),
                                      dict(prompt_eval_count=None), dict(total_duration=1.5)])
def test_bad_metadata(changes, offline):
    offline.return_value = response(**changes)
    result = b.ask("m", "p", "http://localhost", 1)
    assert result["valid"] and result["metadata_error"] and not b.successful(result)


def test_http_and_outer_failures(offline):
    offline.side_effect = requests.Timeout("timeout")
    result = b.ask("m", "p", "http://localhost", 1)
    assert not result["valid"] and "timeout" in result["error"]
    offline.side_effect = None
    offline.return_value = response()
    offline.return_value.json.return_value = []
    assert "Outer JSON" in b.ask("m", "p", "http://localhost", 1)["error"]
    offline.return_value = response(done=False)
    assert not b.ask("m", "p", "http://localhost", 1)["valid"]


def test_failed_warmup_and_cycling(tmp_path, offline, capsys):
    offline.side_effect = [response("bad")] + [response()] * 9
    directory = b.run(args("--n", "2", "--warmup", "3"), tmp_path)
    rows = read_calls(directory)
    assert len(rows) == 10  # exact three warmups even though n=2
    assert rows[0]["prompt"] == rows[2]["prompt"]
    assert "failed warmup" in capsys.readouterr().err
    summary = b.summarize(directory / "calls.csv", ["m1", "m2"], 2)
    assert summary[0]["warmup_failure_count"] == 1
    assert summary[0]["n"] == 2 and summary[0]["failure_count"] == 0


@pytest.mark.parametrize("label", ["../escape", "/tmp/escape", "..", "a/b", "a\\b", "", "a.b", "x" * 81])
def test_labels(tmp_path, offline, label):
    with pytest.raises(ValueError, match="Label"):
        b.run(args("--label", label), tmp_path)
    offline.assert_not_called()
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize("options", [("--n", "0"), ("--n", "-1"), ("--warmup", "-1"),
                                     ("--timeout", "nan"), ("--timeout", "0"),
                                     ("--models", "m1", "m1")])
def test_invalid_inputs(tmp_path, offline, options):
    with pytest.raises(ValueError):
        b.run(args(*options), tmp_path)
    offline.assert_not_called()
    assert not list(tmp_path.iterdir())


def test_collisions(tmp_path, offline):
    directory = b.run(args("--n", "1", "--warmup", "0"), tmp_path)
    before = (directory / "calls.csv").read_bytes()
    with pytest.raises(FileExistsError):
        b.run(args(), tmp_path)
    assert (directory / "calls.csv").read_bytes() == before
    (tmp_path / "legacy.csv").write_text("preserve")
    with pytest.raises(FileExistsError):
        b.run(args("--label", "legacy"), tmp_path)
    assert (tmp_path / "legacy.csv").read_text() == "preserve"


def test_interruption(tmp_path, offline):
    offline.side_effect = [response(), KeyboardInterrupt()]
    with pytest.raises(KeyboardInterrupt):
        b.run(args("--n", "5", "--warmup", "0"), tmp_path)
    directory = tmp_path / "test-run"
    assert len(read_calls(directory)) == 1
    assert json.loads((directory / "metadata.json").read_text())["status"] == "interrupted"
    summary = b.summarize(directory / "calls.csv", ["m1", "m2"], 5)
    assert summary[0]["n"] == 1 and summary[1]["n"] == 0
    assert summary[1]["all_median_s"] == summary[1]["valid_rate"] == ""
    assert (directory / "summary.csv").exists()


def test_statistics(tmp_path):
    path = tmp_path / "calls.csv"
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=b.FIELDS)
        w.writeheader()
        for i, wall in enumerate([1., 2., 3., 10.]):
            w.writerow(dict(model="m", phase="timed", wall_s=wall,
                            valid=i != 3, error="bad" if i == 3 else "", metadata_error=""))
        w.writerow(dict(model="m", phase="warmup", wall_s=100, valid=True))
    summary = b.summarize(path, ["m"], 4)[0]
    assert summary["all_median_s"] == 2.5
    assert summary["all_p90_s"] == pytest.approx(7.9)
    assert summary["successful_median_s"] == 2
    assert summary["successful_p90_s"] == 2.8
    assert summary["failure_count"] == 1 and summary["valid_rate"] == .75


def test_protocol_hash():
    assert hashlib.sha256(b.archive_bytes(b.prompt_archive(100, 0))).hexdigest() == (
        "fd401e766112cb0ecc2ad506817d42cdfdfe4b316c7c0a84b2ae222ca99e9087")


def test_csv_multiline_and_metadata_failure(tmp_path, offline):
    raw = '{\n "decision": "RIGHT"\n}'
    offline.return_value = response(raw, total_duration=None)
    directory = b.run(args("--n", "1", "--warmup", "0"), tmp_path)
    rows = read_calls(directory)
    assert rows[0]["raw"] == raw and rows[0]["total_duration"] == ""
    summary = b.summarize(directory / "calls.csv", ["m1"], 1)[0]
    assert summary["valid_rate"] == 1 and summary["failure_count"] == 1
    assert summary["successful_p90_s"] == ""
    assert summary["all_p90_s"] == summary["all_median_s"]


@pytest.mark.parametrize("url", ["http://user:secret@localhost:11434", "http://localhost?token=secret",
                                 "http://localhost#secret", "file:///tmp/x", "http://localhost/path"])
def test_sensitive_or_invalid_url(tmp_path, offline, url):
    with pytest.raises(ValueError, match="server origin"):
        b.run(args("--url", url), tmp_path)
    offline.assert_not_called()
    assert not list(tmp_path.iterdir())


def test_probe_failure_and_identifiers(monkeypatch):
    get = Mock(side_effect=requests.ConnectionError("offline"))
    monkeypatch.setattr(b.requests, "get", get)
    assert "offline" in b.probe("http://localhost", "/api/ps", 1)["error"]
    get.side_effect = None
    r = Mock()
    r.json.return_value = {"models": [{"name": "m1", "digest": "sha256:example", "size_vram": 0}]}
    get.return_value = r
    assert b.probe("http://localhost", "/api/tags", 1)["data"]["models"][0]["digest"] == "sha256:example"


def test_no_completed_calls_on_interrupt(tmp_path, offline):
    offline.side_effect = KeyboardInterrupt()
    with pytest.raises(KeyboardInterrupt):
        b.run(args("--n", "1", "--warmup", "0"), tmp_path)
    assert read_calls(tmp_path / "test-run") == []
    assert (tmp_path / "test-run/summary.csv").exists()


def test_hardware_labels(tmp_path, offline):
    directory = b.run(args("--n", "1", "--warmup", "0", "--server-os", "WSL Ubuntu 22.04",
                           "--server-cpu", "Intel Core Ultra 5 225U",
                           "--placement-evidence", "Operator observed ollama ps: 100% CPU"), tmp_path)
    meta = json.loads((directory / "metadata.json").read_text())
    assert meta["server_hardware"]["cpu"] == "Intel Core Ultra 5 225U"
    assert meta["server_hardware"]["gpu"] == "unverified"
    assert "100% CPU" in meta["placement"]["user_evidence"]
    assert meta["placement"]["status"] == "unverified"
