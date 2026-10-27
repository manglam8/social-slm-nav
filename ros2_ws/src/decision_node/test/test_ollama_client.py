"""Ollama HTTP boundary tests; no model, ROS, or network is required."""
import json
from unittest.mock import Mock

import pytest
import requests

from decision_node.ollama_client import A0_SCHEMA, ask


@pytest.fixture
def post(monkeypatch):
    mocked = Mock()
    monkeypatch.setattr("decision_node.ollama_client.requests.post", mocked)
    return mocked


def respond(post, data, status=200):
    response = requests.Response()
    response.status_code = status
    response._content = json.dumps(data).encode()
    response.encoding = "utf-8"
    post.return_value = response
    return response


def assert_failure(reply, diagnostic, raw):
    assert not reply.valid
    assert reply.parsed is None
    assert diagnostic in reply.error
    assert reply.raw == raw
    assert reply.wall_s >= 0


@pytest.mark.parametrize("decision", ["LEFT", "RIGHT", "STRAIGHT"])
def test_valid_decisions_and_request_contract(post, decision):
    generated = json.dumps({"decision": decision})
    respond(post, {"response": generated, "unknown": {"ignored": True}})
    reply = ask("test-model", "test prompt", url="http://example.test:11434", timeout_s=4.5)
    assert reply.valid and reply.parsed == {"decision": decision}
    assert reply.raw == generated and reply.error is None
    assert reply.model == "test-model" and reply.prompt == "test prompt"
    assert reply.wall_s >= 0
    assert reply.total_duration_s is None
    assert reply.eval_count is None and reply.prompt_eval_count is None
    post.assert_called_once_with(
        "http://example.test:11434/api/generate",
        json={"model": "test-model", "prompt": "test prompt", "format": A0_SCHEMA,
              "stream": False, "options": {"temperature": 0}},
        timeout=4.5,
    )


@pytest.mark.parametrize("metadata", [
    {"total_duration": 2_500_000_000, "eval_count": 4, "prompt_eval_count": 20},
    {"total_duration": 0, "eval_count": 0, "prompt_eval_count": 0},
    {"total_duration": 1.5},
    {"eval_count": 3},
    {"prompt_eval_count": 7},
])
def test_valid_optional_metadata(post, metadata):
    respond(post, {"response": '{"decision":"LEFT"}', **metadata})
    reply = ask("model", "prompt")
    assert reply.valid and reply.metadata_error is None
    duration = metadata.get("total_duration")
    assert reply.total_duration_s == (duration / 1e9 if duration is not None else None)
    assert reply.eval_count == metadata.get("eval_count")
    assert reply.prompt_eval_count == metadata.get("prompt_eval_count")


@pytest.mark.parametrize("exception", [requests.exceptions.Timeout("timed out"),
                                       requests.exceptions.ConnectionError("offline")])
def test_transport_failures(post, exception):
    post.side_effect = exception
    reply = ask("model", "prompt")
    assert_failure(reply, type(exception).__name__, "")
    assert str(exception) in reply.error


def test_http_error_retains_body(post):
    response = respond(post, {"error": "model missing"}, status=404)
    assert_failure(ask("model", "prompt"), "HTTPError", response.text)


def test_malformed_outer_json_retains_body(post):
    response = respond(post, {})
    response._content = b"not JSON"
    assert_failure(ask("model", "prompt"), "Malformed outer JSON", "not JSON")


@pytest.mark.parametrize("data", [None, [], "text", 3, True])
def test_unexpected_outer_json_types(post, data):
    response = respond(post, data)
    assert_failure(ask("model", "prompt"), "Outer JSON must be an object", response.text)


@pytest.mark.parametrize("data", [{}, {"response": None}, {"response": 3},
                                  {"response": []}, {"response": {}}, {"response": True}])
def test_missing_or_non_string_generated_text(post, data):
    response = respond(post, data)
    assert_failure(ask("model", "prompt"), "response must be a string", response.text)


@pytest.mark.parametrize("generated", ["", "LEFT", '{"decision":'])
def test_malformed_generated_json(post, generated):
    respond(post, {"response": generated})
    assert_failure(ask("model", "prompt"), "Malformed generated JSON", generated)


@pytest.mark.parametrize("generated", [None, [], "LEFT", {}, {"decision": "BACK"},
                                       {"decision": "left"}, {"decision": None},
                                       {"decision": []}, {"decision": True}])
def test_invalid_generated_decisions(post, generated):
    raw = json.dumps(generated)
    respond(post, {"response": raw})
    assert_failure(ask("model", "prompt"), "decision schema", raw)


@pytest.mark.parametrize("key", ["total_duration", "eval_count", "prompt_eval_count"])
@pytest.mark.parametrize("value", [None, True, False, -1, "3", [], {},
                                   float("nan"), float("inf"), -float("inf")])
def test_invalid_metadata(post, key, value):
    raw = '{"decision":"RIGHT"}'
    # Supply decoded data directly so the JSON decoder's NaN policy is irrelevant.
    response = respond(post, {"response": raw})
    response.json = Mock(return_value={"response": raw, key: value})
    reply = ask("model", "prompt")
    assert reply.valid and reply.parsed == json.loads(raw)
    assert reply.error is None and f"Invalid {key}" in reply.metadata_error
    assert getattr(reply, "total_duration_s" if key == "total_duration" else key) is None


@pytest.mark.parametrize("key", ["eval_count", "prompt_eval_count"])
@pytest.mark.parametrize("value", [1.0, 1.5])
def test_token_counts_must_be_integers(post, key, value):
    raw = '{"decision":"STRAIGHT"}'
    respond(post, {"response": raw, key: value})
    reply = ask("model", "prompt")
    assert reply.valid and reply.parsed == json.loads(raw)
    assert reply.error is None and f"Invalid {key}" in reply.metadata_error
    assert getattr(reply, "total_duration_s" if key == "total_duration" else key) is None


def test_unrepresentable_duration(post):
    raw = '{"decision":"LEFT"}'
    respond(post, {"response": raw, "total_duration": 10 ** 400})
    reply = ask("model", "prompt")
    assert reply.valid and reply.error is None
    assert reply.total_duration_s is None
    assert "Invalid total_duration" in reply.metadata_error


def test_unrelated_programming_errors_are_not_hidden(post):
    post.side_effect = RuntimeError("unexpected bug")
    with pytest.raises(RuntimeError, match="unexpected bug"):
        ask("model", "prompt")


@pytest.mark.parametrize("decision", ["LEFT", "RIGHT", "STRAIGHT"])
def test_metadata_errors_preserve_decision_and_valid_siblings(post, decision):
    respond(post, {"response": json.dumps({"decision": decision}),
                   "total_duration": "bad", "eval_count": 4, "prompt_eval_count": -1})
    reply = ask("model", "prompt")
    assert reply.valid and reply.parsed == {"decision": decision}
    assert reply.error is None and reply.eval_count == 4
    assert reply.total_duration_s is None and reply.prompt_eval_count is None
    assert "Invalid total_duration" in reply.metadata_error
    assert "Invalid prompt_eval_count" in reply.metadata_error
