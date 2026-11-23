"""Minimal A1 (T2.3): A0's sentence plus closest approach, time to it and speed trend."""
import math

import pytest

from conftest import crowd, robot_tf
from decision_node.features import a1_features
from decision_node.prompts import Person, a0_prompt, a1_prompt

QUESTION = "Which way do you move to get past them: LEFT, RIGHT or STRAIGHT?"


def test_head_on_features():
    # Person 4 m ahead, 0.5 m left, walking toward a robot doing 0.5 m/s: closing at 1 m/s.
    ca, t, trend = a1_features(4.0, 0.5, -0.5, 0.0, 0.5, 0.0, [0.5, 0.5, 0.5])
    assert ca == pytest.approx(0.5) and t == pytest.approx(4.0) and trend == "steady"


def test_overtaking_and_moving_apart():
    ca, t, _ = a1_features(3.0, -0.4, 0.3, 0.0, 0.6, 0.0, [])      # robot faster: catches up in 10 s
    assert ca == pytest.approx(0.4) and t == pytest.approx(10.0)
    ca, t, _ = a1_features(3.0, -0.4, 0.9, 0.0, 0.6, 0.0, [])      # person faster: closest is now
    assert ca == pytest.approx(math.hypot(3.0, 0.4)) and t == 0.0
    assert a1_features(3, 0, 0, 0, 0, 0, [0.2, 0.5])[2] == "speeding up"


def test_a1_text_is_a0_plus_features_with_the_fixed_question():
    p = Person(0, 4.0, 0.5, -0.5, 0.0)
    a0, a1 = a0_prompt(p), a1_prompt(p, 0.5, 4.0, "steady", None)
    assert a0.endswith(QUESTION) and a1.endswith(QUESTION)
    assert a1.startswith(a0.rsplit(" You are", 1)[0])
    assert "If nobody changes course you pass 0.5 m apart in 4.0 s. Their speed is steady." in a1


def test_node_uses_a1_prompt_and_robot_velocity(dispatch):
    module, node, clock, pending = dispatch
    node.prompt_stage = "A1"
    node.goal_x = 200.0
    person = crowd(x=5.0)                      # person at map x 5, walking toward the robot at 1 m/s
    node._on_people(person)
    node.tf_buffer.lookup_transform.return_value = robot_tf(0.0, 0.0, 0.0)
    clock.now = 10.0
    node._tick()                               # first tick: robot velocity unknown -> no decision yet
    assert pending == [] and not node.busy
    node.tf_buffer.lookup_transform.return_value = robot_tf(1.0, 0.0, 0.0)
    clock.now = 12.0                           # moved 1 m in 2 s: 0.5 m/s forward
    node._tick()
    second = pending.pop()["args"][0]
    assert second.endswith(QUESTION)
    assert "pass 0.0 m apart in 2.7 s" in second     # 4 m, closing at 1.5 m/s
    assert node._speeds[0] == [1.0, 1.0]


def test_a0_stage_unchanged(dispatch):
    module, node, clock, pending = dispatch
    node.goal_x = 200.0
    node._on_people(crowd())
    node._tick()
    prompt = pending.pop()["args"][0]
    assert "If nobody changes course" not in prompt and node._last_pose is None


def test_prediction_capped_at_horizon():
    # Same speed as the robot: unlimited closest approach would be far in the future.
    ca, t, _ = a1_features(7.9, 0.5, 0.599, 0.0, 0.6, 0.0, [])
    assert t == 10.0 and ca == pytest.approx(math.hypot(7.9 - 0.001 * 10, 0.5))


def test_capped_prediction_is_worded_as_still_apart():
    p = Person(0, 7.9, 0.5, 0.6, 0.0)
    assert "you are still 7.5 m apart in 10.0 s" in a1_prompt(p, 7.5, 10.0, "steady", None)
    assert "you pass 0.4 m apart in 3.0 s" in a1_prompt(p, 0.4, 3.0, "steady", None)


def test_moving_apart_is_worded_as_moving_apart():
    # Nov 22 A1 S1 seed 1, first decision: "you pass 5.5 m apart in 0.0 s".
    p = Person(0, 5.5, 0.0, 0.3, 0.0)
    text = a1_prompt(p, 5.5, 0.0, "steady", None)
    assert "you move apart; you are 5.5 m apart now" in text and "in 0.0 s" not in text
