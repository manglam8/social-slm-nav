"""Pure-Python A1 wording and legacy prompt contracts."""
from dataclasses import replace
import math

import pytest

from decision_node.features import RobotState, PedestrianState, assemble_a1_features
from decision_node.prompts import Person, a0_prompt, a1_prompt, format_a1_features
from decision_node.ollama_client import A0_SCHEMA, validate


@pytest.fixture
def features():
    return assemble_a1_features(RobotState(0, 0, 1, 0, 0), PedestrianState(10, .5, -1, 0))


def test_exact_feature_prompt(features):
    expected = (
        "A person is 10.0 m from the robot. Pedestrian side: to the robot's left. "
        "Relative motion: approaching the robot (radial velocity -2.0 m/s; negative means closing). "
        "Assuming constant velocities over the next 10.0 s, predicted closest separation is "
        "0.5 m in 5.0 s. Speed trend: unavailable. Group flow: unavailable. "
        "You are a robot walking down a corridor. Answer LEFT, RIGHT or STRAIGHT."
    )
    assert a1_prompt(features=features) == expected
    assert a1_prompt(features=features) == a1_prompt(features=features)


@pytest.mark.parametrize('side,text', [('left', "to the robot's left"),
    ('right', "to the robot's right"), ('center', "near the robot's heading centerline"),
    (None, 'unavailable')])
def test_sides(features, side, text):
    result = format_a1_features(replace(features, side=side))
    assert f'Pedestrian side: {text}.' in result
    assert 'ahead' not in result


@pytest.mark.parametrize('motion,text', [('approaching', 'approaching the robot'),
    ('receding', 'receding from the robot'), ('stationary', 'approximately constant separation')])
def test_relative_motion(features, motion, text):
    result = format_a1_features(replace(features, motion=motion))
    assert text in result
    assert 'standing still' not in result
    assert 'collision' not in result


@pytest.mark.parametrize('flow', ['left', 'right', 'LEFT'])
def test_observed_flow(features, flow):
    result = a1_prompt(features=features, flow_side=flow)
    assert f'Group flow: people mostly keep to the {flow.lower()}.' in result
    assert result.count('Answer LEFT, RIGHT or STRAIGHT.') == 1


def test_missing_heading_and_zero_relative_velocity():
    f = assemble_a1_features(RobotState(0, 0, 1, 0), PedestrianState(3, 0, 1, 0))
    text = a1_prompt(features=f)
    assert 'Pedestrian side: unavailable.' in text
    assert 'Group flow: unavailable.' in text
    assert 'approximately constant separation' in text
    assert '3.0 m in 0.0 s' in text


def test_rounding_and_negative_zero(features):
    text = format_a1_features(replace(features, distance_m=1.26, closest_separation_m=.14,
                                     time_to_closest_s=1.26, radial_velocity_mps=-.001))
    assert '1.3 m from' in text
    assert '0.1 m in 1.3 s' in text
    assert 'radial velocity 0.0 m/s' in text
    assert '-0.0' not in text


def test_horizon_wording():
    f = assemble_a1_features(RobotState(0, 0, 0, 0), PedestrianState(10, 0, -1, 0),
                             prediction_horizon_s=2)
    assert 'next 2.0 s, predicted closest separation is 8.0 m in 2.0 s' in a1_prompt(features=f)


def test_a0_exact_output_and_schema():
    assert a0_prompt(Person(1, 3, 4, -1, 0)) == (
        'A person is 5.0 m ahead, to your left, walking toward you at 1.0 m/s. '
        'You are a robot walking down a corridor. Answer LEFT, RIGHT or STRAIGHT.')
    assert A0_SCHEMA['properties']['decision']['enum'] == ['LEFT', 'RIGHT', 'STRAIGHT']
    for decision in ('LEFT', 'RIGHT', 'STRAIGHT'):
        assert validate({'decision': decision}, A0_SCHEMA)
    assert not validate({'decision': 'BACK'}, A0_SCHEMA)


def test_legacy_a1_output():
    p = Person(1, 3, 4, -1, 0)
    expected = (
        'A person is 5.0 m ahead, to your left, walking toward you at 1.0 m/s. '
        'If nobody changes course you pass 0.5 m apart in 2.0 s. Their speed is steady. '
        'People here mostly keep to the right. '
        'You are a robot walking down a corridor. Answer LEFT, RIGHT or STRAIGHT.')
    assert a1_prompt(p, .5, 2, 'steady', 'RIGHT') == expected
    assert a1_prompt(p=p, closest_approach_m=.5, time_to_closest_s=2,
                     speed_trend='steady', flow_side='RIGHT') == expected
    assert 'People here' not in a1_prompt(p, .5, 2, 'steady', None)


def test_features_override_optional_a0_person(features):
    assert a1_prompt(Person(1, 1, -1, 1, 0), features=features) == a1_prompt(features=features)


@pytest.mark.parametrize('field,value', [('distance_m', math.nan),
    ('closest_separation_m', math.inf), ('time_to_closest_s', -1),
    ('time_to_closest_s', 11), ('prediction_horizon_s', -1),
    ('radial_velocity_mps', math.nan), ('side', 'ahead'), ('motion', 'walking')])
def test_invalid_features(features, field, value):
    with pytest.raises(ValueError):
        format_a1_features(replace(features, **{field: value}))


def test_invalid_flow_and_mixed_calls(features):
    with pytest.raises(ValueError):
        a1_prompt(features=features, flow_side='unknown')
    with pytest.raises(ValueError):
        a1_prompt(features=features, closest_approach_m=1)
    with pytest.raises(TypeError):
        a1_prompt()
