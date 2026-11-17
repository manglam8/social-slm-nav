"""A1 numerical and semantic contracts; no live services required."""
import math
from dataclasses import replace

import pytest

from decision_node.features import PedestrianState, RobotState, assemble_a1_features


@pytest.mark.parametrize('person,robot_velocity,expected', [
    ((10, 0, -1, 0), (1, 0), (10, 5, 0, 'approaching')),
    ((3, -4, 0, 2), (0, 0), (5, 2, 3, 'approaching')),
    ((3, 4, 1, 0), (0, 0), (5, 0, 5, 'receding')),
    ((3, 4, 1, 0), (1, 0), (5, 0, 5, 'stationary')),
    ((3, 4, 0, 0), (0, 0), (5, 0, 5, 'stationary')),
    ((3, 0, 0, 1), (0, 0), (3, 0, 3, 'stationary')),
])
def test_encounters(person, robot_velocity, expected):
    robot = RobotState(0, 0, *robot_velocity)
    p = PedestrianState(*person)
    result = assemble_a1_features(robot, p)
    assert result.distance_m == pytest.approx(expected[0])
    assert result.time_to_closest_s == pytest.approx(expected[1])
    assert result.closest_separation_m == pytest.approx(expected[2])
    assert result.motion == expected[3]
    assert result.relative_velocity_mps == (p.vx - robot.vx, p.vy - robot.vy)
    assert result.side is None and result.group_flow is None
    assert result == assemble_a1_features(robot, p)


@pytest.mark.parametrize('horizon,time,distance', [(0, 0, 10), (2, 2, 6), (5, 5, 0), (20, 5, 0)])
def test_horizon(horizon, time, distance):
    f = assemble_a1_features(RobotState(0, 0, 1, 0), PedestrianState(10, 0, -1, 0),
                             prediction_horizon_s=horizon)
    assert f.time_to_closest_s == time
    assert f.closest_separation_m == pytest.approx(distance)


@pytest.mark.parametrize('velocity,motion', [(-.100001, 'approaching'), (-.1, 'stationary'),
                                           (0, 'stationary'), (.1, 'stationary'),
                                           (.100001, 'receding')])
def test_motion_threshold(velocity, motion):
    f = assemble_a1_features(RobotState(0, 0, 0, 0), PedestrianState(1, 0, velocity, 0))
    assert f.motion == motion


@pytest.mark.parametrize('y,side', [(-.200001, 'right'), (-.2, 'center'),
                                  (0, 'center'), (.2, 'center'), (.200001, 'left')])
def test_side_threshold(y, side):
    assert assemble_a1_features(RobotState(0, 0, 0, 0, 0),
                                PedestrianState(1, y, 0, 0)).side == side


def test_translated_rotated_heading_and_absolute_velocities():
    f = assemble_a1_features(RobotState(10, 20, 0, 1, math.pi / 2),
                             PedestrianState(9, 24, 0, -1))
    assert f.side == 'left'
    assert f.relative_velocity_mps == (0, -2)
    assert f.time_to_closest_s == pytest.approx(2)
    assert f.closest_separation_m == pytest.approx(1)


@pytest.mark.parametrize('distance', [0, 1e-12])
def test_coincident_and_near_coincident(distance):
    f = assemble_a1_features(RobotState(0, 0, 0, 0), PedestrianState(distance, 0, -1, 0))
    assert f.time_to_closest_s == pytest.approx(distance, abs=1e-20)
    assert f.closest_separation_m == 0
    assert f.motion == ('stationary' if distance == 0 else 'approaching')


def test_slow_velocity_is_not_discarded():
    f = assemble_a1_features(RobotState(0, 0, 0, 0), PedestrianState(1, 0, -1e-6, 0),
                             prediction_horizon_s=2e6, motion_tolerance_mps=0)
    assert f.time_to_closest_s == pytest.approx(1e6)
    assert f.closest_separation_m == 0
    assert f.motion == 'approaching'


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf])
def test_nonfinite_states(bad):
    robot, person = RobotState(0, 0, 0, 0), PedestrianState(1, 2, 0, 0)
    for field in ('x', 'y', 'vx', 'vy'):
        with pytest.raises(ValueError):
            assemble_a1_features(replace(robot, **{field: bad}), person)
        with pytest.raises(ValueError):
            assemble_a1_features(robot, replace(person, **{field: bad}))
    with pytest.raises(ValueError):
        assemble_a1_features(replace(robot, heading=bad), person)


@pytest.mark.parametrize('name', ['prediction_horizon_s', 'motion_tolerance_mps', 'side_deadband_m'])
@pytest.mark.parametrize('bad', [-1, math.nan, math.inf, -math.inf])
def test_invalid_parameters(name, bad):
    with pytest.raises(ValueError):
        assemble_a1_features(RobotState(0, 0, 0, 0), PedestrianState(1, 0, 0, 0), **{name: bad})


def test_unrepresentable_relative_state():
    with pytest.raises(ValueError):
        assemble_a1_features(RobotState(-1e308, 0, 0, 0), PedestrianState(1e308, 0, 0, 0))


def test_large_finite_state_and_long_cpa_are_bounded():
    f = assemble_a1_features(RobotState(0, 0, 0, 0), PedestrianState(1e200, 0, -1e-200, 0))
    assert f.time_to_closest_s == 10
    assert math.isfinite(f.closest_separation_m)
    f = assemble_a1_features(RobotState(0, 0, 0, 0), PedestrianState(10, 0, -1e200, 0))
    assert f.time_to_closest_s == pytest.approx(1e-199, abs=0)
    assert f.closest_separation_m == pytest.approx(0)
