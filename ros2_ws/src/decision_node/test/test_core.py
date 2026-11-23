"""Unit tests for the parts of the decision layer that do not need ROS or Ollama."""
import math

from decision_node.features import closest_approach, speed_trend
from decision_node.ollama_client import A0_SCHEMA, A3_SCHEMA, validate
from decision_node.prompts import Person, a0_prompt, nearest
from decision_node.waypoints import decision_to_waypoint, lane_change_allowed


def test_closest_approach_head_on_offset():
    # Person 10 m ahead, 0.5 m left, closing at 2 m/s: passes 0.5 m apart in 5 s.
    d, t = closest_approach(10.0, 0.5, -2.0, 0.0)
    assert math.isclose(d, 0.5, abs_tol=1e-9)
    assert math.isclose(t, 5.0, abs_tol=1e-9)


def test_closest_approach_moving_apart_is_now():
    d, t = closest_approach(3.0, 4.0, 1.0, 0.0)
    assert t == 0.0 and math.isclose(d, 5.0)


def test_speed_trend():
    assert speed_trend([1.0, 1.0, 1.3]) == "speeding up"
    assert speed_trend([1.2, 1.0, 0.9]) == "slowing down"
    assert speed_trend([1.0, 1.05]) == "steady"


def test_validate_a0_and_a3():
    assert validate({"decision": "LEFT"}, A0_SCHEMA)
    assert not validate({"decision": "BACK"}, A0_SCHEMA)
    assert not validate(None, A0_SCHEMA)
    ok = {"decision": "RIGHT", "hold_s": 3.0, "drop_if": ["target_stops"]}
    assert validate(ok, A3_SCHEMA)
    assert not validate({**ok, "drop_if": ["made_up_condition"]}, A3_SCHEMA)
    assert not validate({**ok, "hold_s": 0}, A3_SCHEMA)


def test_waypoint_sides_facing_plus_x():
    lx, ly, _ = decision_to_waypoint("LEFT", 0, 0, 0.0, 3.0, 0.8)
    rx, ry, _ = decision_to_waypoint("RIGHT", 0, 0, 0.0, 3.0, 0.8)
    sx, sy, _ = decision_to_waypoint("STRAIGHT", 0, 0, 0.0, 3.0, 0.8)
    assert math.isclose(lx, 3.0) and math.isclose(ly, 0.8)
    assert math.isclose(rx, 3.0) and math.isclose(ry, -0.8)
    assert math.isclose(sx, 3.0) and math.isclose(sy, 0.0)


def test_nearest_and_prompt():
    people = [Person(1, 8.0, 0.0, -1.0, 0.0), Person(2, 3.0, 0.5, -1.0, 0.0), Person(3, -2.0, 0.0, 1.0, 0.0)]
    p = nearest(people, radius_m=10.0)
    assert p.pid == 2
    text = a0_prompt(p)
    assert "to your left" in text and "walking toward you" in text and "LEFT, RIGHT or STRAIGHT" in text


def test_waypoint_ignores_heading_and_stays_in_lanes():
    # Nov 22 run: robot turned during recovery; old code put the waypoint at y = -2.07, in the wall.
    for yaw in (0.0, 0.6, -0.6, math.pi / 2):
        lx, ly, lyaw = decision_to_waypoint("LEFT", 2.0, 0.3, yaw, 3.0, 0.8)
        rx, ry, _ = decision_to_waypoint("RIGHT", 2.0, 0.3, yaw, 3.0, 0.8)
        sx, sy, _ = decision_to_waypoint("STRAIGHT", 2.0, 0.3, yaw, 3.0, 0.8)
        assert (lx, ly, lyaw) == (5.0, 0.8, 0.0)
        assert (rx, ry) == (5.0, -0.8)
        assert (sx, sy) == (5.0, 0.3)


def test_waypoint_capped_at_goal():
    wx, wy, _ = decision_to_waypoint("RIGHT", 16.5, 0.0, 0.0, 3.0, 0.8, x_max=18.0)
    assert (wx, wy) == (18.0, -0.8)


def test_no_lane_change_near_goal():
    assert lane_change_allowed(10.0, 18.0, 1.5)
    assert lane_change_allowed(16.5, 18.0, 1.5)
    assert not lane_change_allowed(17.0, 18.0, 1.5)
    assert not lane_change_allowed(18.0, 18.0, 1.5)  # the Nov 22 case: waypoint capped at the goal
