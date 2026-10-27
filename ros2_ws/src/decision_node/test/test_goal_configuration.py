"""Required corridor coordinates: declared NOT_SET parameters and startup cleanup."""
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest



@pytest.fixture
def configured(node_module, monkeypatch):
    module, overrides, declarations = node_module, {}, {}
    cls = module.A0Node

    def declare(self, name, value=None, descriptor=None):
        # Humble declaration semantics: explicit overrides take precedence;
        # a dynamic declaration with no override/value returns NOT_SET/None.
        if name in ("goal_x", "goal_y"):
            assert value is None and descriptor.dynamic_typing is True
        effective = overrides[name] if name in overrides else value
        kind = {type(None): "NOT_SET", bool: "BOOL", int: "INTEGER",
                float: "DOUBLE", str: "STRING"}[type(effective)]
        parameter = NS(value=effective, type_=kind)
        declarations[name] = parameter
        return parameter

    monkeypatch.setattr(cls, "declare_parameter", declare, raising=False)
    for name in ("create_subscription", "create_publisher", "create_timer", "destroy_node"):
        monkeypatch.setattr(cls, name, Mock(), raising=False)
    module.ask = Mock()
    return NS(module=module, cls=cls, overrides=overrides, declarations=declarations)


def assert_no_work(state):
    state.cls.create_subscription.assert_not_called()
    state.cls.create_publisher.assert_not_called()
    state.cls.create_timer.assert_not_called()
    state.module.ActionClient.assert_not_called()
    state.module.ask.assert_not_called()


@pytest.mark.parametrize("overrides, missing", [({}, "goal_x"),
    ({"goal_x": 0}, "goal_y"), ({"goal_y": 0.0}, "goal_x")])
def test_missing_or_partial_goals_fail_before_entities(configured, overrides, missing):
    state = configured
    state.overrides.update(overrides)
    with pytest.raises(ValueError, match=missing + " is required"):
        state.cls()
    assert state.declarations[missing].type_ == "NOT_SET"
    state.cls.destroy_node.assert_called_once_with()
    assert_no_work(state)


@pytest.mark.parametrize("name", ["goal_x", "goal_y"])
@pytest.mark.parametrize("value", [True, False, "0", "1.5", float("nan"),
                                   float("inf"), -float("inf")])
def test_invalid_coordinate_is_parameter_specific(configured, name, value):
    state = configured
    state.overrides.update(goal_x=0.0, goal_y=0.0)
    state.overrides[name] = value
    with pytest.raises(ValueError, match=name + " must be a finite numeric coordinate"):
        state.cls()
    state.cls.destroy_node.assert_called_once_with()
    assert_no_work(state)


@pytest.mark.parametrize("x, y", [(0, 0), (0.0, 0.0), (-2, 3.5), (1.5, -4)])
def test_explicit_numeric_coordinates_include_zero(configured, x, y):
    state = configured
    state.overrides.update(goal_x=x, goal_y=y)
    node = state.cls()
    assert node.goal_x == x and node.goal_y == y
    assert type(node.goal_x) is float and type(node.goal_y) is float
    assert all(state.declarations[name].type_ in ("INTEGER", "DOUBLE")
               for name in ("goal_x", "goal_y"))
    state.cls.destroy_node.assert_not_called()
    assert state.cls.create_subscription.call_count == 1
    state.module.ActionClient.assert_called_once()
    state.cls.create_timer.assert_called_once()


@pytest.mark.parametrize("overrides, error", [({}, "goal_x is required"),
    ({"goal_x": 0}, "goal_y is required"),
    ({"goal_x": 0, "goal_y": True}, "goal_y must be a finite numeric coordinate")])
def test_invalid_goal_constructor_cleans_node_and_ros_context(configured, request, overrides, error):
    state = configured
    state.overrides.update(overrides)
    shutdown = request.getfixturevalue("lifecycle")
    shutdown.constructor.side_effect = state.cls
    with pytest.raises(ValueError, match=error):
        state.module.main()
    state.cls.destroy_node.assert_called_once_with()
    state.module.rclpy.spin.assert_not_called()
    shutdown.cleanup.assert_called_once_with()
    shutdown.uninstall.assert_called_once_with()
    assert not shutdown.context.active
    assert_no_work(state)


@pytest.mark.parametrize("frame", ["odom", "base_link", "", " map", "/map"])
def test_goal_frame_must_equal_map_before_entities(configured, frame):
    state = configured
    state.overrides.update(goal_frame=frame, goal_x=0.0, goal_y=0.0)
    with pytest.raises(ValueError, match="goal_frame must equal map"):
        state.cls()
    state.cls.destroy_node.assert_called_once_with()
    state.module.Buffer.assert_not_called()
    state.module.TransformListener.assert_not_called()
    assert_no_work(state)
