"""Shared isolated ROS stubs and A0 node fixtures; no live services."""
import math
import importlib.util
from pathlib import Path
import sys
import threading
from types import ModuleType, SimpleNamespace
from types import SimpleNamespace as NS
from unittest.mock import Mock
import pytest
from decision_node.ollama_client import Reply


class HumbleParameterException(Exception):
    def __init__(self, error_msg, parameters, *args):
        super().__init__(f"{error_msg}: {parameters}")


class HumbleInvalidParameterTypeException(HumbleParameterException):
    def __init__(self, desired_parameter, expected_type, *args):
        Exception.__init__(self, f"{desired_parameter.name} expects {expected_type}", *args)


class HumbleInvalidParameterValueException(HumbleParameterException):
    def __init__(self, parameter, value, reason, *args):
        super().__init__(f"Invalid value {value}: {reason}", parameter, *args)


@pytest.fixture
def node_module(monkeypatch):
    """Load the real node code against isolated import stubs; restore on teardown."""
    exports = {
        "rclpy": {"time": NS(Time=Mock(return_value="latest"))},
        "rclpy.time": {"Time": Mock(return_value="latest")},
        "tf2_ros": {"TransformException": type("TransformException", (Exception,), {})},
        "tf2_ros.buffer": {"Buffer": Mock()},
        "tf2_ros.transform_listener": {"TransformListener": Mock()},
        "rcl_interfaces": {},
        "rcl_interfaces.msg": {"ParameterDescriptor": SimpleNamespace},
        "rclpy.action": {"ActionClient": Mock()},
        "rclpy.exceptions": {
            "InvalidParameterTypeException": HumbleInvalidParameterTypeException,
            "InvalidParameterValueException": HumbleInvalidParameterValueException,
        },
        "rclpy.node": {"Node": type("Node", (), {"__init__": lambda self, name: None})},
        "geometry_msgs": {}, "geometry_msgs.msg": {"PoseStamped": Mock(side_effect=lambda: SimpleNamespace(
            header=SimpleNamespace(frame_id="", stamp=None),
            pose=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                                 orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0))))},
        "nav2_msgs": {}, "nav2_msgs.action": {"NavigateThroughPoses": Mock()},
        "people_msgs": {}, "people_msgs.msg": {"People": Mock()},
        "std_msgs": {}, "std_msgs.msg": {"String": SimpleNamespace},
        "run_harness": {}, "run_harness.world_control": {"PausedWorld": Mock()},
    }
    for name, attributes in exports.items():
        stub = ModuleType(name)
        stub.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, stub)
    path = Path(__file__).resolve().parents[1] / "decision_node" / "a0_node.py"
    spec = importlib.util.spec_from_file_location("a0_under_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def robot_tf(x=0.0, y=0.0, yaw=0.0):
    return NS(header=NS(frame_id="map"), child_frame_id="base_link",
              transform=NS(translation=NS(x=x, y=y, z=0.0),
                           rotation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))))


def crowd(x=3.0, frame_id="map"):
    return NS(header=NS(frame_id=frame_id),
              people=[NS(position=NS(x=x, y=0.0), velocity=NS(x=-1.0, y=0.0))])


@pytest.fixture
def gate(node_module, monkeypatch):
    module = node_module
    node = module.A0Node.__new__(module.A0Node)
    node._state_lock = threading.Lock()
    node._stopping = threading.Event()
    node._worker = None
    node.goal_frame = "map"
    node.goal_x, node.goal_y = 10.0, 2.0  # Synthetic unit-test endpoint.
    node.people, node._people_frame = None, None
    node.tf_buffer = Mock()
    node.tf_buffer.lookup_transform.return_value = robot_tf()
    node.busy = False
    node._goal_attempted = False
    node.phase, node.interval_s = 2, 2.0
    node.radius_m = 10.0
    node.world, node.model, node.ollama_url = "world", "model", "http://unused"
    node.pub, node._send = Mock(), Mock(return_value="submitted")
    node.get_logger = Mock(return_value=Mock())
    node.get_clock = Mock(return_value=NS(now=lambda: NS(nanoseconds=0)))
    clock = NS(now=10.0)
    pending = []
    monkeypatch.setattr(module, "threading", NS(Thread=lambda **kw:
                        NS(start=lambda: pending.append(kw), is_alive=lambda: node.busy)))
    reply = Reply("model", "prompt", '{"decision":"LEFT"}', {"decision": "LEFT"},
                  True, 0.1, None, None, None)

    def infer(*args, **kwargs):
        assert not node._state_lock.locked()
        return reply

    monkeypatch.setattr(module, "ask", Mock(side_effect=infer))
    context = Mock(__enter__=Mock(return_value=NS(ok=True)),
                   __exit__=Mock(return_value=False))
    module.PausedWorld.return_value = context
    return module, node, clock, pending


@pytest.fixture
def dispatch(gate):
    module, node, clock, pending = gate
    node._send = module.A0Node._send.__get__(node)
    node.lookahead_m, node.offset_m = 3.0, 0.8
    node.nav = Mock()
    node.get_clock = Mock(return_value=NS(
        now=lambda: NS(nanoseconds=int(clock.now * 1e9), to_msg=lambda: "stamp")))
    node._on_people(crowd())

    def unlocked_wait(**kwargs):
        assert not node._state_lock.locked()
        return True

    def unlocked_submit(goal):
        assert not node._state_lock.locked()
        return NS(done=lambda: False, result=Mock())  # Still pending, not accepted.

    node.nav.wait_for_server.side_effect = unlocked_wait
    node.nav.send_goal_async.side_effect = unlocked_submit
    node.pub.publish.side_effect = lambda msg: assert_unlocked(node)
    return gate


def assert_unlocked(node):
    assert not node._state_lock.locked()



class ExternalShutdownException(Exception):
    """Test stand-in for the executor's external shutdown notification."""


@pytest.fixture
def lifecycle(node_module, monkeypatch):
    module = node_module
    events = []
    context = SimpleNamespace(active=True, shutdown_count=0)

    def try_shutdown():
        events.append("try_shutdown")
        # Model the installed Humble Context.try_shutdown() idempotency contract.
        if context.active:
            context.active = False
            context.shutdown_count += 1

    cleanup = Mock(side_effect=try_shutdown)
    uninstall = Mock(side_effect=lambda: events.append("uninstall"))
    for name, exports in {
        "rclpy.executors": {"ExternalShutdownException": ExternalShutdownException},
        "rclpy.utilities": {"try_shutdown": cleanup},
        "rclpy.signals": {"uninstall_signal_handlers": uninstall},
    }.items():
        stub = ModuleType(name)
        stub.__dict__.update(exports)
        monkeypatch.setitem(sys.modules, name, stub)
    node = SimpleNamespace(
        destroy_node=Mock(side_effect=lambda: events.append("destroy")),
        prepare_shutdown=Mock(side_effect=lambda: (events.append("prepare"), True)[1]))
    constructor = Mock(side_effect=lambda: (events.append("construct"), node)[1])
    monkeypatch.setattr(module, "A0Node", constructor)
    module.rclpy.init = Mock(side_effect=lambda: events.append("init"))
    module.rclpy.spin = Mock(side_effect=lambda actual: events.append("spin"))
    module.rclpy.shutdown = Mock(side_effect=AssertionError("unconditional shutdown forbidden"))
    return SimpleNamespace(module=module, events=events, context=context, node=node,
                           constructor=constructor, cleanup=cleanup, uninstall=uninstall)
