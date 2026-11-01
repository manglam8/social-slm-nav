"""Mocked entry-point lifecycle tests; no ROS graph, signals, or workers run."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from conftest import ExternalShutdownException


def assert_cleaned(state, constructed=True):
    state.cleanup.assert_called_once_with()
    state.uninstall.assert_called_once_with()
    state.module.rclpy.shutdown.assert_not_called()
    assert not state.context.active
    if constructed:
        state.node.prepare_shutdown.assert_called_once_with()
        state.node.destroy_node.assert_called_once_with()
        assert state.events[-3:] == ["destroy", "try_shutdown", "uninstall"]
    else:
        state.node.prepare_shutdown.assert_not_called()
        state.node.destroy_node.assert_not_called()
        assert state.events[-2:] == ["try_shutdown", "uninstall"]


def test_normal_spin_return(lifecycle):
    state = lifecycle
    assert state.module.main() is None
    assert state.events == ["init", "construct", "spin", "prepare", "destroy",
                            "try_shutdown", "uninstall"]
    state.module.rclpy.init.assert_called_once_with()
    state.module.rclpy.spin.assert_called_once_with(state.node)
    assert state.context.shutdown_count == 1
    assert_cleaned(state)


@pytest.mark.parametrize("exception", [KeyboardInterrupt, ExternalShutdownException])
@pytest.mark.parametrize("already_shutdown", [False, True])
def test_interrupts_exit_gracefully(lifecycle, exception, already_shutdown):
    state = lifecycle

    def spin(node):
        state.events.append("spin")
        if already_shutdown:
            state.context.active = False
            state.context.shutdown_count += 1  # Simulated ROS signal-handler shutdown.
        raise exception()

    state.module.rclpy.spin.side_effect = spin
    assert state.module.main() is None
    assert state.context.shutdown_count == 1
    assert_cleaned(state)


def test_spin_returns_after_external_context_shutdown(lifecycle):
    state = lifecycle

    def spin(node):
        state.context.active = False
        state.context.shutdown_count += 1

    state.module.rclpy.spin.side_effect = spin
    state.module.main()
    assert state.context.shutdown_count == 1
    assert_cleaned(state)


def test_constructor_failure_still_cleans_context(lifecycle):
    state = lifecycle
    error = ValueError("invalid node configuration")
    state.constructor.side_effect = error
    with pytest.raises(ValueError) as caught:
        state.module.main()
    assert caught.value is error
    state.module.rclpy.spin.assert_not_called()
    assert_cleaned(state, constructed=False)


@pytest.mark.parametrize("exception", [KeyboardInterrupt, ExternalShutdownException])
def test_constructor_interruption_is_graceful(lifecycle, exception):
    state = lifecycle
    state.constructor.side_effect = exception()
    assert state.module.main() is None
    state.module.rclpy.spin.assert_not_called()
    assert_cleaned(state, constructed=False)


def test_node_destruction_failure_still_cleans_context(lifecycle):
    state = lifecycle
    error = RuntimeError("destroy failed")

    def destroy():
        state.events.append("destroy")
        raise error

    state.node.destroy_node.side_effect = destroy
    with pytest.raises(RuntimeError) as caught:
        state.module.main()
    assert caught.value is error
    assert_cleaned(state)


def test_unrelated_spin_exception_propagates(lifecycle):
    state = lifecycle
    error = RuntimeError("unexpected callback error")
    state.module.rclpy.spin.side_effect = error
    with pytest.raises(RuntimeError) as caught:
        state.module.main()
    assert caught.value is error
    assert_cleaned(state)


def test_context_cleanup_failure_still_uninstalls_handlers(lifecycle):
    state = lifecycle
    error = RuntimeError("unexpected context cleanup error")
    state.cleanup.side_effect = error
    with pytest.raises(RuntimeError) as caught:
        state.module.main()
    assert caught.value is error
    state.node.destroy_node.assert_called_once_with()
    state.cleanup.assert_called_once_with()
    state.uninstall.assert_called_once_with()


def test_signal_cleanup_error_is_not_hidden(lifecycle):
    state = lifecycle
    error = RuntimeError("unexpected handler cleanup error")
    state.uninstall.side_effect = error
    with pytest.raises(RuntimeError) as caught:
        state.module.main()
    assert caught.value is error
    state.cleanup.assert_called_once_with()
    state.uninstall.assert_called_once_with()


def test_worker_cannot_destroy_its_own_node(lifecycle):
    state = lifecycle
    state.node.prepare_shutdown.return_value = False
    state.node.prepare_shutdown.side_effect = None
    with pytest.raises(RuntimeError, match="inference worker"):
        state.module.main()
    state.node.destroy_node.assert_not_called()
    state.cleanup.assert_called_once_with()
    state.uninstall.assert_called_once_with()


def test_worker_cleanup_error_still_cleans_context(lifecycle):
    state = lifecycle
    error = RuntimeError("unexpected join failure")
    state.node.prepare_shutdown.side_effect = error
    with pytest.raises(RuntimeError) as caught:
        state.module.main()
    assert caught.value is error
    state.node.destroy_node.assert_not_called()
    state.cleanup.assert_called_once_with()
    state.uninstall.assert_called_once_with()
