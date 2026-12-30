import os
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.parameter import Parameter
from wuji_revo2_agx_retarget.retarget_node import AgxRetargetNode
from wuji_revo2_bringup.mock_glove import messages


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(130 + os.getpid() % 60))
    rclpy.init(args=[])
    engine = Mock()
    engine.solve.return_value = SimpleNamespace(positions=np.full(6, .2), diagnostics={"backend": "agx"})
    n = AgxRetargetNode(engine_factory=lambda *a, **k: engine)
    n.targets, n.preview, n.fault, n.diagnostics = Mock(), Mock(), Mock(), Mock()
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


def frame(node):
    return messages("right", node.get_clock().now().to_msg(), .8)[0]


def test_only_skeleton_is_needed_and_source_stamp_is_preserved(node):
    msg = frame(node)
    node.receive(msg)
    out = node.targets.publish.call_args.args[0]
    assert out.header.stamp == msg.header.stamp
    assert len(out.name) == len(out.position) == 6
    assert node.preview.publish.called and node.diagnostics.publish.called
    assert not node.fault.publish.called
    node.receive(msg)
    assert node.engine.solve.call_count == 1
    assert node.targets.publish.call_count == 1


@pytest.mark.parametrize("problem", ["side", "confidence", "nan", "missing", "old_stamp"])
def test_bad_frames_fail_closed(node, problem):
    msg = frame(node)
    if problem == "side":
        msg.header.frame_id = "l_wrist"
    elif problem == "confidence":
        msg.poses[0].confidence = 0.
    elif problem == "nan":
        msg.poses[2].pose.position.x = float("nan")
    elif problem == "missing":
        msg.poses.pop()
    else:
        msg.header.stamp.sec -= 1
    node.receive(msg)
    assert not node.targets.publish.called
    assert node.fault.publish.called and node.engine.reset.called
    assert not node.engine.solve.called


@pytest.mark.parametrize("problem", ["exception", "nonfinite", "range", "diagnostic"])
def test_solver_failure_never_publishes_a_target(node, problem):
    if problem == "exception":
        node.engine.solve.side_effect = RuntimeError("solver failed")
    elif problem == "nonfinite":
        node.engine.solve.return_value.positions[0] = np.nan
    elif problem == "range":
        node.engine.solve.return_value.positions[0] = 4.
    else:
        node.engine.solve.return_value.diagnostics["bad"] = float("nan")
    node.receive(frame(node))
    assert not node.targets.publish.called
    assert node.fault.publish.called


def test_deadline_is_checked_after_solve(node, monkeypatch):
    values = iter([0., .31])
    monkeypatch.setattr("wuji_revo2_agx_retarget.retarget_node.time.monotonic", lambda: next(values))
    node.receive(frame(node))
    assert node.engine.solve.called
    assert not node.targets.publish.called and node.fault.publish.called


def test_stream_timeout_is_reported_once_and_duplicates_do_not_refresh_it(node, monkeypatch):
    now = [0.]
    monkeypatch.setattr("wuji_revo2_agx_retarget.retarget_node.time.monotonic", lambda: now[0])
    msg = frame(node)
    node.receive(msg)
    now[0] = .2
    node.receive(msg)
    assert node.last_received == 0.
    now[0] = .31
    node.check_timeout()
    node.check_timeout()
    assert node.fault.publish.call_count == 1
    assert node.last_received is None
    assert node.targets.publish.call_count == 1


def test_shared_calibration_is_used_by_preview(monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(130 + os.getpid() % 60))
    rclpy.init(args=[])
    engine = Mock()
    from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS
    engine.solve.return_value = SimpleNamespace(positions=np.asarray(LIMITS), diagnostics={})
    n = AgxRetargetNode(engine_factory=lambda *a, **k: engine,
                        parameter_overrides=[Parameter("closed_cmd", value=[30.] * 6)])
    try:
        n.targets, n.preview = Mock(), Mock()
        n.receive(frame(n))
        assert list(n.preview.publish.call_args.args[0].data) == [30] * 6
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
