"""AGX selection and actual DDS mock preview, never a hardware connection."""

import json
import os
from pathlib import Path
import runpy
import signal
import subprocess
import time
from unittest.mock import Mock

import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[3]
LAUNCH = ROOT / "src/wuji_revo2_bringup/launch/teleop.launch.py"


def context(**changes):
    values = dict(source="mock", side="right", hardware="false", serial_number="",
                  arm_model="", firmware="", can_channel="", home_on_start="false",
                  rviz="false", revo2_rviz="false", glove_ns="glove", control_mode="",
                  max_units_per_s="", thumb_mode="", active_channel="all", config="original.yaml")
    values.update(changes)
    ctx = LaunchContext()
    ctx.launch_configurations.update(values)
    return ctx


@pytest.mark.parametrize("backend", [None, "current", "agx"])
def test_backend_selection_changes_only_retarget_node(monkeypatch, backend):
    build = runpy.run_path(str(LAUNCH))["build_nodes"]
    nodes = Mock()
    monkeypatch.setitem(build.__globals__, "Node", nodes)
    monkeypatch.setitem(build.__globals__, "get_package_share_directory", lambda name: str(ROOT / "install" / name / "share" / name))
    changes = {} if backend is None else {"retarget_backend": backend}
    if backend == "agx":
        changes["agx_python"] = "/usr/bin/python3"
    build(context(**changes))
    retarget, = [call.kwargs for call in nodes.call_args_list if call.kwargs["name"] == "retarget"]
    assert retarget["namespace"] == "/revo2_demo/preview/right"
    if backend == "agx":
        assert retarget["package"] == "wuji_revo2_agx_retarget"
        assert retarget["executable"] == "agx_retarget"
        assert retarget["remappings"] == [("hand_skeleton", "/wuji_revo2_mock/right/hand_skeleton")]
        assert retarget["prefix"] == "/usr/bin/python3"
    else:
        assert retarget["package"] == "wuji_revo2_retarget"
        assert retarget["parameters"] == ["original.yaml", {"side": "right"}]
        assert "prefix" not in retarget
    assert not any(call.kwargs["name"] == "bridge" for call in nodes.call_args_list)
    mock, = [call.kwargs for call in nodes.call_args_list if call.kwargs["name"] == "mock_glove"]
    assert "prefix" not in mock


def test_agx_keeps_bridge_control_calibration_and_manual_enable(monkeypatch):
    build = runpy.run_path(str(LAUNCH))["build_nodes"]
    nodes = Mock()
    monkeypatch.setitem(build.__globals__, "Node", nodes)
    monkeypatch.setitem(build.__globals__, "get_package_share_directory", lambda name: str(ROOT / "install" / name / "share" / name))
    build(context(source="glove", hardware="true", serial_number="actual-test-sn",
                  arm_model="piper", firmware="default", can_channel="vcan-test",
                  control_mode="speed", retarget_backend="agx", agx_python="/usr/bin/python3"))
    bridge, = [call.kwargs for call in nodes.call_args_list if call.kwargs["name"] == "bridge"]
    assert bridge["parameters"][0] == "original.yaml"
    assert bridge["parameters"][-1]["control_mode"] == "speed"
    assert bridge["parameters"][-1]["home_on_start"] is False
    assert "prefix" not in bridge
    assert all(not any(name.startswith("agx_") for name in layer) for layer in bridge["parameters"] if isinstance(layer, dict))


def test_agx_hardware_without_serial_number_uses_side_discovery(monkeypatch):
    build = runpy.run_path(str(LAUNCH))["build_nodes"]
    nodes = Mock()
    monkeypatch.setitem(build.__globals__, "Node", nodes)
    monkeypatch.setitem(build.__globals__, "get_package_share_directory", lambda name: str(ROOT / "install" / name / "share" / name))
    build(context(source="glove", hardware="true", serial_number="",
                  arm_model="piper", firmware="default", can_channel="vcan-test",
                  control_mode="speed", retarget_backend="agx", agx_python="/usr/bin/python3"))
    bridge, = [call.kwargs for call in nodes.call_args_list if call.kwargs["name"] == "bridge"]
    assert bridge["parameters"][-1]["allow_hardware"] is True


@pytest.mark.parametrize("backend,package,filename", [
    ("current", "wuji_revo2_bringup", "demo.yaml"),
    ("agx", "wuji_revo2_agx_retarget", "revo2_control.yaml"),
])
def test_backend_defaults_isolate_config_and_keep_its_two_nodes_in_sync(monkeypatch, backend, package, filename):
    # Node construction is mocked even with hardware=true: no device is opened.
    build = runpy.run_path(str(LAUNCH))["build_nodes"]
    nodes = Mock()
    monkeypatch.setitem(build.__globals__, "Node", nodes)
    monkeypatch.setitem(build.__globals__, "get_package_share_directory",
                        lambda name: str(ROOT / "install" / name / "share" / name))
    build(context(source="glove", hardware="true", arm_model="nero", firmware="default", can_channel="offline",
                  config="", retarget_backend=backend, agx_python="/usr/bin/python3"))
    expected = str(ROOT / "install" / package / "share" / package / "config" / filename)
    for name in ("retarget", "bridge"):
        selected, = [call.kwargs for call in nodes.call_args_list if call.kwargs["name"] == name]
        assert selected["parameters"][0] == expected
    bridge, = [call.kwargs for call in nodes.call_args_list if call.kwargs["name"] == "bridge"]
    assert bridge["parameters"][-1]["home_on_start"] is False


def test_config_argument_does_not_pin_both_backends_to_original_yaml():
    generate = runpy.run_path(str(LAUNCH))["generate_launch_description"]
    declaration, = [a for a in generate().entities if getattr(a, "name", None) == "config"]
    assert ''.join(x.perform(LaunchContext()) for x in declaration.default_value) == ''


@pytest.mark.parametrize("changes", [
    {"retarget_backend": "unknown"},
    {"retarget_backend": "agx", "thumb_mode": "joint_thumb"},
    {"retarget_backend": "agx", "agx_python": "python3"},
    {"retarget_backend": "agx", "agx_python": "/missing/python"},
    {"retarget_backend": "agx", "hardware": "true"},
])
def test_invalid_combinations_rejected_without_launching(changes, monkeypatch):
    build = runpy.run_path(str(LAUNCH))["build_nodes"]
    monkeypatch.setitem(build.__globals__, "get_package_share_directory", lambda name: str(ROOT / "install" / name / "share" / name))
    with pytest.raises(ValueError):
        build(context(**changes))


@pytest.mark.parametrize("side", ["right", "left"])
def test_real_agx_mock_pipeline_over_dds_has_targets_and_no_bridge(tmp_path, monkeypatch, side):
    python = Path(os.environ.get("WUJI_AGX_PYTHON", str(ROOT / ".venv-agx/bin/python")))
    if not python.is_file():
        pytest.skip("Optional AGX Python environment is not installed")
    get_package_share_directory("wuji_revo2_agx_retarget")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(130 + os.getpid() % 60))
    rclpy.init(args=[])
    listener = Node("agx_mock_test_listener")
    targets, diagnostics = [], []
    ns = f"/revo2_demo/preview/{side}/"
    listener.create_subscription(JointState, ns + "target_joint_states", targets.append, 10)
    listener.create_subscription(String, ns + "retarget_diagnostics", diagnostics.append, 10)
    with (tmp_path / "agx-launch.log").open("w+") as log:
        child = subprocess.Popen(
            ["ros2", "launch", "wuji_revo2_bringup", "teleop.launch.py", "source:=mock",
             f"side:={side}", "retarget_backend:=agx", f"agx_python:={python}"],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline and len(targets) < 35 and child.poll() is None:
                rclpy.spin_once(listener, timeout_sec=.1)
            log.flush()
            log.seek(0)
            output = log.read()
            assert len(targets) >= 10, output
            assert diagnostics, output
            assert "Retarget backend: agx" in output
            assert "revo2_bridge" not in output and "wuji_glove_driver" not in output
            values = np.asarray([target.position for target in targets])
            assert values.shape[1] == 6 and np.isfinite(values).all()
            assert np.max(np.ptp(values, axis=0)) > .01
            stamps = [target.header.stamp.sec * 10**9 + target.header.stamp.nanosec for target in targets]
            assert all(a < b for a, b in zip(stamps, stamps[1:]))
            diagnostic = json.loads(diagnostics[-1].data)
            assert diagnostic["backend"] == "agx"
            assert diagnostic["pipeline_ms"] < 300
            assert set(diagnostic["pinch"]["pairs"]) == {"index", "middle", "ring", "pinky"}
            capture = tmp_path / f"pinch-{side}.json"
            inspector = subprocess.run(
                [str(ROOT / "scripts/inspect_agx_pinch.sh"), "--side", side,
                 "--namespace", ns.rstrip("/"), "--seconds", "2", "--output", str(capture)],
                capture_output=True, text=True, timeout=10,
            )
            assert inspector.returncode == 0, inspector.stdout + inspector.stderr
            report = json.loads(capture.read_text())
            assert report["summary"]["pair_samples"] > 0
            assert report["summary"]["bridge_samples"] == 0  # mock preview never starts a bridge
            assert report["summary"]["pd_filtered_following_error"]["index_finger"]["samples"] == 0
        finally:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
            listener.destroy_node()
            rclpy.try_shutdown()
