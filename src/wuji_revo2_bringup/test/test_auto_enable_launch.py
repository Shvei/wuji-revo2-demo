"""只构造启动动作，检查自动使能参数和离线预览保护。"""

from pathlib import Path
import runpy
from unittest.mock import Mock

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

LAUNCH = runpy.run_path(str(Path(__file__).resolve().parents[1] / "launch" / "teleop.launch.py"))


def context(**overrides):
    result = LaunchContext()
    result.launch_configurations.update(overrides)
    for action in LAUNCH["generate_launch_description"]().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(result)
    return result


def test_single_hand_keeps_manual_enable_default():
    assert context().launch_configurations["auto_enable"] == "false"


@pytest.mark.parametrize("auto_enable", ["true", "false"])
@pytest.mark.parametrize("side", ["left", "right"])
def test_live_bridge_gets_typed_auto_enable_override(monkeypatch, auto_enable, side):
    nodes = Mock()
    monkeypatch.setitem(LAUNCH["build_nodes"].__globals__, "Node", nodes)
    args = context(source="glove", hardware="true", side=side, auto_enable=auto_enable,
                   arm_model="nero", firmware="default", can_channel="offline",
                   serial_number="offline-fixture", hand_transport="classic")
    LAUNCH["build_nodes"](args)
    bridge, = [call.kwargs for call in nodes.call_args_list if call.kwargs["name"] == "bridge"]
    parameters = bridge["parameters"][-1]
    assert parameters["auto_enable"] is (auto_enable == "true")
    assert parameters["home_on_start"] is False


@pytest.mark.parametrize("source", ["mock", "glove", "topics"])
def test_auto_enable_requires_real_hardware_pipeline(monkeypatch, source):
    nodes = Mock()
    monkeypatch.setitem(LAUNCH["build_nodes"].__globals__, "Node", nodes)
    with pytest.raises(ValueError, match="auto_enable requires hardware:=true"):
        LAUNCH["build_nodes"](context(source=source, hardware="false", auto_enable="true"))
    nodes.assert_not_called()


def test_invalid_auto_enable_value_is_rejected_before_nodes(monkeypatch):
    nodes = Mock()
    monkeypatch.setitem(LAUNCH["build_nodes"].__globals__, "Node", nodes)
    args = context()
    args.launch_configurations["auto_enable"] = "yes"
    with pytest.raises(ValueError, match="auto_enable must be true or false"):
        LAUNCH["build_nodes"](args)
    nodes.assert_not_called()
