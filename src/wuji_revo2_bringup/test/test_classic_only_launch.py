"""检查 classic 默认启动和已删除参数，不执行任何启动动作。"""

from pathlib import Path
import runpy
from unittest.mock import Mock

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

LAUNCH_DIR = Path(__file__).resolve().parents[1] / "launch"
SINGLE = runpy.run_path(str(LAUNCH_DIR / "teleop.launch.py"))
DUAL = runpy.run_path(str(LAUNCH_DIR / "dual_teleop.launch.py"))


def make_context(module, **overrides):
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for action in module["generate_launch_description"]().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context


@pytest.mark.parametrize("module, auto_enable", [(SINGLE, "false"), (DUAL, "true")])
def test_launch_only_declares_classic_and_preserves_auto_enable_defaults(module, auto_enable):
    declarations = {action.name: action for action in module["generate_launch_description"]().entities
                    if isinstance(action, DeclareLaunchArgument)}
    context = make_context(module)
    assert context.launch_configurations["hand_transport"] == "classic"
    assert context.launch_configurations["auto_enable"] == auto_enable
    assert list(declarations["hand_transport"].choices) == ["classic"]
    retired = {"wrist_slave_id", "left_wrist_slave_id", "right_wrist_slave_id",
               "wrist_master_id", "revo2_python"}
    assert retired.isdisjoint(declarations)


@pytest.mark.parametrize("side", ["left", "right"])
def test_default_live_classic_bridge_has_no_sdk_python_prefix(monkeypatch, side):
    nodes = Mock()
    monkeypatch.setitem(SINGLE["build_nodes"].__globals__, "Node", nodes)
    context = make_context(SINGLE, source="glove", hardware="true", side=side,
                           arm_model="nero", firmware="default", can_channel="offline")
    SINGLE["build_nodes"](context)
    bridge, = [call.kwargs for call in nodes.call_args_list if call.kwargs["name"] == "bridge"]
    assert "prefix" not in bridge
    parameters = bridge["parameters"][-1]
    assert parameters["hand_transport"] == "classic"
    assert "wrist_slave_id" not in parameters and "wrist_master_id" not in parameters
    assert parameters["home_on_start"] is False


@pytest.mark.parametrize("transport", ["wrist", "canfd", "unknown"])
def test_single_launch_refuses_other_transports_before_node_creation(monkeypatch, transport):
    nodes = Mock()
    monkeypatch.setitem(SINGLE["build_nodes"].__globals__, "Node", nodes)
    context = make_context(SINGLE)
    context.launch_configurations["hand_transport"] = transport
    with pytest.raises(ValueError, match="Only classic"):
        SINGLE["build_nodes"](context)
    nodes.assert_not_called()


def test_dual_launch_refuses_removed_transport_before_building_groups():
    context = make_context(DUAL)
    context.launch_configurations["hand_transport"] = "wrist"
    with pytest.raises(ValueError, match="Only classic"):
        DUAL["launch_hands"](context)
