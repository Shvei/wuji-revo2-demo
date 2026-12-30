"""离线检查双手 launch 的参数和话题隔离，不连接设备。"""

from pathlib import Path
import runpy
from unittest.mock import Mock

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription

LAUNCH_DIR = Path(__file__).resolve().parents[1] / "launch"
DUAL = runpy.run_path(str(LAUNCH_DIR / "dual_teleop.launch.py"))


def launch_context(**overrides):
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for action in DUAL["generate_launch_description"]().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context


def test_dual_defaults_match_hardware_setup():
    context = launch_context()
    assert context.launch_configurations["left_serial_number"] == "WG1JA01B9T8D2013"
    assert context.launch_configurations["right_serial_number"] == "WG1KA06260812544"
    assert context.launch_configurations["left_can_channel"] == "canfl"
    assert context.launch_configurations["right_can_channel"] == "canfr"
    assert context.launch_configurations["source"] == "glove"
    assert context.launch_configurations["hardware"] == "true"
    assert context.launch_configurations["auto_enable"] == "true"
    assert context.launch_configurations["arm_model"] == "nero"
    assert context.launch_configurations["firmware"] == "default"
    assert context.launch_configurations["hand_transport"] == "classic"


def test_dual_live_forwards_default_device_bindings():
    context = launch_context()
    groups = DUAL["launch_hands"](context)
    expected = [
        ("left", "WG1JA01B9T8D2013", "canfl"),
        ("right", "WG1KA06260812544", "canfr"),
    ]
    assert len(groups) == len(expected)
    for group, (side, serial_number, can_channel) in zip(groups, expected):
        include, = [action for action in group.get_sub_entities()
                    if isinstance(action, IncludeLaunchDescription)]
        arguments = dict(include.launch_arguments)
        assert arguments["side"] == side
        assert arguments["serial_number"] == serial_number
        assert arguments["can_channel"] == can_channel
        assert arguments["source"] == "glove"
        assert arguments["hardware"] == "true"
        assert arguments["auto_enable"] == "true"
        assert arguments["arm_model"] == "nero"
        assert arguments["firmware"] == "default"
        assert arguments["hand_transport"] == "classic"
        assert arguments["home_on_start"] == "false"


@pytest.mark.parametrize("source", ["mock", "glove"])
def test_dual_preview_can_explicitly_disable_hardware(source):
    context = launch_context(source=source, hardware="false")
    groups = DUAL["launch_hands"](context)
    assert len(groups) == 2
    for group in groups:
        include, = [action for action in group.get_sub_entities()
                    if isinstance(action, IncludeLaunchDescription)]
        arguments = dict(include.launch_arguments)
        assert arguments["source"] == source
        assert arguments["hardware"] == "false"
        assert arguments["auto_enable"] == "false"
        assert arguments["home_on_start"] == "false"


def test_dual_empty_serial_overrides_allow_hand_side_discovery():
    context = launch_context(
        source="glove", left_serial_number="", right_serial_number="",
    )
    groups = DUAL["launch_hands"](context)
    assert len(groups) == 2
    for group in groups:
        include, = [action for action in group.get_sub_entities()
                    if isinstance(action, IncludeLaunchDescription)]
        assert dict(include.launch_arguments)["serial_number"] == ""


def test_dual_live_uses_matching_glove_and_can_for_each_side(monkeypatch):
    context = launch_context(
        source="glove", hardware="true", arm_model="nero", firmware="default",
        control_mode="speed", home_on_start="true",
        left_can_channel="vcan0", left_serial_number="test-left-sn", left_config="left.yaml",
        right_can_channel="vcan1", right_serial_number="test-right-sn", right_config="right.yaml",
    )
    groups = DUAL["launch_hands"](context)
    assert len(groups) == 2
    build_nodes = runpy.run_path(str(LAUNCH_DIR / "teleop.launch.py"))["build_nodes"]
    node = Mock()
    monkeypatch.setitem(build_nodes.__globals__, "Node", node)

    for group, side, can in zip(groups, ("left", "right"), ("vcan0", "vcan1")):
        include, = [action for action in group.get_sub_entities()
                    if isinstance(action, IncludeLaunchDescription)]
        side_context = LaunchContext()
        side_context.launch_configurations.update(
            dict(include.launch_arguments), rviz="false", active_channel="all", max_units_per_s="",
        )

        glove_group, _, _ = build_nodes(side_context)
        glove, = [action for action in glove_group.get_sub_entities()
                  if isinstance(action, IncludeLaunchDescription)]
        glove_args = dict(glove.launch_arguments)
        assert glove_args["hand_side"] == side
        assert glove_args["namespace"] == f"/glove/{side}"
        assert glove_args["serial_number"] == f"test-{side}-sn"

        retarget, bridge = [call.kwargs for call in node.call_args_list]
        assert retarget["namespace"] == bridge["namespace"] == f"/revo2_demo/live/{side}"
        assert retarget["remappings"] == [
            ("hand_skeleton", f"/glove/{side}/hand_skeleton"),
            ("joint_angles", f"/glove/{side}/joint_angles"),
        ]
        assert retarget["parameters"] == bridge["parameters"][:2] == [f"{side}.yaml", {"side": side}]
        assert bridge["parameters"][-1]["can_channel"] == can
        assert bridge["parameters"][-1]["home_on_start"] is False
        assert bridge["parameters"][-1]["auto_enable"] is True
        assert bridge["parameters"][-1]["hand_transport"] == "classic"
        assert "prefix" not in bridge
        assert "wrist_slave_id" not in bridge["parameters"][-1]
        assert "wrist_master_id" not in bridge["parameters"][-1]
        node.reset_mock()


@pytest.mark.parametrize(("overrides", "message"), [
    ({"source": "mock"}, "requires source:=glove"),
    ({"arm_model": ""}, "requires arm_model and firmware"),
    ({"right_can_channel": ""}, "two distinct CAN interfaces"),
    ({"right_can_channel": " vcan0 "}, "two distinct CAN interfaces"),
    ({"right_serial_number": "test-left-sn"}, "serial_number must be different"),
    ({"right_serial_number": "YOUR_GLOVE_SN"}, "Use real glove serial numbers"),
])
def test_dual_live_rejects_incomplete_or_conflicting_bindings(overrides, message):
    valid = dict(source="glove", hardware="true", arm_model="nero", firmware="default",
                 left_can_channel="vcan0", right_can_channel="vcan1",
                 left_serial_number="test-left-sn", right_serial_number="test-right-sn")
    context = launch_context(**{**valid, **overrides})
    with pytest.raises(ValueError, match=message):
        DUAL["launch_hands"](context)


def test_dual_explicit_classic_option_remains_compatible():
    context = launch_context(hand_transport="classic")
    groups = DUAL["launch_hands"](context)
    for group in groups:
        include, = [action for action in group.get_sub_entities()
                    if isinstance(action, IncludeLaunchDescription)]
        arguments = dict(include.launch_arguments)
        assert arguments["hand_transport"] == "classic"
        assert "wrist_slave_id" not in arguments
        assert "wrist_master_id" not in arguments
        assert "revo2_python" not in arguments


def test_dual_auto_enable_can_be_explicitly_disabled():
    context = launch_context(auto_enable="false")
    groups = DUAL["launch_hands"](context)
    for group in groups:
        include, = [action for action in group.get_sub_entities()
                    if isinstance(action, IncludeLaunchDescription)]
        assert dict(include.launch_arguments)["auto_enable"] == "false"
