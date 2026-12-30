"""左右手四指方向、独立标定和模拟输入的离线回归测试。"""

import json
import os
from unittest.mock import Mock

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from ament_index_python.packages import get_package_share_path
from builtin_interfaces.msg import Time
from wuji_revo2_bringup.mock_glove import messages
from wuji_revo2_retarget.retarget_node import RetargetNode
from wuji_revo2_retarget.wuji_input import FINGERS


@pytest.fixture
def make_node(monkeypatch):
    # 使用独立 DDS 域，测试不会连接实际手套或灵巧手。
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(130 + os.getpid() % 60))
    nodes = []

    def make(side, *, params_file=None, **parameters):
        args = ["--ros-args"]
        if params_file is not None:
            args.extend(["--params-file", str(params_file)])
        args.extend(["-p", "side:=" + side])
        for name, value in parameters.items():
            args.extend(["-p", name + ":=" + json.dumps(value)])
        rclpy.init(args=args)
        node = RetargetNode()
        nodes.append(node)
        node.targets, node.preview, node.fault = Mock(), Mock(), Mock()
        return node

    try:
        yield make
    finally:
        for node in nodes:
            node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize("side, sign", [("left", -1.0), ("right", 1.0)])
def test_default_four_finger_signs_follow_hand_side(make_node, side, sign):
    node = make_node(side)
    assert list(node.get_parameter("four_angle_signs").value) == [sign] * 12
    np.testing.assert_array_equal(node.adapter.angle_signs, np.full((4, 3), sign))
    np.testing.assert_array_equal(node.adapter.angle_zeros, np.zeros((4, 3)))


@pytest.mark.parametrize("side, sign", [("left", -1.0), ("right", 1.0)])
@pytest.mark.parametrize("thumb_mode", ["joint_thumb", "revo2_legacy", "revo3_thumb"])
def test_mirrored_flexion_produces_positive_targets_and_preserves_thumb(make_node, side, sign, thumb_mode):
    node = make_node(side, thumb_mode=thumb_mode)
    skeleton, angles = messages(side, node.get_clock().now().to_msg(), 1.0)
    raw_thumb = list(angles.fingers[0].angles)
    for finger in angles.fingers[1:]:
        finger.angles = [sign * 0.6, -0.25, sign * 0.8, sign * 0.4]
    sample = node.adapter.angles(
        1, angles.header.frame_id, FINGERS,
        [finger.angles for finger in angles.fingers], [0.95] * 5,
    )
    assert sample.thumb_angles_rad == tuple(raw_thumb)
    node.receive("angles", angles)
    node.receive("skeleton", skeleton)
    assert node.targets.publish.call_count == 1
    assert not node.fault.publish.called
    target = node.targets.publish.call_args.args[0]
    np.testing.assert_allclose(target.position[2:], [0.64] * 4, atol=1e-12)


@pytest.mark.parametrize("side, sign", [("left", -1.0), ("right", 1.0)])
def test_extension_is_not_changed_to_flexion_by_absolute_value(make_node, side, sign):
    node = make_node(side)
    skeleton, angles = messages(side, node.get_clock().now().to_msg(), 1.0)
    for finger in angles.fingers[1:]:
        finger.angles = [-sign * 0.6, 0.0, -sign * 0.8, -sign * 0.4]
    node.receive("skeleton", skeleton)
    node.receive("angles", angles)
    target = node.targets.publish.call_args.args[0]
    np.testing.assert_array_equal(target.position[2:], [0.0] * 4)
    assert not node.fault.publish.called


@pytest.mark.parametrize("side", ["left", "right"])
def test_explicit_per_joint_signs_override_side_defaults(make_node, side):
    signs = [1.0, -1.0, 1.0, -1.0, 1.0, -1.0,
             1.0, 1.0, -1.0, -1.0, -1.0, 1.0]
    config = get_package_share_path("wuji_revo2_bringup") / "config" / "demo.yaml"
    node = make_node(side, params_file=config, four_angle_signs=signs)
    assert list(node.get_parameter("four_angle_signs").value) == signs
    np.testing.assert_array_equal(node.adapter.angle_signs, np.array(signs).reshape(4, 3))


@pytest.mark.parametrize("side, sign", [("left", -1.0), ("right", 1.0)])
def test_raw_zero_offsets_are_applied_before_side_sign(make_node, side, sign):
    node = make_node(side, four_zero_rad=[sign * 0.1] * 12)
    skeleton, angles = messages(side, node.get_clock().now().to_msg(), 1.0)
    for finger in angles.fingers[1:]:
        finger.angles = [sign * 0.4, 0.0, sign * 0.6, sign * 0.8]
    node.receive("angles", angles)
    node.receive("skeleton", skeleton)
    target = node.targets.publish.call_args.args[0]
    np.testing.assert_allclose(target.position[2:], [0.43] * 4, atol=1e-12)
    assert not node.fault.publish.called


def test_mock_four_finger_angles_are_mirrored_but_thumb_is_unchanged():
    _, left = messages("left", Time(sec=1), 1.0)
    _, right = messages("right", Time(sec=1), 1.0)
    assert list(left.fingers[0].angles) == list(right.fingers[0].angles)
    for left_finger, right_finger in zip(left.fingers[1:], right.fingers[1:]):
        np.testing.assert_allclose(left_finger.angles, -np.array(right_finger.angles))


@pytest.mark.parametrize("side, raw, expected", [
    ("left", [[-1.0632, -0.2688, -0.0087, -0.0087],
              [-0.6457, -0.2499, -0.6752, -0.0087],
              [-0.3317, -0.0483, -0.8187, -0.0087],
              [0.1376, 0.3331, -1.1568, -0.0803]], [37, 38, 31, 28]),
    ("right", [[0.6130, -0.2621, 0.4470, 0.1838],
               [0.4849, -0.2607, 0.3132, 0.2233],
               [0.3766, 0.0007, 0.0744, 0.4394],
               [0.2827, 0.2762, 0.0087, 0.8741]], [33, 26, 19, 19]),
])
def test_passive_hardware_sample_replay_only_changes_left_targets(make_node, side, raw, expected):
    # 固定回放 2026-12-24 的只读采样，不访问 CAN，也不发布实际控制命令。
    node = make_node(side, closed_cmd=[100.0] * 6)
    skeleton, angles = messages(side, node.get_clock().now().to_msg(), 1.0)
    for finger, values in zip(angles.fingers[1:], raw):
        finger.angles = values
    node.receive("skeleton", skeleton)
    node.receive("angles", angles)
    assert list(node.preview.publish.call_args.args[0].data)[2:] == expected
    assert not node.fault.publish.called


@pytest.mark.parametrize("side, sign", [("left", -1.0), ("right", 1.0)])
def test_real_demo_yaml_does_not_override_hand_side_defaults(make_node, side, sign):
    # 加载启动实际使用的 YAML，防止公共参数覆盖代码中的左右手默认方向。
    config = get_package_share_path("wuji_revo2_bringup") / "config" / "demo.yaml"
    node = make_node(side, params_file=config)
    assert list(node.get_parameter("four_angle_signs").value) == [sign] * 12
    skeleton, angles = messages(side, node.get_clock().now().to_msg(), 1.0)
    node.receive("angles", angles)
    node.receive("skeleton", skeleton)
    assert node.targets.publish.call_count == 1
    assert not node.fault.publish.called
    assert all(value > 0.0 for value in node.targets.publish.call_args.args[0].position[2:])
