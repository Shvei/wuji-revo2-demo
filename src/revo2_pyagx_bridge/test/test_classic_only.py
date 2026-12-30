"""固定 classic 后端，并保证旧 classic 调用和工厂注入仍兼容。"""

import importlib.util
import inspect
from unittest.mock import Mock

import pytest
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from revo2_pyagx_bridge import backend
from revo2_pyagx_bridge.backend import Hand
from revo2_pyagx_bridge.bridge_node import Bridge


@pytest.mark.parametrize("side", ["left", "right"])
def test_hand_always_uses_classic_backend(monkeypatch, side):
    factory = Mock()
    monkeypatch.setattr(backend, "PyAgxArmBackend", factory)
    hand = Hand(side, "nero", "default", "offline", hand_transport="classic")
    factory.assert_called_once_with("nero", "default", "offline")
    assert hand.backend is factory.return_value


def test_classic_factory_injection_remains_compatible(monkeypatch):
    hardware = Mock()
    injected = Mock()
    monkeypatch.setattr(backend, "PyAgxArmBackend", hardware)
    hand = Hand("left", "nero", "default", "offline", factory=injected)
    injected.assert_called_once_with("nero", "default", "offline")
    hardware.assert_not_called()
    assert hand.backend is injected.return_value


@pytest.mark.parametrize("transport", ["wrist", "canfd", "unknown"])
def test_removed_transport_is_rejected_before_any_backend(monkeypatch, transport):
    hardware, injected = Mock(), Mock()
    monkeypatch.setattr(backend, "PyAgxArmBackend", hardware)
    with pytest.raises(ValueError, match="Only classic"):
        Hand("left", "nero", "default", "offline", factory=injected, hand_transport=transport)
    hardware.assert_not_called()
    injected.assert_not_called()


def test_hand_no_longer_exposes_tunnel_address_settings():
    parameters = inspect.signature(Hand).parameters
    assert "wrist_slave_id" not in parameters
    assert "wrist_master_id" not in parameters
    assert parameters["hand_transport"].default == "classic"


@pytest.mark.parametrize("module", ["wrist_backend", "wrist_tunnel"])
def test_removed_backend_modules_are_not_importable(module):
    assert importlib.util.find_spec("revo2_pyagx_bridge." + module) is None


@pytest.mark.parametrize("transport", ["wrist", "canfd"])
def test_bridge_rejects_removed_transport_before_creating_hardware(transport):
    rclpy.init(args=[])
    node = Bridge.__new__(Bridge)
    factory = Mock()
    try:
        with pytest.raises(ValueError, match="Only classic"):
            Bridge.__init__(node, hand_factory=factory, parameter_overrides=[
                Parameter("allow_hardware", value=True),
                Parameter("hand_transport", value=transport),
            ])
        factory.assert_not_called()
    finally:
        # 初始化失败时没有硬件对象，只清理已构造的 ROS 基类。
        Node.destroy_node(node)
        rclpy.try_shutdown()
