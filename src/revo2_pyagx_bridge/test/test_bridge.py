from types import SimpleNamespace

import numpy as np
import pytest
from revo2_command_model.contract import Mapping
from revo2_command_model.revo2_joints import (
    REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS,
)
from revo2_command_model.revo2_joints import (
    joint_names_for_side,
)
from revo2_pyagx_bridge.backend import Hand
from revo2_pyagx_bridge.control import Gate


def setup_gate():
    t = [1.0]
    m = Mapping([0] * 6, LIMITS, [0] * 6, [30] * 6)
    gate = Gate("right", m, 20.0, monotonic=lambda: t[0], wall=lambda: int(t[0] * 1e9))

    def feed():
        gate.receive(joint_names_for_side("right"), LIMITS, int(t[0] * 1e9))

    return t, gate, feed


def test_activation_ramp_replay_and_feedback_range():
    t, gate, feed = setup_gate()
    assert gate.step() is None
    with pytest.raises(ValueError):
        gate.enable([0] * 6)
    feed()
    with pytest.raises(ValueError):
        gate.enable([45] * 6)
    gate.enable([12] * 6)
    assert gate.step() is None
    t[0] += 0.05
    feed()
    assert gate.step() == [13] * 6 and gate.step() is None
    with pytest.raises(ValueError):
        feed()  # duplicate timestamp latches off
    assert not gate.armed


def test_timeout_does_not_resume_on_recovery_even_if_timer_was_delayed():
    t, gate, feed = setup_gate()
    feed()
    gate.enable([5] * 6)
    t[0] += 0.31
    with pytest.raises(ValueError):
        feed()
    t[0] += 0.05
    feed()
    assert gate.step() is None and not gate.armed
    gate.enable([5] * 6)
    t[0] += 0.31
    with pytest.raises(ValueError):
        gate.step()
    assert not gate.armed


def test_post_enable_target_excludes_an_already_received_future_stamp():
    t, gate, feed = setup_gate()
    # A source clock 20 ms ahead is within the input timestamp tolerance.
    gate.receive(gate.names, LIMITS, int(1.02e9))
    gate.enable([5] * 6)
    assert gate.active_target() is None
    t[0] += 0.05
    feed()
    np.testing.assert_array_equal(gate.active_target(), [30.] * 6)


@pytest.mark.parametrize(
    "field,bad",
    [
        ("side", "left"),
        ("states", [0, 2, 0, 0, 0, 0]),
        ("positions", [float("nan")] * 6),
        ("currents", [float("nan")] * 6),
        ("currents", [0] * 5),
    ],
)
def test_feedback_faults(field, bad):
    fb = SimpleNamespace(side="right", positions=[0] * 6, states=[0] * 6, currents=[0] * 6)
    hand = Hand(
        "right", "nero", "default", "unused", factory=lambda *_: SimpleNamespace(poll=lambda _: fb)
    )
    np.testing.assert_equal(hand.feedback(), [0] * 6)
    setattr(fb, field, bad)
    with pytest.raises(ValueError):
        hand.feedback()


def test_motor_status_reports_all_faulted_channels_and_keeps_failing_closed():
    fb = SimpleNamespace(side='right', positions=(0,)*6, currents=(0,)*6,
                         states=(0, 1, 2, 0, 255, 0))
    hand = Hand('right', 'nero', 'default', 'unused',
                factory=lambda *_: SimpleNamespace(poll=lambda _: fb))
    with pytest.raises(ValueError) as err:
        hand.feedback()
    assert str(err.value) == 'Revo2 motor state fault: index_finger=2 (stalled), ring_finger=255 (unknown)'
    fb.states = (0,)*5
    with pytest.raises(ValueError, match='expected 6 channels, got 5'):
        hand.feedback()
    fb.states = (0, 1, 1, 0, 0, 1)
    np.testing.assert_equal(hand.feedback(), [0]*6)


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('settings', [{}, {'max_abs_current_sdk': 1},
                                     {'max_abs_current_sdk': 150}, {'max_abs_current_sdk': 0}])
def test_all_signed_sdk_currents_are_observation_only(side, settings):
    fb = SimpleNamespace(side=side, positions=[0]*6, states=[0]*6, currents=[0]*6)
    hand = Hand(side, 'nero', 'default', 'unused', **settings,
                factory=lambda *_: SimpleNamespace(poll=lambda _: fb))
    assert not hasattr(hand, 'max_abs_current_sdk')
    for current in range(-128, 128):
        fb.currents[:] = [current]*6
        np.testing.assert_equal(hand.feedback(), [0]*6)
        assert fb.currents == [current]*6  # no clipping or unit conversion


def test_ros_enable_and_feedback_loss_no_more_sends():
    import time

    import rclpy
    from rclpy.parameter import Parameter
    from revo2_pyagx_bridge.bridge_node import Bridge
    from sensor_msgs.msg import JointState
    from std_srvs.srv import SetBool

    sent = []
    fake = SimpleNamespace(feedback=lambda: np.array([6] * 6), send=sent.append, close=lambda: None)

    def make_hand(*args, **kwargs):
        assert len(args) == 4 and not kwargs  # no software current limit is forwarded
        return fake

    rclpy.init()
    node = None
    try:
        node = Bridge(
            hand_factory=make_hand,
            parameter_overrides=[Parameter("allow_hardware", value=True),
                                 Parameter("max_abs_current_sdk", value=22)],
        )
        assert node.describe_parameter('max_abs_current_sdk').read_only
        assert not node.set_parameters([Parameter('max_abs_current_sdk', value=24)])[0].successful

        def target():
            msg = JointState(name=list(joint_names_for_side("right")), position=list(LIMITS))
            msg.header.stamp = node.get_clock().now().to_msg()
            node.on_target(msg)

        req = SetBool.Request(data=True)
        assert not node.enable(req, SetBool.Response()).success
        target()
        node.tick()
        assert not sent
        assert node.enable(req, SetBool.Response()).success
        node.tick()
        assert not sent
        time.sleep(0.05)
        target()
        node.tick()
        assert sent == [[7] * 6]

        def missing():
            raise ValueError("feedback lost")

        fake.feedback = missing
        target()
        node.tick()
        assert not node.gate.armed and sent == [[7] * 6]
        target()
        node.tick()
        assert sent == [[7] * 6]
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def test_single_channel_holds_other_measured_positions():
    t = [1.0]
    gate = Gate(
        "left",
        Mapping([0] * 6, LIMITS, [0] * 6, [30] * 6),
        20.0,
        active_channel="index_finger",
        monotonic=lambda: t[0],
        wall=lambda: int(t[0] * 1e9),
    )
    gate.receive(joint_names_for_side("left"), LIMITS, int(1e9))
    gate.enable([1, 2, 3, 4, 5, 6])
    t[0] += 0.05
    gate.receive(joint_names_for_side("left"), LIMITS, int(t[0] * 1e9))
    assert gate.step() == [1, 2, 4, 4, 5, 6]
