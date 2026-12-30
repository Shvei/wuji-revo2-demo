"""Run the installed launch over DDS and verify fail-closed input validation."""

import os
import runpy
import signal
import subprocess
import time
from unittest.mock import Mock

import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_share_path
from geometry_msgs.msg import TransformStamped
from launch import LaunchContext
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from revo2_command_model.revo2_joints import joint_names_for_side
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32MultiArray
from wuji_revo2_bringup.mock_glove import messages
from wuji_revo2_retarget.retarget_node import RetargetNode


@pytest.fixture
def isolated_ros(monkeypatch):
    # These tests have no real input/output path, even if a robot is on the LAN.
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", str(130 + os.getpid() % 60))
    rclpy.init(args=[])
    try:
        yield
    finally:
        rclpy.try_shutdown()


@pytest.mark.parametrize("thumb_mode", ["joint_thumb", "revo2_legacy", "revo3_thumb"])
def test_mock_launch_all_six_axes_and_no_driver(isolated_ros, tmp_path, thumb_mode):
    # Exercise a known position envelope, independent of the operator's demo.yaml.
    config = tmp_path / 'mock_position_range.yaml'
    other_mode = 'revo2_legacy' if thumb_mode == 'joint_thumb' else 'joint_thumb'
    config.write_text('/**:\n  ros__parameters:\n    closed_cmd: [30.0, 30.0, 30.0, 30.0, 30.0, 30.0]\n'
                      f'    thumb_mode: {other_mode}\n')
    node = Node("demo_test_listener")
    targets, previews, wrists = [], [], []
    ns = "/revo2_demo/preview/right/"
    node.create_subscription(JointState, ns + "target_joint_states", targets.append, 5)
    node.create_subscription(Int32MultiArray, ns + "preview_position", previews.append, 5)
    node.create_subscription(TransformStamped, '/wuji_revo2_mock/right/wrist_transform',
                             wrists.append, qos_profile_sensor_data)
    with (tmp_path / "launch.log").open("w+") as log:
        child = subprocess.Popen(
            ["ros2", "launch", "wuji_revo2_bringup", "teleop.launch.py", f"config:={config}",
             f"thumb_mode:={thumb_mode}"],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            end = time.monotonic() + 12
            while time.monotonic() < end and child.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.1)
                if len(previews) >= 15 and np.all(
                    np.ptp([list(p.data) for p in previews], axis=0) > 0
                ):
                    break
            log.flush()
            log.seek(0)
            output = log.read()
            assert targets and len(previews) >= 15, output
            actual_mode = "revo2_legacy" if thumb_mode == "revo3_thumb" else thumb_mode
            assert f"Thumb control mode: {actual_mode} (Revo2:" in output
            assert wrists and all(t.child_frame_id == 'r_wrist' for t in wrists)
            assert np.ptp([t.transform.rotation.y for t in wrists]) > 0.01
            assert np.all(np.ptp([list(p.data) for p in previews], axis=0) > 0), output
            assert tuple(targets[-1].name) == joint_names_for_side("right")
            assert len(targets[-1].position) == 6 and targets[-1].header.stamp.sec > 0
            assert all(0 <= v <= 30 for p in previews for v in p.data)
            names = node.get_node_names()
            assert (
                "mock_glove" in names and "bridge" not in names and "wuji_glove_driver" not in names
            )
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)  # launch forwards a single SIGINT to its nodes
                try:
                    child.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
            node.destroy_node()


def test_mock_cannot_enable_hardware():
    proc = subprocess.run(
        ["ros2", "launch", "wuji_revo2_bringup", "teleop.launch.py", "hardware:=true"],
        capture_output=True,
        text=True,
        timeout=8,
    )
    assert proc.returncode != 0 and "hardware requires source:=glove" in proc.stdout + proc.stderr


def test_preview_refuses_startup_motion():
    proc = subprocess.run(
        ['ros2', 'launch', 'wuji_revo2_bringup', 'teleop.launch.py', 'home_on_start:=true'],
        capture_output=True, text=True, timeout=8,
    )
    assert proc.returncode != 0 and 'home_on_start requires hardware:=true' in proc.stdout + proc.stderr


@pytest.mark.parametrize('hardware', ['true', 'false'])
def test_example_serial_rejected_before_launching(hardware):
    # Build the launch actions only. Never execute them or open the SDK/CAN in this test.
    share = get_package_share_path('wuji_revo2_bringup')
    build_nodes = runpy.run_path(str(share / 'launch' / 'teleop.launch.py'))['build_nodes']
    ctx = LaunchContext()
    ctx.launch_configurations.update(source='glove', side='right', serial_number='YOUR_GLOVE_SN',
                                     hardware=hardware, arm_model='nero', firmware='default',
                                     can_channel='can0', active_channel='index_finger', rviz='false',
                                     config=str(share / 'config' / 'demo.yaml'), glove_ns='glove')
    with pytest.raises(ValueError, match='YOUR_GLOVE_SN is an example'):
        build_nodes(ctx)


@pytest.mark.parametrize('mode,speed,hardware,expected', [
    ('', '', True, {}), ('', '25', True, {'max_units_per_s': 25.0}),
    ('speed', '22.5', True, {'control_mode': 'speed', 'max_units_per_s': 22.5}),
    ('position', '', True, {'control_mode': 'position'}),
    ('', 'nan', True, None), ('', '0', True, None), ('', '101', True, None),
    ('', 'fast', True, None), ('', '25', False, None),
    ('speed', '', False, None), ('invalid', '', True, None),
])
def test_hardware_mode_and_rate_overrides(mode, speed, hardware, expected, monkeypatch):
    # Inspect launch wiring only. No launch action is executed.
    share = get_package_share_path('wuji_revo2_bringup')
    build = runpy.run_path(str(share / 'launch' / 'teleop.launch.py'))['build_nodes']
    ctx = LaunchContext()
    ctx.launch_configurations.update(source='glove', side='right', serial_number='offline-fixture',
                                     hardware=str(hardware).lower(), arm_model='nero', firmware='default',
                                     can_channel='offline', active_channel='index_finger', rviz='false',
                                     home_on_start='false', config='operator.yaml', glove_ns='glove',
                                     control_mode=mode, max_units_per_s=speed)
    actions = Mock()
    monkeypatch.setitem(build.__globals__, 'Node', actions)
    if expected is None:
        with pytest.raises(ValueError, match='control_mode' if mode else 'max_units_per_s'):
            build(ctx)
        actions.assert_not_called()
        return
    build(ctx)
    params, = (c.kwargs['parameters'] for c in actions.call_args_list if c.kwargs['name'] == 'bridge')
    assert params[0] == 'operator.yaml'
    assert {k: v for k, v in params[-1].items() if k in ('max_units_per_s', 'control_mode')} == expected
    if 'max_units_per_s' in expected:
        assert type(params[-1]['max_units_per_s']) is float  # ROS parameter must be a double


def test_pairing_side_and_invalid_angle_never_produce_target(isolated_ros):
    node = RetargetNode()
    try:
        node.targets, node.fault = Mock(), Mock()
        sk, a = messages("right", node.get_clock().now().to_msg(), 0.5)
        node.receive("angles", a)
        assert not node.targets.publish.called
        node.receive("skeleton", sk)
        assert node.targets.publish.call_count == 1
        assert node.targets.publish.call_args.args[0].header.stamp == a.header.stamp
        node.receive("skeleton", sk)
        node.receive("angles", a)
        assert node.targets.publish.call_count == 1
        sk, a = messages("right", node.get_clock().now().to_msg(), 0.5)
        a.header.stamp = type(a.header.stamp)(
            sec=a.header.stamp.sec, nanosec=a.header.stamp.nanosec ^ 1
        )
        node.receive("angles", a)
        node.receive("skeleton", sk)
        assert node.targets.publish.call_count == 1
        sk, a = messages("left", node.get_clock().now().to_msg(), 0.5)
        node.receive("skeleton", sk)
        node.receive("angles", a)
        assert node.fault.publish.called and node.targets.publish.call_count == 1
        sk, a = messages("right", node.get_clock().now().to_msg(), 0.5)
        a.fingers[3].angles[0] = float("nan")
        node.receive("skeleton", sk)
        node.receive("angles", a)
        assert node.targets.publish.call_count == 1
    finally:
        node.destroy_node()


def test_live_input_calibration_only_affects_new_complete_pairs(isolated_ros):
    from rclpy.parameter import Parameter
    node = RetargetNode()
    try:
        node.targets, node.fault = Mock(), Mock()
        def frame():
            return messages('right', node.get_clock().now().to_msg(), 2.0)

        sk, a = frame()
        node.receive('angles', a)
        node.receive('skeleton', sk)
        assert node.targets.publish.call_args.args[0].position[2] > 0
        sk, a = frame()
        node.receive('angles', a)  # cached with the old sign convention
        assert node.set_parameters_atomically([Parameter('four_angle_signs', value=[-1.]*3+[1.]*9)]).successful
        node.receive('skeleton', sk)
        assert node.targets.publish.call_count == 1 and not node.fault.publish.called
        sk, a = frame()
        node.receive('angles', a)
        node.receive('skeleton', sk)
        assert node.targets.publish.call_count == 2 and node.targets.publish.call_args.args[0].position[2] == 0

        result = node.set_parameters_atomically([Parameter('min_confidence', value=.99),
                                                 Parameter('position_offset_m', value=[0., 0.])])
        assert not result.successful and node.get_parameter('min_confidence').value == .1
        assert node.set_parameters([Parameter('min_confidence', value=.99)])[0].successful
        sk, _ = frame()  # simulated glove publishes confidence .95
        node.receive('skeleton', sk)
        assert node.fault.publish.called and node.targets.publish.call_count == 2
    finally:
        node.destroy_node()


@pytest.mark.parametrize("legacy_mode", ["revo2_legacy", "revo3_thumb"])
def test_live_thumb_mapping_updates_only_on_complete_pair_and_keeps_four_history(isolated_ros, legacy_mode):
    from rclpy.parameter import Parameter
    node = RetargetNode()
    try:
        node.targets, node.fault = Mock(), Mock()
        assert node.get_parameter('thumb_mode').value == 'joint_thumb'
        assert node.describe_parameter('thumb_meta_axis').integer_range[0].to_value == 2
        def frame():
            return messages('right', node.get_clock().now().to_msg(), 1.0)
        sk, a = frame()
        node.receive('angles', a)
        node.receive('skeleton', sk)
        original = list(node.targets.publish.call_args.args[0].position)
        history = node.engine.filter.previous.copy()
        # An invalid atomic edit changes neither committed values nor engine state.
        result = node.set_parameters_atomically([
            Parameter('thumb_prox_mcp_weight', value=.9), Parameter('thumb_prox_range_deg', value=0.)])
        assert not result.successful
        assert node.get_parameter('thumb_prox_mcp_weight').value == .6
        np.testing.assert_array_equal(node.engine.filter.previous, history)
        sk, a = frame()
        node.receive('angles', a)
        assert node.set_parameters([Parameter('thumb_mcp_scale', value=.2)])[0].successful
        assert node.engine.thumb_mapping.thumb_mcp_scale == 1.  # not adopted in set callback
        node.receive('skeleton', sk)
        updated = list(node.targets.publish.call_args.args[0].position)
        assert node.engine.thumb_mapping.thumb_mcp_scale == .2
        assert updated[0] < original[0]
        np.testing.assert_array_equal(updated[2:], original[2:])
        assert not node.fault.publish.called
        assert node.set_parameters([Parameter('thumb_mode', value=legacy_mode)])[0].successful
        sk, a = frame()
        node.receive('angles', a)
        node.receive('skeleton', sk)
        legacy = list(node.targets.publish.call_args.args[0].position)
        np.testing.assert_array_equal(legacy[2:], original[2:])
        assert node.engine.thumb_mapping.thumb_mode == 'revo2_legacy'
        history = node.engine.filter.previous.copy()
        assert not node.set_parameters([Parameter('thumb_mode', value='unknown')])[0].successful
        assert node.get_parameter('thumb_mode').value == legacy_mode
        np.testing.assert_array_equal(node.engine.filter.previous, history)
        assert node.set_parameters([Parameter('thumb_mode', value='joint_thumb')])[0].successful
        sk, a = frame()
        node.receive('angles', a)
        node.receive('skeleton', sk)
        returned = list(node.targets.publish.call_args.args[0].position)
        assert node.engine.thumb_mapping.thumb_mode == 'joint_thumb'
        assert returned[0] != legacy[0]
        np.testing.assert_array_equal(returned[2:], original[2:])
        assert not node.fault.publish.called
    finally:
        node.destroy_node()


@pytest.mark.parametrize('source,hardware', [('mock', False), ('topics', False), ('glove', False), ('glove', True)])
@pytest.mark.parametrize('thumb_mode', ['', 'joint_thumb', 'revo2_legacy', 'revo3_thumb', 'unknown'])
def test_thumb_launch_switch_only_overrides_retarget_and_keeps_bridge_speed(source, hardware, thumb_mode, monkeypatch):
    # Construct mocked launch actions only, even for hardware=True. Never execute
    # them, instantiate a backend, open an SDK device or send a CAN command.
    share = get_package_share_path('wuji_revo2_bringup')
    build = runpy.run_path(str(share / 'launch' / 'teleop.launch.py'))['build_nodes']
    ctx = LaunchContext()
    ctx.launch_configurations.update(source=source, side='right', serial_number='offline-fixture',
        hardware=str(hardware).lower(), arm_model='nero', firmware='default', can_channel='offline',
        active_channel='all', rviz='false', home_on_start='false', config='operator.yaml', glove_ns='glove',
        control_mode='speed' if hardware else '', max_units_per_s='', thumb_mode=thumb_mode)
    actions = Mock()
    monkeypatch.setitem(build.__globals__, 'Node', actions)
    if thumb_mode == 'unknown':
        with pytest.raises(ValueError, match='thumb_mode'):
            build(ctx)
        actions.assert_not_called()
        return
    build(ctx)
    retarget, = (c.kwargs['parameters'] for c in actions.call_args_list if c.kwargs['name'] == 'retarget')
    assert retarget[0] == 'operator.yaml'
    explicit_values = {k: v for layer in retarget if isinstance(layer, dict) for k, v in layer.items()}
    assert explicit_values == ({'side': 'right', 'thumb_mode': thumb_mode} if thumb_mode else {'side': 'right'})
    bridges = [c.kwargs['parameters'] for c in actions.call_args_list if c.kwargs['name'] == 'bridge']
    assert len(bridges) == int(hardware)
    if hardware:
        assert bridges[0][-1]['control_mode'] == 'speed'
        assert all('thumb_mode' not in layer for layer in bridges[0] if isinstance(layer, dict))
        assert bridges[0][-1]['active_channel'] == 'all'


def test_thumb_launch_argument_is_optional_and_declares_both_algorithms():
    share = get_package_share_path('wuji_revo2_bringup')
    generate = runpy.run_path(str(share / 'launch' / 'teleop.launch.py'))['generate_launch_description']
    declarations = [a for a in generate().entities if getattr(a, 'name', None) == 'thumb_mode']
    declaration, = declarations
    assert declaration.choices == ['', 'joint_thumb', 'revo2_legacy', 'revo3_thumb']
    assert ''.join(x.perform(LaunchContext()) for x in declaration.default_value) == ''
