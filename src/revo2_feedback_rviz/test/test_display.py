"""Pure calibration/telemetry checks and a read-only ROS viewer; no SDK/CAN."""
import json
from unittest.mock import Mock

import numpy as np
import pytest
import rclpy
from builtin_interfaces.msg import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32MultiArray, String
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS, joint_names_for_side
from revo2_feedback_rviz.adapter import FeedbackView
from revo2_feedback_rviz.calibration import FeedbackCalibration
from revo2_feedback_rviz.dashboard import Dashboard
from revo2_feedback_rviz.model import load_description
import xml.etree.ElementTree as ET


def calibration():
    return FeedbackCalibration([0.]*6, [100.]*6, [0.]*6, LIMITS)


def test_feedback_is_not_normalized_to_demo_command_cap():
    np.testing.assert_allclose(calibration().convert([30]*6), np.asarray(LIMITS)*.3)
    np.testing.assert_allclose(calibration().convert([100]*6), LIMITS)
    reverse = FeedbackCalibration([100.]*6, [0.]*6, [0.]*6, LIMITS)
    np.testing.assert_allclose(reverse.convert([75]*6), np.asarray(LIMITS)*.25)


@pytest.mark.parametrize('bad', [[1]*5, [1]*7, [float('nan')]*6, [-1]*6, [101]*6, [0.5]*6])
def test_invalid_measured_feedback_is_not_a_fake_pose(bad):
    with pytest.raises(ValueError):
        calibration().convert(bad)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_bundled_model_has_all_six_measured_joints_and_original_mimics(side):
    root = ET.fromstring(load_description(side))
    joints = {j.get('name'): j for j in root.findall('joint')}
    for name, upper in zip(joint_names_for_side(side), LIMITS):
        assert joints[name].find('mimic') is None
        assert float(joints[name].find('limit').get('upper')) == upper
    for finger in ('thumb', 'index', 'middle', 'ring', 'pinky'):
        mimic = joints[f'{side}_{finger}_distal_joint'].find('mimic')
        assert mimic.get('joint') == f'{side}_{finger}_proximal_joint'
        assert float(mimic.get('multiplier')) == (1. if finger == 'thumb' else 1.155)


@pytest.fixture
def viewer():
    rclpy.init(args=[])
    node = FeedbackView()
    node.joints, node.markers, node.status, node.error = Mock(), Mock(), Mock(), Mock()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_no_synthetic_or_repeated_joint_feedback(viewer):
    viewer.check_feedback(); viewer.publish_dashboard()
    viewer.joints.publish.assert_not_called()
    viewer.on_feedback(Int32MultiArray(data=[0, 10, 20, 30, 40, 50]))
    state = viewer.joints.publish.call_args.args[0]
    assert list(state.name) == list(joint_names_for_side('right'))
    np.testing.assert_allclose(state.position, np.asarray(LIMITS)*[0,.1,.2,.3,.4,.5])
    assert state.header.stamp.sec > 0
    count = viewer.joints.publish.call_count
    viewer.last_received_ns -= 2_000_000_000
    viewer.check_feedback(); viewer.publish_dashboard()
    assert viewer.status.publish.call_args.args[0].data.startswith('STALE')
    assert viewer.joints.publish.call_count == count


def test_dashboard_distinguishes_model_error_from_true_filtered_pd_error(viewer):
    target = JointState(name=list(joint_names_for_side('right')), position=list(np.asarray(LIMITS)*.75))
    viewer.on_target(target)
    viewer.on_feedback(Int32MultiArray(data=[25]*6))
    np.testing.assert_allclose(viewer.error.publish.call_args.args[0].data, np.asarray(LIMITS)*.5)
    viewer.on_speed(Int32MultiArray(data=[0,0,48,0,0,0]))
    viewer.on_telemetry(String(data=json.dumps(dict(mode='speed', armed=True, pd_error_rad=[.1]*6,
                            currents_sdk=[-121]*6, motor_states=[1]*6, velocity_kp=10., velocity_kd=2.))))
    viewer.publish_dashboard()
    text='\n'.join(m.text for m in viewer.markers.publish.call_args.args[0].markers)
    assert 'PDerr=filtered control error' in text and 'ENABLED' in text and '-121' in text
    assert '+5.7' in text and 'Index' in text and 'Kp=10.0 Kd=2.0' in text
    assert all(m.scale.x > 0 for m in viewer.markers.publish.call_args.args[0].markers)
    assert 'NOT measured velocity' in text


def test_invalid_telemetry_does_not_change_valid_dashboard():
    d=Dashboard('right', .5)
    d.observe_telemetry('{"mode":"speed","pd_error_rad":[0,0,0,0,0,0]}', 10.)
    with pytest.raises(ValueError):
        d.observe_telemetry('{"pd_error_rad":[0]}', 11.)
    assert d.telemetry['mode'] == 'speed' and d.telemetry_at == 10.
    text='\n'.join(m.text for m in d.markers(11.,Time(sec=11)).markers)
    assert 'WAITING/STALE' in text and 'telemetry waiting' in text


def test_stamped_telemetry_displays_fault_feedback_once_without_restamping(viewer):
    now=viewer.get_clock().now().nanoseconds/1e9
    data=dict(positions_sdk=[40]*6,position_source_stamp=now-.05,
              motor_states=[2]*6,currents_sdk=[-121]*6,armed=False,fault='motor stalled')
    msg=String(data=json.dumps(data))
    viewer.on_telemetry(msg)
    assert viewer.telemetry_pose_enabled
    np.testing.assert_allclose(viewer.joints.publish.call_args.args[0].position,np.asarray(LIMITS)*.4)
    count=viewer.joints.publish.call_count
    viewer.on_telemetry(msg)
    viewer.on_feedback(Int32MultiArray(data=[90]*6))
    assert viewer.joints.publish.call_count==count
    data['position_source_stamp']+=.02
    data['positions_sdk']=[41]*6
    viewer.on_telemetry(String(data=json.dumps(data)))
    assert viewer.joints.publish.call_count==count+1
    np.testing.assert_allclose(viewer.joints.publish.call_args.args[0].position,np.asarray(LIMITS)*.41)
