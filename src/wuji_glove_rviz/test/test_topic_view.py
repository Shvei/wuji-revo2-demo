"""Exercise the standalone attach launch without a display, glove, or CAN."""
import os
import signal
import subprocess
import time
from contextlib import ExitStack

import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray
from wuji_msgs.msg import HandJointAngles, TrackedPoseArray

from test_adapter import sample


@pytest.mark.parametrize('side,mode', [('left', 'sdk'), ('right', 'sdk'), ('right', 'fixed')])
def test_attach_to_custom_namespace(side, mode, monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(141 + os.getpid() % 45))
    src = '/test_input'
    view = src + '/view_' + side
    angles, skeleton = sample(side)
    with ExitStack() as stack:
        rclpy.init(args=[]); stack.callback(rclpy.try_shutdown)
        probe = Node('viewer_test'); stack.callback(probe.destroy_node)
        a = probe.create_publisher(HandJointAngles, src+'/joint_angles', qos_profile_sensor_data)
        s = probe.create_publisher(TrackedPoseArray, src+'/hand_skeleton', qos_profile_sensor_data)
        p = probe.create_publisher(TransformStamped, src+'/wrist_transform', qos_profile_sensor_data)
        states, markers, frames, roots = [], [], set(), []
        wrist = side[0]+'_wrist'
        pose = TransformStamped(child_frame_id=wrist)
        pose.header.frame_id = 'waist'
        pose.transform.rotation.w = 1.
        def capture(msg):
            frames.update(t.child_frame_id for t in msg.transforms)
            roots.extend(t for t in msg.transforms if t.child_frame_id == wrist)
        probe.create_subscription(JointState, view+'/joint_states', states.append, 1)
        probe.create_subscription(MarkerArray, view+'/skeleton_markers', markers.append, 1)
        probe.create_subscription(TFMessage, view+'/tf', capture, 10)
        path = tmp_path/'launch.log'
        with path.open('w') as log:
            proc = subprocess.Popen(['ros2', 'launch', 'wuji_glove_rviz', 'glove_view.launch.py',
                                    'gui:=false', 'glove_ns:='+src, 'side:='+side, 'pose_mode:='+mode], stdout=log,
                                    stderr=subprocess.STDOUT, start_new_session=True)
            try:
                end = time.monotonic()+9
                while time.monotonic()<end and proc.poll() is None:
                    angles.header.stamp = skeleton.header.stamp = probe.get_clock().now().to_msg()
                    a.publish(angles); s.publish(skeleton)
                    rclpy.spin_once(probe, timeout_sec=.05)
                    if states and markers and side[0]+'_thumb_proximal' in frames:
                        break
                    time.sleep(.01)
                assert states and len(states[-1].position) == 21, path.read_text()
                assert markers and len(markers[-1].markers[0].points) == 21
                assert side[0]+'_thumb_proximal' in frames
                assert not roots, 'no fake transform before a wrist sample'
                if mode == 'sdk':
                    for y,w in ((0.,1.), (.6,.8)):
                        pose.transform.rotation.y, pose.transform.rotation.w = y,w
                        end = time.monotonic()+3
                        while time.monotonic()<end:
                            pose.header.stamp = probe.get_clock().now().to_msg()
                            p.publish(pose)
                            rclpy.spin_once(probe, timeout_sec=.05)
                            if roots and roots[-1].transform.rotation.y == pytest.approx(y):
                                break
                        assert roots and roots[-1].header.frame_id == 'glove_world', path.read_text()
                        assert roots[-1].transform.rotation.y == pytest.approx(y)
                else:
                    assert p.get_subscription_count() == 0
                assert not {'wuji_glove_driver','bridge','retarget'} & set(probe.get_node_names())
                assert not probe.get_publishers_info_by_topic('/tf')
            finally:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                    try: proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGKILL); proc.wait()
