"""Both URDFs, mimic TF and dashboard over isolated DDS; no device or GUI."""
import json
import os
import signal
import subprocess
import time
from contextlib import ExitStack

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Int32MultiArray, String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray
from wuji_msgs.msg import HandJointAngles, TrackedPoseArray
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS, joint_names_for_side
from wuji_revo2_bringup.mock_glove import messages


@pytest.mark.parametrize('side,mode', [('right','sdk'), ('left','sdk'), ('right','fixed')])
def test_combined_models_follow_feedback_not_target(side, mode, monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(170+os.getpid()%35))
    view, source, robot = '/isolated_view', '/isolated_glove', '/isolated_robot'
    states, gloves, dashboard, errors, status, frames = [], [], [], [], [], set()
    with ExitStack() as stack:
        rclpy.init(args=[]); stack.callback(rclpy.try_shutdown)
        node=Node('combined_view_probe'); stack.callback(node.destroy_node)
        feedback=node.create_publisher(Int32MultiArray,robot+'/bridge/feedback_position',1)
        target=node.create_publisher(JointState,robot+'/target_joint_states',1)
        speed=node.create_publisher(Int32MultiArray,robot+'/bridge/sent_speed',1)
        telemetry=node.create_publisher(String,robot+'/bridge/telemetry',1)
        a=node.create_publisher(HandJointAngles,source+'/joint_angles',qos_profile_sensor_data)
        s=node.create_publisher(TrackedPoseArray,source+'/hand_skeleton',qos_profile_sensor_data)
        w=node.create_publisher(TransformStamped,source+'/wrist_transform',qos_profile_sensor_data)
        node.create_subscription(JointState,view+'/revo2/joint_states',states.append,1)
        node.create_subscription(JointState,view+'/glove/joint_states',gloves.append,1)
        node.create_subscription(MarkerArray,view+'/revo2/dashboard_markers',dashboard.append,1)
        node.create_subscription(Float64MultiArray,view+'/revo2/tracking_error',errors.append,1)
        node.create_subscription(String,view+'/revo2/status',status.append,1)
        def capture(msg):
            frames.update(t.child_frame_id for t in msg.transforms)
        node.create_subscription(TFMessage,view+'/tf',capture,10)
        node.create_subscription(TFMessage,view+'/tf_static',capture,
                                 QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        with (tmp_path/'view.log').open('w+') as log:
            proc=subprocess.Popen(['ros2','launch','revo2_feedback_rviz','revo2_view.launch.py',
                    'gui:=false','side:='+side,'pose_mode:='+mode,'glove_ns:='+source,'view_ns:='+view,
                    'feedback_topic:='+robot+'/bridge/feedback_position','target_topic:='+robot+'/target_joint_states',
                    'bridge_ns:='+robot+'/bridge'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            def publish(measured):
                stamp=node.get_clock().now().to_msg()
                sk,angles=messages(side,stamp,.4)
                a.publish(angles); s.publish(sk)
                pose=TransformStamped(child_frame_id=side[0]+'_wrist')
                pose.header.frame_id='waist'; pose.header.stamp=stamp; pose.transform.rotation.w=1.
                w.publish(pose)
                target.publish(JointState(name=list(joint_names_for_side(side)),position=list(np.asarray(LIMITS)*.75)))
                speed.publish(Int32MultiArray(data=[0,0,48,0,0,0]))
                telemetry.publish(String(data=json.dumps(dict(mode='speed',armed=True,pd_error_rad=[.1]*6,
                                    currents_sdk=[-121,0,0,0,0,0],motor_states=[1]*6))))
                if measured is not None:
                    feedback.publish(Int32MultiArray(data=measured))
                rclpy.spin_once(node,timeout_sec=.03)
            try:
                end=time.monotonic()+12
                while time.monotonic()<end and proc.poll() is None:
                    publish([0,10,20,30,40,50])
                    if states and gloves and errors and side+'_index_distal_link' in frames and side[0]+'_wrist' in frames:
                        break
                log.flush(); log.seek(0); output=log.read()
                assert states and gloves and errors,output
                np.testing.assert_allclose(states[-1].position,np.asarray(LIMITS)*[0,.1,.2,.3,.4,.5])
                assert len(gloves[-1].position)==21 and side+'_index_distal_link' in frames,output
                assert side+'_hand_base_link' in frames and side[0]+'_wrist' in frames,output
                end=time.monotonic()+3
                while time.monotonic()<end:
                    publish([50]*6)
                    if states and np.allclose(states[-1].position,np.asarray(LIMITS)*.5) and errors:
                        break
                np.testing.assert_allclose(states[-1].position,np.asarray(LIMITS)*.5)
                # Drain the pending old feedback; glove/targets keep streaming, but no new robot pose.
                end=time.monotonic()+.3
                while time.monotonic()<end: publish(None)
                count=len(states)
                end=time.monotonic()+1.6
                while time.monotonic()<end: publish(None)
                assert len(states)==count and status[-1].data.startswith('STALE'),output
                assert dashboard and any('Index' in m.text for m in dashboard[-1].markers)
                assert not {'bridge','retarget','wuji_glove_driver','joint_state_publisher_gui'} & set(node.get_node_names())
                assert not node.get_publishers_info_by_topic('/tf')
                assert not node.get_publishers_info_by_topic('/tf_static')
            finally:
                if proc.poll() is None:
                    proc.send_signal(signal.SIGINT)
                    try: proc.wait(timeout=6)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid,signal.SIGKILL); proc.wait()
