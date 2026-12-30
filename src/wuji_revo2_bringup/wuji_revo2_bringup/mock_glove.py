"""Synthetic Wuji *ROS messages*, never opens a device or imports pyAgxArm."""

import math
import time

from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from revo2_command_model.ros_utils import param, spin
from wuji_msgs.msg import (
    FingerJointAngles,
    HandJointAngles,
    TrackedPose,
    TrackedPoseArray,
)
from wuji_revo2_retarget.wuji_input import FINGERS, SDK_NAMES


def messages(side, stamp, phase):
    skeleton, angles = TrackedPoseArray(), HandJointAngles()
    skeleton.header.frame_id, angles.header.frame_id = side[0] + "_wrist", side[0] + "_hand_emf_tx"
    skeleton.header.stamp = angles.header.stamp = stamp

    def wave(p):
        return 0.5 - 0.5 * math.cos(p)

    bend = wave(phase)
    # Two thumb poses in Wuji wrist coordinates (mm), chosen to exercise
    # both thumb axes rather than demonstrating a permanently saturated axis.
    if side == "right":
        start = ((30, 8, -25), (51, 14, -31), (73, 16, -38))
        end = ((20, 17, -25), (11, 31, -43), (21, 45, -62))
    else:
        start = ((29, -7, -25), (51, -10, -31), (72, -15, -38))
        end = ((19, -16, -25), (30, -30, -43), (20, -44, -62))
    points = [(0.0, 0.0, 0.0), (0.015, 0.0, -0.020)]
    points.extend(
        tuple(0.001 * (u + (v - u) * bend) for u, v in zip(a, b)) for a, b in zip(start, end)
    )
    for n, x in enumerate((0.035, 0.012, -0.012, -0.035)):
        b = wave(phase + n * 0.65)
        points.extend((x, b * i * 0.009, -0.075 - i * 0.025 + i * b * 0.012) for i in range(4))
    for name, point in zip(SDK_NAMES, points):
        p = TrackedPose(name=name, confidence=0.95)
        p.pose.position.x, p.pose.position.y, p.pose.position.z = point
        p.pose.orientation.w = 1.0
        skeleton.poses.append(p)
    fingers = [FingerJointAngles(name="thumb", angles=[bend] * 5, confidence=0.95)]
    # 模拟数据使用实机的左右手屈曲方向，保证左手离线预览仍能控制四指。
    four_angle_sign = 1.0
    if side == "left":
        four_angle_sign = -1.0
    for n, name in enumerate(FINGERS[1:]):
        b = four_angle_sign * wave(phase + n * 0.65)
        fingers.append(
            FingerJointAngles(name=name, angles=[1.2 * b, 0.0, 1.45 * b, 0.9 * b], confidence=0.95)
        )
    angles.fingers = fingers
    return skeleton, angles


def mock_wrist(side, stamp, phase):
    """Synthetic rotation, never used in the live input namespace."""
    msg = TransformStamped(child_frame_id=side[0] + '_wrist')
    msg.header.frame_id, msg.header.stamp = 'waist', stamp
    half_angle = 0.65 * math.sin(phase)
    msg.transform.rotation.y = math.sin(half_angle)
    msg.transform.rotation.w = math.cos(half_angle)
    return msg


class MockGlove(Node):
    def __init__(self):
        super().__init__("mock_glove")
        self.side = param(self, "side", "right")
        self.skeleton = self.create_publisher(
            TrackedPoseArray, "hand_skeleton", qos_profile_sensor_data
        )
        self.angles = self.create_publisher(
            HandJointAngles, "joint_angles", qos_profile_sensor_data
        )
        self.start = time.monotonic()
        self.wrist = self.create_publisher(TransformStamped, 'wrist_transform', qos_profile_sensor_data)
        self.create_timer(1 / 30, self.tick)

    def tick(self):
        stamp = self.get_clock().now().to_msg()
        phase = time.monotonic() - self.start
        sk, ang = messages(self.side, stamp, phase)
        self.wrist.publish(mock_wrist(self.side, stamp, phase))
        self.skeleton.publish(sk)
        self.angles.publish(ang)


def main(args=None):
    spin(MockGlove, args)
