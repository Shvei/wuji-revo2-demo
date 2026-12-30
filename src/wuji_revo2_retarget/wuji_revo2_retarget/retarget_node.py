import time

import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from revo2_command_model.contract import TIMEOUT, check_age
from revo2_command_model.live_parameters import LiveParameters
from revo2_command_model.revo2_joints import joint_names_for_side
from revo2_command_model.ros_utils import mapping_from_params, param, spin, stamp_ns
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Int32MultiArray
from wuji_msgs.msg import HandJointAngles, TrackedPoseArray

from .retarget import Retargeter
from .thumb_mapping import THUMB_DEFAULTS, THUMB_RANGES, ThumbMapping
from .wuji_input import DEFAULT_ROTATIONS, ExactFrameSynchronizer, WujiInputAdapter


class RetargetNode(Node):
    def __init__(self):
        super().__init__("retarget")
        self.side = param(self, "side", "right")
        self.thumb_params = LiveParameters(
            self, THUMB_DEFAULTS, lambda values: ThumbMapping(**values), ranges=THUMB_RANGES,
        )
        self.engine = Retargeter(self.side, self.thumb_params.current)
        self._log_thumb_mode()
        rotation = np.array(DEFAULT_ROTATIONS[self.side]).flatten().tolist()
        # Wuji 左右手屈曲角方向相反，先按手别统一方向，避免左手目标被截成零。
        # 这里只设置默认值，仍允许通过四指标定参数逐关节覆盖。
        four_angle_sign = 1.0
        if self.side == "left":
            four_angle_sign = -1.0
        self.input_params = LiveParameters(self, {
            "wrist_rotation": rotation, "min_confidence": 0.1, "position_scale": 1.0,
            "position_offset_m": [0.0] * 3,
            "four_angle_signs": [four_angle_sign] * 12,
            "four_zero_rad": [0.0] * 12,
        }, self._input_config)
        self.adapter = self.input_params.current
        self.sync = ExactFrameSynchronizer(16)
        self.mapping = mapping_from_params(self)
        self.targets = self.create_publisher(JointState, "target_joint_states", 1)
        self.preview = self.create_publisher(Int32MultiArray, "preview_position", 1)
        self.fault = self.create_publisher(Empty, "input_fault", 1)
        self.create_subscription(
            TrackedPoseArray,
            "hand_skeleton",
            lambda m: self.receive("skeleton", m),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            HandJointAngles,
            "joint_angles",
            lambda m: self.receive("angles", m),
            qos_profile_sensor_data,
        )
        self.last_pair = None

    def _log_thumb_mode(self):
        mode = self.engine.thumb_mapping.thumb_mode
        description = ("Wuji joint mapping" if mode == "joint_thumb"
                       else "previous bone-chain flexion + root IK")
        self.get_logger().info(f"Thumb control mode: {mode} (Revo2: {description})")

    def _input_config(self, values):
        return WujiInputAdapter(
            self.side, rotation=values["wrist_rotation"], min_confidence=values["min_confidence"],
            position_scale=values["position_scale"], position_offset=values["position_offset_m"],
            four_angle_signs=values["four_angle_signs"], four_angle_zero_offsets_rad=values["four_zero_rad"],
        )

    def receive(self, kind, msg):
        stamp = None
        try:
            changed = self.input_params.refresh()
            if changed:
                self.adapter = self.input_params.current
                self.sync.clear()  # never combine halves processed with different calibration/confidence
                if changed != {"min_confidence"}:
                    self.engine.reset()
            stamp = stamp_ns(msg.header)
            check_age(stamp, self.get_clock().now().nanoseconds)
            if stamp <= self.sync.last_stamp_ns or stamp in self.sync.rejected:
                return
            if kind == "skeleton":
                p = msg.poses
                sample = self.adapter.skeleton(
                    stamp,
                    msg.header.frame_id,
                    [x.name for x in p],
                    [[x.pose.position.x, x.pose.position.y, x.pose.position.z] for x in p],
                    [x.confidence for x in p],
                )
            else:
                f = msg.fingers
                sample = self.adapter.angles(
                    stamp,
                    msg.header.frame_id,
                    [x.name for x in f],
                    [x.angles for x in f],
                    [x.confidence for x in f],
                )
            pair = self.sync.push(kind, sample, time.monotonic())
            if pair is None:
                return
            sk, ang, received = pair
            if self.last_pair is not None and received - self.last_pair > TIMEOUT:
                self.engine.reset()
                self.fault.publish(Empty())
            thumb_changed = self.thumb_params.refresh()
            if thumb_changed:
                self.engine.configure_thumb(self.thumb_params.current)
                if "thumb_mode" in thumb_changed:
                    self._log_thumb_mode()
            q = self.engine.solve(self.adapter.combine(sk, ang))
            units = self.mapping.convert(q)
            check_age(stamp, self.get_clock().now().nanoseconds)
            if time.monotonic() - received > TIMEOUT:
                raise ValueError("exact-time pair expired before publication")
            out = JointState()
            out.header.stamp = msg.header.stamp  # preserve the source timestamp
            out.name = list(joint_names_for_side(self.side))
            out.position = q.tolist()
            self.targets.publish(out)
            self.preview.publish(Int32MultiArray(data=np.rint(units).astype(int).tolist()))
            self.last_pair = received
        except (ValueError, ArithmeticError) as exc:
            if stamp is not None:
                self.sync.reject(stamp)
            self.sync.clear()
            self.engine.reset()
            self.last_pair = None
            self.fault.publish(Empty())
            self.get_logger().warn(f"Invalid Wuji frame: {exc}", throttle_duration_sec=1.0)


def main(args=None):
    spin(RetargetNode, args)
