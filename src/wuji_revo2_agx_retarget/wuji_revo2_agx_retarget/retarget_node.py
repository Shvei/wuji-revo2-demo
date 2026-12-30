"""Skeleton-only AGX ROS node; reuses target/fault topics, never opens hardware."""

import json
import time

import numpy as np
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from revo2_command_model.contract import PERIOD, TIMEOUT, check_age
from revo2_command_model.revo2_joints import joint_names_for_side
from revo2_command_model.ros_utils import mapping_from_params, param, spin, stamp_ns
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Int32MultiArray, String
from wuji_msgs.msg import TrackedPoseArray

from .engine import AgxEngine
from .input_adapter import WujiSkeletonAdapter


class AgxRetargetNode(Node):
    def __init__(self, *, engine_factory=AgxEngine, **kwargs):
        super().__init__("retarget", **kwargs)
        self.side = param(self, "side", "right")
        self.adapter = WujiSkeletonAdapter(
            self.side, min_confidence=param(self, "agx_min_confidence", 0.1),
            max_reach_m=param(self, "agx_max_reach_m", 0.5),
        )
        self.mapping = mapping_from_params(self)
        # Numba compilation happens in engine construction, before subscribing.
        self.get_logger().info("Initializing optional AGX solver (first startup may compile kernels)...")
        self.engine = engine_factory(
            self.side, model_config=param(self, "agx_model_config", ""),
            optimizer_config=param(self, "agx_optimizer_config", ""),
            solver_backend=param(self, "agx_solver_backend", "proxqp"),
            input_scale=param(self, "agx_input_scale", 1.0),
            require_convergence=param(self, "agx_require_convergence", False),
        )
        self.targets = self.create_publisher(JointState, "target_joint_states", 1)
        self.preview = self.create_publisher(Int32MultiArray, "preview_position", 1)
        self.fault = self.create_publisher(Empty, "input_fault", 1)
        self.diagnostics = self.create_publisher(String, "retarget_diagnostics", 1)
        self.last_stamp_ns = 0
        self.last_received = None
        # Only the newest skeleton is useful; do not build a stale solver backlog.
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(TrackedPoseArray, "hand_skeleton", self.receive, qos)
        self.create_timer(PERIOD, self.check_timeout, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            "Retarget backend: agx; consumes Wuji hand_skeleton only; "
            "joint_angles/thumb_mode are unused. Revo2 bridge control mode is unchanged."
        )

    def reject(self, reason):
        self.engine.reset()
        self.last_received = None
        self.fault.publish(Empty())
        self.get_logger().warn(f"AGX input/solve rejected: {reason}", throttle_duration_sec=1.0)

    def check_timeout(self):
        if self.last_received is not None and time.monotonic() - self.last_received > TIMEOUT:
            self.reject("Wuji skeleton stream timed out")

    def receive(self, msg):
        received = time.monotonic()
        try:
            stamp = stamp_ns(msg.header)
            check_age(stamp, self.get_clock().now().nanoseconds)
            if stamp <= self.last_stamp_ns:
                return  # duplicates must not refresh the watchdog or replay a target
            self.last_stamp_ns = stamp
            sample = self.adapter.skeleton(
                stamp, msg.header.frame_id, [p.name for p in msg.poses],
                [[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in msg.poses],
                [p.confidence for p in msg.poses],
            )
            if self.last_received is not None and received - self.last_received > TIMEOUT:
                self.reject("Wuji stream resumed after a timeout")
            result = self.engine.solve(sample)
            units = self.mapping.convert(result.positions)
            diagnostic = String(data=json.dumps(result.diagnostics, allow_nan=False))
            check_age(stamp, self.get_clock().now().nanoseconds)
            if time.monotonic() - received > TIMEOUT:
                raise ValueError("AGX frame expired during solve; no target published")
            out = JointState()
            out.header.stamp = msg.header.stamp
            out.name = list(joint_names_for_side(self.side))
            out.position = result.positions.tolist()
            self.targets.publish(out)
            self.preview.publish(Int32MultiArray(data=np.rint(units).astype(int).tolist()))
            self.diagnostics.publish(diagnostic)
            self.last_received = received
        except Exception as exc:
            # Unlike the legacy arithmetic-only backend, native solvers may raise
            # RuntimeError/linear algebra errors. Fail closed through the same bridge gate.
            self.reject(exc)


def main(args=None):
    spin(AgxRetargetNode, args)
