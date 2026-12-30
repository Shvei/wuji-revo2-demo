"""Attach to existing bridge feedback; never import a driver, enable or send CAN."""

import math

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Int32MultiArray, String
from visualization_msgs.msg import MarkerArray
from revo2_command_model.revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD, joint_names_for_side

from .calibration import FeedbackCalibration
from .dashboard import Dashboard


class FeedbackView(Node):
    def __init__(self, **kwargs):
        super().__init__('feedback_view_adapter', **kwargs)
        def param(name, default):
            return self.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value
        self.side = param('side', 'right')
        if self.side not in ('left', 'right'):
            raise ValueError('side must be left or right')
        self.calibration = FeedbackCalibration(
            param('feedback_open_sdk', [0.0]*6), param('feedback_closed_sdk', [100.0]*6),
            param('feedback_open_rad', [0.0]*6),
            param('feedback_closed_rad', list(REVO2_JOINT_UPPER_LIMITS_RAD)),
        )
        self.timeout = float(param('feedback_timeout', 0.5))
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('feedback_timeout must be positive and finite')
        self.dashboard = Dashboard(self.side, self.timeout)
        self.last_received_ns = None
        self.telemetry_pose_enabled = False
        self.last_source_position_stamp = None
        self.joints = self.create_publisher(JointState, 'joint_states', 1)
        self.status = self.create_publisher(String, 'status', 1)
        self.create_subscription(Int32MultiArray, 'feedback_position', self.on_feedback, 1)
        self.error = self.create_publisher(Float64MultiArray, 'tracking_error', 1)
        self.markers = self.create_publisher(MarkerArray, 'dashboard_markers', 1)
        self.create_subscription(JointState, 'target_joint_states', self.on_target, 1)
        self.create_subscription(Int32MultiArray, 'sent_speed', self.on_speed, 1)
        self.create_subscription(String, 'bridge_telemetry', self.on_telemetry, 1)
        self.create_timer(0.1, self.publish_dashboard)
        self.create_timer(1.0, self.check_feedback)
        self.get_logger().info('Read-only actual-position display; waiting on ' +
                               self.resolve_topic_name('feedback_position'))

    def on_feedback(self, msg):
        if not self.telemetry_pose_enabled:
            now = self.get_clock().now()
            self.publish_pose(msg.data, now, now.to_msg())

    def publish_pose(self, values, now, stamp):
        try:
            positions = self.calibration.convert(values)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.0)
            return False
        out = JointState(name=list(joint_names_for_side(self.side)), position=positions.tolist())
        # Stamped telemetry uses the SDK source time; legacy Int32MultiArray
        # falls back to receipt time. Never periodically repeat an old pose.
        out.header.stamp = stamp
        self.joints.publish(out)
        self.last_received_ns = now.nanoseconds
        self.dashboard.observe_feedback(values, positions, now.nanoseconds/1e9)
        if self.dashboard.target is not None:
            self.error.publish(Float64MultiArray(data=(self.dashboard.target-positions).tolist()))
        return True

    def observe(self, method, data):
        try:
            method(data, self.get_clock().now().nanoseconds/1e9)
        except (ValueError, TypeError, KeyError) as exc:
            self.get_logger().warning('Dashboard input rejected: ' + str(exc), throttle_duration_sec=2.0)

    def on_target(self, msg):
        self.observe(self.dashboard.observe_target, msg)

    def on_speed(self, msg):
        self.observe(self.dashboard.observe_speed, msg.data)

    def on_telemetry(self, msg):
        now = self.get_clock().now()
        try:
            self.dashboard.observe_telemetry(msg.data, now.nanoseconds/1e9)
        except (ValueError, TypeError, KeyError) as exc:
            self.get_logger().warning('Dashboard telemetry rejected: ' + str(exc), throttle_duration_sec=2.0)
            return
        data = self.dashboard.telemetry
        source = data.get('position_source_stamp')
        if (data.get('positions_sdk') is not None and isinstance(source, (int, float))
                and not isinstance(source, bool) and math.isfinite(source) and source > 0):
            # Prefer source-stamped raw feedback, including on motor-state trips.
            # A repeatedly cached telemetry snapshot must not refresh the pose.
            if self.last_source_position_stamp is None or source > self.last_source_position_stamp:
                if self.publish_pose(data['positions_sdk'], now, Time(seconds=source).to_msg()):
                    self.last_source_position_stamp = source
                    self.telemetry_pose_enabled = True

    def publish_dashboard(self):
        now = self.get_clock().now()
        self.markers.publish(self.dashboard.markers(now.nanoseconds/1e9, now.to_msg()))

    def check_feedback(self):
        if self.last_received_ns is None:
            detail = 'WAITING: no valid measured Revo2 feedback; no synthetic joint pose published'
        else:
            age = (self.get_clock().now().nanoseconds - self.last_received_ns)/1e9
            detail = ('STALE' if age > self.timeout or age < 0 else 'LIVE') + f': last feedback received {age:.3f}s ago'
        self.status.publish(String(data=detail))
        if not detail.startswith('LIVE'):
            self.get_logger().warning(detail + '; display only, teleop is not affected.', throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FeedbackView()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
