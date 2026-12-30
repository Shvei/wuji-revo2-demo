"""Wuji ROS messages -> display-only joints, wrist orientation and skeleton."""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
from wuji_msgs.msg import HandJointAngles, TrackedPoseArray

from .model import JOINT_NAMES

FINGERS = ('thumb', 'index', 'middle', 'ring', 'pinky')
CHAINS = (
    ('thumb_cmc', 'thumb_mcp', 'thumb_ip', 'thumb_tip'),
    *(tuple(f'{f}_{j}' for j in ('mcp', 'pip', 'dip', 'tip'))
      for f in ('index_finger', 'middle_finger', 'ring_finger', 'pinky')),
)
LANDMARKS = ('wrist', *(j for chain in CHAINS for j in chain))
DISPLAY_FRAME = 'glove_world'  # axes aligned with the SDK reference, origin at the displayed wrist
POSE_TIMEOUT_NS = 500_000_000


def display_wrist(msg, side, now_ns):
    wrist = side[0] + '_wrist'
    if msg.child_frame_id != wrist or msg.header.frame_id not in ('waist', 'world'):
        raise ValueError(f'expected SDK waist/world -> {wrist}')
    stamp = msg.header.stamp
    ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    if ns <= 0 or stamp.nanosec >= 1_000_000_000 or not -250_000_000 <= now_ns - ns <= POSE_TIMEOUT_NS:
        raise ValueError('invalid or stale wrist timestamp (check ROS clock)')
    r = msg.transform.rotation
    norm = math.hypot(r.x, r.y, r.z, r.w)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError('invalid wrist quaternion')
    out = TransformStamped(child_frame_id=wrist)
    out.header.frame_id = DISPLAY_FRAME
    out.header.stamp = stamp
    # SDK translation is a nominal waist offset, not room tracking. Ignore it
    # rather than moving the model or camera to a fictitious measured position.
    q = out.transform.rotation
    q.x, q.y, q.z, q.w = (v / norm for v in (r.x, r.y, r.z, r.w))
    return out


def joint_state(msg, side):
    prefix = side[0] + '_'
    if msg.header.frame_id != prefix + 'hand_emf_tx':
        raise ValueError(f'expected {prefix}hand_emf_tx, got {msg.header.frame_id!r}')
    if tuple(f.name for f in msg.fingers) != FINGERS:
        raise ValueError('unexpected finger names or order')
    angles = []
    for finger, size in zip(msg.fingers, (5, 4, 4, 4, 4)):
        if len(finger.angles) != size or not all(map(math.isfinite, finger.angles)):
            raise ValueError(f'invalid joint angles for {finger.name}')
        angles.extend(finger.angles)
    out = JointState(name=[prefix + n for n in JOINT_NAMES], position=angles)
    out.header.stamp = msg.header.stamp  # no wall-time restamping or radians conversion
    return out


def skeleton_markers(msg, side):
    if msg.header.frame_id != side[0] + '_wrist':
        raise ValueError(f'unexpected skeleton frame {msg.header.frame_id!r}')
    points = {p.name: p.pose.position for p in msg.poses}
    if len(msg.poses) != len(LANDMARKS) or set(points) != set(LANDMARKS):
        raise ValueError('expected 21 distinct named Wuji landmarks')
    if not all(math.isfinite(v) for p in points.values() for v in (p.x, p.y, p.z)):
        raise ValueError('non-finite skeleton point')

    def marker(kind, idx, width):
        m = Marker(header=msg.header, ns='sdk_skeleton', id=idx, type=kind, action=Marker.ADD)
        # These points are LOCAL to the wrist. RViz's MarkerArray looks up TF
        # immediately: a 120 Hz skeleton often arrives before its 50 Hz wrist
        # TF. Follow the latest wrist exactly like RobotModel; keep the source
        # stamp and expiry rather than restamping or extrapolating motion.
        m.frame_locked = True
        m.pose.orientation.w = 1.0
        m.scale.x = width
        m.color.r, m.color.g, m.color.b, m.color.a = 0.15, 0.95, 0.95, 1.0
        m.lifetime.nanosec = 350_000_000  # do not leave stale measurements on screen
        return m

    dots = marker(Marker.SPHERE_LIST, 0, .004)
    dots.scale.y = dots.scale.z = dots.scale.x
    dots.points = [points[n] for n in LANDMARKS]
    bones = marker(Marker.LINE_LIST, 1, .0012)
    for chain in CHAINS:
        for a, b in zip(('wrist', *chain[:-1]), chain):
            bones.points.extend((points[a], points[b]))
    return MarkerArray(markers=[dots, bones])


class GloveView(Node):
    def __init__(self):
        super().__init__('glove_view_adapter')
        self.side = self.declare_parameter('side', 'right').value
        if self.side not in ('left', 'right'):
            raise ValueError('side must be left or right')
        self.joints = self.create_publisher(JointState, 'joint_states', 1)
        self.markers = self.create_publisher(MarkerArray, 'skeleton_markers', 1)
        self.create_subscription(HandJointAngles, 'joint_angles', self.on_angles, qos_profile_sensor_data)
        self.create_subscription(TrackedPoseArray, 'hand_skeleton', self.on_skeleton, qos_profile_sensor_data)
        mode = self.declare_parameter('pose_mode', 'sdk').value
        if mode == 'sdk':
            self.tf = TransformBroadcaster(self)
            self.last_wrist_ns = None
            self.create_subscription(TransformStamped, 'wrist_transform', self.on_wrist, qos_profile_sensor_data)
            self.create_timer(1.0, self.check_wrist)
        elif mode != 'fixed':
            raise ValueError('pose_mode must be sdk or fixed')

    def on_wrist(self, msg):
        now = self.get_clock().now().nanoseconds
        try:
            tf = display_wrist(msg, self.side, now)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.)
            return
        self.tf.sendTransform(tf)
        self.last_wrist_ns = now

    def check_wrist(self):
        if self.last_wrist_ns is None or self.get_clock().now().nanoseconds - self.last_wrist_ns > POSE_TIMEOUT_NS:
            topic = self.resolve_topic_name('wrist_transform')
            self.get_logger().warning(f'No fresh wrist orientation on {topic}; check the driver. '
                                      'For finger-only recordings use pose_mode:=fixed.', throttle_duration_sec=5.)

    def on_angles(self, msg):
        try:
            self.joints.publish(joint_state(msg, self.side))
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.)

    def on_skeleton(self, msg):
        try:
            self.markers.publish(skeleton_markers(msg, self.side))
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.)


def main(args=None):
    rclpy.init(args=args)
    node = GloveView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
