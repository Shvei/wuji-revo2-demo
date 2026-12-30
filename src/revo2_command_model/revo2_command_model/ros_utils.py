import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException

from .contract import Mapping
from .revo2_joints import REVO2_JOINT_UPPER_LIMITS_RAD as LIMITS


def param(node, name, default):
    return node.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value


def mapping_from_params(node):
    return Mapping(
        param(node, "open_rad", [0.0] * 6),
        param(node, "closed_rad", list(LIMITS)),
        param(node, "open_cmd", [0.0] * 6),
        param(node, "closed_cmd", [30.0] * 6),
    )


def stamp_ns(header):
    s = header.stamp
    if not 0 <= s.nanosec < 1_000_000_000:
        raise ValueError("invalid nanoseconds")
    return s.sec * 1_000_000_000 + s.nanosec


def spin(cls, args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = cls()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
