"""Shared helpers: vehicle settings and rotations."""
import math
import pathlib

import numpy as np
import rclpy
import yaml


def load_yaml(name):
    from ament_index_python.packages import get_package_share_directory
    return yaml.safe_load((pathlib.Path(get_package_share_directory('auv_repair_sim')) / 'config' / name).read_text())


def rot(q):
    """Body-to-world rotation matrix from a ROS quaternion."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def turn(q, angle):
    """Quaternion q turned by an angle about the vertical world axis."""
    from geometry_msgs.msg import Quaternion
    c, s = math.cos(angle / 2), math.sin(angle / 2)
    return Quaternion(x=c * q.x - s * q.y, y=c * q.y + s * q.x, z=c * q.z + s * q.w, w=c * q.w - s * q.z)


def yaw_of(R):
    return math.atan2(R[1, 0], R[0, 0])


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def run(node_class):
    """Runs a node until Ctrl+C, without a traceback on exit. Returns the node."""
    rclpy.init()
    node = None
    try:
        node = node_class()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    return node
