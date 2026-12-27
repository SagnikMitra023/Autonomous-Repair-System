"""Moves the 3-servo arm along the crack and runs the repair pump. The path is in world coordinates,
so the arm keeps aiming correctly when the vehicle slides on the wall. The position estimate drifts slowly sideways;
the camera corrects that by watching the end of the crack that is filled last."""
import math

import numpy as np
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, String

from .arm import camera_to_world, inverse_kinematics, world_to_shoulder
from .common import load_yaml, rot, run

STEP = 0.4            # s per path point
SETTLE = 2.5          # s to reach the first point
SMOOTH = 0.04         # low-pass on the estimated position, about 0.5 s
CAMERA_GAIN = 0.3     # share of each new camera correction that is used
MAX_JUMP = 0.015      # m, larger jumps are wrong detections
STOW = (0.0, -90.0, 0.0)


def xyz(pose):
    return np.array([pose.position.x, pose.position.y, pose.position.z])


def crack_end(last_two):
    """Path points are bin centres, so the real end is half a step further."""
    return last_two[1] + 0.5 * (last_two[1] - last_two[0])


class ArmNode(Node):
    def __init__(self):
        super().__init__('arm')
        self.a = load_yaml('vehicle.yaml')['arm']
        self.reach_gap = self.declare_parameter('max_nozzle_gap', 0.08).value
        self.create_subscription(PoseArray, '/arm/repair_path', self.on_path, 10)
        self.create_subscription(Odometry, '/auv/odom', self.on_odom, 10)
        self.create_subscription(PoseArray, '/crack/path', self.on_camera, 10)
        self.camera_x = self.declare_parameter('camera_x', 0.25).value
        self.pos, self.R, self.offset = None, None, np.zeros(3)
        self.joints = [self.create_publisher(Float64, f'/auv/arm_{n}/cmd', 10) for n in ('yaw', 'pitch', 'roll')]
        self.pump = self.create_publisher(Bool, '/arm/pump', 10)
        self.status = self.create_publisher(String, '/arm/status', 10)
        self.path, self.wait, self.i = [], 0.0, 0
        self.create_timer(0.1, self.tick)

    def move(self, yaw, pitch, roll):
        for pub, deg in zip(self.joints, (yaw, -pitch, roll)):
            pub.publish(Float64(data=math.radians(max(-90.0, min(90.0, deg)))))

    def on_odom(self, m):
        p = m.pose.pose.position
        new = np.array([p.x, p.y, p.z])
        self.pos = new if self.pos is None else self.pos + SMOOTH * (new - self.pos)
        self.R = rot(m.pose.pose.orientation)

    def on_camera(self, m):
        """Compares where the crack end is seen now with where the stored path has it."""
        if not self.path or len(m.poses) < 5:
            return
        seen = crack_end([camera_to_world(xyz(p), self.pos, self.R, self.camera_x) for p in m.poses[-2:]])
        error = seen - crack_end(self.path[-2:]) - self.offset
        error[0] = 0.0                                      # distance to the wall comes from the sonar
        if np.linalg.norm(error) < MAX_JUMP:
            self.offset += CAMERA_GAIN * error

    def target(self, p):
        return world_to_shoulder(p, self.pos, self.R, self.a['x'], self.a['z'])

    def on_path(self, m):
        if self.path or not m.poses or self.R is None:
            return
        world = [xyz(p) for p in m.poses]
        self.offset = np.zeros(3)
        pts = [self.target(p) for p in world]
        gaps = [float(np.linalg.norm(p)) - self.a['length'] for p in pts]
        if min(gaps) < 0.0 or max(gaps) > self.reach_gap:
            self.get_logger().warning(f'Crack out of reach: nozzle gap {min(gaps)*100:.1f} to {max(gaps)*100:.1f} cm')
            self.status.publish(String(data='unreachable'))
            return
        self.path, self.i, self.wait = world, 0, SETTLE
        self.get_logger().info(f'Repairing along {len(pts)} points, nozzle gap {min(gaps)*100:.1f} to {max(gaps)*100:.1f} cm')
        self.status.publish(String(data='busy'))

    def tick(self):
        if not self.path:
            self.move(*STOW)
            return
        self.move(*inverse_kinematics(*self.target(self.path[min(self.i, len(self.path) - 1)] + self.offset)))
        self.wait -= 0.1
        if self.wait > 0:
            return
        if self.i >= len(self.path):
            self.path = []
            self.pump.publish(Bool(data=False))
            self.status.publish(String(data='done'))
            return
        self.pump.publish(Bool(data=True))
        self.i, self.wait = self.i + 1, STEP


def main():
    run(ArmNode)
