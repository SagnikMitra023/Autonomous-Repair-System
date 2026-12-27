"""Drive the AUV with the keyboard. Depth and heading are held automatically."""
import math
import select
import sys
import termios
import tty

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32MultiArray

from .common import clamp, wrap, yaw_of
from .pilot import DT, Pilot

HELP = """
  Up arrow / Down arrow     rise / dive 10 cm
  Left arrow / Right arrow  turn 10 degrees (only works while moving forward)
  W / S                     faster / slower
  Space                     stop and stay at this depth
  R                         put the vehicle back at the start (simulation only)
  Q                         surface and quit

  The line below shows now/target.
"""
KEYS = {'\x1b[A': 'up', '\x1b[B': 'down', '\x1b[D': 'left', '\x1b[C': 'right',
        '\x1bOA': 'up', '\x1bOB': 'down', '\x1bOD': 'left', '\x1bOC': 'right',
        'w': 'faster', 's': 'slower', ' ': 'stop', 'r': 'reset', 'q': 'quit', '\x03': 'quit'}
MAX_SPEED, SPEED_STEP = 0.35, 0.05


class Teleop(Pilot):
    def __init__(self):
        super().__init__('teleop', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.floor = -(self.v['world']['pool_depth'] - 0.3)
        self.z_ref, self.yaw_ref, self.speed = None, 0.0, 0.0
        self.command = self.create_publisher(Int32MultiArray, '/auv/command', 10)
        self.wall = math.inf
        self.create_subscription(LaserScan, '/auv/sonar', self.on_sonar, qos_profile_sensor_data)
        self.set_pose = self.create_client(SetEntityPose, '/world/pool/set_pose')
        self.set_filters = self.create_publisher(PoseWithCovarianceStamped, '/filters/set_pose', 10)
        self.create_timer(DT, self.tick)

    def on_sonar(self, m):
        good = [r for r in m.ranges if math.isfinite(r)]
        self.wall = float(np.median(good)) if good else math.inf

    def reset(self):
        """Moves the vehicle to the start point at its present depth."""
        s, z = self.v['start'], float(self.pos[2])
        r = SetEntityPose.Request()
        r.entity.name, r.entity.type = 'auv', Entity.MODEL
        p, q = r.pose.position, r.pose.orientation
        p.x, p.y, p.z = float(s['x']), float(s['y']), z
        q.z, q.w = math.sin(s['yaw'] / 2), math.cos(s['yaw'] / 2)
        self.speed, self.yaw_ref = 0.0, float(s['yaw'])

        def moved(_):
            m = PoseWithCovarianceStamped()
            m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), 'world'
            m.pose.pose = r.pose
            for i in range(6):
                m.pose.covariance[7 * i] = 1e-2 if i < 3 else 1e-4
            self.set_filters.publish(m)
        self.set_pose.call_async(r).add_done_callback(moved)

    def key(self, k):
        if self.z_ref is None:
            return
        if k in ('up', 'down'):
            self.z_ref = clamp(round(self.z_ref + (0.1 if k == 'up' else -0.1), 1), self.floor, 0.0)
        elif k in ('left', 'right'):
            self.yaw_ref = wrap(self.yaw_ref + math.radians(10 if k == 'left' else -10))
        elif k in ('faster', 'slower'):
            self.speed = clamp(round(self.speed + (SPEED_STEP if k == 'faster' else -SPEED_STEP), 2), 0.0, MAX_SPEED)
        elif k == 'reset':
            self.reset()
        elif k == 'stop':
            self.speed, self.z_ref, self.yaw_ref = 0.0, clamp(float(self.pos[2]), self.floor, 0.0), yaw_of(self.R)

    def tick(self):
        if self.R is None or self.air is None:
            return
        if self.z_ref is None:
            self.z_ref, self.yaw_ref = clamp(round(float(self.pos[2]), 1), self.floor, 0.0), yaw_of(self.R)
        if self.z_ref > -0.05:
            self.ballast(pumps=range(4))                    # float
        else:
            self.hold_depth(self.z_ref)
        self.steer(self.yaw_ref)
        self.drive(self.speed)

    def status(self):
        if self.z_ref is None:
            return 'Waiting for the simulation...'
        d = math.degrees
        under = self.pos[2] < -0.15                         # at the surface the sonar sees the water surface
        wall = f'  wall {self.wall:.1f} m' if under and self.wall < 3 else ''
        if under and self.wall < 0.25:
            wall = '  AT WALL: press R'
        return (f'depth {max(0.0, -self.pos[2]):.2f}/{abs(self.z_ref):.2f} m  heading {d(yaw_of(self.R)):.0f}/{d(self.yaw_ref):.0f} deg  '
                f'speed {self.vel[0]:.2f}/{self.speed:.2f} m/s{wall}')


def read_key(fd):
    """One key press, or None. Arrow keys arrive as three characters."""
    import os
    if not select.select([fd], [], [], 0)[0]:
        return None
    k = os.read(fd, 1).decode(errors='ignore')
    if k == '\x1b' and select.select([fd], [], [], 0.02)[0]:
        k += os.read(fd, 2).decode(errors='ignore')
    return KEYS.get(k if k.startswith('\x1b') else k.lower())


def main():
    if not sys.stdin.isatty():
        sys.exit('Run this in its own terminal: ros2 run auv_repair_sim teleop')
    rclpy.init()
    node = Teleop()
    for _ in range(15):                                     # let the node discover the others
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.count_publishers('/mission/state'):
        sys.exit('The automatic mission is running. Launch with mission:=false to drive yourself.')
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print(HELP)
    try:
        tty.setcbreak(fd)
        n = 0
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            k = read_key(fd)
            if k == 'quit':
                break
            if k:
                node.key(k)
            n += 1
            if k or n % 15 == 0:
                print('\r\x1b[K' + node.status(), end='', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        if rclpy.ok():
            node.command.publish(Int32MultiArray(data=[2]))  # float up, propeller off
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.05)
        print('\nSurfacing.')


if __name__ == '__main__':
    main()
