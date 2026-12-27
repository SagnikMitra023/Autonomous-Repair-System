"""Compares both position filters with the true motion, and passes the chosen one on to the vehicle.
Writes a CSV file to ~/auv_filter_logs and prints a result table when the mission ends or on Ctrl+C."""
import csv
import math
import pathlib
import signal
import time
from collections import deque

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose, SpawnEntity
from std_msgs.msg import String

from .common import rot, run, wrap, yaw_of

FILTERS = ('kalman', 'robot_localization')
LOG_DIR = pathlib.Path.home() / 'auv_filter_logs'
MARKERS = {'true': '0.85 0.85 0.85', 'kalman': '0.15 0.49 0.88', 'robot_localization': '0.96 0.45 0.19'}
BALL = """<sdf version="1.9"><model name="{n}"><static>true</static><link name="l"><visual name="v">
<geometry><sphere><radius>0.03</radius></sphere></geometry><material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse>
<emissive>{c} 1</emissive></material></visual></link></model></sdf>"""


def pose_row(m):
    """x, y, z, yaw"""
    p = m.pose.pose.position
    return np.array([p.x, p.y, p.z, yaw_of(rot(m.pose.pose.orientation))])


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def interpolate(a, b, t):
    """True motion at time t between two (time, row) samples."""
    k = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
    row = a[1] + k * (b[1] - a[1])
    row[3] = a[1][3] + k * wrap(b[1][3] - a[1][3])
    return row


def summary(samples):
    """samples: rows of (time, error x, y, z, yaw, underwater). Errors are estimate minus truth."""
    e = np.array(samples, float)
    under = e[e[:, 5] > 0]
    rms = lambda a: float(np.sqrt(np.mean(np.square(a))))
    out = {'horizontal': rms(np.hypot(e[:, 1], e[:, 2])) * 100, 'depth': rms(e[:, 3]) * 100, 'heading': math.degrees(rms(e[:, 4]))}
    # GPS leaves a fixed offset at the start. Drift is how far the error moves away from that offset underwater.
    out['drift'] = float(np.hypot(*(under[-1, 1:3] - under[0, 1:3]))) * 100 if len(under) > 1 else math.nan
    return out


class CompareNode(Node):
    def __init__(self):
        super().__init__('compare')
        self.use = self.declare_parameter('filter', 'kalman').value
        self.markers = self.declare_parameter('markers', False).value
        self.truth, self.state, self.printed, self.last = deque(maxlen=100), '', False, {}
        self.waiting, self.samples = {f: deque(maxlen=100) for f in FILTERS}, {f: [] for f in FILTERS}
        LOG_DIR.mkdir(exist_ok=True)
        self.log_path = LOG_DIR / time.strftime('run_%Y%m%d_%H%M%S.csv')
        self.file = open(self.log_path, 'w', newline='')
        self.csv = csv.writer(self.file)
        self.csv.writerow(['time', 'filter', 'mission_state', 'x', 'y', 'z', 'yaw', 'true_x', 'true_y', 'true_z', 'true_yaw'])
        self.pub = self.create_publisher(Odometry, '/auv/odom', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 50)
        for f in FILTERS:
            self.create_subscription(Odometry, f'/filters/{f}', lambda m, f=f: self.on_filter(f, m), 50)
        self.create_subscription(String, '/mission/state', self.on_state, 10)
        self.spawn = self.create_client(SpawnEntity, '/world/pool/create')
        self.move = self.create_client(SetEntityPose, '/world/pool/set_pose')
        self.spawned = set()
        if self.markers:
            self.create_timer(0.2, self.draw)
        self.get_logger().info(f'The vehicle is steered with: {self.use}')

    def on_state(self, m):
        self.state = m.data
        if self.state == 'DONE' and not self.printed:
            self.report()

    def on_filter(self, f, m):
        if f == self.use:
            self.pub.publish(m)
        self.last[f] = m
        self.waiting[f].append((stamp(m), pose_row(m)))

    def on_truth(self, m):
        self.last['true'] = m
        self.truth.append((stamp(m), pose_row(m)))
        if len(self.truth) < 2:
            return
        for f, queue in self.waiting.items():
            while queue and queue[0][0] <= self.truth[-1][0]:
                t, est = queue.popleft()
                pair = next(((a, b) for a, b in zip(list(self.truth)[-2::-1], list(self.truth)[:0:-1]) if a[0] <= t <= b[0]), None)
                if pair:
                    self.add(f, t, est, interpolate(*pair, t))

    def add(self, f, t, est, true):
        if self.printed:
            return
        d = est - true
        self.samples[f].append((t, d[0], d[1], d[2], wrap(d[3]), float(true[2] < -0.3 and self.state != 'SURFACE')))
        self.csv.writerow([f'{t:.3f}', f, self.state] + [f'{a:.5f}' for a in (*est, *true)])

    def report(self):
        self.printed = True
        self.file.flush()
        lines = ['', 'Filter comparison with the true motion', f'{"":20}{"horizontal":>12}{"depth":>10}{"heading":>11}{"drift":>10}']
        for f in FILTERS:
            if len(self.samples[f]) > 10:
                s = summary(self.samples[f])
                lines.append(f'{f:20}{s["horizontal"]:9.1f} cm{s["depth"]:7.2f} cm{s["heading"]:7.2f} deg{s["drift"]:7.1f} cm'
                             + ('   <- steered the vehicle' if f == self.use else ''))
        lines += ['First three: RMS error. Drift: change of the horizontal error while underwater.', f'Data: {self.log_path}',
                  'Plot: ros2 run auv_repair_sim plot_filters', '']
        print('\n'.join(lines), flush=True)

    def draw(self):
        """Balls 30 cm above the true and the estimated positions, outside the camera's view."""
        if not (self.spawn.service_is_ready() and self.move.service_is_ready() and 'true' in self.last):
            return
        for name, colour in MARKERS.items():
            m = self.last.get(name)
            if m is None:
                continue
            if name not in self.spawned:
                self.spawned.add(name)
                r = SpawnEntity.Request()
                r.entity_factory.name = f'marker_{name}'
                r.entity_factory.sdf = BALL.format(n=r.entity_factory.name, c=colour)
                r.entity_factory.pose.position.z = 5.0
                self.spawn.call_async(r)
                continue
            r = SetEntityPose.Request()
            r.entity.name, r.entity.type = f'marker_{name}', Entity.MODEL
            p = m.pose.pose.position
            r.pose.position.x, r.pose.position.y, r.pose.position.z = p.x, p.y, p.z + 0.3
            r.pose.orientation.w = 1.0
            self.move.call_async(r)


def main():
    node = run(CompareNode)
    signal.signal(signal.SIGINT, signal.SIG_IGN)            # Ctrl+C arrives twice; finish the report first
    if node:
        if not node.printed:
            node.report()
        node.file.close()
