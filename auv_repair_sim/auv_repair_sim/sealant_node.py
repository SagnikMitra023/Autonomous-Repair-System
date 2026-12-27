"""Draws the repair material where the nozzle really points, and scores the repair against the true crack."""
import math

import numpy as np
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.srv import SpawnEntity
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32

from .arm import nozzle_direction
from .common import load_yaml, rot, run

SDF = """<sdf version="1.9"><model name="{n}"><static>true</static><link name="l"><visual name="v">
<geometry><ellipsoid><radii>0.003 {r} {r}</radii></ellipsoid></geometry>
<material><ambient>0.9 0.9 0.85 1</ambient><diffuse>0.9 0.9 0.85 1</diffuse></material></visual></link></model></sdf>"""


def score(points_yz, hits, radius):
    """Share of the crack length covered, sampled every millimetre."""
    p = np.asarray(points_yz, float)
    line = np.vstack([np.linspace(a, b, max(2, int(np.linalg.norm(b - a) * 1000))) for a, b in zip(p[:-1], p[1:])])
    if not len(hits):
        return 0.0, math.nan
    d = np.linalg.norm(line[:, None] - np.asarray(hits)[None], axis=2)
    return float((d.min(1) <= radius).mean()), float(d.min(0).mean())


class SealantNode(Node):
    def __init__(self):
        super().__init__('sealant')
        v = load_yaml('vehicle.yaml')
        self.crack = load_yaml('crack.yaml')
        self.arm, self.wall_x = v['arm'], v['world']['wall_x']
        self.radius = self.declare_parameter('bead_radius', 0.008).value
        self.max_gap = self.declare_parameter('max_nozzle_gap', 0.08).value
        self.pump, self.pose, self.R, self.q, self.hits = False, None, None, None, []
        self.create_subscription(Bool, '/arm/pump', self.on_pump, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, 10)
        self.create_subscription(JointState, '/auv/joint_states', self.on_joints, 10)
        self.spawn = self.create_client(SpawnEntity, '/world/pool/create')
        self.pub = self.create_publisher(Float32, '/repair/coverage', 10)
        self.create_timer(0.1, self.tick)

    def on_odom(self, m):
        p = m.pose.pose.position
        self.pose, self.R = np.array([p.x, p.y, p.z]), rot(m.pose.pose.orientation)

    def on_joints(self, m):
        j = dict(zip(m.name, m.position))
        self.q = (j['arm_yaw'], j['arm_pitch'])

    def on_pump(self, m):
        if self.pump and not m.data:
            cov, err = score(self.crack['points_yz'], self.hits, self.radius)
            self.pub.publish(Float32(data=cov))
            self.get_logger().info(f'Repair result: {cov*100:.0f}% of the crack covered, mean aiming error {err*1000:.1f} mm')
        self.pump = m.data

    def tick(self):
        if not self.pump or self.pose is None or self.q is None:
            return
        start = self.pose + self.R @ np.array([self.arm['x'], 0, self.arm['z']])
        d = self.R @ nozzle_direction(*self.q)
        if d[0] < 0.2:
            return
        s = (self.wall_x - start[0]) / d[0]
        if s - self.arm['length'] > self.max_gap:
            return
        hit = start + s * d
        if self.hits and np.linalg.norm(hit[1:] - self.hits[-1]) < 0.003:
            return
        self.hits.append(hit[1:])
        if self.spawn.service_is_ready():
            r = SpawnEntity.Request()
            r.entity_factory.name = f'sealant_{len(self.hits)}'
            r.entity_factory.sdf = SDF.format(n=r.entity_factory.name, r=self.radius)
            r.entity_factory.pose.position = Point(x=float(self.wall_x), y=float(hit[1]), z=float(hit[2]))
            self.spawn.call_async(r)


def main():
    run(SealantNode)
