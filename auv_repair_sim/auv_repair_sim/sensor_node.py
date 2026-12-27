"""Prepares the sensor messages that both position filters use.
DVL, depth and GPS are the simulator's true motion plus noise. The IMU comes from Gazebo; compass noise is added."""
import math

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from .common import load_yaml, run, turn


def diagonal(n, values):
    """Covariance matrix as the flat list that ROS messages use."""
    m = np.zeros((n, n))
    m[range(n), range(n)] = values
    return m.flatten().tolist()


class SensorNode(Node):
    def __init__(self):
        super().__init__('sensors')
        self.n = load_yaml('vehicle.yaml')['sensor_noise']
        self.rng = np.random.default_rng()
        self.bad_dvl = self.declare_parameter('bad_dvl', False).value
        self.odom, self.batch = None, []
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/auv/imu', self.on_imu, qos_profile_sensor_data)
        self.imu = self.create_publisher(Imu, '/auv/imu/data', 10)
        self.dvl = self.create_publisher(TwistWithCovarianceStamped, '/auv/dvl', 10)
        self.depth = self.create_publisher(PoseWithCovarianceStamped, '/auv/depth', 10)
        self.gps = self.create_publisher(PoseWithCovarianceStamped, '/auv/gps', 10)
        self.create_timer(0.1, self.fast)
        self.create_timer(1.0, self.slow)

    def noise(self, name):
        return float(self.rng.normal(0, self.n[name]))

    def on_odom(self, m):
        self.odom = m

    def on_imu(self, m):
        """Averages 5 samples (250 to 50 Hz), as real IMUs do. Without this, a short bump is missed or counted 5 times."""
        w, a = m.angular_velocity, m.linear_acceleration
        self.batch.append((w.x, w.y, w.z, a.x, a.y, a.z))
        if len(self.batch) < 5:
            return
        w.x, w.y, w.z, a.x, a.y, a.z = (float(x) for x in np.mean(self.batch, axis=0))
        self.batch = []
        m.header.frame_id = 'base_link'
        m.orientation = turn(m.orientation, self.noise('yaw'))
        m.orientation_covariance = diagonal(3, [1e-6, 1e-6, self.n['yaw']**2])
        m.angular_velocity_covariance = diagonal(3, [self.n['gyro']**2] * 3)
        m.linear_acceleration_covariance = diagonal(3, [self.n['accel']**2] * 3)
        self.imu.publish(m)

    def fast(self):
        if self.odom is None:
            return
        v, t = self.odom.twist.twist.linear, TwistWithCovarianceStamped()
        t.header.stamp, t.header.frame_id = self.odom.header.stamp, 'base_link'
        out = t.twist.twist.linear
        out.x, out.y, out.z = v.x + self.noise('dvl'), v.y + self.noise('dvl'), v.z + self.noise('dvl')
        if self.bad_dvl and self.rng.random() < 0.02:       # about one false echo every 5 s
            out.x, out.y = out.x + float(self.rng.normal(0, 0.5)), out.y + float(self.rng.normal(0, 0.5))
        t.twist.covariance = diagonal(6, [self.n['dvl']**2] * 3 + [1.0] * 3)
        self.dvl.publish(t)
        self.depth.publish(self.position('depth', [0, 0, 1]))

    def slow(self):
        """Radio signals do not pass through water, so GPS stops below 0.2 m."""
        if self.odom is not None and self.odom.pose.pose.position.z > -0.2:
            self.gps.publish(self.position('gps', [1, 1, 0]))

    def position(self, name, measured):
        """Position message; `measured` says which of x, y, z this sensor gives."""
        p, m = self.odom.pose.pose.position, PoseWithCovarianceStamped()
        m.header.stamp, m.header.frame_id = self.odom.header.stamp, 'world'
        q = m.pose.pose.position
        q.x, q.y, q.z = (a + self.noise(name) if use else 0.0 for a, use in zip((p.x, p.y, p.z), measured))
        m.pose.pose.orientation.w = 1.0
        m.pose.covariance = diagonal(6, [self.n[name]**2 if use else 1e3 for use in measured] + [1e3] * 3)
        return m


def main():
    run(SensorNode)
