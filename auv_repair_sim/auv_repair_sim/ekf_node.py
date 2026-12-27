"""Runs the EKF on IMU, DVL, depth and GPS. Publishes /ekf/odom."""
import numpy as np
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from .common import load_yaml, rot, run, yaw_of
from .ekf import Ekf


class EkfNode(Node):
    def __init__(self):
        super().__init__('ekf')
        v = load_yaml('vehicle.yaml')
        n = v['sensor_noise']
        self.yaw_noise = n['yaw']
        self.rng = np.random.default_rng(2)
        self.ekf = Ekf(n['dvl']**2, n['gps']**2, n['depth']**2)
        self.ekf.x[:3] = [v['start']['x'], v['start']['y'], v['start']['z']]   # launch point is surveyed
        self.R, self.t, self.truth, self.err2, self.count = None, None, None, 0.0, 0
        self.create_subscription(Imu, '/auv/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, '/auv/dvl', self.on_dvl, 10)
        self.create_subscription(PointStamped, '/auv/depth', lambda m: self.ekf.depth(m.point.z), 10)
        self.create_subscription(PointStamped, '/auv/gps', lambda m: self.ekf.gps([m.point.x, m.point.y]), 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 10)
        self.create_subscription(PointStamped, '/ekf/set_position', self.on_set, 10)
        self.pub = self.create_publisher(Odometry, '/ekf/odom', 10)
        self.create_timer(20.0, self.report)

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.R = rot(m.orientation)
        if self.t is not None and 0 < t - self.t < 0.5:
            w, a = m.angular_velocity, m.linear_acceleration
            self.ekf.predict(self.R, yaw_of(self.R) + self.rng.normal(0, self.yaw_noise),
                             np.array([w.x, w.y, w.z]), np.array([a.x, a.y, a.z]), t - self.t)
            self.publish(m)
        self.t = t

    def on_set(self, m):
        """The vehicle was moved by hand in the simulator: restart from the given position."""
        self.ekf.x[:] = [m.point.x, m.point.y, m.point.z, 0, 0, 0]
        self.ekf.P, self.ekf.heading = np.eye(6) * 0.01, None

    def on_dvl(self, m):
        if self.R is not None and self.ekf.heading is not None:
            v = m.twist.linear
            self.ekf.dvl(np.array([v.x, v.y, v.z]), self.R)

    def publish(self, imu):
        o, x = Odometry(), self.ekf.x
        o.header.stamp, o.header.frame_id, o.child_frame_id = imu.header.stamp, 'world', 'base_link'
        p, l = o.pose.pose.position, o.twist.twist.linear
        p.x, p.y, p.z = (float(a) for a in x[:3])
        o.pose.pose.orientation = imu.orientation
        l.x, l.y, l.z = (float(a) for a in self.ekf.R_full(self.R).T @ x[3:])
        o.twist.twist.angular = imu.angular_velocity
        self.pub.publish(o)

    def on_truth(self, m):
        p = m.pose.pose.position
        self.err2 += float(np.sum((self.ekf.x[:3] - [p.x, p.y, p.z])**2))
        self.count += 1

    def report(self):
        if self.count:
            self.get_logger().info(f'EKF position RMS error so far: {np.sqrt(self.err2 / self.count):.3f} m')


def main():
    run(EkfNode)
