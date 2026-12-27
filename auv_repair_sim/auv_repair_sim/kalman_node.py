"""Runs the ported Kalman filter on IMU, DVL, depth and GPS. Publishes /filters/kalman."""
import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

from .common import load_yaml, rot, run, turn, wrap, yaw_of
from .kalman import Kalman


class KalmanNode(Node):
    def __init__(self):
        super().__init__('kalman')
        v = load_yaml('vehicle.yaml')
        n = v['sensor_noise']
        self.kf = Kalman(n['dvl']**2, n['gps']**2, n['depth']**2)
        self.kf.x[:3] = [v['start']['x'], v['start']['y'], v['start']['z']]
        self.R, self.t = None, None
        self.create_subscription(Imu, '/auv/imu/data', self.on_imu, 10)
        self.create_subscription(TwistWithCovarianceStamped, '/auv/dvl', self.on_dvl, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/auv/depth', lambda m: self.kf.depth(m.pose.pose.position.z), 10)
        self.create_subscription(PoseWithCovarianceStamped, '/auv/gps', lambda m: self.kf.gps([m.pose.pose.position.x, m.pose.pose.position.y]), 10)
        self.create_subscription(PoseWithCovarianceStamped, '/filters/set_pose', self.on_set, 10)
        self.pub = self.create_publisher(Odometry, '/filters/kalman', 10)

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.R = rot(m.orientation)
        if self.t is not None and 0 < t - self.t < 0.5:
            w, a = m.angular_velocity, m.linear_acceleration
            self.kf.predict(self.R, yaw_of(self.R), np.array([w.x, w.y, w.z]), np.array([a.x, a.y, a.z]), t - self.t)
            self.publish(m)
        self.t = t

    def on_dvl(self, m):
        if self.R is not None and self.kf.heading is not None:
            v = m.twist.twist.linear
            self.kf.dvl(np.array([v.x, v.y, v.z]), self.R)

    def on_set(self, m):
        """The vehicle was moved by hand in the simulator: restart from the given position."""
        p = m.pose.pose.position
        self.kf.x[:] = [p.x, p.y, p.z, 0, 0, 0]
        self.kf.P, self.kf.heading = np.eye(6) * 0.01, None

    def publish(self, imu):
        o, x = Odometry(), self.kf.x
        o.header.stamp, o.header.frame_id, o.child_frame_id = imu.header.stamp, 'world', 'base_link'
        p, l = o.pose.pose.position, o.twist.twist.linear
        p.x, p.y, p.z = (float(a) for a in x[:3])
        o.pose.pose.orientation = turn(imu.orientation, wrap(self.kf.heading - yaw_of(self.R)))
        l.x, l.y, l.z = (float(a) for a in self.kf.R_full(self.R).T @ x[3:])
        o.twist.twist.angular = imu.angular_velocity
        self.pub.publish(o)


def main():
    run(KalmanNode)
