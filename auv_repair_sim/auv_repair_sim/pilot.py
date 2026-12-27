"""Depth, heading and speed control shared by the mission and the keyboard driver.
Uses only the real actuators: ballast valves and pumps, an on/off propeller, and the fins."""
import math

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray, Int32MultiArray

from .common import clamp, load_yaml, rot, wrap, yaw_of

DT = 0.1


class Pilot(Node):
    def __init__(self, name, **kwargs):
        super().__init__(name, **kwargs)
        self.v = load_yaml('vehicle.yaml')
        self.rho_g = self.v['fluid_density'] * self.v['gravity']
        self.v_neutral = (self.v['mass'] / self.v['fluid_density'] - self.v['hull_volume']) * 1e6      # mL
        self.R, self.air = None, None
        self.pos = self.vel = self.omega = np.zeros(3)
        self.zi, self.duty_sum = 0.0, 0.0
        self.create_subscription(Odometry, '/auv/odom', self.on_odom, 10)
        self.create_subscription(Float32MultiArray, '/auv/tank_air_ml', self.on_air, 10)
        self.valves = self.create_publisher(Int32MultiArray, '/auv/valves', 10)
        self.pumps = self.create_publisher(Int32MultiArray, '/auv/pumps', 10)
        self.prop = self.create_publisher(Bool, '/auv/propeller', 10)
        self.servos = self.create_publisher(Float32MultiArray, '/auv/servos', 10)

    def on_odom(self, m):
        p, v, w = m.pose.pose.position, m.twist.twist.linear, m.twist.twist.angular
        self.R = rot(m.pose.pose.orientation)
        self.pos, self.vel, self.omega = np.array([p.x, p.y, p.z]), np.array([v.x, v.y, v.z]), np.array([w.x, w.y, w.z])

    def on_air(self, m):
        self.air = np.array(m.data)

    def ballast(self, valves=(), pumps=()):
        self.valves.publish(Int32MultiArray(data=[int(i in valves) for i in range(4)]))
        self.pumps.publish(Int32MultiArray(data=[int(i in pumps) for i in range(4)]))

    def hold_depth(self, z_ref):
        """PID on depth gives a wanted air volume; valves or pumps switch until the tanks match it."""
        vz = float(self.R[2] @ self.vel)
        e = z_ref - self.pos[2]
        if abs(e) < 0.3:
            self.zi = clamp(self.zi + 0.02 * e * DT, -0.2, 0.2)
        force = clamp(1.2 * e - 6.0 * vz + self.zi, -0.9, 0.9)
        want = self.v_neutral + force / self.rho_g * 1e6
        diff = want - float(self.air.sum())
        band = 1.5                                          # mL, stops relay chatter
        self.ballast(valves=range(4) if diff < -band else (), pumps=range(4) if diff > band else ())

    def steer(self, heading):
        """Rudder holds heading, pitch fins level the vehicle."""
        yaw_err = math.degrees(wrap(heading - yaw_of(self.R)))
        pitch_up = math.degrees(math.asin(clamp(self.R[2, 0], -1, 1)))
        q_up = -math.degrees(self.omega[1])
        rudder = clamp(1.5 * yaw_err - 1.5 * math.degrees(self.omega[2]), -30, 30)
        fins = clamp(-1.0 * pitch_up - 1.0 * q_up, -30, 30)
        self.servos.publish(Float32MultiArray(data=[90.0 + fins, 90.0 + fins, 90.0 + rudder]))

    def drive(self, speed):
        """Pulses the on/off propeller so the average thrust gives the wanted speed."""
        duty = 0.0
        if speed > 0:
            duty = self.v['drag']['surge'] * speed**2 / self.v['propeller']['thrust'] + 3.0 * (speed - self.vel[0])
        self.duty_sum = clamp(self.duty_sum + clamp(duty, 0, 1), 0, 2)
        on = self.duty_sum >= 1
        self.duty_sum -= on
        self.prop.publish(Bool(data=bool(on)))
