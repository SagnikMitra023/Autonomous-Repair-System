"""Stands in for the Arduino: relays, tanks, propeller and fin servos."""
import math

from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray, Float64, Int32MultiArray

from .common import clamp, load_yaml, run
from .firmware import NEUTRAL, Firmware

DT = 0.05


class FirmwareNode(Node):
    def __init__(self):
        super().__init__('firmware')
        self.v = load_yaml('vehicle.yaml')
        b = self.v['ballast']
        self.fw = Firmware(b['tank_max'], b['valve_rate'], b['pump_rate'])
        self.z = 0.0
        self.create_subscription(Int32MultiArray, '/auv/command', self.on_command, 10)
        self.create_subscription(Int32MultiArray, '/auv/valves', self.on_valves, 10)
        self.create_subscription(Int32MultiArray, '/auv/pumps', self.on_pumps, 10)
        self.create_subscription(Bool, '/auv/propeller', self.on_propeller, 10)
        self.create_subscription(Float32MultiArray, '/auv/servos', self.on_servos, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 10)
        self.tank_pubs = [self.create_publisher(Float64, f'/auv/tank_{i}/air_cmd', 10) for i in range(1, 5)]
        self.thrust_pub = self.create_publisher(Float64, '/auv/propeller/thrust', 10)
        self.servo_pubs = [self.create_publisher(Float64, f'/auv/{n}_servo/cmd', 10) for n in ('fin_1', 'fin_2', 'rudder')]
        self.air_pub = self.create_publisher(Float32MultiArray, '/auv/tank_air_ml', 10)
        self.create_timer(DT, self.tick)

    def on_command(self, m):
        if not m.data:
            return
        angle = float(m.data[1]) if len(m.data) > 1 else NEUTRAL
        ok = self.fw.command(m.data[0], angle)
        self.get_logger().info(f'Option {m.data[0]}, angle {angle:.0f}' if ok else 'Stop')

    def on_valves(self, m):
        if len(m.data) == 4:
            self.fw.valves = [bool(x) for x in m.data]

    def on_pumps(self, m):
        if len(m.data) == 4:
            self.fw.pumps = [bool(x) for x in m.data]

    def on_propeller(self, m):
        self.fw.propeller = m.data

    def on_servos(self, m):
        if len(m.data) == 3:
            self.fw.servos = list(m.data)

    def on_truth(self, m):
        self.z = m.pose.pose.position.z

    def tick(self):
        if self.fw.step(DT):
            self.get_logger().info('Action completed')
        for pub, air in zip(self.tank_pubs, self.fw.air):
            pub.publish(Float64(data=float(air)))
        in_water = self.z < 0.03                      # a propeller in air gives no thrust
        self.thrust_pub.publish(Float64(data=self.v['propeller']['thrust'] if self.fw.propeller and in_water else 0.0))
        lim = self.v['fins']['max_deflection']
        s = [math.radians(clamp(a - NEUTRAL, -lim, lim)) for a in self.fw.servos]
        s[2] = -s[2]                                  # above 90 must turn left; the joint turns the other way
        for pub, a in zip(self.servo_pubs, s):
            pub.publish(Float64(data=a))
        self.air_pub.publish(Float32MultiArray(data=[a * 1e6 for a in self.fw.air]))


def main():
    run(FirmwareNode)
