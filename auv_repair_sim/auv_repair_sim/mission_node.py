"""Dive, find the crack, rest against the wall, repair, surface. Uses only the real actuators:
ballast valves and pumps for depth, an on/off propeller, and the fins."""
import math

import numpy as np
from geometry_msgs.msg import PointStamped, Pose, PoseArray
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

from .arm import camera_to_world, pixel_to_camera
from .common import run, yaw_of
from .pilot import DT, Pilot


class Mission(Pilot):
    def __init__(self):
        super().__init__('mission')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.goal = np.array([p('inspect_x', 4.0), p('inspect_y', 0.10), p('inspect_z', -1.10)])   # rough crack report
        self.camera_x = p('camera_x', 0.25)
        self.aim_below = p('aim_below', 0.045)            # crack sits this far below the camera when docked
        self.cruise, self.dock_speed = p('cruise_speed', 0.25), p('dock_speed', 0.12)
        self.dock_range = self.v['bow']['bumper_x'] - self.camera_x

        self.range = math.inf
        self.crack, self.crack_time, self.paths, self.widths, self.arm = None, -1e9, [], [], ''
        self.state, self.since = 'WAIT', 0.0

        self.create_subscription(LaserScan, '/auv/sonar', self.on_sonar, qos_profile_sensor_data)
        self.create_subscription(PointStamped, '/crack/center_px', self.on_crack, 10)
        self.create_subscription(PoseArray, '/crack/path', self.on_path, 10)
        self.create_subscription(Float32, '/crack/width_mm', self.on_width, 10)
        self.create_subscription(String, '/arm/status', self.on_arm, 10)
        self.repair = self.create_publisher(PoseArray, '/arm/repair_path', 10)
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.create_timer(DT, self.tick)

    # --- inputs ---
    def on_sonar(self, m):
        good = [r for r in m.ranges if math.isfinite(r)]
        self.range = float(np.median(good)) if good else math.inf

    def on_crack(self, m):
        """Turns the image position into a world position and smooths it."""
        if self.R is None or self.state not in ('TRANSIT', 'APPROACH'):
            return
        c = self.v['camera']
        d = m.point.z
        world = self.to_world(pixel_to_camera(m.point.x, m.point.y, d, c['focal_px'], c['width'], c['height']))
        self.crack = world if self.crack is None else 0.7 * self.crack + 0.3 * world
        self.crack_time = self.now()

    def on_path(self, m):
        if self.state == 'INSPECT' and len(m.poses) >= 5:
            self.paths.append([self.to_world(np.array([p.position.x, p.position.y, p.position.z])) for p in m.poses])

    def on_width(self, m):
        if self.state == 'INSPECT':
            self.widths.append(m.data)

    def on_arm(self, m):
        self.arm = m.data

    # --- helpers ---
    def to_world(self, p_cam):
        """Camera frame (x right, y down, z forward) to world, using the estimated position."""
        return camera_to_world(p_cam, self.pos, self.R, self.camera_x)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def go(self, state, note=''):
        self.get_logger().info(f'{self.state} -> {state}  {note}')
        self.state, self.since = state, self.now()

    def heading_to(self, target):
        d = target - self.pos
        return math.atan2(d[1], d[0])

    # --- states ---
    def tick(self):
        self.state_pub.publish(String(data=self.state))
        if self.R is None or self.air is None:
            return
        t = self.now() - self.since
        getattr(self, 'do_' + self.state.lower())(t)

    def do_wait(self, t):
        if self.now() > 3.0:
            self.go('DIVE', f'to {-self.goal[2]:.2f} m')

    def do_dive(self, t):
        self.hold_depth(self.goal[2])
        self.steer(yaw_of(self.R))
        self.drive(0)
        if abs(self.pos[2] - self.goal[2]) < 0.08 and abs(self.vel[2]) < 0.03:
            self.go('TRANSIT', f'after {t:.0f} s')
        elif t > 180:
            self.abort('could not reach depth')

    def do_transit(self, t):
        self.hold_depth(self.goal[2])
        self.steer(self.heading_to(self.goal))
        self.drive(self.cruise if self.range > 1.2 else self.dock_speed)
        if self.crack is not None and self.range < 1.8:
            self.go('APPROACH', f'crack seen at {self.range:.2f} m, world {np.round(self.crack, 2)}')
        elif self.range < 0.5:
            self.abort('no crack found')
        elif t > 180:
            self.abort('transit took too long')

    def do_approach(self, t):
        self.hold_depth(self.crack[2] + self.aim_below)
        self.steer(self.heading_to(self.crack))
        depth_ok = abs(self.pos[2] - self.crack[2] - self.aim_below) < 0.05
        slow = self.range < 0.9 and not depth_ok            # wait for the right depth before contact
        self.drive(0.0 if slow else self.dock_speed)
        if self.range < self.dock_range + 0.02:
            self.go('DOCK', f'contact at {self.range:.2f} m')
        elif t > 240:
            self.abort('approach took too long')

    def press_on_wall(self):
        self.hold_depth(self.crack[2] + self.aim_below)
        self.servos.publish(Float32MultiArray(data=[90.0, 90.0, 90.0]))
        self.prop.publish(Bool(data=True))

    def do_dock(self, t):
        self.press_on_wall()
        if t > 8 and np.linalg.norm(self.vel) < 0.03:
            self.paths, self.widths = [], []
            self.go('INSPECT')
        elif t > 30:
            self.abort('could not settle on the wall')

    def do_inspect(self, t):
        self.press_on_wall()
        if len(self.paths) >= 8:
            n = min(map(len, self.paths))
            path = PoseArray()
            path.header.stamp, path.header.frame_id = self.get_clock().now().to_msg(), 'world'
            for xyz in np.median([p[:n] for p in self.paths], axis=0):
                q = Pose()
                q.position.x, q.position.y, q.position.z = (float(a) for a in xyz)
                path.poses.append(q)
            self.arm = ''
            self.repair.publish(path)
            self.go('REPAIR', f'crack width {np.median(self.widths):.1f} mm')
        elif t > 20:
            self.abort('crack not visible after docking')

    def do_repair(self, t):
        self.press_on_wall()
        if self.arm == 'done' and t > 3:
            self.go('SURFACE', 'repair finished')
        elif self.arm == 'unreachable':
            self.abort('arm cannot reach the crack')
        elif t > 60:
            self.abort('arm did not finish')

    def abort(self, why):
        self.get_logger().error(f'Aborting: {why}')
        self.go('SURFACE', why)

    def do_surface(self, t):
        self.prop.publish(Bool(data=False))
        self.servos.publish(Float32MultiArray(data=[90.0, 90.0, 90.0]))
        if self.pos[2] < -0.2:
            self.hold_depth(-0.1)                           # rise gently, then empty the tanks to float
        else:
            self.ballast(pumps=range(4))
            if self.air.sum() > 190:
                self.ballast()
                self.go('DONE', f'at the surface after {t:.0f} s')

    def do_done(self, t):
        pass


def main():
    run(Mission)
