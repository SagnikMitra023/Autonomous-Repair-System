"""Finds the crack in the camera image and measures it with the sonar distance."""
import math
import pathlib

import cv2
import numpy as np
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, Pose, PoseArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float32

from .arm import pixel_to_camera
from .common import load_yaml, run
from .vision import CrackDetector


class CrackNode(Node):
    def __init__(self):
        super().__init__('crack_detector')
        self.c = load_yaml('vehicle.yaml')['camera']
        model = pathlib.Path(get_package_share_directory('auv_repair_sim')) / 'config' / 'model.yml.gz'
        self.detector = CrackDetector(model)
        self.get_logger().info('Edge detector: ' + ('Structured Forest' if self.detector.forest else 'Canny (cv2.ximgproc not installed)'))
        self.range = math.inf
        self.create_subscription(LaserScan, '/auv/sonar', self.on_sonar, qos_profile_sensor_data)
        self.create_subscription(Image, '/auv/camera', self.on_image, qos_profile_sensor_data)
        self.center = self.create_publisher(PointStamped, '/crack/center_px', 10)
        self.path = self.create_publisher(PoseArray, '/crack/path', 10)
        self.width = self.create_publisher(Float32, '/crack/width_mm', 10)
        self.view = self.create_publisher(Image, '/crack/image', 2)

    def on_sonar(self, m):
        good = [r for r in m.ranges if math.isfinite(r)]
        self.range = float(np.median(good)) if good else math.inf

    def on_image(self, m):
        rgb = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        d = self.range
        found = self.detector.detect(bgr, d, self.c['focal_px']) if d < 2.5 else None
        if found:
            p = PointStamped()
            p.header = m.header
            p.point.x, p.point.y, p.point.z = float(found['center'][0]), float(found['center'][1]), d
            self.center.publish(p)
            path = PoseArray()
            path.header = m.header
            for u, v in found['path']:
                q = Pose()
                xyz = pixel_to_camera(u, v, d, self.c['focal_px'], m.width, m.height)
                q.position.x, q.position.y, q.position.z = (float(a) for a in xyz)
                path.poses.append(q)
            self.path.publish(path)
            self.width.publish(Float32(data=float(found['width'] * 1000)))
        if self.view.get_subscription_count():
            if found:
                cv2.polylines(bgr, [found['path'].astype(np.int32).reshape(-1, 1, 2)], False, (0, 0, 255), 2, cv2.LINE_AA)
                cv2.putText(bgr, f"crack {found['width']*1000:.1f} mm wide, {found['length']*1000:.0f} mm long", (10, 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
            cv2.putText(bgr, f'wall {d:.2f} m', (10, m.height - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
            out = Image(header=m.header, height=m.height, width=m.width, encoding='bgr8', step=m.width * 3)
            out.data = bgr.tobytes()
            self.view.publish(out)


def main():
    run(CrackNode)
