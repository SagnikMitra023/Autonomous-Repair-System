"""Port of Imu_Motion_Tracking.m. State: east, north, up, and their velocities.
The MATLAB file calls it an EKF, but its equations are linear, so it is a linear Kalman filter.
Heading is estimated separately with a complementary filter."""
import math

import numpy as np

from .common import wrap

G = 9.81


class Kalman:
    # Process noise per 0.01 s step. The MATLAB file uses [1e-4, 1e-4, 1e-6, 1e-2, 1e-2, 1e-2], tuned for its
    # recorded dataset. That makes the filter copy the sensor noise (5-10 mm here); the arm needs a few mm.
    Q100 = np.diag([1e-9, 1e-9, 1e-9, 5e-7, 5e-7, 5e-7])
    LPF_HZ = 4.0
    HEADING_ALPHA = 0.95

    def __init__(self, r_dvl, r_gps, r_depth):
        self.R_dvl, self.R_gps, self.R_depth = np.eye(3) * r_dvl, np.eye(2) * r_gps, np.eye(1) * r_depth
        self.x, self.P = np.zeros(6), np.eye(6) * 0.1
        self.acc = np.zeros(3)
        self.heading = None

    def predict(self, R_imu, compass_yaw, gyro, acc_body, dt):
        """R_imu gives roll and pitch; heading blends the gyro with the compass."""
        pitch = -math.asin(max(-1.0, min(1.0, R_imu[2, 0])))
        roll = math.atan2(R_imu[2, 1], R_imu[2, 2])
        if self.heading is None:
            self.heading = compass_yaw
        rate = (math.sin(roll) * gyro[1] + math.cos(roll) * gyro[2]) / max(0.1, math.cos(pitch))
        h = self.heading + rate * dt
        self.heading = wrap(h + (1 - self.HEADING_ALPHA) * wrap(compass_yaw - h))

        raw = self.R_full(R_imu) @ acc_body - np.array([0, 0, G])
        k = 2 * math.pi * dt * self.LPF_HZ
        self.acc += k / (k + 1) * (raw - self.acc)
        F = np.eye(6)
        F[:3, 3:] = dt * np.eye(3)
        self.x = F @ self.x + np.concatenate([0.5 * dt**2 * self.acc, dt * self.acc])
        self.P = F @ self.P @ F.T + self.Q100 * dt / 0.01

    def R_full(self, R_imu):
        """IMU roll and pitch combined with the filtered heading."""
        d = self.heading - math.atan2(R_imu[1, 0], R_imu[0, 0])
        c, s = math.cos(d), math.sin(d)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ R_imu

    def _update(self, H, z, R):
        K = self.P @ H.T @ np.linalg.inv(H @ self.P @ H.T + R)
        self.x = self.x + K @ (z - H @ self.x)
        self.P = (np.eye(6) - K @ H) @ self.P

    def dvl(self, v_body, R_imu):
        self._update(np.hstack([np.zeros((3, 3)), np.eye(3)]), self.R_full(R_imu) @ v_body, self.R_dvl)

    def gps(self, xy):
        self._update(np.eye(6)[:2], np.asarray(xy), self.R_gps)

    def depth(self, z):
        self._update(np.eye(6)[2:3], np.array([z]), self.R_depth)
