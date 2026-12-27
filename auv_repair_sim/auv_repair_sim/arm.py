"""Arm geometry from 'robotic arm code.py', with the image point converted to metres first."""
import math

import numpy as np


def pixel_to_camera(u, v, distance, focal_px, width, height):
    """Point in the camera frame: x right, y down, z forward, in metres."""
    return np.array([(u - width / 2) * distance / focal_px, (v - height / 2) * distance / focal_px, distance])


def camera_to_world(p, vehicle_pos, vehicle_R, camera_x):
    """Camera point to world, using the vehicle position from the filter."""
    return vehicle_pos + vehicle_R @ np.array([p[2] + camera_x, -p[0], -p[1]])


def world_to_shoulder(p, vehicle_pos, vehicle_R, arm_x, arm_z):
    """World point to arm shoulder frame: x forward, y left, z up."""
    return vehicle_R.T @ (np.asarray(p) - vehicle_pos) - np.array([arm_x, 0.0, arm_z])


def inverse_kinematics(x, y, z):
    """Same formulas as the original. Returns yaw, pitch, roll in degrees; pitch is up-positive."""
    return math.degrees(math.atan2(y, x)), math.degrees(math.atan2(z, math.hypot(x, y))), 0.0


def nozzle_direction(yaw, pitch_joint):
    """Unit vector along the arm for joint angles in radians (joint pitch is down-positive)."""
    return np.array([math.cos(pitch_joint) * math.cos(yaw), math.cos(pitch_joint) * math.sin(yaw), -math.sin(pitch_joint)])
