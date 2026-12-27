import math

import numpy as np
import pytest

from auv_repair_sim.arm import inverse_kinematics, nozzle_direction, world_to_shoulder
from auv_repair_sim.kalman import Kalman
from auv_repair_sim.firmware import Firmware, option_plan


def test_arm_points_at_the_target():
    c, s = math.cos(0.1), math.sin(0.1)
    R, pos = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]), np.array([3.55, 0.02, -1.19])
    target = np.array([4.0, 0.05, -1.21])
    p = world_to_shoulder(target, pos, R, 0.27, -0.09)
    yaw, pitch, _ = inverse_kinematics(*p)
    d = nozzle_direction(math.radians(yaw), -math.radians(pitch))
    shoulder = pos + R @ np.array([0.27, 0, -0.09])
    assert np.allclose(shoulder + np.linalg.norm(p) * R @ d, target)


def test_down_floods_and_up_empties():
    fw = Firmware(50e-6, 5e-6, 2.5e-6)
    fw.command(1)
    for _ in range(100):
        fw.step(0.05)
    assert fw.air == pytest.approx([25e-6] * 4)
    fw.command(2)
    for _ in range(1000):
        fw.step(0.05)
    assert fw.air == pytest.approx([50e-6] * 4)


def test_pitch_and_roll_use_different_tank_pairs():
    assert set(option_plan(3)[1]) == {0, 1}
    assert set(option_plan(7)[1]) == {1, 3}
    assert option_plan(12) is None


def test_kalman_follows_constant_speed():
    e = Kalman(1e-4, 0.09, 1e-4)
    for i in range(1000):
        e.predict(np.eye(3), 0.0, np.zeros(3), np.array([0, 0, 9.81]), 0.02)
        if i % 5 == 0:
            e.dvl(np.array([0.3, 0, 0]), np.eye(3))
    assert e.x[0] == pytest.approx(6.0, abs=0.1)
    assert e.x[3] == pytest.approx(0.3, abs=0.01)
