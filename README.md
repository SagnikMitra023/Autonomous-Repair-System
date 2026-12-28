# Autonomous Repair System

A vision-guided robot that finds a crack, measures it, aims a 3-servo arm at it and dispenses repair material.

This repository contains two parts:

1. **Hardware code** for a Raspberry Pi with camera, distance sensor, robotic arm and pump
2. **ROS 2 simulation**, in which the arm is mounted on an autonomous underwater vehicle (AUV) that repairs a crack in a wall by itself

![The simulated AUV repairing a crack in Gazebo](auv_repair_sim/docs/repair.png)

## Repository contents

| Path | Content |
| --- | --- |
| [`robotic arm code.py`](robotic%20arm%20code.py) | Complete hardware program: detect, measure, aim, dispense |
| [`structure forest updated(2).py`](structure%20forest%20updated%282%29.py) | Crack detection only, with contrast and brightness correction |
| `model.yml.gz` | Trained model for the Structured Forest edge detector |
| [`auv_repair_sim/`](auv_repair_sim) | ROS 2 package with the Gazebo simulation |

## How it works

```mermaid
flowchart LR
  C[Camera image] --> D[Edge detection] --> F[Clean and smooth] --> P[Crack position and width]
  U[Distance sensor] --> P
  P --> K[Inverse kinematics] --> A[Arm aims] --> R[Pump dispenses]
```

- **Detection:** OpenCV Structured Edge Detection, then the dark centre line of the crack is traced; it must stay the same over several frames
- **Measurement:** the distance and the camera's focal length convert pixels into real size
- **Aiming:** inverse kinematics gives the yaw and pitch angles for each point along the crack
- **Real time:** camera, processing and display run in separate threads; only the newest image is used

## Part 1: Hardware

| Component | Purpose | GPIO (BCM) |
| --- | --- | --- |
| Raspberry Pi 4 or older, with camera | Runs the program; `pigpio` does not support the Pi 5 | |
| 3 servos | Arm yaw, pitch, roll | 18, 19, 20 |
| BTS7960 driver and pump | Dispenses the repair material | 5 (RPWM), 6 (LPWM), 13 (R_EN), 26 (L_EN) |
| Ultrasonic sensor | Distance to the wall, only works in air | 23 (trigger), 24 (echo) |
| MPU6050 IMU | Stops the repair if the robot moves | I²C, address 0x68 |

A 5 V ultrasonic sensor needs a voltage divider on the echo pin, because the GPIO pins only accept 3.3 V.

```bash
pip install opencv-contrib-python numpy pigpio mpu6050-raspberrypi
sudo pigpiod
python3 "robotic arm code.py" --dry-run    # camera only, no other hardware needed
python3 "robotic arm code.py" --no-pump    # arm moves, pump stays off
python3 "robotic arm code.py"              # full repair
```

Press `r` to repair again and `q` to quit. Add `--no-display` when there is no screen.

**Before the first repair**, measure the values in the block "Measure these on your robot" at the top of the program: arm length, focal length, position of the arm relative to the camera, and centre and direction of each servo.

**The program only pumps when**

- the crack looks the same in five images in a row
- the robot is not moving
- the distance reading is valid and the nozzle is 0.5 to 8 cm from the wall

**Known limitations**

- The camera must be fixed to the base and point straight at a flat wall.
- Any long, dark, thin object can be taken for a crack.
- This version was tested with synthetic images and simulated sensors, not yet on the real robot.

## Part 2: ROS 2 simulation

The simulation combines this repair system with my [AUV-System](https://github.com/SagnikMitra023/AUV-System). The vehicle dives, finds the crack, presses against the wall, repairs the crack and surfaces, without any input.

**Built with:** ROS 2 Lyrical, Gazebo Jetty, Python, OpenCV

- Ballast, propeller and fin control, with depth and heading hold
- Kalman filter combining IMU, DVL, depth and GPS, compared with the `robot_localization` package
- Crack detection and measurement from the simulated camera
- Arm control that corrects its aim with the camera while the vehicle moves
- Automatic mission or keyboard control

**Results in simulation**

| Test | Result |
| --- | --- |
| Repair missions completed, five starting positions | 10 of 10 |
| Crack covered | 90 to 100% |
| Mean aiming error | 1.5 to 5.1 mm |
| Measured crack width (true width 8 mm) | about 8.6 mm |

These values come from clear, still water and one clearly visible crack. Several vehicle dimensions are estimates.

**Start it** (Ubuntu 26.04 with ROS 2 Lyrical)

```bash
sudo apt install ros-lyrical-ros-gz ros-lyrical-xacro ros-lyrical-robot-localization ros-lyrical-rqt-image-view python3-opencv python3-numpy python3-matplotlib
mkdir -p ~/auv_ws/src && cd ~/auv_ws/src
git clone https://github.com/SagnikMitra023/Autonomous-Repair-System.git
cd ~/auv_ws
source /opt/ros/lyrical/setup.bash
colcon build
source install/setup.bash
ros2 launch auv_repair_sim sim.launch.py
```

More information: [simulation README](auv_repair_sim/README.md) and [project guide](auv_repair_sim/docs/PROJECT_GUIDE.md)

## Author

Sagnik Mitra, [GitHub profile](https://github.com/SagnikMitra023)