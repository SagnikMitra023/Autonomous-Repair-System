# AUV crack repair simulation

One vehicle that combines `AUV-System` and `Autonomous-Repair-System`: it dives, finds a crack in a wall, presses against the wall, fills the crack with the 3-servo arm, and surfaces.

ROS 2 Lyrical, Gazebo Jetty, Ubuntu 26.04 (works in WSL).

![Repair in progress](docs/repair.png)

## Run

```bash
sudo apt install ros-lyrical-ros-gz ros-lyrical-xacro ros-lyrical-robot-localization ros-lyrical-rqt-image-view python3-opencv python3-numpy python3-matplotlib
cd ~/auv_ws
source /opt/ros/lyrical/setup.bash
colcon build                      # without --symlink-install
source install/setup.bash
ros2 launch auv_repair_sim sim.launch.py
```

The mission takes about 90 seconds. The terminal prints each step and the repair score. In 10 test runs from five starting positions it covered 90-100% of the crack.

Full explanation: [docs/PROJECT_GUIDE.md](docs/PROJECT_GUIDE.md)

| Option | Effect |
| --- | --- |
| `view:=true` | Shows the crack detector image |
| `gui:=false` | Runs without the Gazebo window |
| `mission:=false` | Manual control only |
| `filter:=robot_localization` | Steers with `robot_localization` instead of the ported Kalman filter |
| `bad_dvl:=true` | Adds false DVL readings, about one every 5 s |

If the Gazebo window is black or crashes in WSL, run `export LIBGL_ALWAYS_SOFTWARE=1` first.

## Drive it yourself

Terminal 1: `ros2 launch auv_repair_sim sim.launch.py mission:=false`

Terminal 2 (after both `source` commands): `ros2 run auv_repair_sim teleop`

| Key | Action |
| --- | --- |
| Up / Down arrow | Rise / dive 10 cm, then hold that depth |
| Left / Right arrow | Turn 10 degrees; needs forward speed |
| W / S | Faster / slower |
| Space | Stop and hold this depth |
| R | Back to the start (simulation only) |
| Q | Surface and quit |

The option numbers of `submarine_full.ino` also work, without depth hold: `ros2 topic pub --once /auv/command std_msgs/msg/Int32MultiArray "{data: [5, 120]}"`. 1 down, 2 up, 3 pitch up, 4 pitch down, 5 yaw left, 6 yaw right, 7 roll anticlockwise, 8 roll clockwise, 9 forward, 0 stop. The second number is the servo angle; 90 is neutral.

## How it works

```mermaid
flowchart LR
  G[Gazebo] -->|camera, sonar| C[crack_detector]
  G -->|IMU, true motion| S[sensors] -->|IMU, DVL, depth, GPS| K[kalman] --> E[compare]
  S -->|same messages| L[robot_localization] --> E
  C -->|crack position, path| M[mission]
  C -->|crack end| A
  E -->|chosen position| M
  E -->|position| A[arm]
  T[teleop: keyboard] -.->|instead of mission| F
  M -->|valves, pumps, propeller, fins| F[firmware] --> G
  M -->|crack path| A -->|joint angles| G
  A -->|pump on| R[sealant: draws and scores] --> G
```

| Node | Based on |
| --- | --- |
| `firmware` | `submarine_full.ino` |
| `kalman` | `Imu_Motion_Tracking.m` (a linear Kalman filter), with a depth sensor and compass added; noise settings retuned |
| `crack_detector` | `structure forest updated(2).py`; uses Canny if `cv2.ximgproc` is missing |
| `arm` | `robotic arm code.py`; the camera corrects the aim during the repair |
| `mission`, `teleop` | New; both use the depth, heading and speed control in `pilot.py` |
| Mass, buoyancy, drag | `Submarine.slx` |

## Filter comparison

Both filters run on the same sensor messages and are compared with the true position. Averages of 10 missions per row:

| Sensors | Drift, `kalman` | Drift, `robot_localization` |
| --- | --- | --- |
| Normal | 3.4 cm | 3.4 cm |
| False DVL readings | 19.0 cm | 3.9 cm |

`robot_localization` ignores false readings; the ported filter accepts them. Draw the errors of the last run with `ros2 run auv_repair_sim plot_filters`.

## Change the vehicle

Every physical number is in `config/vehicle.yaml`, marked `[S]` Simulink, `[C]` your code or `[E]` estimate. Replace the `[E]` values with measurements, then run `colcon build` again. `python3 tools/make_wall_texture.py` redraws the crack.

## Fixed while porting

The real code still has these faults.

| File | Fault | Effect |
| --- | --- | --- |
| `submarine_full.ino`, option 9 | Propeller pin is set HIGH twice | Never drives forward (relays are active-low) |
| `submarine_full.ino`, option 6 | `delay(time_op)` is 10 ms, option 5 uses 5 s | Yaw right does almost nothing |
| `submarine_full.ino`, `setup()` | Propeller pin is never set HIGH | Propeller can start at power-up |
| `submarine_full.ino`, options 7 and 8 | Same tank pairs as pitch (1+2, 3+4) | Cannot roll and pitch with the same pairs |
| `robotic arm code.py` | GPIO 19 is both pitch servo and pump enable | The two outputs conflict |
| `robotic arm code.py`, crack width | Uses the crack's horizontal extent, on a 30% image with the full-size focal length | Reads about 47 mm for an 8 mm crack |
| `robotic arm code.py`, arm angles | Mixes pixels with centimetres | Arm points to the wrong place |
| `Submarine.slx` | Tank holds up to 10 L, the hull displaces 4.9 L | Tank cannot fit; the simulation uses 4 x 50 mL |

## Limits

- Water is clear: no murk, currents or waves.
- The wall is flat, with one dark crack and no other marks.
- The HC-SR04 ultrasonic sensor works only in air, so the simulation uses a sonar. The real vehicle needs one too.
- DVL, depth and GPS readings are true motion plus noise. GPS stops below 0.2 m.
- The propeller cannot reverse, so a missed crack ends the mission and the vehicle surfaces.
- The hull does not lose buoyancy as it leaves the water, so motion at the surface is approximate.
