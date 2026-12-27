# AUV Crack Repair Simulation: Project Guide

An autonomous underwater vehicle (AUV) dives in a pool, finds a crack in a concrete wall, presses itself against the wall, fills the crack with a 3-servo arm, and surfaces.

It combines two projects into one ROS 2 package, `auv_repair_sim`:

- [AUV-System](https://github.com/SagnikMitra023/AUV-System): ballast tanks, propeller, fins, navigation filter, Simulink model
- [Autonomous-Repair-System](https://github.com/SagnikMitra023/Autonomous-Repair-System): crack detection and the repair arm

**Software:** Ubuntu 26.04 (WSL or native), ROS 2 Lyrical, Gazebo Jetty, Python 3, OpenCV

## Contents

1. [Setup](#1-setup)
2. [Run](#2-run)
3. [Package structure](#3-package-structure)
4. [How the parts connect](#4-how-the-parts-connect)
5. [The code, step by step](#5-the-code-step-by-step)
6. [The mission, step by step](#6-the-mission-step-by-step)
7. [Change and test it](#7-change-and-test-it)
8. [Troubleshooting](#8-troubleshooting)
9. [Filter comparison](#9-filter-comparison)
10. [Results and limits](#10-results-and-limits)

---

## 1. Setup

ROS 2 Lyrical must already be installed.

**Step 1: Install the packages**

```bash
sudo apt install unzip ros-lyrical-ros-gz ros-lyrical-xacro ros-lyrical-robot-localization ros-lyrical-rqt-image-view python3-opencv python3-numpy python3-matplotlib
```

**Step 2: Copy the workspace into WSL.** Keep it in the WSL home folder; builds under `/mnt/c` are slower.

```bash
cd ~
cp "$(ls -t /mnt/c/Users/*/Downloads/auv_ws*.zip | head -1)" ~/auv_ws_new.zip
unzip auv_ws_new.zip
```

**Step 3: Build**

```bash
cd ~/auv_ws
source /opt/ros/lyrical/setup.bash
colcon build
```

Do not use `--symlink-install`. It failed with the Python tools this was tested with.

**Step 4: Load ROS and the workspace in every new terminal**

```bash
echo 'source /opt/ros/lyrical/setup.bash' >> ~/.bashrc
echo 'source ~/auv_ws/install/setup.bash' >> ~/.bashrc
source ~/.bashrc
```

Skip this step if the lines are already in `~/.bashrc`.

**Step 5: Check**

```bash
ros2 pkg executables auv_repair_sim
```

This lists ten programs: `arm`, `compare`, `crack_detector`, `firmware`, `kalman`, `mission`, `plot_filters`, `sealant`, `sensors`, `teleop`.

---

## 2. Run

### Automatic mission

```bash
ros2 launch auv_repair_sim sim.launch.py
```

It takes about 90 seconds. The terminal prints every step and the repair result.

| Option | Effect |
| --- | --- |
| `view:=true` | Opens a window with the detected crack drawn on the camera image |
| `gui:=false` | Runs without the Gazebo window |
| `mission:=false` | Turns the automatic mission off, for manual control |
| `filter:=robot_localization` | Steers with `robot_localization` instead of the ported Kalman filter |
| `bad_dvl:=true` | Adds false DVL readings, about one every 5 seconds |
| `markers:=false` | Hides the coloured balls that show the estimated positions |

### Manual control

Terminal 1:

```bash
ros2 launch auv_repair_sim sim.launch.py mission:=false
```

Terminal 2 (click on it before pressing keys):

```bash
ros2 run auv_repair_sim teleop
```

| Key | Action |
| --- | --- |
| Up / Down arrow | Rise / dive 10 cm, then hold that depth |
| Left / Right arrow | Turn 10°; works only while moving forward |
| W / S | Faster / slower by 0.05 m/s |
| Space | Stop and hold this depth |
| R | Back to the start point (simulation only) |
| Q | Surface and quit |

The status line shows current/target. `depth 0.85/1.00 m` means it is at 0.85 m and heading for 1.00 m.

---

## 3. Package structure

```text
auv_ws/src/auv_repair_sim/
├── launch/sim.launch.py        starts everything
├── config/
│   ├── robot_localization.yaml settings of the robot_localization filter
│   ├── vehicle.yaml            every physical number: mass, tanks, fins, arm, noise
│   ├── bridge.yaml             which topics pass between Gazebo and ROS 2
│   ├── crack.yaml              true crack position, used only for scoring
│   ├── gui.config              Gazebo window layout
│   └── model.yml.gz            trained Structured Forest edge model
├── models/auv.xacro            the vehicle: hull, tanks, fins, arm, sensors
├── worlds/pool.sdf.xacro       the pool: water, wall, floor, lights
├── media/wall.jpg              wall picture with the crack
├── tools/make_wall_texture.py  draws the wall and the crack
├── auv_repair_sim/             Python code (section 5)
└── test/                       automatic tests
```

Most nodes are split in two: the calculation in one file (`kalman.py`) and the ROS 2 part in another (`kalman_node.py`). The calculation can then be tested without starting the simulator.

---

## 4. How the parts connect

```mermaid
flowchart LR
  G[Gazebo] -->|camera, sonar| C[crack_detector]
  G -->|IMU, true motion| S[sensors]
  S -->|IMU, DVL, depth, GPS| K[kalman]
  S -->|same messages| L[robot_localization]
  K --> E[compare]
  L --> E
  C -->|crack position| M[mission]
  C -->|crack end| A[arm]
  E -->|chosen position| M
  E -->|position| A
  M -->|valves, pumps, propeller, fins| F[firmware]
  T[teleop] -.->|instead of mission| F
  M -->|crack path| A
  F --> G
  A -->|joint angles| G
  A -->|pump on| R[sealant]
  R -->|beads| G
```

| Topic | Content | From → to |
| --- | --- | --- |
| `/auv/camera`, `/auv/sonar`, `/auv/imu` | Sensor data | Gazebo → nodes |
| `/auv/imu/data`, `/auv/dvl`, `/auv/depth`, `/auv/gps` | Motion, velocity, depth, surface position | sensors → both filters |
| `/filters/kalman`, `/filters/robot_localization` | Position from each filter | filters → compare |
| `/auv/odom` | Position from the chosen filter | compare → mission, arm, teleop |
| `/crack/center_px`, `/crack/path`, `/crack/width_mm` | Detected crack | crack_detector → mission, arm |
| `/auv/valves`, `/auv/pumps`, `/auv/propeller`, `/auv/servos` | Actuator commands | mission or teleop → firmware |
| `/arm/repair_path`, `/arm/status` | Repair request and reply | mission ↔ arm |
| `/arm/pump` | Repair pump on/off | arm → sealant |
| `/ground_truth/odom` | True motion from the simulator | Gazebo → sensors, sealant, firmware, compare |

The mission never reads the true position. It uses only the filter, sonar and camera, as a real vehicle would.

**World axes:** x points towards the wall, y to the left, z up. The water surface is z = 0, so a depth of 1.1 m is z = -1.1.

---

## 5. The code, step by step

### Step 1: Launch file (`launch/sim.launch.py`)

1. Builds the Gazebo world from the xacro templates and `vehicle.yaml`.
2. Starts Gazebo with that world.
3. Starts `parameter_bridge`, which copies messages between Gazebo and ROS 2.
4. Starts the support nodes and both position filters, and the mission unless `mission:=false`.

All nodes use simulation time, so they stay in step if Gazebo runs slower than real time.

### Step 2: Vehicle model (`models/auv.xacro`)

Mass (5 kg), hull volume (0.0049 m³) and the drag value 5 come from `Submarine.slx`. The model computes the hull length from the volume, 0.48 m.

**Buoyancy.** The vehicle neither sinks nor rises when its mass equals the mass of the displaced water:

```text
air needed = mass / water density - hull volume
           = 5 / 1000 - 0.0049 = 0.0001 m³ = 100 mL
```

Four tanks hold up to 50 mL of air each, so neutral is 25 mL per tank. More air makes it rise, less makes it sink. With no air, the net downward force is about 0.98 N.

| Physics | Gazebo plugin |
| --- | --- |
| Fixed buoyancy of the hull | Buoyancy |
| Air in each ballast tank | BuoyancyEngine, one per tank |
| Water drag, F = k · v · \|v\| | Hydrodynamics |
| Fin forces | LiftDrag |
| Propeller | Thruster |
| Fin and arm servos | JointPositionController |

### Step 3: Actuators (`firmware.py`, `firmware_node.py`)

Replaces the Arduino. It has the same nine options as `submarine_full.ino`, but uses a timer instead of `delay()`, so it can still react during an action.

Every 0.05 s it updates the air in each tank:

```python
flow = self.pumps[i] * self.pump_rate - self.valves[i] * self.valve_rate
self.air[i] = min(self.tank_max, max(0.0, self.air[i] + flow * dt))
```

An open valve lets water in, so there is less air. A running pump pushes water out, so there is more air. Tanks 1 and 2 are at the front, 3 and 4 at the rear; 1 and 3 are left, 2 and 4 right.

### Step 4: Sensors (`sensor_node.py`)

Prepares the messages for both filters, so they always work with identical data. It takes the true motion from Gazebo and adds random noise to imitate three sensors:

| Sensor | Measures | Rate | Noise (standard deviation) |
| --- | --- | --- | --- |
| DVL | Velocity | 10 Hz | 0.01 m/s |
| Depth sensor | Depth | 10 Hz | 0.01 m |
| GPS | x and y position | 1 Hz | 0.3 m |

GPS stops below 0.2 m, because its radio signal does not travel through water. The camera and sonar are simulated by Gazebo directly.

The IMU also comes from Gazebo, at 250 Hz. The node averages every 5 samples to get 50 Hz, as real IMUs do internally. Without averaging, the short bump when touching the wall is either missed or counted five times too strongly.

### Step 5: Position estimate (`kalman.py`, `kalman_node.py`)

A port of `Imu_Motion_Tracking.m`. The MATLAB file calls it an EKF, but its equations are linear, so it is a **linear Kalman filter**. Heading is estimated separately with a complementary filter. The state holds position and velocity:

```text
x = [east, north, up, v_east, v_north, v_up]
```

**Predict**, at 50 Hz from the IMU:

1. Blend the gyro and compass into one heading (95% gyro, 5% compass).
2. Rotate the measured acceleration into world axes and subtract gravity.
3. Smooth it with a 4 Hz low-pass filter.
4. Move the state forward and let the uncertainty grow: `P = F P Fᵀ + Q`.

**Correct**, whenever a DVL, depth or GPS reading arrives:

```python
K = self.P @ H.T @ np.linalg.inv(H @ self.P @ H.T + R)   # how much to trust the reading
self.x = self.x + K @ (z - H @ self.x)                   # move the estimate towards it
self.P = (np.eye(6) - K @ H) @ self.P                    # uncertainty shrinks
```

Depth stays accurate because it is measured directly. Sideways position drifts slowly underwater, because only velocity is measured there. Step 8 shows how the camera corrects this.

The process noise `Q` is much smaller than in the MATLAB file. The original values made the estimate wander by 5 to 10 mm while the vehicle was docked, too much for a bead with an 8 mm radius.

### Step 6: Crack detection (`vision.py`, `crack_node.py`)

Runs on every camera image (5 per second) when the wall is closer than 2.5 m:

1. **Improve the image:** CLAHE contrast, gamma correction if dark, light blur.
2. **Find edges:** Structured Forest model. If `cv2.ximgproc` is missing, Canny is used.
3. **Close small gaps** in the edges and group them into regions.
4. **Keep dark lines:** pixels darker than 62% of the surrounding wall brightness.
5. **Reject wrong shapes:** a crack must be at least 4 times longer than wide, and 3 cm to 1 m long.
6. **Trace it:** split the longest candidate into 15 sections and take the middle of each.
7. **Convert to real size** with the sonar distance:

```text
size in metres = size in pixels × distance / focal length (500 px)
crack width    = dark area / crack length
```

### Step 7: Vehicle control (`pilot.py`)

Shared by the mission and the keyboard control, at 10 Hz.

**Depth.** A PID controller calculates the force needed, then the matching air volume. Valves or pumps run until the tanks hold that amount:

```python
force = clamp(1.2 * e - 6.0 * vz + self.zi, -0.9, 0.9)      # N; e = depth error, vz = vertical speed
want = self.v_neutral + force / self.rho_g * 1e6            # mL of air
```

A 1.5 mL dead band stops the relays from switching constantly.

**Heading.** The rudder turns the vehicle towards the target heading, limited to ±30°. The side fins keep it level.

**Speed.** The propeller can only be on or off, so it is pulsed. Longer "on" time gives more average thrust. The base value comes from the drag: thrust needed = 5 · speed².

### Step 8: Repair arm (`arm.py`, `arm_node.py`)

Points the nozzle at each of the 15 crack points in turn:

1. **Pixel → camera:** use the sonar distance to get metres.
2. **Camera → world:** add the estimated vehicle position.
3. **World → arm shoulder:** recalculated 10 times per second, so the aim follows if the vehicle slides.
4. **Shoulder → servo angles:** the same formulas as `robotic arm code.py`:

```python
yaw   = atan2(y, x)
pitch = atan2(z, hypot(x, y))
roll  = 0
```

The arm has a fixed length of 15 cm, so it aims at the point and does not touch it. It starts only if the gap between nozzle and wall is 0 to 8 cm for every point.

**Camera correction.** During the repair, the arm compares where the camera sees the far end of the crack with where the stored path has it. The difference is the drift of the position estimate, and the aim is shifted by it. Jumps above 15 mm are ignored as wrong detections.

### Step 9: Repair result (`sealant_node.py`)

Uses the true vehicle position to calculate where the nozzle really points, and draws a white bead there. At the end it prints:

- **Coverage:** share of the true crack line within 8 mm of a bead.
- **Aiming error:** average distance from the beads to the true crack.

The mission cannot see these values, so the score is independent.

### Step 10: Mission and keyboard (`mission_node.py`, `teleop_node.py`)

Both build on `pilot.py`. The mission is a state machine (section 6). `teleop` reads the keys and changes the target depth, heading and speed. It refuses to start while the mission is running, so the two never fight over the actuators.

---

## 6. The mission, step by step

```mermaid
stateDiagram-v2
  [*] --> WAIT
  WAIT --> DIVE: 3 s
  DIVE --> TRANSIT: at 1.1 m
  TRANSIT --> APPROACH: crack seen, wall closer than 1.8 m
  APPROACH --> DOCK: bumper at the wall
  DOCK --> INSPECT: settled
  INSPECT --> REPAIR: 8 measurements
  REPAIR --> SURFACE: arm done, or crack out of reach
  SURFACE --> DONE: floating
  TRANSIT --> SURFACE: no crack found
  DOCK --> SURFACE: cannot settle
```

| State | What the vehicle does |
| --- | --- |
| WAIT | Waits until 3 s of simulation time, so the sensors are running |
| DIVE | Floods the tanks and settles at 1.1 m |
| TRANSIT | Drives at 0.25 m/s towards the rough crack location, slower near the wall |
| APPROACH | Steers to the detected crack at 0.12 m/s and matches its depth |
| DOCK | Four bumper tips touch the wall; the propeller stays on to hold it there |
| INSPECT | Takes 8 crack measurements and uses the median |
| REPAIR | The arm follows the crack with the pump on, about 9 s |
| SURFACE | Propeller off, tanks emptied |
| DONE | Floats at the surface |

DIVE, TRANSIT, APPROACH, DOCK, INSPECT and REPAIR also have time limits. If one runs out, the vehicle surfaces.

**Why it docks:** one forward-only propeller cannot hold the vehicle still in open water. Pressing four bumper tips against the wall keeps it steady and square to the wall.

---

## 7. Change and test it

**Change the vehicle.** Edit `config/vehicle.yaml`. Each value is marked:

- `[S]` from the Simulink model
- `[C]` from the original code
- `[E]` estimate; replace it with a measured value

Then rebuild and open a new terminal:

```bash
cd ~/auv_ws && colcon build
```

**Change the crack.** Edit the values at the top of `tools/make_wall_texture.py`, run it, then rebuild:

```bash
cd ~/auv_ws/src/auv_repair_sim && python3 tools/make_wall_texture.py
```

**Run the tests:**

```bash
sudo apt install python3-pytest
cd ~/auv_ws/src/auv_repair_sim && python3 -m pytest test
```

They check the arm geometry, the tank logic, the Kalman filter, and that the model keeps the mass and volume from `vehicle.yaml`.

**Look inside a running simulation:**

```bash
ros2 topic echo /mission/state        # current mission step
ros2 topic echo /auv/tank_air_ml      # air in each tank
ros2 topic echo /crack/width_mm       # measured crack width
```

---

## 8. Troubleshooting

| Problem | Solution |
| --- | --- |
| `Could not get lock /var/lib/dpkg/lock-frontend` | Ubuntu is updating itself. Wait; do not delete the lock file. |
| `Package 'auv_repair_sim' not found` | Run `colcon build` in `~/auv_ws`, then `source ~/.bashrc`. |
| Gazebo window is black or crashes | Run `export LIBGL_ALWAYS_SOFTWARE=1`, then launch again. |
| Keys do nothing | Click on terminal 2, and check that terminal 1 uses `mission:=false`. |
| Vehicle does not turn | Press W first. The rudder needs water flowing past it. |
| `AT WALL: press R` | It cannot reverse. Press R to go back to the start. |
| `robot_localization is not installed` | Run `sudo apt install ros-lyrical-robot-localization`. |
| Changes in `vehicle.yaml` have no effect | Run `colcon build` again. |
| Red `process has died` lines after `Ctrl+C` | Normal when stopping. |

---

## 9. Filter comparison

Two filters run at the same time on the same sensor messages:

- **`kalman`:** the port of the MATLAB filter, 6 values, about 60 lines of code.
- **`robot_localization`:** the standard ROS 2 package, an extended Kalman filter with 15 values, including orientation and acceleration.

`compare_node.py` measures both against the true position from Gazebo and passes the chosen one to the vehicle.

**Run it**

```bash
ros2 launch auv_repair_sim sim.launch.py                                            # normal sensors
ros2 launch auv_repair_sim sim.launch.py bad_dvl:=true                              # with false DVL readings
ros2 launch auv_repair_sim sim.launch.py bad_dvl:=true filter:=robot_localization   # robot_localization steers
```

In Gazebo, three balls float above the vehicle: white is the true position, blue is `kalman`, orange is `robot_localization`. The result table appears in the terminal when the mission ends or after `Ctrl+C`. Then draw the error plot:

```bash
ros2 run auv_repair_sim plot_filters
```

It saves a picture next to the data in `~/auv_filter_logs`.

![Errors of both filters in one mission with false DVL readings](filter_comparison.png)

**Results** (averages; 10 missions per row, five starting positions, each filter steering in half of them)

| Sensors | Measure | `kalman` | `robot_localization` |
| --- | --- | --- | --- |
| Normal | Horizontal drift underwater | 3.4 cm | 3.4 cm |
| Normal | Crack covered when steering | 90 to 100% | 97 to 100% |
| False DVL readings | Horizontal drift underwater | 19.0 cm | 3.9 cm |
| False DVL readings | Crack covered when steering | 43 to 97% | 87 to 100% |

**What this shows**

- With normal sensors, both filters are equally accurate. The sensors set the limit, not the filter.
- With false readings, `robot_localization` drifts about five times less, because it ignores readings that are far from what it expects. The ported filter accepts everything. It has no outlier rejection yet; adding it would probably close most of the gap.
- Both start with a horizontal offset of several centimetres, because GPS at the surface has 0.3 m noise. The offset does not disturb the repair, because the vehicle steers to the crack it sees.

**The rejection limit needs care.** Touching the wall changes the speed by about 0.12 m/s at once. With a limit of 5 standard deviations, `robot_localization` treated the correct readings after contact as false and drifted 70 cm. Averaging the IMU samples and raising the limit to 20 fixed it.

---

## 10. Results and limits

**Results** from 10 simulated missions with normal sensors, two from each of five starting positions:

| Measure | Result |
| --- | --- |
| Missions that completed the repair | 10 of 10 |
| Crack covered | 90 to 100% |
| Mean aiming error | 1.5 to 5.1 mm |

The detector reads the crack as about 8.6 mm wide; the true width is 8 mm. With no crack on the wall, the vehicle gives up and surfaces.

**Limits**

- Fin size, propeller thrust, pump and valve speeds, tank positions, bumper and arm position are estimates. Real motion will differ until they are measured.
- The water is clear and still. The wall is flat, with one dark crack and no other marks.
- DVL, depth and GPS are true motion plus noise, not full sensor models. The false DVL readings are random jumps, not recorded faults.
- The bumper and the underwater sonar are not in the original repositories. The real vehicle would need both, or thrusters for hovering.
- Motion right at the water surface is approximate.

Faults found in the original code while porting it are listed in the package's `README.md`.
