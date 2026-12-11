# Dual-EKF Localization with ROS 1 Noetic

This project estimates the position, heading, and velocity of a differential-drive robot in **Gazebo**. Two extended Kalman filters (EKFs) from [`robot_localization`](https://github.com/cra-ros-pkg/robot_localization) combine wheel odometry and inertial measurements. The **local EKF** provides continuous motion estimates for control. The **global EKF** also uses GPS to limit drift over longer trajectories.

<p align="center">
  <img src="https://github.com/user-attachments/assets/3bb26043-6604-4c67-9db7-9fa83bdb1e81" width="100%" alt="Estimated global trajectory of the simulated differential-drive robot">
</p>

[Quick start](#quick-start) · [Sensor fusion](#sensor-fusion) · [Configuration](#configuration) · [ROS topics](#ros-topics)

## Quick start

### 1. Install dependencies

These commands assume Ubuntu 20.04, ROS 1 Noetic Desktop-Full, and Bash. Only the driving example in step 5 requires `teleop_twist_keyboard`.

```bash
sudo apt update
sudo apt install git \
  ros-noetic-robot-localization \
  ros-noetic-gazebo-ros-control \
  ros-noetic-diff-drive-controller \
  ros-noetic-hector-gazebo-plugins \
  ros-noetic-teleop-twist-keyboard
```

### 2. Build the workspace

If you already cloned this repository for the [navigation project](https://github.com/p-ioakeimidis/robot-autonomous-navigation), skip the `git clone` command.

```bash
source /opt/ros/noetic/setup.bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
git clone https://github.com/p-ioakeimidis/robot-ekf-localization.git

cd ~/catkin_ws
catkin_make
```

### 3. Launch the simulation and filters

Run each block in a **separate terminal** and leave it running. Wait for the robot to appear in Gazebo before starting the filters.

**Terminal 1 — Gazebo, drive controller, and RViz**

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch first_robot sim.launch
```

**Terminal 2 — Local EKF**

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch local_localization local_ekf.launch
```

**Terminal 3 — Global EKF and GPS conversion**

```bash
source ~/catkin_ws/devel/setup.bash
roslaunch global_localization global_ekf.launch
```

### 4. Check the GPS connection

The [Gazebo GPS plugin](src/first_robot/urdf/gps.urdf.xacro) publishes on `gps_data`, while the [global launch file](src/global_localization/launch/global_ekf.launch) configures `navsat_transform_node` to listen on `/navsat/fix`. Check the active connections in a new terminal.

```bash
source ~/catkin_ws/devel/setup.bash
rostopic info /gps_data
rostopic info /navsat/fix
```

If `/gps_data` has a publisher and `/navsat/fix` has none, keep this relay running to forward the simulated fixes.

```bash
rosrun topic_tools relay /gps_data /navsat/fix
```

The global EKF can publish estimates even when GPS fixes are missing. To verify that the conversion node is producing position measurements, check for a message on `/odometry/gps` in another terminal.

```bash
source ~/catkin_ws/devel/setup.bash
rostopic echo -n 1 /odometry/gps
```

### 5. Drive the robot and inspect the estimates

Start [keyboard control](https://github.com/ros-teleop/teleop_twist_keyboard) in a new terminal.

```bash
source ~/catkin_ws/devel/setup.bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py \
  cmd_vel:=/tu_delft_base_control/cmd_vel \
  _repeat_rate:=10.0 _key_timeout:=0.6
```

Use `i` to drive forward, `j` and `l` to turn, and `k` to stop. To watch the estimates as you drive a short loop, set up RViz as follows.

1. Add a **TF** display and two **Odometry** displays.
2. Assign the odometry displays to `/odometry/filtered_local` and `/odometry/filtered_global`. Choose a different color for each.
3. Set **Fixed Frame** to `odom` to inspect local motion. Switch to `map` to see the robot in the global frame.
4. Return focus to the keyboard control terminal and drive the robot.

## Sensor fusion

Both filters run in parallel with `two_d_mode` enabled. They use the same wheel odometry but select different measurements from the inertial measurement unit (IMU).

| Setting | Local EKF | Global EKF |
|---|---|---|
| Reference frame | `odom` | `map` |
| Configured output rate | 50 Hz | 30 Hz |
| Wheel odometry | Planar velocity and yaw rate | Planar velocity and yaw rate |
| IMU | Yaw, yaw rate, and planar acceleration | Yaw rate |
| GPS | Disabled | Horizontal position from `/odometry/gps` |
| Published transform | `odom → base_footprint` | `map → odom` |

### How GPS corrections work

`navsat_transform_node` uses the GPS fix, IMU heading, and global odometry estimate to express latitude and longitude as Cartesian coordinates in the `map` frame. The global EKF fuses the resulting position measurements.

```mermaid
flowchart TD
    W["Wheel odometry"] --> L["Local EKF"]
    I["IMU"] --> L
    W --> G["Global EKF"]
    I --> G
    I --> N["navsat_transform_node"]
    F["GPS fixes"] --> N
    N -->|GPS position| G
    G -->|Global odometry| N
    L --> O["odom → base_footprint"]
    G --> M["map → odom"]
```

The full transform chain is `map → odom → base_footprint → base_link`. GPS corrections adjust `map → odom`, so the local estimate stays continuous even when the global position shifts.

The two pose markers can overlap in RViz because it transforms both estimates into the same fixed frame. To observe the corrections directly, run `rosrun tf tf_echo map odom` while driving.

## Configuration

| Package | Files | Purpose |
|---|---|---|
| [`first_robot`](src/first_robot) | [Simulation](src/first_robot/launch/sim.launch) · [Robot model](src/first_robot/urdf/v2_robot.urdf.xacro) · [Controller](src/first_robot/config/controllers.yaml) · [RViz](src/first_robot/config/default.rviz) | Gazebo world, robot geometry, sensors, and differential drive |
| [`local_localization`](src/local_localization) | [Launch file](src/local_localization/launch/local_ekf.launch) · [EKF parameters](src/local_localization/config/local_ekf.yaml) | Continuous local state estimation |
| [`global_localization`](src/global_localization) | [Launch file](src/global_localization/launch/global_ekf.launch) · [EKF parameters](src/global_localization/config/global_ekf.yaml) | GPS conversion and global state estimation |

The [occupancy grid files](src/first_robot/maps) are available for visualization and navigation. Both EKFs can run independently of the grid.

## ROS topics

| Topic | Message type | Purpose |
|---|---|---|
| `/tu_delft_base_control/odom` | `nav_msgs/Odometry` | Wheel odometry |
| `/imu` | `sensor_msgs/Imu` | Orientation, angular velocity, and linear acceleration |
| `/gps_data` | `sensor_msgs/NavSatFix` | Simulated GPS fixes |
| `/navsat/fix` | `sensor_msgs/NavSatFix` | GPS input expected by `navsat_transform_node` |
| `/odometry/gps` | `nav_msgs/Odometry` | GPS position in Cartesian coordinates |
| `/odometry/filtered_local` | `nav_msgs/Odometry` | Local state estimate in `odom` |
| `/odometry/filtered_global` | `nav_msgs/Odometry` | Global state estimate in `map` |
| `/tu_delft_base_control/cmd_vel` | `geometry_msgs/Twist` | Linear and angular velocity commands |

## Autonomous navigation

The companion [autonomous navigation repository](https://github.com/p-ioakeimidis/robot-autonomous-navigation) uses these estimates with `move_base`, Navfn, and the Dynamic Window Approach (DWA) to navigate to goals selected in RViz.

## Future work

- Compare both estimates against Gazebo ground truth on repeatable trajectories.
- Evaluate localization during GPS outages and wheel slip.
- Integrate SLAM for online mapping.
- Port the simulation and localization stack to ROS 2.

## Author

[Panagiotis Ioakeimidis](https://github.com/p-ioakeimidis) · Robotics, state estimation, and autonomous navigation
