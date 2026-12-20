# AgileX Limo Navigation & Bringup System Guide

This document summarizes the hardware configuration, verification status of all navigation/bringup launch files, bug fixes applied, TF frame relationships, and operational instructions for the AgileX Limo robot (`agilex@LAB_IP`).

---

## 1. System & Environment Overview

- **Host Machine**: Jetson Linux Tegra kernel `5.10.120-tegra` (aarch64)
- **Host User**: `agilex@LAB_IP`
- **Primary Runtime**: Docker container `limo_humble` (`limo_humble_lasthope:latest`)
- **ROS Distribution**: ROS 2 Humble (`/workspace`)
- **Middleware**: FastRTPS (`rmw_fastrtps_cpp`)

### Hardware Interfaces & Devices
- **Chassis Serial Communication**: `/dev/ttyTHS0` (50 Hz odometry & IMU telemetry)
- **LiDAR Port**: `/dev/ttyUSB0` / `/dev/ydlidar` (YDLIDAR @ `230400` baud, 10 Hz)
- **RGB-D / Camera Devices**: `/dev/video0`, `/dev/video1`

---

## 2. Launch Files Verification Status

| Launch File | Status | Description |
| :--- | :---: | :--- |
| `limo_bringup/launch/limo_start.launch.py` | **WORKING** | Starts `limo_base` chassis driver, `ydlidar_ros2_driver_node`, and static TF transforms (`laser_frame`, `camera_link`, `imu_link`). |
| `limo_bringup/launch/navigation2.launch.py` | **WORKING** | Full Nav2 bringup stack (`map_server`, `amcl`, `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `waypoint_follower`, `velocity_smoother`). |
| `limo_bringup/launch/limo_localization.launch.py` | **WORKING** | Map server + AMCL localization. |
| `limo_bringup/launch/limo_navigation.launch.py` | **WORKING** | Nav2 navigation stack (DWB controller, Navfn planner, Behavior server). |
| `limo_bringup/launch/limo_start_navigation.launch.py` | **WORKING** | Integrated localization + navigation bringup with top-level lifecycle management. |
| `limo_bringup/launch/cartographer.launch.py` | **WORKING** | Cartographer 2D real-time SLAM. |
| `limo_bringup/launch/occupancy_grid.launch.py` | **WORKING** | Cartographer occupancy grid submap publisher. |
| `rf2o_laser_odometry/launch/rf2o_laser_odometry.launch.py` | **WORKING** | Laser scan-matching odometry. |
| `limo_bringup/launch/limon_teletop_keyboard.launch.py` | **WORKING** | Keyboard teleoperation node. |

---

## 3. Key Fixes Applied

1. **AMCL Motion Model Plugin (ROS 2 Humble Migration)**:
   - Fixed `robot_model_type: "differential"` to `robot_model_type: "nav2_amcl::DifferentialMotionModel"` in `navigation2.yaml` and `amcl_params.yaml`.
   - Enabled `set_initial_pose: true` with default `initial_pose` coordinates to immediately initialize the particle filter.

2. **Recoveries to Behaviors Migration**:
   - Replaced deprecated ROS 2 Foxy `nav2_recoveries` / `recoveries_server` with ROS 2 Humble `nav2_behaviors` / `behavior_server`.
   - Updated behavior plugins: `nav2_behaviors/Spin`, `nav2_behaviors/BackUp`, `nav2_behaviors/DriveOnHeading`, `nav2_behaviors/Wait`.

3. **Cartographer Crash Fix (`sensor_bridge.cpp` assertion failure)**:
   - Fixed assertion failure `points.points.back().time <= 0.f (nan vs. 0)` in `cartographer_ros` by setting `scan_msg->time_increment = 0.0` in `ydlidar_ros2_driver_node.cpp`.
   - Aligned `limo_lds_2d.lua` frame definitions with namespaced frames (`limo1_base_link`, `limo1_odom`).

4. **Launch File Node Import Fix**:
   - Replaced invalid `from nav2_common.launch import Node` with standard `from launch_ros.actions import Node` across launch files.

5. **Map Assets**:
   - Installed `warehouse_tg30_12th.yaml` and `warehouse_tg30_12th.pgm` into `limo_bringup/maps/` and rebuilt `limo_bringup`.

---

## 4. TF Frames Tree

```
map
 └── limo1_odom  (Broadcaster: amcl / cartographer_node)
      └── limo1_base_link  (Broadcaster: /limo1/limo_base @ ~50.2 Hz)
           ├── limo1_laser_frame   (Broadcaster: tf2_ros static transform)
           ├── limo1_camera_link  (Broadcaster: tf2_ros static transform)
           └── limo1_imu_link     (Broadcaster: tf2_ros static transform)
```

### Transform Details:
- **`map` $\rightarrow$ `limo1_odom`**:
  - **Broadcaster**: `amcl` (during localization) / `cartographer_node` (during SLAM)
  - **Translation**: `[0.000, 0.000, 0.000]` *(initial pose origin)*
  - **Rotation $(x,y,z,w)$**: `[0.0, 0.0, 0.0, 1.0]`

- **`limo1_odom` $\rightarrow$ `limo1_base_link`**:
  - **Broadcaster**: `/limo1/limo_base`
  - **Update Rate**: `~50.2 Hz`
  - **Buffer Length**: `~4.3 - 4.5 s`

- **`limo1_base_link` $\rightarrow$ `limo1_laser_frame`**:
  - **Translation**: `x: 0.18 m`, `y: 0.0 m`, `z: 0.0 m`

- **`limo1_base_link` $\rightarrow$ `limo1_camera_link`**:
  - **Translation**: `x: 0.18 m`, `y: 0.0 m`, `z: 0.18 m`

- **`limo1_base_link` $\rightarrow$ `limo1_imu_link`**:
  - **Translation**: `x: 0.0 m`, `y: 0.0 m`, `z: 0.0 m`

---

## 5. Usage & Operation Commands

### Step 1: Start Robot Base & LiDAR
Open a terminal and run:
```bash
docker exec -it limo_humble bash
source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash
ros2 launch limo_bringup limo_start.launch.py
```

### Step 2 (Option A): Run Autonomous Navigation (Known Map)
In a second terminal:
```bash
docker exec -it limo_humble bash
source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash
ros2 launch limo_bringup navigation2.launch.py
```

### Step 2 (Option B): Run Cartographer SLAM (Mapping)
In a second terminal:
```bash
docker exec -it limo_humble bash
source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash
ros2 launch limo_bringup cartographer.launch.py
```

### Step 3: Keyboard Teleoperation
```bash
docker exec -it limo_humble bash
source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/limo1_cmd_vel
```
