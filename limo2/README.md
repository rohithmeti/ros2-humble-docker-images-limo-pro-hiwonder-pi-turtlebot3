# limo2: ROS 2 workspace

| | |
|---|---|
| Robot | AgileX Limo Pro with camera and screw jack |
| Address | 192.168.0.141 |
| ROS 2 runs | directly on the robot (no container) |
| System | Ubuntu 22.04.5 LTS aarch64 kernel 5.15.148-tegra ROS_DISTRO=humble |
| Copied on | 2026-12-20 |

This is a copy of the code and settings on the robot. The laptop does not build it (`COLCON_IGNORE`).

**Docker image:** none, ROS 2 runs directly on this robot.

The addresses below are from our own network. `scripts/vda5050/...` belongs to our fleet manager, which is in a separate repository.

## Log in

| | |
|---|---|
| User | `agilex` |
| Password | ask the robot owner |
| IP address | `192.168.0.141` |
| MAC address | `54:ef:33:9f:e7:84` |
| Wi-Fi network | `fleet` |

```bash
ssh agilex@192.168.0.141
# ROS 2 runs directly on this robot, no container
```

The fleet scripts find the robot by its MAC address, so they still work if its IP changes.

To look at ROS topics on the robot, use the same settings as the fleet:

```bash
source /opt/ros/humble/setup.bash && source /home/agilex/agilex_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0
export CYCLONEDDS_URI=file:///home/agilex/vda5050_ws/cyclonedds_localhost.xml
ros2 topic list
```

## Start and stop

Use the dashboard, or from the laptop:

```bash
cd ~/ros2_fleet/scripts/vda5050
./Fleet_VDA_map2.sh start  --robots limo2
./Fleet_VDA_map2.sh status --robots limo2
./Fleet_VDA_map2.sh stop   --robots limo2
```

By hand, on the robot, in two terminals: `ros2 launch limo_bringup limo_start.launch.py use_apriltag:=true tag_size:=0.040`, then `ros2 launch /home/agilex/agilex_ws/map2_tmp/limo2_navigation_map2.launch.py`.

Logs on the robot: `/home/agilex/agilex_ws/vda_logs/` (`hw` drivers, `nav` navigation, `vda5050` link to the laptop, `payload` jack, `shelf_ops` docking).

## Settings to know

| Setting | Value |
|---|---|
| Top speed | 0.35 m/s |
| Goal tolerance | 0.20 m, 0.6 rad |
| Start position (dock, Map 2) | x -0.6016, y 0.0244, yaw -1.99 |
| Robot radius / inflation | 0.20 m / 0.22 m |

| What | File (in `agilex_ws/`) |
|---|---|
| Nav2 settings | `map2_tmp/navi_map2.yaml` |
| Map | `map2_tmp/momap_cleaned.yaml` |
| Shelf docking settings | `src/limo2_pallet_docking/config/*.yaml` |
| Camera and tag launch | `src/limo_bringup/launch/limo2_apriltag.launch.py` |
| Link to the laptop: broker, topics | `../vda5050_ws/src/fleet_vda5050_robot/config/limo2.yaml` |

Files ending in `.bak_...` are older versions kept before a change.

## Known issues

- **Wi-Fi cut in and out on 2026-12-20** with 65 % of packets lost. It was working again later that day.
- **The jack controller (ESP32) drops off USB.** It was missing again on 2026-12-20. Check the cable; limo2 takes no deliveries without it.
- The lidar and the ESP32 use the same USB chip. A USB rule ties the lidar to port 1-2.4, so always plug the lidar into that port.

**Jack and shelf docking:** see [JACK_AND_DOCKING.md](JACK_AND_DOCKING.md).

## What is here

| Folder | On the robot | What it is |
|---|---|---|
| `agilex_ws/` | `/home/agilex/agilex_ws` | drivers, robot model, Nav2 settings, maps |
| `agilex_ws/map2_tmp/` | `/home/agilex/agilex_ws/map2_tmp` | Nav2 launch, settings and map used for Map 2 |
| `vda5050_ws/` | `/home/agilex/vda5050_ws` | VDA 5050 node that talks to the fleet manager |
| `esp32_jack/` | `/home/agilex/esp32_jack` | screw-jack server and ESP32 firmware |
| `agilex_ws/src/limo2_pallet_docking/` | same path in `agilex_ws` | AprilTag shelf docking: pick and drop |
| `system/` | | installed ROS and Python packages, USB rules |

Packages in `agilex_ws/src`: `.devcontainer`, `.vscode`, `OrbbecSDK_ROS2`, `YDLidar-SDK`, `catmux`, `costmap_converter`, `docs`, `limo2_pallet_docking`, `limo_base`, `limo_bringup`, `limo_description`, `limo_msgs`, `limo_visions`, `mycobot_ros2`, `navigation2`, `navigation2_old_degraded_1.1.14`, `not_being_used`, `rf2o_laser_odometry`, `teb_local_planner`, `tf_test`, `voice_control`, `ydlidar_ros2`.

## Put it back on a robot

1. Install Ubuntu 22.04 and ROS 2 Humble, then the packages in `system/ros_packages.txt`.
2. Copy `agilex_ws/` to `/home/agilex/agilex_ws` and `vda5050_ws/` to `/home/agilex/vda5050_ws`.
3. Build:
   ```bash
   source /opt/ros/humble/setup.bash
   cd /home/agilex/agilex_ws && rosdep install --from-paths src --ignore-src -y && colcon build --symlink-install
   cd /home/agilex/vda5050_ws && colcon build --symlink-install
   ```
4. Add the USB rules from `system/udev_rules.txt` on the robot itself, so the lidar and motor board get the right names.
5. Start it from the laptop: `scripts/vda5050/Fleet_VDA_map2.sh start --robots limo2`.

## Where the third-party packages came from

| Package | Source | Commit | Files changed on the robot |
|---|---|---|---|
| `YDLidar-SDK` | https://github.com/YDLIDAR/YDLidar-SDK.git | `2b7e756` | 1 |
| `OrbbecSDK_ROS2` | https://github.com/orbbec/OrbbecSDK_ROS2.git | `ae8df6e` | 8 |
| `mycobot_ros2` | https://github.com/elephantrobotics/mycobot_ros2.git | `c3db344` | 0 |
| `rf2o_laser_odometry` | https://github.com/MAPIRlab/rf2o_laser_odometry.git | `e00a10e` | 2 |
| `navigation2` | https://github.com/ros-navigation/navigation2.git | `3c3db59d` | 1 |
| `navigation2_old_degraded_1.1.14` | https://github.com/ros-planning/navigation2.git | `77e43865` | 2 |
| `costmap_converter` | https://github.com/rst-tu-dortmund/costmap_converter.git | `9565858` | 3 |
| `teb_local_planner` | https://github.com/rst-tu-dortmund/teb_local_planner.git | `e4562a6` | 2 |

The robot password was blanked out in: `agilex_ws/src/docker_setup.sh`, `agilex_ws/src/readme.md`, `agilex_ws/src/docs/README.md`.
