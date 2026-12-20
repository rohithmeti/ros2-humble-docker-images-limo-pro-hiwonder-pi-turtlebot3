# limo1: ROS 2 workspace

| | |
|---|---|
| Robot | AgileX Limo Pro |
| Address | 192.168.0.179 |
| ROS 2 runs | Docker container `limo1_humble` |
| System | Ubuntu 22.04.5 LTS aarch64 kernel 5.10.120-tegra ROS_DISTRO=humble |
| Copied on | 2026-12-20 |

This is a copy of the code and settings on the robot. The laptop does not build it (`COLCON_IGNORE`).

**Docker image:** [`rohithmeti2005/amr-fleet:limo1`](https://hub.docker.com/r/rohithmeti2005/amr-fleet/tags?name=limo1). See the [main README](../README.md) for how to run it.

The addresses below are from our own network. `scripts/vda5050/...` belongs to our fleet manager, which is in a separate repository.

## Log in

| | |
|---|---|
| User | `agilex` |
| Password | ask the robot owner |
| IP address | `192.168.0.179` |
| MAC address | `54:ef:33:9f:e8:7a` |
| Wi-Fi network | `fleet` |

```bash
ssh agilex@192.168.0.179
docker start limo1_humble          # if the container is not running
docker exec -it limo1_humble bash     # ROS 2 is inside the container
```

The fleet scripts find the robot by its MAC address, so they still work if its IP changes.

To look at ROS topics on the robot, use the same settings as the fleet:

```bash
source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0
export CYCLONEDDS_URI=file:///root/vda5050_ws/cyclonedds_localhost.xml
ros2 topic list
```

## Start and stop

Use the dashboard, or from the laptop:

```bash
cd ~/ros2_fleet/scripts/vda5050
./Fleet_VDA_map2.sh start  --robots limo1
./Fleet_VDA_map2.sh status --robots limo1
./Fleet_VDA_map2.sh stop   --robots limo1
```

By hand, on the robot, in two terminals: `ros2 launch limo_bringup limo_start.launch.py`, then `ros2 launch /workspace/map2_tmp/limo1_navigation_map2.launch.py`.

Logs on the robot: `/workspace/vda_logs/` (`hw` drivers, `nav` navigation, `vda5050` link to the laptop).

## Settings to know

| Setting | Value |
|---|---|
| Top speed | 0.35 m/s |
| Goal tolerance | 0.20 m, 0.6 rad |
| Start position (dock, Map 2) | x 0.0, y -0.2, yaw -1.99 |
| Robot radius / inflation | 0.10 m / 0.25 m |

| What | File (in `workspace/`) |
|---|---|
| Nav2 settings | `map2_tmp/navigation2_map2.yaml` |
| Map | `map2_tmp/momap_cleaned.yaml` |
| Second (small) lidar | `map2_tmp/tmini_scan2.yaml` |
| Bringup | `src/limo_bringup/launch/limo_start.launch.py` |
| Link to the laptop: broker, topics | `../vda5050_ws/src/fleet_vda5050_robot/config/limo1.yaml` |

Files ending in `.bak_...` are older versions kept before a change.

## Known issues

- **Wi-Fi drops while it still looks connected** (14 December). The robot stops by itself. Restart it and check the antenna.
- **Disk about 91 % full.** The biggest item is a 13 GB Docker image backup, `~/limo_humble_v2.tar`. Copy it elsewhere before deleting it.
- Two lidars: the main one gives `/limo1/scan`; the small one, mounted lower, is used only to see obstacles.

## What is here

| Folder | On the robot | What it is |
|---|---|---|
| `workspace/` | `/workspace` | drivers, robot model, Nav2 settings, maps |
| `workspace/map2_tmp/` | `/workspace/map2_tmp` | Nav2 launch, settings and map used for Map 2 |
| `vda5050_ws/` | `/root/vda5050_ws` | VDA 5050 node that talks to the fleet manager |
| `system/` | | installed ROS and Python packages, USB rules, container settings |

Packages in `workspace/src`: `.devcontainer`, `.vscode`, `OrbbecSDK_ROS2`, `YDLidar-SDK`, `catmux`, `costmap_converter`, `docs`, `limo_base`, `limo_bringup`, `limo_description`, `limo_msgs`, `limo_visions`, `mycobot_ros2`, `navigation2`, `rf2o_laser_odometry`, `teb_local_planner`, `tf_test`, `voice_control`, `ydlidar_ros2`.

## Put it back on a robot

1. Install Ubuntu 22.04 and ROS 2 Humble in the container, then the packages in `system/ros_packages.txt`.
2. Copy `workspace/` to `/workspace` and `vda5050_ws/` to `/root/vda5050_ws`.
3. Build:
   ```bash
   source /opt/ros/humble/setup.bash
   cd /workspace && rosdep install --from-paths src --ignore-src -y && colcon build --symlink-install
   cd /root/vda5050_ws && colcon build --symlink-install
   ```
4. Add the USB rules from `system/udev_rules.txt` on the robot itself, so the lidar and motor board get the right names.
5. Start it from the laptop: `scripts/vda5050/Fleet_VDA_map2.sh start --robots limo1`.

The container image is not stored here; only its settings are.

## Where the third-party packages came from

| Package | Source | Commit | Files changed on the robot |
|---|---|---|---|
| `teb_local_planner` | https://github.com/rst-tu-dortmund/teb_local_planner.git | `e4562a6` | 0 |
| `mycobot_ros2` | https://github.com/elephantrobotics/mycobot_ros2.git | `c3db344` | 0 |
| `rf2o_laser_odometry` | https://github.com/MAPIRlab/rf2o_laser_odometry.git | `e00a10e` | 4 |
| `YDLidar-SDK` | https://github.com/YDLIDAR/YDLidar-SDK.git | `2b7e756` | 1 |
| `OrbbecSDK_ROS2` | https://github.com/orbbec/OrbbecSDK_ROS2.git | `ae8df6e` | 0 |
| `navigation2` | https://github.com/ros-navigation/navigation2.git | `3c3db59d` | 1 |
| `costmap_converter` | https://github.com/rst-tu-dortmund/costmap_converter.git | `9565858` | 2 |

The robot password was blanked out in: `workspace/src/docker_setup.sh`, `workspace/src/readme.md`, `workspace/src/docs/README.md`.
